// vis2serial: feeds the vumeter.ino sketch with a 12-band spectrum of whatever
// squeezelite is playing, read from its visualizer shared memory (squeezelite -v;
// in pCP: VISUALISER="yes").
//
// Build on the Pi:  gcc -O2 -o vis2serial vis2serial.c -lm
// Usage:            vis2serial [-r repeats] [-s px_per_s] [-d delay_s] [-t text] [/dev/ttyACMx]
//   -r  how many times the artist/title scrolls after each track change
//       (default 1, 0 = off)
//   -s  scroll speed in pixels per second (default 37)
//   -d  seconds of spectrum before the title scrolls (default 5)
//   -t  scroll this text (UTF-8) once the board is open, after the delay (for testing)
//   The serial port defaults to the board found by USB id.
//
// Written in C rather than Python because pCP ships Python without numpy; this
// keeps it a single dependency-free binary.

#include <arpa/inet.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <netinet/in.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

// Must match VIS_BUF_SIZE in squeezelite's output_vis.c.
#define VIS_BUF_SIZE 16384

// 2048 is the smallest power of two that gives each of the lowest bands
// (40-66 Hz, 66-109 Hz) bins of its own at 44.1 kHz; with 1024 they share one.
#define FFT_N 2048

#define NBANDS 12
#define FPS 30
#define F_LO 40.0
#define F_HI 16000.0

// DB_RANGE spreads ~5 dB per LED over the 8 rows; a starting point, not yet
// tuned on real music.
#define DB_RANGE 42.0

// The AGC ceiling is the loudest level of the last AGC_WINDOW_S seconds of
// playback. Only peaks reach the top row, and a quieter passage visibly drops
// for that long before the display re-adapts to it. The previous design (jump to
// the current loudest band, decay 3 dB/s) re-caught the ceiling on nearly every
// beat, so the loudest band always sat at the top and loudness changes vanished.
// Longer windows show more of a track's dynamics; shorter ones adapt faster.
#define AGC_WINDOW_S 5
#define AGC_FRAMES (AGC_WINDOW_S * FPS)

// Per-frame multiplier on falling bars: half-life ~3 frames (~100 ms at 30 fps).
#define RELEASE 0.80

// hdr->updated has one-second resolution, so anything below 2 s would blank the
// display between updates.
#define STALE_SECONDS 2

// 0xFE and 0xFF are frame markers in the protocol, so payload tops out at 253.
#define MAX_VALUE 253

// Layout of squeezelite's struct vis_t on pCP's 32-bit (armv7, glibc) userland,
// confirmed from the shm size: 32820 = 52-byte header + 16384 * 2.
// A 64-bit build would have a larger rwlock and time_t, shifting every field.
//
// The rwlock is deliberately not taken: locking needs a writable mapping, and if
// this process died holding the lock, squeezelite's output thread would block and
// audio would stop. A torn read only costs one slightly wrong frame.
struct vis_hdr {
  uint8_t rwlock[32];
  uint32_t buf_size;
  uint32_t buf_index;        // next write position, counted in s16 samples
  uint32_t running;          // C bool padded to 4 bytes; only the first byte is valid
  uint32_t rate;
  uint32_t updated;          // 32-bit time_t
};
#define HEADER_SIZE sizeof(struct vis_hdr)

// The board is looked up by USB id on every (re)open rather than by a fixed
// device name: after an unplug the kernel hands out the next free ttyACM number,
// so a replugged board can come back as ttyACM1.
#define BOARD_VID "2341"
#define BOARD_PID "1002"   // UNO R4 WiFi

static const char *serial_arg = NULL;
static char serial_path[300];   // "/dev/" + d_name (up to 255) must fit
static int serial_fd = -1;

static int read_sysfs(const char *path, char *buf, size_t n) {
  FILE *f = fopen(path, "r");
  if (!f) return -1;
  int ok = fgets(buf, n, f) != NULL;
  fclose(f);
  if (!ok) return -1;
  buf[strcspn(buf, "\n")] = 0;
  return 0;
}

static int find_board(char *out, size_t n) {
  DIR *d = opendir("/sys/class/tty");
  if (!d) return -1;
  struct dirent *e;
  int found = -1;
  while (found < 0 && (e = readdir(d))) {
    if (strncmp(e->d_name, "ttyACM", 6) != 0) continue;
    char p[300], vid[8], pid[8];
    // device/ is the USB interface; idVendor/idProduct live on its parent device.
    snprintf(p, sizeof p, "/sys/class/tty/%s/device/../idVendor", e->d_name);
    if (read_sysfs(p, vid, sizeof vid) < 0) continue;
    snprintf(p, sizeof p, "/sys/class/tty/%s/device/../idProduct", e->d_name);
    if (read_sysfs(p, pid, sizeof pid) < 0) continue;
    if (strcmp(vid, BOARD_VID) == 0 && strcmp(pid, BOARD_PID) == 0) {
      snprintf(out, n, "/dev/%s", e->d_name);
      found = 0;
    }
  }
  closedir(d);
  return found;
}

// squeezelite names the segment after the player MAC, e.g. squeezelite-b8:27:eb:..
// That MAC is also the player id LMS uses, so it is kept for the LMS client.
static char player_id[64];

static int open_shm(void) {
  DIR *d = opendir("/dev/shm");
  if (!d) return -1;
  struct dirent *e;
  char path[300] = "";
  while ((e = readdir(d)))
    if (strncmp(e->d_name, "squeezelite-", 12) == 0) {
      snprintf(path, sizeof path, "/dev/shm/%s", e->d_name);
      snprintf(player_id, sizeof player_id, "%s", e->d_name + 12);
      break;
    }
  closedir(d);
  return path[0] ? open(path, O_RDONLY) : -1;
}

// Non-blocking, because a blocking write() stalls forever once the board stops
// reading (seen on macOS: the process hung in the kernel and could not be killed).
// HUPCL is cleared so closing the port never drops DTR, which resets many boards.
static void serial_open(void) {
  if (serial_arg)
    snprintf(serial_path, sizeof serial_path, "%s", serial_arg);
  else if (find_board(serial_path, sizeof serial_path) < 0)
    return;
  serial_fd = open(serial_path, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (serial_fd < 0) return;
  struct termios t;
  tcgetattr(serial_fd, &t);
  cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~HUPCL;
  cfsetispeed(&t, B115200);
  cfsetospeed(&t, B115200);
  tcsetattr(serial_fd, TCSANOW, &t);
  fprintf(stderr, "vis2serial: opened %s\n", serial_path);
}

static void serial_close(const char *op, int err) {
  fprintf(stderr, "vis2serial: %s on %s failed (%s), closing port\n",
          op, serial_path, err ? strerror(err) : "hangup");
  // close() on a tty waits for pending output to drain; after an unplug it
  // never would.
  tcflush(serial_fd, TCOFLUSH);
  close(serial_fd);
  serial_fd = -1;
}

// Frames are disposable: on EAGAIN the frame is dropped rather than queued, since
// a stale spectrum is worse than a skipped one.
static void serial_send(const uint8_t *buf, size_t n) {
  if (serial_fd < 0) {
    static time_t last_try;
    time_t now = time(NULL);
    if (now - last_try < 2) return;
    last_try = now;
    serial_open();
    if (serial_fd < 0) return;
  }
  ssize_t w = write(serial_fd, buf, n);
  if (w < 0 && errno != EAGAIN) serial_close("write", errno);
}

// Called every tick, music or not, for two reasons:
// - An older or debug sketch that prints would otherwise fill the host buffer
//   during long pauses, which appears to wedge the R4 WiFi USB bridge until a
//   power cycle.
// - It is the only way to notice an unplug while nothing is being written: a
//   hung-up tty reads as EOF (0) or EIO. Holding the dead fd open keeps its
//   ttyACM number taken, so the replugged board would get a different name.
static void serial_drain(void) {
  if (serial_fd < 0) return;
  uint8_t junk[256];
  for (;;) {
    ssize_t r = read(serial_fd, junk, sizeof junk);
    if (r > 0) continue;
    if (r == 0) serial_close("read", 0);
    else if (errno != EAGAIN && errno != EINTR) serial_close("read", errno);
    return;
  }
}

// Text frames are sent only while the port is open, i.e. while music plays;
// a track title that arrives with the board unplugged is simply not shown.
#define TEXT_MAX 160          // must match TEXT_MAX in vumeter.ino

static int scroll_repeats = 1;
// Chosen by the user: 1.5x the ~25 px/s first proposed as a comfortable
// reading speed. A 35-character "Artist - Title" (~210 px) takes ~6 s per pass.
static int scroll_speed = 37;
static int scroll_delay = 5;

static void serial_send_text(const char *text) {
  if (serial_fd < 0 || scroll_repeats == 0) return;
  size_t len = strlen(text);
  if (len == 0) return;
  if (len > TEXT_MAX) len = TEXT_MAX;
  uint8_t msg[5 + TEXT_MAX] = {0xFE, 2, (uint8_t)scroll_repeats, (uint8_t)scroll_speed,
                               (uint8_t)len};
  memcpy(msg + 5, text, len);
  ssize_t w = write(serial_fd, msg, 5 + len);
  if (w < 0 && errno != EAGAIN) serial_close("write", errno);
}

// The title waits scroll_delay seconds so each track opens with the spectrum.
// A track change during the wait replaces the pending title, so skipping
// quickly through a playlist shows only the track that stays.
static char delayed_text[520];          // serial_send_text truncates to TEXT_MAX
static time_t delayed_at;

static void queue_text(const char *text) {
  snprintf(delayed_text, sizeof delayed_text, "%s", text);
  delayed_at = time(NULL) + scroll_delay;
}

static void send_due_text(void) {
  if (!delayed_text[0] || time(NULL) < delayed_at) return;
  serial_send_text(delayed_text);
  delayed_text[0] = 0;
}

// --- Track titles from LMS ---------------------------------------------------
// LMS's CLI (port 9090) pushes "<player> playlist newsong ..." on every track
// change, including AirPlay via ShairTunes2W and title changes on radio streams.
// Everything here is non-blocking and optional: with LMS down the spectrum
// keeps running and the client retries every LMS_RETRY_S seconds.

#define LMS_PORT 9090
#define LMS_RETRY_S 5

static int lms_fd = -1;
static char lms_buf[4096];
static size_t lms_len;
static char pending_artist[256];

static int hexval(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

static void url_decode(const char *in, char *out, size_t n) {
  size_t o = 0;
  while (*in && o + 1 < n) {
    int hi, lo;
    if (in[0] == '%' && (hi = hexval(in[1])) >= 0 && (lo = hexval(in[2])) >= 0) {
      out[o++] = (char)(hi * 16 + lo);
      in += 3;
    } else {
      out[o++] = *in++;
    }
  }
  out[o] = 0;
}

// Text goes to the board as ISO-8859-1, which the sketch's font covers, plus
// bytes 0x80..0x8F for the 16 Polish letters (ISO-8859-2 only) that the sketch
// draws itself. Anything else is folded to a close ASCII character or '?'.
static const uint32_t POLISH[16] = {          // order must match PL_GLYPHS in vumeter.ino
  0x104, 0x106, 0x118, 0x141, 0x143, 0x15A, 0x179, 0x17B,   // ĄĆĘŁŃŚŹŻ
  0x105, 0x107, 0x119, 0x142, 0x144, 0x15B, 0x17A, 0x17C,   // ąćęłńśźż
};
static const struct { uint32_t cp; char ascii; } FOLD[] = {
  {0xFE, 't'},                                // thorn: 0xFE is the protocol marker
  {0xFF, 'y'},                                // not in the font
  {0x2013, '-'}, {0x2014, '-'}, {0x2018, '\''}, {0x2019, '\''}, {0x201C, '"'}, {0x201D, '"'},
};

static uint8_t to_matrix_byte(uint32_t cp) {
  for (size_t i = 0; i < sizeof FOLD / sizeof FOLD[0]; i++)
    if (FOLD[i].cp == cp) return (uint8_t)FOLD[i].ascii;
  if ((cp >= 0x20 && cp <= 0x7E) || (cp >= 0xA0 && cp <= 0xFD)) return (uint8_t)cp;
  for (int i = 0; i < 16; i++)
    if (POLISH[i] == cp) return (uint8_t)(0x80 + i);
  return '?';
}

static void utf8_to_matrix(const char *in, char *out, size_t n) {
  const unsigned char *p = (const unsigned char *)in;
  size_t o = 0;
  while (*p && o + 1 < n) {
    uint32_t cp;
    int extra;
    if (*p < 0x80) { cp = *p; extra = 0; }
    else if ((*p & 0xE0) == 0xC0) { cp = *p & 0x1F; extra = 1; }
    else if ((*p & 0xF0) == 0xE0) { cp = *p & 0x0F; extra = 2; }
    else if ((*p & 0xF8) == 0xF0) { cp = *p & 0x07; extra = 3; }
    else { p++; continue; }                     // stray continuation byte
    p++;
    for (; extra > 0 && (*p & 0xC0) == 0x80; extra--) cp = (cp << 6) | (*p++ & 0x3F);
    if (extra > 0) continue;                    // truncated sequence
    if (cp < 0x20) continue;                    // control characters
    out[o++] = (char)to_matrix_byte(cp);
  }
  out[o] = 0;
}

static void lms_close(void) {
  close(lms_fd);
  lms_fd = -1;
  lms_len = 0;
}

static void lms_send(const char *cmd) {
  if (write(lms_fd, cmd, strlen(cmd)) < 0 && errno != EAGAIN) lms_close();
}

// A blocking connect is fine: to localhost it either succeeds or is refused at once.
static void lms_connect(void) {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return;
  struct sockaddr_in a = {0};
  a.sin_family = AF_INET;
  a.sin_port = htons(LMS_PORT);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (connect(fd, (struct sockaddr *)&a, sizeof a) < 0) { close(fd); return; }
  fcntl(fd, F_SETFL, O_NONBLOCK);
  lms_fd = fd;
  lms_send("subscribe playlist\n");
  fprintf(stderr, "vis2serial: connected to LMS CLI\n");
}

// Lines are "<player> <cmd> <args...>", every token URL-encoded. On newsong we
// ask for artist and title; LMS answers in order, so the title reply completes
// the text.
static void lms_handle_line(char *line) {
  char *tok[3] = {0}, *save = NULL;
  int ntok = 0;
  for (char *t = strtok_r(line, " ", &save); t && ntok < 3; t = strtok_r(NULL, " ", &save))
    tok[ntok++] = t;
  if (ntok < 2) return;
  char id[64];
  url_decode(tok[0], id, sizeof id);
  if (strcmp(id, player_id) != 0) return;

  const char *arg = ntok > 2 && strcmp(tok[2], "?") != 0 ? tok[2] : "";
  if (strcmp(tok[1], "playlist") == 0 && strcmp(arg, "newsong") == 0) {
    char cmd[200];
    snprintf(cmd, sizeof cmd, "%s artist ?\n%s title ?\n", tok[0], tok[0]);
    lms_send(cmd);
  } else if (strcmp(tok[1], "artist") == 0) {
    char raw[512];
    url_decode(arg, raw, sizeof raw);
    utf8_to_matrix(raw, pending_artist, sizeof pending_artist);
  } else if (strcmp(tok[1], "title") == 0) {
    char raw[512], title[256];
    char text[sizeof pending_artist + sizeof title + 3];   // serial_send_text truncates
    url_decode(arg, raw, sizeof raw);
    utf8_to_matrix(raw, title, sizeof title);
    if (pending_artist[0] && title[0])
      snprintf(text, sizeof text, "%s - %s", pending_artist, title);
    else
      snprintf(text, sizeof text, "%s", title[0] ? title : pending_artist);
    pending_artist[0] = 0;
    queue_text(text);
  }
}

static void lms_poll(void) {
  if (scroll_repeats == 0 || !player_id[0]) return;
  if (lms_fd < 0) {
    static time_t last_try;
    time_t now = time(NULL);
    if (now - last_try < LMS_RETRY_S) return;
    last_try = now;
    lms_connect();
    if (lms_fd < 0) return;
  }
  for (;;) {
    ssize_t r = read(lms_fd, lms_buf + lms_len, sizeof lms_buf - 1 - lms_len);
    if (r == 0 || (r < 0 && errno != EAGAIN && errno != EINTR)) { lms_close(); return; }
    if (r < 0) return;
    lms_len += r;
    lms_buf[lms_len] = 0;
    char *start = lms_buf, *nl;
    while ((nl = strchr(start, '\n'))) {
      *nl = 0;
      if (nl > start && nl[-1] == '\r') nl[-1] = 0;
      lms_handle_line(start);
      if (lms_fd < 0) return;
      start = nl + 1;
    }
    lms_len -= start - lms_buf;
    memmove(lms_buf, start, lms_len);
    if (lms_len == sizeof lms_buf - 1) lms_len = 0;   // over-long line: drop it
  }
}

static void fft(float *re, float *im, int n) {
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
  }
  for (int len = 2; len <= n; len <<= 1) {
    float ang = -2 * M_PI / len;
    float wr = cosf(ang), wi = sinf(ang);
    for (int i = 0; i < n; i += len) {
      float cr = 1, ci = 0;
      for (int k = 0; k < len / 2; k++) {
        int a = i + k, b = i + k + len / 2;
        float xr = re[b] * cr - im[b] * ci;
        float xi = re[b] * ci + im[b] * cr;
        re[b] = re[a] - xr; im[b] = im[a] - xi;
        re[a] += xr; im[a] += xi;
        float nr = cr * wr - ci * wi;
        ci = cr * wi + ci * wr;
        cr = nr;
      }
    }
  }
}

// Sliding-window maximum over the last AGC_FRAMES values. A linear scan of 150
// doubles per frame is cheaper than maintaining a monotonic deque here.
struct rolling_max {
  double v[AGC_FRAMES];
  int next, count;
};

static double rolling_max_push(struct rolling_max *r, double x) {
  r->v[r->next] = x;
  r->next = (r->next + 1) % AGC_FRAMES;
  if (r->count < AGC_FRAMES) r->count++;
  double m = r->v[0];
  for (int i = 1; i < r->count; i++)
    if (r->v[i] > m) m = r->v[i];
  return m;
}

static uint8_t to_byte(double db, double ceiling) {
  double v = (db - (ceiling - DB_RANGE)) / DB_RANGE;
  if (v < 0) v = 0;
  if (v > 1) v = 1;
  return (uint8_t)(v * MAX_VALUE + 0.5);
}

int main(int argc, char **argv) {
  const char *test_text = NULL;
  int opt;
  while ((opt = getopt(argc, argv, "r:s:d:t:")) != -1) {
    switch (opt) {
      case 'r': scroll_repeats = atoi(optarg); break;
      case 's': scroll_speed = atoi(optarg); break;
      case 'd': scroll_delay = atoi(optarg); break;
      case 't': test_text = optarg; break;
      default:
        fprintf(stderr, "usage: %s [-r repeats] [-s px_per_s] [-d delay_s] [-t text] [/dev/ttyACMx]\n", argv[0]);
        return 2;
    }
  }
  // Both go out as single protocol bytes, which must stay below the 0xFE marker.
  if (scroll_repeats < 0) scroll_repeats = 0;
  if (scroll_repeats > 20) scroll_repeats = 20;
  if (scroll_speed < 1) scroll_speed = 1;
  if (scroll_speed > 200) scroll_speed = 200;
  if (scroll_delay < 0) scroll_delay = 0;
  if (optind < argc) serial_arg = argv[optind];

  static float hann[FFT_N], re[FFT_N], im[FFT_N];
  for (int i = 0; i < FFT_N; i++)
    hann[i] = 0.5f - 0.5f * cosf(2 * M_PI * i / (FFT_N - 1));

  const struct vis_hdr *hdr = NULL;
  const int16_t *buf = NULL;
  // The window counts played frames only (paused/stale ticks `continue` below),
  // so after a pause the ceiling resumes from the music before it.
  static struct rolling_max band_peak, level_peak;
  double shown[NBANDS] = {0};

  for (;;) {
    usleep(1000000 / FPS);
    serial_drain();

    if (!hdr) {
      int fd = open_shm();
      if (fd < 0) { sleep(1); continue; }
      void *m = mmap(NULL, HEADER_SIZE + VIS_BUF_SIZE * 2, PROT_READ, MAP_SHARED, fd, 0);
      close(fd);
      if (m == MAP_FAILED) { sleep(1); continue; }
      hdr = m;
      buf = (const int16_t *)((const uint8_t *)m + HEADER_SIZE);
      fprintf(stderr, "vis2serial: attached to squeezelite\n");
    }

    lms_poll();
    if (test_text) {
      char text[TEXT_MAX + 1];
      utf8_to_matrix(test_text, text, sizeof text);
      queue_text(text);
      test_text = NULL;
    }
    send_due_text();

    // Sending nothing lets the sketch fall back to its idle screen.
    if (!(hdr->running & 0xff) || time(NULL) - (time_t)hdr->updated > STALE_SECONDS)
      continue;

    uint32_t rate = hdr->rate ? hdr->rate : 44100;
    uint32_t idx = hdr->buf_index % VIS_BUF_SIZE;
    int start = (int)idx - FFT_N * 2;
    if (start < 0) start += VIS_BUF_SIZE;
    double sumL = 0, sumR = 0;
    for (int i = 0; i < FFT_N; i++) {
      int p = (start + i * 2) % VIS_BUF_SIZE;
      float l = buf[p] / 32768.0f, r = buf[p + 1] / 32768.0f;
      sumL += l * l;
      sumR += r * r;
      re[i] = (l + r) * 0.5f * hann[i];
      im[i] = 0;
    }
    fft(re, im, FFT_N);

    double band_db[NBANDS], max_db = -200;
    for (int b = 0; b < NBANDS; b++) {
      double f0 = F_LO * pow(F_HI / F_LO, (double)b / NBANDS);
      double f1 = F_LO * pow(F_HI / F_LO, (double)(b + 1) / NBANDS);
      int k0 = (int)(f0 * FFT_N / rate), k1 = (int)(f1 * FFT_N / rate);
      if (k0 < 1) k0 = 1;
      if (k1 <= k0) k1 = k0 + 1;
      if (k1 > FFT_N / 2) k1 = FFT_N / 2;
      double p = 0;
      for (int k = k0; k < k1; k++) p += re[k] * re[k] + im[k] * im[k];
      // Summing power over log-spaced bands already makes pink noise flat. Music
      // has less treble than pink noise, so the 1.5 dB per band (~2 dB/octave)
      // tilt keeps the right side alive. It is a guess, to retune on real music.
      band_db[b] = 10 * log10(p + 1e-12) + b * 1.5;
      if (band_db[b] > max_db) max_db = band_db[b];
    }
    double dbL = 10 * log10(sumL / FFT_N + 1e-12);
    double dbR = 10 * log10(sumR / FFT_N + 1e-12);

    double band_ceiling = rolling_max_push(&band_peak, max_db);
    double level_ceiling = rolling_max_push(&level_peak, dbL > dbR ? dbL : dbR);

    uint8_t frame[3 + NBANDS];
    frame[0] = 0xFF;
    frame[1] = to_byte(dbL, level_ceiling);
    frame[2] = to_byte(dbR, level_ceiling);
    for (int b = 0; b < NBANDS; b++) {
      double v = to_byte(band_db[b], band_ceiling);
      shown[b] = v > shown[b] ? v : shown[b] * RELEASE;
      frame[3 + b] = (uint8_t)(shown[b] + 0.5);
    }
    serial_send(frame, sizeof frame);
  }
}
