// vis2serial: feeds the vumeter.ino sketch with a 12-band spectrum of whatever
// squeezelite is playing, read from its visualizer shared memory (squeezelite -v;
// in pCP: VISUALISER="yes").
//
// Build on the Pi:  gcc -O2 -o vis2serial vis2serial.c -lm
// Usage:            vis2serial [/dev/ttyACMx]   (default: find the board by USB id)
//
// Written in C rather than Python because pCP ships Python without numpy; this
// keeps it a single dependency-free binary.

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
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
static int open_shm(void) {
  DIR *d = opendir("/dev/shm");
  if (!d) return -1;
  struct dirent *e;
  char path[300] = "";
  while ((e = readdir(d)))
    if (strncmp(e->d_name, "squeezelite-", 12) == 0) {
      snprintf(path, sizeof path, "/dev/shm/%s", e->d_name);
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
  if (argc > 1) serial_arg = argv[1];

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
