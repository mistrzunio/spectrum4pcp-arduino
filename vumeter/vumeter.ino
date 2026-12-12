// Spectrum analyzer / stereo VU meter on the UNO R4 WiFi 12x8 LED matrix, driven
// over USB serial by vis2serial running on piCorePlayer.
//
// Protocol, 115200 bps:
//   data:  0xFF, L, R, b0..b11   L/R channel levels, b0..b11 bands low->high
//   mode:  0xFE, m               m = 0 stereo VU, 1 spectrum
//   text:  0xFE, 2, repeats, speed, len, len text bytes
//          scrolls the text `repeats` times at `speed` px/s, then back to the meter
// Payload values are 0..253 and already log-scaled by the sender. Text bytes are
// ISO-8859-1 (what Font_5x7 covers) except 0x80..0x8F, which carry the Polish
// letters below. 0xFE and 0xFF never occur inside a message (the sender folds
// thorn, 0xFE), so either one can resynchronise the parser mid-message.
//
// The sketch never writes to Serial. On the R4 WiFi, if the host stops reading
// (e.g. vis2serial idle while music is stopped), the ESP32 USB bridge appears to
// stall in both directions until the board is power-cycled. Periodic diagnostics
// output was removed for that reason.
//
// Needs the ArduinoGraphics library, for its 5x7 Latin-1 font data only. Its own text
// scrolling (endText(SCROLL_LEFT)) blocks until the scroll ends; Serial would go
// unread for seconds, so the scroller here is non-blocking and the meter frames
// keep being consumed while text is shown.

#include "ArduinoGraphics.h"
#include "Arduino_LED_Matrix.h"

const int ROWS = 8;
const int COLS = 12;
const int NBANDS = 12;
const uint8_t MAX_VALUE = 253;
const unsigned long IDLE_MS = 2000;
const unsigned long PEAK_HOLD_MS = 600;
const unsigned long PEAK_FALL_MS = 60;
const int TEXT_MAX = 160;
const int CHAR_W = 6;                 // 5 px glyph + 1 px gap

enum Mode : uint8_t { MODE_VU = 0, MODE_SPECTRUM = 1 };
const uint8_t CMD_TEXT = 2;

ArduinoLEDMatrix matrix;
uint8_t frame[ROWS][COLS];

Mode mode = MODE_SPECTRUM;
uint8_t level[2];
uint8_t bands[NBANDS];
unsigned long lastData = 0;

// Peak-hold markers, used only in VU mode. The spectrum view had them too, but
// they were dropped as visual noise on such a small matrix.
int peak[2];
unsigned long peakTime[2];

// Polish letters, which Font_5x7 lacks (they are in ISO-8859-2), as text bytes
// 0x80+i in the order ĄĆĘŁŃŚŹŻąćęłńśźż. Unlike Font_5x7's 7 rows these cover all
// 8 matrix rows: capitals carry their accent in the free top row, since the font
// leaves no room above them (its own Á, É... are drawn without accents).
const uint8_t PL_FIRST = 0x80;
const int PL_COUNT = 16;
const uint8_t PL_GLYPHS[PL_COUNT][ROWS] = {
  {0x00, 0x60, 0x90, 0x90, 0xF0, 0x90, 0x90, 0x08},  // U+0104
  {0x20, 0x60, 0x90, 0x80, 0x80, 0x90, 0x60, 0x00},  // U+0106
  {0x00, 0xF0, 0x80, 0xE0, 0x80, 0x80, 0xF0, 0x10},  // U+0118
  {0x00, 0x40, 0x40, 0x50, 0x60, 0xC0, 0x78, 0x00},  // U+0141
  {0x20, 0x90, 0xD0, 0xD0, 0xB0, 0xB0, 0x90, 0x00},  // U+0143
  {0x20, 0x60, 0x90, 0x40, 0x20, 0x90, 0x60, 0x00},  // U+015A
  {0x20, 0xF0, 0x10, 0x20, 0x40, 0x80, 0xF0, 0x00},  // U+0179
  {0x40, 0xF0, 0x10, 0x20, 0x40, 0x80, 0xF0, 0x00},  // U+017B
  {0x00, 0x00, 0x00, 0x70, 0x90, 0xB0, 0x50, 0x08},  // U+0105
  {0x00, 0x20, 0x40, 0x60, 0x80, 0x80, 0x60, 0x00},  // U+0107
  {0x00, 0x00, 0x00, 0x60, 0xB0, 0xC0, 0x60, 0x10},  // U+0119
  {0x00, 0x40, 0x40, 0x50, 0x60, 0xC0, 0x40, 0x60},  // U+0142
  {0x00, 0x20, 0x40, 0xE0, 0x90, 0x90, 0x90, 0x00},  // U+0144
  {0x00, 0x20, 0x40, 0x70, 0xC0, 0x30, 0xE0, 0x00},  // U+015B
  {0x00, 0x20, 0x40, 0xF0, 0x20, 0x40, 0xF0, 0x00},  // U+017A
  {0x00, 0x40, 0x00, 0xF0, 0x20, 0x40, 0xF0, 0x00},  // U+017C
};

struct Scroll {
  char text[TEXT_MAX];
  int len;
  uint8_t repeats;
  uint8_t speed;                      // px/s
  unsigned long start;
  bool active;
} scroll;

enum RxState : uint8_t { RX_IDLE, RX_DATA, RX_CMD, RX_TEXT_HDR, RX_TEXT };
RxState rxState = RX_IDLE;
uint8_t rx[14];
int rxPos;
uint8_t textHdr[3];                   // repeats, speed, len
char textBuf[TEXT_MAX];

void resetPeaks() {
  for (int i = 0; i < 2; i++) { peak[i] = 0; peakTime[i] = 0; }
}

void startScroll(const char *text, int len, uint8_t repeats, uint8_t speed) {
  if (len == 0 || repeats == 0 || speed == 0) return;
  memcpy(scroll.text, text, len);
  scroll.len = len;
  scroll.repeats = repeats;
  scroll.speed = speed;
  scroll.start = millis();
  scroll.active = true;
}

void handleByte(uint8_t b) {
  if (b == 0xFF) { rxState = RX_DATA; rxPos = 0; return; }
  if (b == 0xFE) { rxState = RX_CMD; return; }
  switch (rxState) {
    case RX_IDLE:
      return;
    case RX_DATA:
      rx[rxPos++] = b;
      if (rxPos == 14) {
        level[0] = rx[0];
        level[1] = rx[1];
        memcpy(bands, rx + 2, NBANDS);
        lastData = millis();
        rxState = RX_IDLE;
      }
      return;
    case RX_CMD:
      if (b == CMD_TEXT) { rxState = RX_TEXT_HDR; rxPos = 0; return; }
      if (b <= MODE_SPECTRUM && b != mode) { mode = (Mode)b; resetPeaks(); }
      rxState = RX_IDLE;
      return;
    case RX_TEXT_HDR:
      textHdr[rxPos++] = b;
      if (rxPos == 3) {
        rxPos = 0;
        rxState = textHdr[2] > 0 && textHdr[2] <= TEXT_MAX ? RX_TEXT : RX_IDLE;
      }
      return;
    case RX_TEXT:
      textBuf[rxPos++] = (char)b;
      if (rxPos == textHdr[2]) {
        startScroll(textBuf, rxPos, textHdr[0], textHdr[1]);
        rxState = RX_IDLE;
      }
      return;
  }
}

void updatePeak(int i, int value, unsigned long now) {
  if (value >= peak[i]) {
    peak[i] = value;
    peakTime[i] = now;
  } else if (now - peakTime[i] > PEAK_HOLD_MS && peak[i] > 0) {
    peak[i]--;
    // Backdate the timestamp so the next step comes after PEAK_FALL_MS
    // rather than after another full hold period.
    peakTime[i] = now - PEAK_HOLD_MS + PEAK_FALL_MS;
  }
}

void drawVU(unsigned long now) {
  // Two 3-row bars with a blank 2-row gap between them, so L and R read as separate.
  const int rowsFor[2][2] = { {0, 2}, {5, 7} };
  for (int ch = 0; ch < 2; ch++) {
    int len = (level[ch] * COLS + MAX_VALUE / 2) / MAX_VALUE;
    updatePeak(ch, len, now);
    for (int r = rowsFor[ch][0]; r <= rowsFor[ch][1]; r++) {
      for (int c = 0; c < len; c++) frame[r][c] = 1;
      if (peak[ch] > 0) frame[r][peak[ch] - 1] = 1;
    }
  }
}

void drawSpectrum() {
  for (int b = 0; b < NBANDS; b++) {
    int h = (bands[b] * ROWS + MAX_VALUE / 2) / MAX_VALUE;
    for (int i = 0; i < h; i++) frame[ROWS - 1 - i][b] = 1;
  }
}

// A blinking dot rather than a dark matrix, so "no data" is distinguishable
// from "board not powered".
void drawIdle(unsigned long now) {
  if ((now / 1000) % 2) frame[ROWS - 1][COLS - 1] = 1;
}

// Each pass starts with the text just off the right edge and ends when it has
// left on the left, so consecutive passes never overlap.
bool drawScroll(unsigned long now) {
  long passWidth = COLS + (long)scroll.len * CHAR_W;
  long offset = (long)((now - scroll.start) * scroll.speed / 1000);
  if (offset >= passWidth * scroll.repeats) {
    scroll.active = false;
    return false;
  }
  long x0 = offset % passWidth;
  for (int c = 0; c < COLS; c++) {
    long tx = x0 + c - COLS;
    if (tx < 0 || tx >= (long)scroll.len * CHAR_W) continue;
    int col = tx % CHAR_W;
    if (col >= Font_5x7.width) continue;
    uint8_t ch = (uint8_t)scroll.text[tx / CHAR_W];
    // Glyph rows are MSB-first; the 7-row font sits on matrix rows 1..7.
    const uint8_t *glyph;
    int top, height;
    if (ch >= PL_FIRST && ch < PL_FIRST + PL_COUNT) {
      glyph = PL_GLYPHS[ch - PL_FIRST]; top = 0; height = ROWS;
    } else {
      glyph = Font_5x7.data[ch]; top = 1; height = Font_5x7.height;
    }
    if (!glyph) continue;
    for (int r = 0; r < height; r++)
      if (glyph[r] & (0x80 >> col)) frame[top + r][c] = 1;
  }
  return true;
}

void drawMeter(unsigned long now) {
  if (lastData == 0 || now - lastData > IDLE_MS) {
    resetPeaks();
    drawIdle(now);
  } else if (mode == MODE_VU) {
    drawVU(now);
  } else {
    drawSpectrum();
  }
}

void setup() {
  Serial.begin(115200);
  matrix.begin();
  resetPeaks();
}

void loop() {
  while (Serial.available()) handleByte(Serial.read());

  unsigned long now = millis();
  memset(frame, 0, sizeof(frame));
  if (!(scroll.active && drawScroll(now))) drawMeter(now);
  matrix.renderBitmap(frame, ROWS, COLS);
  delay(10);
}
