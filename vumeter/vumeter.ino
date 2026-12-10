// Spectrum analyzer / stereo VU meter on the UNO R4 WiFi 12x8 LED matrix, driven
// over USB serial by vis2serial running on piCorePlayer.
//
// Protocol, 115200 bps:
//   data:  0xFF, L, R, b0..b11   L/R channel levels, b0..b11 bands low->high
//   mode:  0xFE, m               m = 0 stereo VU, 1 spectrum
// Payload values are 0..253 and already log-scaled by the sender. 0xFE and 0xFF
// never occur in a payload, so either one can resynchronise the parser mid-frame.

#include "Arduino_LED_Matrix.h"

const int ROWS = 8;
const int COLS = 12;
const int NBANDS = 12;
const uint8_t MAX_VALUE = 253;
const unsigned long IDLE_MS = 2000;
const unsigned long PEAK_HOLD_MS = 600;
const unsigned long PEAK_FALL_MS = 60;

enum Mode : uint8_t { MODE_VU = 0, MODE_SPECTRUM = 1 };

ArduinoLEDMatrix matrix;
uint8_t frame[ROWS][COLS];

Mode mode = MODE_SPECTRUM;
uint8_t level[2];
uint8_t bands[NBANDS];
unsigned long lastData = 0;
unsigned long statBytes = 0, statFrames = 0, statLast = 0;

// Peak-hold markers, used only in VU mode. The spectrum view had them too, but
// they were dropped as visual noise on such a small matrix.
int peak[2];
unsigned long peakTime[2];

uint8_t rx[14];
int rxPos = -1;              // -1: between frames, waiting for a marker byte
bool rxMode = false;

void resetPeaks() {
  for (int i = 0; i < 2; i++) { peak[i] = 0; peakTime[i] = 0; }
}

void handleByte(uint8_t b) {
  statBytes++;
  if (b == 0xFF) { rxPos = 0; rxMode = false; return; }
  if (b == 0xFE) { rxPos = 0; rxMode = true; return; }
  if (rxPos < 0) return;
  if (rxMode) {
    if (b <= MODE_SPECTRUM && b != mode) { mode = (Mode)b; resetPeaks(); }
    rxPos = -1;
    return;
  }
  rx[rxPos++] = b;
  if (rxPos == 14) {
    level[0] = rx[0];
    level[1] = rx[1];
    memcpy(bands, rx + 2, NBANDS);
    lastData = millis();
    statFrames++;
    rxPos = -1;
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

void setup() {
  Serial.begin(115200);
  matrix.begin();
  resetPeaks();
}

void loop() {
  while (Serial.available()) handleByte(Serial.read());

  unsigned long now = millis();
  // Lets the host tell "nothing arrives" from "frames arrive but don't parse".
  if (now - statLast >= 1000) {
    statLast = now;
    Serial.print("rx bytes="); Serial.print(statBytes);
    Serial.print(" frames="); Serial.println(statFrames);
  }
  memset(frame, 0, sizeof(frame));
  if (lastData == 0 || now - lastData > IDLE_MS) {
    resetPeaks();
    drawIdle(now);
  } else if (mode == MODE_VU) {
    drawVU(now);
  } else {
    drawSpectrum();
  }
  matrix.renderBitmap(frame, ROWS, COLS);
  delay(10);
}
