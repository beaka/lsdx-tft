// Display_TFT.cpp
#include "RadioDisplay.h"

#ifdef USE_TFT_DISPLAY

// ============================================================================
// Non-Blocking ILI9341 320x240 Transceiver Dashboard (Hardware SPI)
// ============================================================================
// TFT Control Pins (Hardware SPI uses D11=MOSI, D13=SCK)
#define TFT_CS_PORT PORTB
#define TFT_CS_DDR DDRB
#define TFT_CS_BIT PB2  // D10

#define TFT_DC_PORT PORTD
#define TFT_DC_DDR DDRD
#define TFT_DC_BIT PD5  // D5

#define TFT_RST_PORT PORTC
#define TFT_RST_DDR DDRC
#define TFT_RST_BIT PC3  // A3

#define TFT_CS_LOW() (TFT_CS_PORT &= ~(1 << TFT_CS_BIT))
#define TFT_CS_HIGH() (TFT_CS_PORT |= (1 << TFT_CS_BIT))
#define TFT_DC_CMD() (TFT_DC_PORT &= ~(1 << TFT_DC_BIT))
#define TFT_DC_DATA() (TFT_DC_PORT |= (1 << TFT_DC_BIT))

// RGB565 Palette
#define CLR_BG 0x0000      // Black
#define CLR_PANEL 0x10A2   // Slate Dark Blue-Gray
#define CLR_BORDER 0x3186  // Muted Steel
#define CLR_VFO 0x07FF     // Cyan
#define CLR_AMBER 0xFD20   // Amber / Orange
#define CLR_YELLOW 0xFFE0  // Yellow
#define CLR_GREEN 0x07E0   // S-Meter Green
#define CLR_RED 0xF800     // TX / Over-S9 Red
#define CLR_TEXT 0xFFFF    // Crisp White
#define CLR_DIM 0x2104     // Unlit Meter Segment

// Compact 5x7 ASCII Font (' ' to 'Z') in PROGMEM
static const uint8_t FONT5X7[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5F, 0x00, 0x00, 0x00, 0x07, 0x00, 0x07, 0x00,
  0x14, 0x7F, 0x14, 0x7F, 0x14, 0x24, 0x2A, 0x7F, 0x2A, 0x12, 0x23, 0x13, 0x08, 0x64, 0x62,
  0x36, 0x49, 0x55, 0x22, 0x50, 0x00, 0x05, 0x03, 0x00, 0x00, 0x00, 0x1C, 0x22, 0x41, 0x00,
  0x00, 0x41, 0x22, 0x1C, 0x00, 0x14, 0x08, 0x3E, 0x08, 0x14, 0x08, 0x08, 0x3E, 0x08, 0x08,
  0x00, 0x50, 0x30, 0x00, 0x00, 0x08, 0x08, 0x08, 0x08, 0x08, 0x00, 0x60, 0x60, 0x00, 0x00,
  0x20, 0x10, 0x08, 0x04, 0x02, 0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00, 0x42, 0x7F, 0x40, 0x00,
  0x42, 0x61, 0x51, 0x49, 0x46, 0x21, 0x41, 0x45, 0x4B, 0x31, 0x18, 0x14, 0x12, 0x7F, 0x10,
  0x27, 0x45, 0x45, 0x45, 0x39, 0x3C, 0x4A, 0x49, 0x49, 0x30, 0x01, 0x71, 0x09, 0x05, 0x03,
  0x36, 0x49, 0x49, 0x49, 0x36, 0x06, 0x49, 0x49, 0x29, 0x1E, 0x00, 0x36, 0x36, 0x00, 0x00,
  0x00, 0x56, 0x36, 0x00, 0x00, 0x08, 0x14, 0x22, 0x41, 0x00, 0x14, 0x14, 0x14, 0x14, 0x14,
  0x00, 0x41, 0x22, 0x14, 0x08, 0x02, 0x01, 0x51, 0x09, 0x06, 0x32, 0x49, 0x79, 0x41, 0x3E,
  0x7E, 0x11, 0x11, 0x11, 0x7E, 0x7F, 0x49, 0x49, 0x49, 0x36, 0x3E, 0x41, 0x41, 0x41, 0x22,
  0x7F, 0x41, 0x41, 0x22, 0x1C, 0x7F, 0x49, 0x49, 0x49, 0x41, 0x7F, 0x09, 0x09, 0x09, 0x01,
  0x3E, 0x41, 0x49, 0x49, 0x7A, 0x7F, 0x08, 0x08, 0x08, 0x7F, 0x00, 0x41, 0x7F, 0x41, 0x00,
  0x20, 0x40, 0x41, 0x3F, 0x01, 0x7F, 0x08, 0x14, 0x22, 0x41, 0x7F, 0x40, 0x40, 0x40, 0x40,
  0x7F, 0x02, 0x0C, 0x02, 0x7F, 0x7F, 0x04, 0x08, 0x10, 0x7F, 0x3E, 0x41, 0x41, 0x41, 0x3E,
  0x7F, 0x09, 0x09, 0x09, 0x06, 0x3E, 0x41, 0x51, 0x21, 0x5E, 0x7F, 0x09, 0x19, 0x29, 0x46,
  0x46, 0x49, 0x49, 0x49, 0x31, 0x01, 0x01, 0x7F, 0x01, 0x01, 0x3F, 0x40, 0x40, 0x40, 0x3F,
  0x1F, 0x20, 0x40, 0x20, 0x1F, 0x3F, 0x40, 0x38, 0x40, 0x3F, 0x63, 0x14, 0x08, 0x14, 0x63,
  0x07, 0x08, 0x70, 0x08, 0x07, 0x61, 0x51, 0x49, 0x45, 0x43
};

// ----------------------------------------------------------------------------
// Low-Level SPI & Primitive Helpers
// ----------------------------------------------------------------------------
static inline uint8_t spiFastXfer(uint8_t data) {
  SPDR = data;
  while (!(SPSR & (1 << SPIF)))
    ;
  return SPDR;
}

static void tftWriteCmd(uint8_t cmd) {
  TFT_DC_CMD();
  TFT_CS_LOW();
  spiFastXfer(cmd);
  TFT_CS_HIGH();
}

static void tftWriteData(uint8_t data) {
  TFT_DC_DATA();
  TFT_CS_LOW();
  spiFastXfer(data);
  TFT_CS_HIGH();
}

static void tftSetWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  TFT_CS_LOW();
  TFT_DC_CMD();
  spiFastXfer(0x2A);
  TFT_DC_DATA();
  spiFastXfer(x0 >> 8);
  spiFastXfer(x0 & 0xFF);
  spiFastXfer(x1 >> 8);
  spiFastXfer(x1 & 0xFF);

  TFT_DC_CMD();
  spiFastXfer(0x2B);
  TFT_DC_DATA();
  spiFastXfer(y0 >> 8);
  spiFastXfer(y0 & 0xFF);
  spiFastXfer(y1 >> 8);
  spiFastXfer(y1 & 0xFF);

  TFT_DC_CMD();
  spiFastXfer(0x2C);
  TFT_DC_DATA();
}

static void tftFillRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
  if (w == 0 || h == 0) return;
  tftSetWindow(x, y, x + w - 1, y + h - 1);
  uint8_t hi = color >> 8, lo = color & 0xFF;
  uint32_t total = (uint32_t)w * (uint32_t)h;
  while (total--) {
    spiFastXfer(hi);
    spiFastXfer(lo);
  }
  TFT_CS_HIGH();
}

static void tftDrawRect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
  tftFillRect(x, y, w, 1, color);
  tftFillRect(x, y + h - 1, w, 1, color);
  tftFillRect(x, y, 1, h, color);
  tftFillRect(x + w - 1, y, 1, h, color);
}

static void tftDrawChar(uint16_t x, uint16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale) {
  if (c >= 'a' && c <= 'z') c -= 32;
  uint8_t idx = (c >= 32 && c <= 90) ? (c - 32) : 0;
  uint8_t cols[5];
  for (uint8_t i = 0; i < 5; i++) {
    cols[i] = pgm_read_byte(&FONT5X7[idx * 5 + i]);
  }
  uint16_t w = 6 * scale;
  uint16_t h = 8 * scale;
  tftSetWindow(x, y, x + w - 1, y + h - 1);
  uint8_t fgHi = fg >> 8, fgLo = fg & 0xFF;
  uint8_t bgHi = bg >> 8, bgLo = bg & 0xFF;
  for (uint8_t row = 0; row < 8; row++) {
    for (uint8_t sy = 0; sy < scale; sy++) {
      for (uint8_t col = 0; col < 6; col++) {
        bool on = (col < 5 && row < 7) ? ((cols[col] >> row) & 0x01) : false;
        uint8_t hi = on ? fgHi : bgHi;
        uint8_t lo = on ? fgLo : bgLo;
        for (uint8_t sx = 0; sx < scale; sx++) {
          spiFastXfer(hi);
          spiFastXfer(lo);
        }
      }
    }
  }
  TFT_CS_HIGH();
}

static void tftDrawStr(uint16_t x, uint16_t y, const char *str, uint16_t fg, uint16_t bg, uint8_t scale) {
  while (*str) {
    tftDrawChar(x, y, *str++, fg, bg, scale);
    x += 6 * scale;
  }
}

static void tftDrawFlashStr(uint16_t x, uint16_t y, const __FlashStringHelper *fstr, uint16_t fg, uint16_t bg, uint8_t scale) {
  PGM_P p = reinterpret_cast<PGM_P>(fstr);
  while (true) {
    char c = (char)pgm_read_byte(p++);
    if (!c) break;
    tftDrawChar(x, y, c, fg, bg, scale);
    x += 6 * scale;
  }
}

// ----------------------------------------------------------------------------
// Hardware Init (Unified Entry Point)
// ----------------------------------------------------------------------------
void setupDisplay() {
  TFT_CS_DDR |= (1 << TFT_CS_BIT);
  TFT_DC_DDR |= (1 << TFT_DC_BIT);
  TFT_RST_DDR |= (1 << TFT_RST_BIT);
  TFT_CS_HIGH();

  // Hardware SPI Master, Mode 0, F_CPU/2 = 16 MHz @ 32 MHz LGT8F328P
  DDRB |= (1 << DDB3) | (1 << DDB5);  // MOSI & SCK outputs
  SPCR = (1 << SPE) | (1 << MSTR);
  SPSR = (1 << SPI2X);

  // Hardware reset pulse
  TFT_RST_PORT |= (1 << TFT_RST_BIT);
  delay(5);
  TFT_RST_PORT &= ~(1 << TFT_RST_BIT);
  delay(15);
  TFT_RST_PORT |= (1 << TFT_RST_BIT);
  delay(120);

  tftWriteCmd(0x01);
  delay(120);         // Software Reset
  tftWriteCmd(0x28);  // Display OFF

  tftWriteCmd(0x3A);
  tftWriteData(0x55);  // 16-bit RGB565 pixel format
  tftWriteCmd(0x36);
  tftWriteData(0x28);  // Landscape 320x240, BGR color order

  tftWriteCmd(0x11);
  delay(120);         // Sleep Out
  tftWriteCmd(0x29);  // Display ON

  tftFillRect(0, 0, 320, 240, CLR_BG);  // cleared once here (ISR not running yet)
}

// ----------------------------------------------------------------------------
// Widget 1: Amateur Band Helper
// ----------------------------------------------------------------------------
static const __FlashStringHelper *getBandLabel(uint32_t freqHz) {
  uint32_t khz = freqHz / 1000UL;
  if (khz >= 1800 && khz <= 2000) return F("160M");
  if (khz >= 3500 && khz <= 4000) return F(" 80M");
  if (khz >= 5330 && khz <= 5410) return F(" 60M");
  if (khz >= 7000 && khz <= 7300) return F(" 40M");
  if (khz >= 10100 && khz <= 10150) return F(" 30M");
  if (khz >= 14000 && khz <= 14350) return F(" 20M");
  if (khz >= 18068 && khz <= 18168) return F(" 17M");
  if (khz >= 21000 && khz <= 21450) return F(" 15M");
  if (khz >= 24890 && khz <= 24990) return F(" 12M");
  if (khz >= 28000 && khz <= 29700) return F(" 10M");
  return F(" GEN");
}

// ----------------------------------------------------------------------------
// Widget 2: Visual Sideband Passband Trapezoid (y = 100..130)
// ----------------------------------------------------------------------------
static void drawPassbandGraphic(bool usb, uint8_t bwMode) {
  tftFillRect(12, 102, 148, 28, CLR_PANEL);
  tftFillRect(86, 104, 2, 24, CLR_AMBER);
  tftFillRect(16, 126, 140, 1, CLR_BORDER);

  if (bwMode == BW_CW_400HZ) {
    int16_t cx = usb ? 102 : 70;
    for (uint8_t h = 0; h < 16; h++) {
      uint8_t halfW = 3 + (h >> 2);
      tftFillRect(cx - halfW, 110 + h, halfW * 2, 1, CLR_GREEN);
    }
    tftDrawFlashStr(170, 110, F("CW 400HZ PEAK "), CLR_TEXT, CLR_BG, 1);
  } else {
    uint8_t topW = (bwMode == BW_SSB_NARROW) ? 28 : 42;
    for (uint8_t h = 0; h < 16; h++) {
      uint8_t curW = topW + (h >> 1);
      uint16_t xStart = usb ? (92 - (h >> 2)) : (80 - curW + (h >> 2));
      tftFillRect(xStart, 110 + h, curW, 1, CLR_VFO);
    }
    if (usb) {
      tftDrawFlashStr(170, 110, (bwMode == BW_SSB_NARROW) ? F("USB +300..2.2K") : F("USB +300..2.8K"), CLR_TEXT, CLR_BG, 1);
    } else {
      tftDrawFlashStr(170, 110, (bwMode == BW_SSB_NARROW) ? F("LSB -2.2K..300") : F("LSB -2.8K..300"), CLR_TEXT, CLR_BG, 1);
    }
  }
}

// ----------------------------------------------------------------------------
// Widget 3: S1-S9 +40dB Meter with Peak Hold (20 segments, y = 158..182)
// ----------------------------------------------------------------------------
static uint8_t prevMeterSegs = 255;
static uint8_t peakHoldSeg = 0;
static uint8_t peakHoldTimer = 0;

static void updateSMeterBar(uint8_t targetSegs, bool isTx) {
  if (targetSegs > 20) targetSegs = 20;

  if (targetSegs >= peakHoldSeg) {
    peakHoldSeg = targetSegs;
    peakHoldTimer = 12;
  } else if (peakHoldTimer > 0) {
    peakHoldTimer--;
  } else if (peakHoldSeg > 0) {
    peakHoldSeg--;
  }

  if (targetSegs == prevMeterSegs && peakHoldSeg == targetSegs) return;
  prevMeterSegs = targetSegs;

  for (uint8_t s = 0; s < 20; s++) {
    uint16_t sx = 14 + s * 14;
    uint16_t col = CLR_DIM;
    if (s < targetSegs) {
      if (isTx) col = (s >= 16) ? CLR_RED : CLR_AMBER;
      else col = (s >= 14) ? CLR_RED : (s >= 9 ? CLR_AMBER : CLR_GREEN);
    } else if (s == peakHoldSeg && peakHoldSeg > 0) {
      col = CLR_TEXT;
    }
    tftFillRect(sx, 160, 11, 20, col);
  }
}
// ----------------------------------------------------------------------------
// Non-Blocking Incremental UI State Machine
// ----------------------------------------------------------------------------
static bool tftForceFullRedraw = true;
static uint8_t tftTask = 0;
static char currVfoStr[11] = "          ";
static char nextVfoStr[11] = "07.074.000";
static uint32_t prevBandFreq = 0;
static uint32_t prevStepHz = 0;
static uint8_t prevUsb = 255;
static uint8_t prevBw = 255;
static bool prevTxState = false;
static UIMode prevUiMode = (UIMode)255;
static uint16_t prevAgcGain = 0;
static uint16_t prevVoxThr = 65535;
static bool prevOverrunFlag = false;
static void drawStaticDashboardFrame() {
  // No full-screen clear here: setupDisplay() already did it, and a second
  // 320x240 fill blocks loop() for hundreds of ms with the sample ISR running.
  // Header Badge Borders (y = 6..32)
  tftDrawRect(6, 6, 62, 26, CLR_BORDER);    // Band Badge
  tftDrawRect(74, 6, 54, 26, CLR_BORDER);   // USB/LSB Badge
  tftDrawRect(134, 6, 76, 26, CLR_BORDER);  // Filter BW Badge
  tftDrawRect(256, 6, 58, 26, CLR_BORDER);  // RX / TX Pill
  // Passband Box (y = 100..132)
  tftDrawRect(10, 100, 152, 32, CLR_BORDER);
  // S-Meter Scale Labels & Frame (y = 142..185)
  tftDrawFlashStr(14, 144, F("S 1  3  5  7  9  +20  +40dB"), CLR_TEXT, CLR_BG, 1);
  tftDrawRect(10, 156, 288, 28, CLR_BORDER);
  // Bottom Telemetry Bar (y = 198..232)
  tftDrawRect(6, 198, 102, 32, CLR_BORDER);
  tftDrawRect(112, 198, 114, 32, CLR_BORDER);
  tftDrawRect(230, 198, 84, 32, CLR_BORDER);
}
static void formatVfoDigits(uint32_t freqHz, char *out) {
  uint32_t mhz = freqHz / 1000000UL;
  uint32_t khz = (freqHz / 1000UL) % 1000UL;
  uint32_t hz = freqHz % 1000UL;
  out[0] = '0' + (mhz / 10);
  out[1] = '0' + (mhz % 10);
  out[2] = '.';
  out[3] = '0' + (khz / 100);
  out[4] = '0' + ((khz / 10) % 10);
  out[5] = '0' + (khz % 10);
  out[6] = '.';
  out[7] = '0' + (hz / 100);
  out[8] = '0' + ((hz / 10) % 10);
  out[9] = '0' + (hz % 10);
  out[10] = '\0';
}
static void formatNumPad(char *dst, int32_t val, uint8_t width, bool showPlus) {
  bool neg = (val < 0);
  uint32_t u = neg ? (uint32_t)(-val) : (uint32_t)val;
  dst[width] = '\0';
  for (int8_t i = width - 1; i >= 0; i--) {
    if (u > 0 || i == (int8_t)(width - 1)) {
      dst[i] = '0' + (u % 10);
      u /= 10;
    } else if (neg) {
      dst[i] = '-';
      neg = false;
    } else if (showPlus) {
      dst[i] = '+';
      showPlus = false;
    } else {
      dst[i] = ' ';
    }
  }
}
void updateDisplayBuffers() {
  formatVfoDigits(radioCfg.vfoFreqHz, nextVfoStr);
  displayDirty = true;
}
// Executes AT MOST ONE small drawing operation per loop() pass (<200 us)
void serviceDisplayIncremental() {
  if (!displayDirty && !tftForceFullRedraw) return;
  if (tftForceFullRedraw) {
    tftForceFullRedraw = false;
    drawStaticDashboardFrame();
    memset(currVfoStr, ' ', 10);
    prevBandFreq = 0;
    prevStepHz = 0;
    prevUsb = 255;
    prevBw = 255;
    prevTxState = !txActive;
    prevUiMode = (UIMode)255;
    prevMeterSegs = 255;
    prevAgcGain = 0;
    prevVoxThr = 65535;
    prevOverrunFlag = !overrun;
    tftTask = 0;
    displayDirty = true;
    return;
  }
  for (uint8_t tries = 0; tries < 9; tries++) {
    uint8_t task = tftTask;
    tftTask = (tftTask + 1) % 9;
    switch (task) {
      case 0:  // RX / TX Status Pill (Top Right)
        if (txActive != prevTxState) {
          prevTxState = txActive;
          if (txActive) {
            tftFillRect(257, 7, 56, 24, CLR_RED);
            tftDrawFlashStr(273, 12, F("TX"), CLR_TEXT, CLR_RED, 2);
          } else {
            tftFillRect(257, 7, 56, 24, CLR_PANEL);
            tftDrawFlashStr(273, 12, F("RX"), CLR_GREEN, CLR_PANEL, 2);
          }
          return;
        }
        break;
      case 1:  // Amateur Band Badge (Top Left)
        if ((radioCfg.vfoFreqHz / 10000UL) != (prevBandFreq / 10000UL)) {
          prevBandFreq = radioCfg.vfoFreqHz;
          tftFillRect(7, 7, 60, 24, CLR_PANEL);
          tftDrawFlashStr(13, 12, getBandLabel(radioCfg.vfoFreqHz), CLR_AMBER, CLR_PANEL, 2);
          return;
        }
        break;
      case 2:  // Sideband Badge & Visual Passband Graphic
        if ((upperSideband ? 1 : 0) != prevUsb || radioCfg.bandwidthMode != prevBw) {
          prevUsb = upperSideband ? 1 : 0;
          prevBw = radioCfg.bandwidthMode;
          tftFillRect(75, 7, 52, 24, CLR_PANEL);
          tftDrawFlashStr(83, 12, upperSideband ? F("USB") : F("LSB"), CLR_YELLOW, CLR_PANEL, 2);
          tftFillRect(135, 7, 74, 24, CLR_PANEL);
          const __FlashStringHelper *bwTxt = F("2.8K");
          if (radioCfg.bandwidthMode == BW_SSB_NARROW) bwTxt = F("2.2K");
          else if (radioCfg.bandwidthMode == BW_CW_400HZ) bwTxt = F("400H");
          tftDrawFlashStr(148, 12, bwTxt, CLR_TEXT, CLR_PANEL, 2);
          drawPassbandGraphic(upperSideband, radioCfg.bandwidthMode);
          return;
        }
        break;
      case 3:  // Giant VFO Digits (Draws ONLY changed characters, scale = 4 -> 24x32 px)
        for (uint8_t i = 0; i < 10; i++) {
          if (currVfoStr[i] != nextVfoStr[i]) {
            currVfoStr[i] = nextVfoStr[i];
            tftDrawChar(10 + i * 24, 52, nextVfoStr[i], CLR_VFO, CLR_BG, 4);
            return;
          }
        }
        break;
      case 4:  // Tuning Step Readout (Right of VFO)
        if (radioCfg.stepHz != prevStepHz) {
          prevStepHz = radioCfg.stepHz;
          tftDrawFlashStr(262, 52, F("STEP"), CLR_AMBER, CLR_BG, 1);
          const __FlashStringHelper *st = F("100H");
          if (radioCfg.stepHz == 10UL) st = F(" 10H");
          else if (radioCfg.stepHz == 1000UL) st = F("  1K");
          else if (radioCfg.stepHz == 10000UL) st = F(" 10K");
          else if (radioCfg.stepHz == 100000UL) st = F("100K");
          tftDrawFlashStr(262, 66, st, CLR_TEXT, CLR_BG, 2);
          return;
        }
        break;
      case 5:  // S1-S9 +40dB Meter Bar
        {
          uint16_t agcGain = getAgcGain();
          uint16_t sig = txActive ? (last_env << 1) : getAgcPeakEnv();
          if (!txActive && agcGain < 256) {
            sig += (256 - agcGain) * 8;
          }
          uint8_t segs = sig / 95;
          uint8_t oldSegs = prevMeterSegs;
          updateSMeterBar(segs, txActive);
          if (prevMeterSegs != oldSegs) return;
        }
        break;
      case 6:  // Calibration Overlay Banner
        if (currentUIMode != prevUiMode || currentUIMode != UI_TUNE) {
          prevUiMode = currentUIMode;
          char buf[10];
          if (currentUIMode == UI_TUNE) {
            drawPassbandGraphic(upperSideband, radioCfg.bandwidthMode);
          } else if (currentUIMode == UI_CAL_GAIN) {
            tftDrawFlashStr(170, 102, F("CAL I/Q GAIN  "), CLR_YELLOW, CLR_BG, 1);
            formatNumPad(buf, iqGainTrim, 6, false);
            tftDrawStr(170, 116, buf, CLR_TEXT, CLR_BG, 2);
          } else if (currentUIMode == UI_CAL_PHASE) {
            tftDrawFlashStr(170, 102, F("CAL I/Q PHASE "), CLR_YELLOW, CLR_BG, 1);
            formatNumPad(buf, iqPhaseTrim, 6, true);
            tftDrawStr(170, 116, buf, CLR_TEXT, CLR_BG, 2);
          } else if (currentUIMode == UI_CAL_XTAL) {
            tftDrawFlashStr(170, 102, F("CAL XTAL HZ   "), CLR_YELLOW, CLR_BG, 1);
            formatNumPad(buf, radioCfg.xtalCalHz, 7, true);
            tftDrawStr(170, 116, buf, CLR_TEXT, CLR_BG, 2);
          } else if (currentUIMode == UI_CAL_VOX) {
            tftDrawFlashStr(170, 102, F("VOX LIVE MIC  "), CLR_YELLOW, CLR_BG, 1);
            formatNumPad(buf, calMicPeakEnv, 5, false);
            calMicPeakEnv = 0;
            tftDrawStr(170, 116, buf, CLR_GREEN, CLR_BG, 2);
          }
          return;
        }
        break;
      case 7:  // Bottom Left Box: AGC Gain Multiplier
        {
          uint16_t agcGain = getAgcGain();
          if ((agcGain >> 4) != (prevAgcGain >> 4)) {
            prevAgcGain = agcGain;
            tftDrawFlashStr(12, 202, F("AGC GAIN"), CLR_AMBER, CLR_BG, 1);
            uint16_t tenths = ((uint32_t)agcGain * 10UL) >> 8;
            char gBuf[6];
            gBuf[0] = (tenths >= 100) ? ('0' + (tenths / 100)) : ' ';
            gBuf[1] = '0' + ((tenths / 10) % 10);
            gBuf[2] = '.';
            gBuf[3] = '0' + (tenths % 10);
            gBuf[4] = 'X';
            gBuf[5] = '\0';
            tftDrawStr(18, 213, gBuf, CLR_TEXT, CLR_BG, 2);
            return;
          }
        }
        break;
      case 8:  // Bottom Center & Right Boxes: VOX Threshold + DSP Overrun Status
        if (voxSquelchEnv != prevVoxThr || overrun != prevOverrunFlag) {
          prevVoxThr = voxSquelchEnv;
          prevOverrunFlag = overrun;
          tftDrawFlashStr(118, 202, F("VOX THRESH"), CLR_AMBER, CLR_BG, 1);
          char vBuf[6];
          formatNumPad(vBuf, voxSquelchEnv, 4, false);
          tftDrawStr(134, 213, vBuf, CLR_TEXT, CLR_BG, 2);
          tftDrawFlashStr(236, 202, F("DSP STAT"), CLR_AMBER, CLR_BG, 1);
          if (overrun || txOverruns > 0) {
            tftDrawFlashStr(244, 213, F("OVR!"), CLR_RED, CLR_BG, 2);
          } else {
            tftDrawFlashStr(248, 213, F("OK  "), CLR_GREEN, CLR_BG, 2);
          }
          return;
        }
        break;
    }
  }
  displayDirty = false;
}
#endif  // USE_TFT_DISPLAY