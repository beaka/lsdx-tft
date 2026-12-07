// Display_LCD.cpp
#include "RadioDisplay.h"

#ifndef USE_TFT_DISPLAY
#include <Wire.h>

// ============================================================================
// Non-Blocking Incremental I2C 16x2 Character LCD Driver (PCF8574 Backpack)
// ============================================================================
#define LCD_I2C_ADDR 0x27
#define LCD_BIT_RS 0x01
#define LCD_BIT_EN 0x04
#define LCD_BIT_BACKLIGHT 0x08

static bool lcdPresent = false;
static char lcdCurrLine1[17] = "                ";
static char lcdCurrLine2[17] = "                ";
static char lcdNextLine1[17] = "                ";
static char lcdNextLine2[17] = "                ";
static uint8_t lcdScanRow = 0;
static uint8_t lcdScanCol = 0;

static void lcdWriteNibble(uint8_t nibble, uint8_t flags) {
  if (!lcdPresent) return;
  uint8_t data = (nibble & 0xF0) | flags | LCD_BIT_BACKLIGHT;
  Wire.beginTransmission(LCD_I2C_ADDR);
  Wire.write(data | LCD_BIT_EN);
  Wire.write(data & ~LCD_BIT_EN);
  Wire.endTransmission();
}

static void lcdWriteCmd(uint8_t cmd) {
  lcdWriteNibble(cmd & 0xF0, 0);
  lcdWriteNibble((cmd << 4) & 0xF0, 0);
  if (cmd == 0x01 || cmd == 0x02) delay(2);
}

// Set DDRAM address and write one character in a SINGLE I2C transaction
// (~0.2 ms at 400 kHz vs ~1.2 ms for four separate transactions at 100 kHz).
static void lcdPutAt(uint8_t ddram, uint8_t ch) {
  const uint8_t n[4] = {(uint8_t)(ddram & 0xF0), (uint8_t)(ddram << 4),
                        (uint8_t)(ch & 0xF0), (uint8_t)(ch << 4)};
  Wire.beginTransmission(LCD_I2C_ADDR);
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t f = (n[i] & 0xF0) | LCD_BIT_BACKLIGHT | (i >= 2 ? LCD_BIT_RS : 0);
    Wire.write(f | LCD_BIT_EN);
    Wire.write(f);
  }
  Wire.endTransmission();
}

void setupDisplay() {
  Wire.beginTransmission(LCD_I2C_ADDR);
  lcdPresent = (Wire.endTransmission() == 0);
  if (!lcdPresent) return;

  delay(50);
  lcdWriteNibble(0x30, 0);
  delay(5);
  lcdWriteNibble(0x30, 0);
  delayMicroseconds(150);
  lcdWriteNibble(0x30, 0);
  lcdWriteNibble(0x20, 0);
  lcdWriteCmd(0x28);
  lcdWriteCmd(0x0C);
  lcdWriteCmd(0x06);
  lcdWriteCmd(0x01);
}

// Lightweight fixed-width LCD formatting helpers (zero stdio/heap/stack bloat)
static void lcdFillSpaces(char *dst, uint8_t len) {
  for (uint8_t i = 0; i < len; i++) dst[i] = ' ';
}

static void lcdCopyFlash(char *dst, const __FlashStringHelper *fstr, uint8_t maxLen) {
  PGM_P p = reinterpret_cast<PGM_P>(fstr);
  for (uint8_t i = 0; i < maxLen; i++) {
    char c = (char)pgm_read_byte(p++);
    if (!c) break;
    dst[i] = c;
  }
}

static void lcdWriteUIntPad(char *dst, uint32_t val, uint8_t width, char padChar) {
  for (int8_t i = (int8_t)width - 1; i >= 0; i--) {
    if (val > 0 || i == (int8_t)width - 1) {
      dst[i] = (char)('0' + (val % 10UL));
      val /= 10UL;
    } else {
      dst[i] = padChar;
    }
  }
}

static void lcdWriteIntSigned(char *dst, int32_t val, uint8_t width) {
  bool neg = (val < 0);
  uint32_t uval = neg ? (uint32_t)(-val) : (uint32_t)val;
  dst[0] = neg ? '-' : '+';
  lcdWriteUIntPad(dst + 1, uval, width - 1, ' ');
}

void updateDisplayBuffers() {
  if (!lcdPresent) return;
  lcdFillSpaces(lcdNextLine1, 16);
  lcdFillSpaces(lcdNextLine2, 16);

  if (currentUIMode == UI_CAL_GAIN) {
    lcdCopyFlash(lcdNextLine1, F("CAL: I/Q GAIN"), 16);
    lcdCopyFlash(lcdNextLine2, F("TRIM:"), 5);
    lcdWriteUIntPad(lcdNextLine2 + 6, (uint32_t)iqGainTrim, 5, ' ');
  } else if (currentUIMode == UI_CAL_PHASE) {
    lcdCopyFlash(lcdNextLine1, F("CAL: I/Q PHASE"), 16);
    lcdCopyFlash(lcdNextLine2, F("TRIM:"), 5);
    lcdWriteIntSigned(lcdNextLine2 + 6, iqPhaseTrim, 6);
  } else if (currentUIMode == UI_CAL_XTAL) {
    lcdCopyFlash(lcdNextLine1, F("CAL: XTAL OFFSET"), 16);
    lcdCopyFlash(lcdNextLine2, F("HZ:"), 3);
    lcdWriteIntSigned(lcdNextLine2 + 4, radioCfg.xtalCalHz, 8);
  } else if (currentUIMode == UI_CAL_VOX) {
    lcdCopyFlash(lcdNextLine1, F("CAL: VOX SQUELCH"), 16);
    lcdCopyFlash(lcdNextLine2, F("THR:"), 4);
    lcdWriteUIntPad(lcdNextLine2 + 4, (uint32_t)voxSquelchEnv, 4, ' ');
    lcdCopyFlash(lcdNextLine2 + 8, F("MIC:"), 4);
    lcdWriteUIntPad(lcdNextLine2 + 12, (uint32_t)calMicPeakEnv, 4, ' ');
    calMicPeakEnv = 0;
  } else {
    // Line 1: "MM.KKK.HHH  STEP"
    uint32_t mhz = radioCfg.vfoFreqHz / 1000000UL;
    uint32_t khz = (radioCfg.vfoFreqHz / 1000UL) % 1000UL;
    uint32_t hz = radioCfg.vfoFreqHz % 1000UL;
    lcdWriteUIntPad(lcdNextLine1 + 0, mhz, 2, '0');
    lcdNextLine1[2] = '.';
    lcdWriteUIntPad(lcdNextLine1 + 3, khz, 3, '0');
    lcdNextLine1[6] = '.';
    lcdWriteUIntPad(lcdNextLine1 + 7, hz, 3, '0');

    const __FlashStringHelper *stepStr = F("100H");
    if (radioCfg.stepHz == 10UL) stepStr = F(" 10H");
    else if (radioCfg.stepHz == 100UL) stepStr = F("100H");
    else if (radioCfg.stepHz == 1000UL) stepStr = F("  1K");
    else if (radioCfg.stepHz == 10000UL) stepStr = F(" 10K");
    else if (radioCfg.stepHz == 100000UL) stepStr = F("100K");
    lcdCopyFlash(lcdNextLine1 + 12, stepStr, 4);

    // Line 2: "USB 2.8k [7-bar S/TX meter]"
    lcdCopyFlash(lcdNextLine2 + 0, upperSideband ? F("USB") : F("LSB"), 3);
    const __FlashStringHelper *statusStr = F("2.8k");
    if (txActive) {
      statusStr = F(" TX ");
    } else if (radioCfg.bandwidthMode == BW_SSB_NARROW) {
      statusStr = F("2.2k");
    } else if (radioCfg.bandwidthMode == BW_CW_400HZ) {
      statusStr = F("400H");
    }
    lcdCopyFlash(lcdNextLine2 + 4, statusStr, 4);

    uint16_t agcGain = getAgcGain();
    uint16_t sigLevel = txActive ? (last_env << 1) : getAgcPeakEnv();
    if (!txActive && agcGain < 256) {
      sigLevel += (256 - agcGain) * 8;
    }
    uint8_t bars = sigLevel / 260;
    if (bars > 7) bars = 7;
    for (uint8_t i = 0; i < 7; i++) {
      lcdNextLine2[9 + i] = (i < bars) ? (char)0xFF : ' ';
    }
  }
  displayDirty = true;
}

void serviceDisplayIncremental() {
  if (!lcdPresent || !displayDirty) return;

  for (uint8_t checked = 0; checked < 32; checked++) {
    char *currRow = (lcdScanRow == 0) ? lcdCurrLine1 : lcdCurrLine2;
    char *nextRow = (lcdScanRow == 0) ? lcdNextLine1 : lcdNextLine2;

    if (currRow[lcdScanCol] != nextRow[lcdScanCol]) {
      uint8_t ddramAddr = (lcdScanRow == 0 ? 0x80 : 0xC0) + lcdScanCol;
      lcdPutAt(ddramAddr, (uint8_t)nextRow[lcdScanCol]);
      currRow[lcdScanCol] = nextRow[lcdScanCol];
      lcdScanCol++;
      if (lcdScanCol >= 16) {
        lcdScanCol = 0;
        lcdScanRow ^= 1;
      }
      return;
    }
    lcdScanCol++;
    if (lcdScanCol >= 16) {
      lcdScanCol = 0;
      lcdScanRow ^= 1;
    }
  }
  displayDirty = false;
}

#endif  // !USE_TFT_DISPLAY