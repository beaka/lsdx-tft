//lsdx V0.5

#include <Arduino.h>
#include <Wire.h>
#include <lgtx8p.h>
#include "udsu.h"
#include "uDSU_Biquad.h"
#include "uDSU_FIR.h"
#include "RadioDisplay.h"

//#define USE_TFT_DISPLAY

// struct __attribute__((packed)) RadioSettings {
//   uint32_t magic;
//   uint32_t vfoFreqHz;
//   uint32_t stepHz;
//   int16_t iqGainTrim;
//   int16_t iqPhaseTrim;
//   int32_t xtalCalHz;  // Si5351 25 MHz crystal offset in Hz
//   uint8_t bandwidthMode;
//   uint8_t upperSideband;
//   uint16_t checksum;
// };

// ============================================================================
// 1. Hardware & DSP Configuration (LGT8F328P LQFP48 @ 32 MHz)
// ============================================================================
#define PWM_TOP 1023  // 32 MHz / 1024 = 31.25 kHz RX PWM carrier
#define BUF_LEN 32    // 32 samples @ 15.625 kSPS = 2,048 us per RX block
#define HILBERT_TAPS 47
#define I_DELAY 22  // Calibrated group delay matching hardware/ADC skew

#define TX_FIFO_LEN 8  // 8 samples @ 15.625 kSPS = 512 us cushion
#define TX_FIFO_MASK (TX_FIFO_LEN - 1)

// Single-Ended ADC Channels (AVCC reference = _BV(REFS0), right-adjusted)
#define ADC_I_CHAN (_BV(REFS0) | 0x00)    // ADC0 (A0 / PC0) = RX I
#define ADC_Q_CHAN (_BV(REFS0) | 0x01)    // ADC1 (A1 / PC1) = RX Q
#define ADC_MIC_CHAN (_BV(REFS0) | 0x02)  // ADC2 (A2 / PC2) = TX Mic

constexpr uint8_t PIN_AD9850_W_CLK = 7;
constexpr uint8_t PIN_AD9850_DATA = 8;
constexpr uint8_t PIN_AD9850_RST = 9;
constexpr uint8_t PIN_AD9850_FQ_UD = 2;  //10;
constexpr uint8_t PIN_ENV_PWM = 3;
constexpr uint8_t PTT_PIN = 6;

constexpr uint32_t AD9850_CLOCK_HZ = 125000000UL;
//constexpr uint16_t VOX_SQUELCH_ENV = 0;
volatile uint16_t voxSquelchEnv = 0;

volatile bool displayDirty = false;

// Rotary Encoder Pins (LQFP48 physical pins 35 & 36 = PF3 & PF4, Switch = Pin 4)
#define ENC_PIN_SW 4

// I2C FRAM Configuration (MB85RC256V / FM24C64)
#define FRAM_I2C_ADDR 0x50
#define FRAM_MAGIC 0x53445232UL  // "SDR2"

// enum UIMode : uint8_t {
//   UI_TUNE = 0,
//   UI_CAL_GAIN = 1,
//   UI_CAL_PHASE = 2,
//   UI_CAL_XTAL = 3
// };

volatile int8_t encDelta = 0;
uint8_t lastEncState = 0;
UIMode currentUIMode = UI_TUNE;
bool framDirty = false;
uint32_t lastTuneMs = 0;

// Shared T/R & TX State
volatile bool txActive = false;
volatile uint32_t carrier_ftw = 0;
volatile bool isr_usb = true;
volatile uint16_t last_env = 0;
volatile uint16_t calMicPeakEnv = 0;
volatile int32_t last_df_ftw = 0;

volatile int16_t txFifo[TX_FIFO_LEN];
volatile uint8_t txHead = 0;
volatile uint8_t txTail = 0;
volatile uint16_t txOverruns = 0;

// ============================================================================
// I2C 16x2 Character LCD Configuration (PCF8574 Backpack)
// ============================================================================
#define LCD_I2C_ADDR 0x27
#define LCD_BIT_RS 0x01
#define LCD_BIT_EN 0x04
#define LCD_BIT_BACKLIGHT 0x08

// bool lcdPresent = false;
// bool = false;
// char lcdCurrLine1[17] = "                ";
// char lcdCurrLine2[17] = "                ";
// char lcdNextLine1[17] = "                ";
// char lcdNextLine2[17] = "                ";
// uint8_t lcdScanRow = 0;
// uint8_t lcdScanCol = 0;
// volatile bool displayDirty = false;

// ============================================================================
// 2. Filter Objects & Pre-Scaled Coefficients (2-Byte Aligned in SRAM)
// ============================================================================
// enum FilterBandwidth : uint8_t {
//   BW_CW_400HZ = 0,
//   BW_SSB_NARROW = 1,
//   BW_SSB_WIDE = 2
// };

// Default 4th-order Butterworth Low-Pass @ fc = 2.8 kHz, fs = 15,625 Hz (Q14)
uDSU_Biquad sectionsI[] = {
  uDSU_Biquad(2583, 5166, 2583, -10893, 4844, 14),
  uDSU_Biquad(3692, 7384, 3692, -15572, 11264, 14)
};

uDSU_Biquad sectionsQ[] = {
  uDSU_Biquad(2583, 5166, 2583, -10893, 4844, 14),
  uDSU_Biquad(3692, 7384, 3692, -15572, 11264, 14)
};

uDSU_BiquadCascade biquadI(sectionsI, 2);
uDSU_BiquadCascade biquadQ(sectionsQ, 2);

// 47-tap Hilbert Transformer (fs = 15.625 kHz, 300 - 3000 Hz SSB, Q15)
int16_t hilbertCoeffsQ15[HILBERT_TAPS] __attribute__((aligned(2))) = {
  -218, 0, -323, 0, -456, 0, -622, 0,
  -832, 0, -1100, 0, -1454, 0, -1946, 0,
  -2684, 0, -3957, 0, -6823, 0, -20816, 0,
  20816, 0, 6823, 0, 3957, 0, 2684, 0,
  1946, 0, 1454, 0, 1100, 0, 832, 0,
  622, 0, 456, 0, 323, 0, 218
};

// Single shared Hilbert instance used for RX (block) and TX (sample-by-sample)
uDSU_FIR<HILBERT_TAPS> hilbertFilter(hilbertCoeffsQ15, HILBERT_TAPS);

static int32_t txDcEst = 2048L << 8;
static uint16_t txPrevPhase = 0;

// ============================================================================
// 3. Ping-Pong I/Q Buffers, Delay Lines & DC Offset Accumulators
// ============================================================================
static int16_t bufI_A[BUF_LEN] __attribute__((aligned(2)));
static int16_t bufI_B[BUF_LEN] __attribute__((aligned(2)));
static int16_t bufQ_A[BUF_LEN] __attribute__((aligned(2)));
static int16_t bufQ_B[BUF_LEN] __attribute__((aligned(2)));

volatile int16_t *isrBufI = bufI_A;
int16_t *procBufI = bufI_B;
volatile int16_t *isrBufQ = bufQ_A;
int16_t *procBufQ = bufQ_B;

static int16_t delayI[I_DELAY] = { 0 };

volatile uint8_t sampleIdx = 0;
volatile bool blockReady = false;
volatile bool overrun = false;

// I/Q Balance & Sideband Parameters
volatile int16_t iqGainTrim = 16384;  // Q14 nominal 1.0000
volatile int16_t iqPhaseTrim = 0;     // Q14 nominal 0.0000
volatile bool upperSideband = true;   // true = USB, false = LSB

// ============================================================================
// 4. Fast Digital AGC With Noise-Floor Hold (Q8 Fixed-Point)
// ============================================================================
#define AGC_TARGET 1850
#define AGC_MIN_GAIN 32
#define AGC_NOMINAL_GAIN 256
#define AGC_MAX_GAIN 1024
#define AGC_NOISE_FLOOR 120

struct DigitalAGC {
  uint16_t gain = AGC_NOMINAL_GAIN;
  uint16_t hangCount = 0;
  uint16_t hangBlocks = 100;
  uint16_t peakEnv = 0;

  void processBlock(int16_t *buf, uint8_t len) {
    uint16_t blockPeak = 0;
    for (uint8_t i = 0; i < len; i++) {
      int16_t s = buf[i];
      uint16_t mag = (s < 0) ? (uint16_t)(-s) : (uint16_t)s;
      if (mag > blockPeak) blockPeak = mag;
    }

    peakEnv = (peakEnv * 3 + blockPeak) >> 2;
    uint32_t predictedOut = ((uint32_t)blockPeak * gain) >> 8;

    if (predictedOut > AGC_TARGET && blockPeak > 0) {
      uint16_t targetGain = (uint16_t)(((uint32_t)AGC_TARGET << 8) / blockPeak);
      if (targetGain < AGC_MIN_GAIN) targetGain = AGC_MIN_GAIN;
      gain = (uint16_t)((targetGain * 3 + gain) >> 2);
      hangCount = hangBlocks;
    } else if (hangCount > 0) {
      hangCount--;
    } else if (peakEnv < AGC_NOISE_FLOOR) {
      if (gain > AGC_NOMINAL_GAIN) {
        uint16_t step = ((gain - AGC_NOMINAL_GAIN) >> 5) + 1;
        gain = (gain > AGC_NOMINAL_GAIN + step) ? (gain - step) : AGC_NOMINAL_GAIN;
      } else if (gain < AGC_NOMINAL_GAIN) {
        uint16_t step = ((AGC_NOMINAL_GAIN - gain) >> 5) + 1;
        gain += step;
      }
    } else if (gain < AGC_MAX_GAIN) {
      uint16_t step = (gain >> 6) + 1;
      gain += step;
      if (gain > AGC_MAX_GAIN) gain = AGC_MAX_GAIN;
    }

    uint16_t g = gain;
    for (uint8_t i = 0; i < len; i++) {
      int32_t scaled = ((int32_t)buf[i] * g) >> 8;
      if (scaled > 2047) scaled = 2047;
      if (scaled < -2047) scaled = -2047;
      buf[i] = (int16_t)scaled;
    }
  }
};

DigitalAGC ssbAGC;

uint16_t getAgcGain() {
  return ssbAGC.gain;
}
uint16_t getAgcPeakEnv() {
  return ssbAGC.peakEnv;
}

// ============================================================================
// 5. Switchable Roofing Filter Bandwidths
// ============================================================================
void setSectionCoeffs(uDSU_Biquad &sec, int16_t b0, int16_t b1, int16_t b2, int16_t a1, int16_t a2) {
  sec = uDSU_Biquad(b0, b1, b2, a1, a2, 14);
}

void setReceiverBandwidth(FilterBandwidth bw) {
  uint8_t sreg = SREG;
  cli();

  switch (bw) {
    case BW_CW_400HZ:
      setSectionCoeffs(sectionsI[0], 1481, 0, -1481, -28793, 13422);
      setSectionCoeffs(sectionsI[1], 1481, 0, -1481, -28793, 13422);
      setSectionCoeffs(sectionsQ[0], 1481, 0, -1481, -28793, 13422);
      setSectionCoeffs(sectionsQ[1], 1481, 0, -1481, -28793, 13422);
      ssbAGC.hangBlocks = 25;
      break;

    case BW_SSB_NARROW:
      setSectionCoeffs(sectionsI[0], 1751, 3501, 1751, -12106, 2725);
      setSectionCoeffs(sectionsI[1], 2316, 4632, 2316, -16017, 8898);
      setSectionCoeffs(sectionsQ[0], 1751, 3501, 1751, -12106, 2725);
      setSectionCoeffs(sectionsQ[1], 2316, 4632, 2316, -16017, 8898);
      ssbAGC.hangBlocks = 100;
      break;

    case BW_SSB_WIDE:
    default:
      setSectionCoeffs(sectionsI[0], 2583, 5166, 2583, -10893, 4844);
      setSectionCoeffs(sectionsI[1], 3692, 7384, 3692, -15572, 11264);
      setSectionCoeffs(sectionsQ[0], 2583, 5166, 2583, -10893, 4844);
      setSectionCoeffs(sectionsQ[1], 3692, 7384, 3692, -15572, 11264);
      ssbAGC.hangBlocks = 100;
      break;
  }

  biquadI.reset();
  biquadQ.reset();
  SREG = sreg;
}

// ============================================================================
// 6. I2C FRAM Settings Persistence
// ============================================================================
RadioSettings radioCfg;
bool framPresent = false;
bool vfoDirty = false;

uint16_t calcChecksum(const struct RadioSettings &cfg) {
  const uint8_t *p = (const uint8_t *)&cfg;
  uint16_t sum = 0;
  for (size_t i = 0; i < sizeof(RadioSettings) - sizeof(uint16_t); i++) {
    sum = (sum << 1) ^ p[i];
  }
  return sum;
}

void framWriteBlock(uint16_t memAddr, const void *src, size_t len) {
  if (!framPresent) return;
  const uint8_t *p = (const uint8_t *)src;
  Wire.beginTransmission(FRAM_I2C_ADDR);
  Wire.write((uint8_t)(memAddr >> 8));
  Wire.write((uint8_t)(memAddr & 0xFF));
  for (size_t i = 0; i < len; i++) {
    Wire.write(p[i]);
  }
  Wire.endTransmission();
}

void framReadBlock(uint16_t memAddr, void *dst, size_t len) {
  if (!framPresent) return;
  uint8_t *p = (uint8_t *)dst;
  Wire.beginTransmission(FRAM_I2C_ADDR);
  Wire.write((uint8_t)(memAddr >> 8));
  Wire.write((uint8_t)(memAddr & 0xFF));
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)FRAM_I2C_ADDR, (uint8_t)len);
  for (size_t i = 0; i < len && Wire.available(); i++) {
    p[i] = Wire.read();
  }
}
void saveSettingsToFRAM() {
  radioCfg.magic = FRAM_MAGIC;
  radioCfg.iqGainTrim = iqGainTrim;
  radioCfg.iqPhaseTrim = iqPhaseTrim;
  radioCfg.voxSquelchEnv = voxSquelchEnv;
  radioCfg.upperSideband = upperSideband ? 1 : 0;
  radioCfg.checksum = calcChecksum(radioCfg);
  framWriteBlock(0x0000, &radioCfg, sizeof(RadioSettings));
}
void loadSettingsFromFRAM() {
  Wire.beginTransmission(FRAM_I2C_ADDR);
  framPresent = (Wire.endTransmission() == 0);
  bool valid = false;
  if (framPresent) {
    framReadBlock(0x0000, &radioCfg, sizeof(RadioSettings));
    if (radioCfg.magic == FRAM_MAGIC && radioCfg.checksum == calcChecksum(radioCfg)) {
      valid = true;
    }
  }
  if (!valid) {
    radioCfg.vfoFreqHz = 7074000UL;
    radioCfg.stepHz = 100UL;
    radioCfg.iqGainTrim = 16384;
    radioCfg.iqPhaseTrim = 0;
    radioCfg.xtalCalHz = 0;
    radioCfg.voxSquelchEnv = 0;
    radioCfg.bandwidthMode = BW_SSB_WIDE;
    radioCfg.upperSideband = 1;
    if (framPresent) saveSettingsToFRAM();
  }
  iqGainTrim = radioCfg.iqGainTrim;
  iqPhaseTrim = radioCfg.iqPhaseTrim;
  voxSquelchEnv = radioCfg.voxSquelchEnv;
  upperSideband = (radioCfg.upperSideband != 0);
  setReceiverBandwidth((FilterBandwidth)radioCfg.bandwidthMode);
  vfoDirty = true;
}
// // ============================================================================
// // 7. Non-Blocking Incremental I2C 16x2 LCD Driver
// // ============================================================================
// void lcdWriteNibble(uint8_t nibble, uint8_t flags) {
//   if (!lcdPresent) return;
//   uint8_t data = (nibble & 0xF0) | flags | LCD_BIT_BACKLIGHT;
//   Wire.beginTransmission(LCD_I2C_ADDR);
//   Wire.write(data | LCD_BIT_EN);
//   Wire.write(data & ~LCD_BIT_EN);
//   Wire.endTransmission();
// }
// void lcdWriteCmd(uint8_t cmd) {
//   lcdWriteNibble(cmd & 0xF0, 0);
//   lcdWriteNibble((cmd << 4) & 0xF0, 0);
//   if (cmd == 0x01 || cmd == 0x02) delay(2);
// }
// void lcdWriteChar(uint8_t ch) {
//   lcdWriteNibble(ch & 0xF0, LCD_BIT_RS);
//   lcdWriteNibble((ch << 4) & 0xF0, LCD_BIT_RS);
// }
// void setupI2CLCD() {
//   Wire.beginTransmission(LCD_I2C_ADDR);
//   lcdPresent = (Wire.endTransmission() == 0);
//   if (!lcdPresent) return;
//   delay(50);
//   lcdWriteNibble(0x30, 0);
//   delay(5);
//   lcdWriteNibble(0x30, 0);
//   delayMicroseconds(150);
//   lcdWriteNibble(0x30, 0);
//   lcdWriteNibble(0x20, 0);
//   lcdWriteCmd(0x28);
//   lcdWriteCmd(0x0C);
//   lcdWriteCmd(0x06);
//   lcdWriteCmd(0x01);
// }
// // Lightweight fixed-width LCD formatting helpers (zero stdio/heap/stack bloat)
// static void lcdFillSpaces(char *dst, uint8_t len) {
//   for (uint8_t i = 0; i < len; i++) dst[i] = ' ';
// }
// static void lcdCopyFlash(char *dst, const __FlashStringHelper *fstr, uint8_t maxLen) {
//   PGM_P p = reinterpret_cast<PGM_P>(fstr);
//   for (uint8_t i = 0; i < maxLen; i++) {
//     char c = (char)pgm_read_byte(p++);
//     if (!c) break;
//     dst[i] = c;
//   }
// }
// static void lcdWriteUIntPad(char *dst, uint32_t val, uint8_t width, char padChar) {
//   for (int8_t i = (int8_t)width - 1; i >= 0; i--) {
//     if (val > 0 || i == (int8_t)width - 1) {
//       dst[i] = (char)('0' + (val % 10UL));
//       val /= 10UL;
//     } else {
//       dst[i] = padChar;
//     }
//   }
// }
// static void lcdWriteIntSigned(char *dst, int32_t val, uint8_t width) {
//   bool neg = (val < 0);
//   uint32_t uval = neg ? (uint32_t)(-val) : (uint32_t)val;
//   dst[0] = neg ? '-' : '+';
//   lcdWriteUIntPad(dst + 1, uval, width - 1, ' ');
// }
// void updateDisplayBuffers() {
//   if (!lcdPresent) return;
//   lcdFillSpaces(lcdNextLine1, 16);
//   lcdFillSpaces(lcdNextLine2, 16);
//   if (currentUIMode == UI_CAL_GAIN) {
//     lcdCopyFlash(lcdNextLine1, F("CAL: I/Q GAIN"), 16);
//     lcdCopyFlash(lcdNextLine2, F("TRIM:"), 5);
//     lcdWriteUIntPad(lcdNextLine2 + 6, (uint32_t)iqGainTrim, 5, ' ');
//   } else if (currentUIMode == UI_CAL_PHASE) {
//     lcdCopyFlash(lcdNextLine1, F("CAL: I/Q PHASE"), 16);
//     lcdCopyFlash(lcdNextLine2, F("TRIM:"), 5);
//     lcdWriteIntSigned(lcdNextLine2 + 6, iqPhaseTrim, 6);
//   } else if (currentUIMode == UI_CAL_XTAL) {
//     lcdCopyFlash(lcdNextLine1, F("CAL: XTAL OFFSET"), 16);
//     lcdCopyFlash(lcdNextLine2, F("HZ:"), 3);
//     lcdWriteIntSigned(lcdNextLine2 + 4, radioCfg.xtalCalHz, 8);
//   } else {
//     // Line 1: "MM.KKK.HHH  STEP"
//     uint32_t mhz = radioCfg.vfoFreqHz / 1000000UL;
//     uint32_t khz = (radioCfg.vfoFreqHz / 1000UL) % 1000UL;
//     uint32_t hz = radioCfg.vfoFreqHz % 1000UL;
//     lcdWriteUIntPad(lcdNextLine1 + 0, mhz, 2, '0');
//     lcdNextLine1[2] = '.';
//     lcdWriteUIntPad(lcdNextLine1 + 3, khz, 3, '0');
//     lcdNextLine1[6] = '.';
//     lcdWriteUIntPad(lcdNextLine1 + 7, hz, 3, '0');
//     const __FlashStringHelper *stepStr = F("100H");
//     if (radioCfg.stepHz == 10UL) stepStr = F(" 10H");
//     else if (radioCfg.stepHz == 100UL) stepStr = F("100H");
//     else if (radioCfg.stepHz == 1000UL) stepStr = F("  1K");
//     else if (radioCfg.stepHz == 10000UL) stepStr = F(" 10K");
//     else if (radioCfg.stepHz == 100000UL) stepStr = F("100K");
//     lcdCopyFlash(lcdNextLine1 + 12, stepStr, 4);
//     // Line 2: "USB 2.8k [7-bar S/TX meter]"
//     lcdCopyFlash(lcdNextLine2 + 0, upperSideband ? F("USB") : F("LSB"), 3);
//     const __FlashStringHelper *statusStr = F("2.8k");
//     if (txActive) {
//       statusStr = F(" TX ");
//     } else if (radioCfg.bandwidthMode == BW_SSB_NARROW) {
//       statusStr = F("2.2k");
//     } else if (radioCfg.bandwidthMode == BW_CW_400HZ) {
//       statusStr = F("400H");
//     }
//     lcdCopyFlash(lcdNextLine2 + 4, statusStr, 4);
//     uint16_t sigLevel = txActive ? (last_env << 1) : ssbAGC.peakEnv;
//     if (!txActive && ssbAGC.gain < 256) {
//       sigLevel += (256 - ssbAGC.gain) * 8;
//     }
//     uint8_t bars = sigLevel / 260;
//     if (bars > 7) bars = 7;
//     for (uint8_t i = 0; i < 7; i++) {
//       lcdNextLine2[9 + i] = (i < bars) ? (char)0xFF : ' ';
//     }
//   }
//    = true;
// }
// void serviceLCDIncremental() {
//   if (!lcdPresent || !) return;
//   for (uint8_t checked = 0; checked < 32; checked++) {
//     char *currRow = (lcdScanRow == 0) ? lcdCurrLine1 : lcdCurrLine2;
//     char *nextRow = (lcdScanRow == 0) ? lcdNextLine1 : lcdNextLine2;
//     if (currRow[lcdScanCol] != nextRow[lcdScanCol]) {
//       uint8_t ddramAddr = (lcdScanRow == 0 ? 0x80 : 0xC0) + lcdScanCol;
//       lcdWriteCmd(ddramAddr);
//       lcdWriteChar((uint8_t)nextRow[lcdScanCol]);
//       currRow[lcdScanCol] = nextRow[lcdScanCol];
//       lcdScanCol++;
//       if (lcdScanCol >= 16) {
//         lcdScanCol = 0;
//         lcdScanRow ^= 1;
//       }
//       return;
//     }
//     lcdScanCol++;
//     if (lcdScanCol >= 16) {
//       lcdScanCol = 0;
//       lcdScanRow ^= 1;
//     }
//   }
//    = false;
// }
// ============================================================================
// 8. Si5351A Quadrature LO & AD9850 DDS Drivers
// ============================================================================
#define SI5351_I2C_ADDR 0x60
#define SI5351_REG_CLK_EN 3
#define SI5351_REG_CLK0_CTL 16
#define SI5351_REG_CLK1_CTL 17
#define SI5351_REG_CLK2_CTL 18
#define SI5351_REG_PLLA 26
#define SI5351_REG_MS0 42
#define SI5351_REG_MS1 50
#define SI5351_REG_CLK0_PH 165
#define SI5351_REG_CLK1_PH 166
#define SI5351_REG_PLL_RST 177
bool si5351Present = false;
uint16_t lastQuadDiv = 0;
uint8_t lastQuadRDivBits = 0;
void si5351WriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(SI5351_I2C_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}
void si5351WriteSynth(uint8_t baseReg, uint32_t p1, uint32_t p2, uint32_t p3, uint8_t rDivBits = 0) {
  Wire.beginTransmission(SI5351_I2C_ADDR);
  Wire.write(baseReg);
  Wire.write((uint8_t)((p3 >> 8) & 0xFF));
  Wire.write((uint8_t)(p3 & 0xFF));
  Wire.write((uint8_t)(((rDivBits & 0x07) << 4) | ((p1 >> 16) & 0x03)));
  Wire.write((uint8_t)((p1 >> 8) & 0xFF));
  Wire.write((uint8_t)(p1 & 0xFF));
  Wire.write((uint8_t)(((p3 >> 12) & 0xF0) | ((p2 >> 16) & 0x0F)));
  Wire.write((uint8_t)((p2 >> 8) & 0xFF));
  Wire.write((uint8_t)(p2 & 0xFF));
  Wire.endTransmission();
}
void setupSi5351Quadrature() {
  Wire.beginTransmission(SI5351_I2C_ADDR);
  si5351Present = (Wire.endTransmission() == 0);
  if (!si5351Present) return;
  si5351WriteReg(SI5351_REG_CLK_EN, 0xFF);
  si5351WriteReg(SI5351_REG_CLK0_CTL, 0x4F);
  si5351WriteReg(SI5351_REG_CLK1_CTL, 0x4F);
  si5351WriteReg(SI5351_REG_CLK2_CTL, 0x80);
  lastQuadDiv = 0;
  lastQuadRDivBits = 0;
}
void updateSi5351Quadrature(uint32_t rfFreqHz) {
  if (!si5351Present) return;
  if (rfFreqHz < 50000UL) rfFreqHz = 50000UL;
  if (rfFreqHz > 30000000UL) rfFreqHz = 30000000UL;
  uint8_t rDivBits = 0;
  uint64_t msFreq = rfFreqHz;
  while (rDivBits < 7 && msFreq < 4800000ULL) {
    msFreq <<= 1;
    rDivBits++;
  }
  uint16_t div = (uint16_t)(800000000ULL / msFreq);
  div &= ~1U;
  if (div < 28) div = 28;
  if (div > 126) div = 126;
  int32_t cal = radioCfg.xtalCalHz;
  if (cal < -100000L || cal > 100000L) cal = 0;
  uint64_t pllaFreq = msFreq * (uint64_t)div;
  uint64_t xtalFreq = (uint64_t)(25000000L + cal);
  uint32_t mult = (uint32_t)(pllaFreq / xtalFreq);
  uint32_t rem = (uint32_t)(pllaFreq % xtalFreq);
  uint32_t p3 = 1048575UL;
  uint32_t p2 = (uint32_t)(((uint64_t)rem * p3) / xtalFreq);
  uint32_t p1 = 128UL * mult + ((128UL * p2) / p3) - 512UL;
  si5351WriteSynth(SI5351_REG_PLLA, p1, p2, p3, 0);
  if (div != lastQuadDiv || rDivBits != lastQuadRDivBits) {
    lastQuadDiv = div;
    lastQuadRDivBits = rDivBits;
    uint32_t msP1 = 128UL * (uint32_t)div - 512UL;
    si5351WriteSynth(SI5351_REG_MS0, msP1, 0, 1, rDivBits);
    si5351WriteSynth(SI5351_REG_MS1, msP1, 0, 1, rDivBits);
    si5351WriteReg(SI5351_REG_CLK0_PH, 0);
    si5351WriteReg(SI5351_REG_CLK1_PH, (uint8_t)div);
    si5351WriteReg(SI5351_REG_PLL_RST, 0x20);
    si5351WriteReg(SI5351_REG_CLK_EN, 0xFC);
  }
}
// Fast 40-bit bit-banged write using D7 (PD7 = W_CLK) and D8 (PB0 = DATA) (~6 us @ 32 MHz)
inline void ad9850WriteByte(uint8_t b) {
  for (uint8_t i = 0; i < 8; i++) {
    if (b & 0x01) PORTB |= (1 << PB0);  // D8 HIGH
    else PORTB &= ~(1 << PB0);          // D8 LOW
    PORTD |= (1 << PD7);                // D7 (W_CLK) HIGH
    PORTD &= ~(1 << PD7);               // D7 (W_CLK) LOW
    b >>= 1;
  }
}

// inline void ad9850WriteFast(uint32_t ftw, uint8_t ctrl = 0x00) {
//   ad9850WriteByte((uint8_t)(ftw));
//   ad9850WriteByte((uint8_t)(ftw >> 8));
//   ad9850WriteByte((uint8_t)(ftw >> 16));
//   ad9850WriteByte((uint8_t)(ftw >> 24));
//   ad9850WriteByte(ctrl);
//   PORTB |= (1 << PB2);
//   PORTB &= ~(1 << PB2);
// }

inline void ad9850WriteFast(uint32_t ftw, uint8_t ctrl = 0x00) {
  ad9850WriteByte((uint8_t)(ftw));
  ad9850WriteByte((uint8_t)(ftw >> 8));
  ad9850WriteByte((uint8_t)(ftw >> 16));
  ad9850WriteByte((uint8_t)(ftw >> 24));
  ad9850WriteByte(ctrl);

  PORTD |= (1 << PD2);
  PORTD &= ~(1 << PD2);
}


// void setupAD9850() {
//   DDRD |= (1 << DDD7);
//   DDRB |= (1 << DDB0) | (1 << DDB1) | (1 << DDB2);
//   PORTD &= ~(1 << PD7);
//   PORTB &= ~((1 << PB0) | (1 << PB1) | (1 << PB2));
//   // Hardware reset pulse on PB1 (Pin 9)
//   PORTB |= (1 << PB1);
//   delayMicroseconds(10);
//   PORTB &= ~(1 << PB1);
//   // Sync serial mode on W_CLK (PD7) and FQ_UD (PB2)
//   PORTD |= (1 << PD7);
//   delayMicroseconds(5);
//   PORTD &= ~(1 << PD7);
//   PORTB |= (1 << PB2);
//   delayMicroseconds(5);
//   PORTB &= ~(1 << PB2);
//   ad9850WriteFast(0, 0x04);
// }

void setupAD9850() {
  DDRD |= (1 << DDD7) | (1 << DDD2);
  DDRB |= (1 << DDB0) | (1 << DDB1);

  PORTD &= ~((1 << PD7) | (1 << PD2));
  PORTB &= ~((1 << PB0) | (1 << PB1));

  // Hardware reset pulse on PB1 (Pin 9)
  PORTB |= (1 << PB1);
  delayMicroseconds(10);
  PORTB &= ~(1 << PB1);

  // Sync serial mode on W_CLK (PD7) and FQ_UD (PD2)
  PORTD |= (1 << PD7);
  delayMicroseconds(5);
  PORTD &= ~(1 << PD7);
  PORTD |= (1 << PD2);
  delayMicroseconds(5);
  PORTD &= ~(1 << PD2);

  ad9850WriteFast(0, 0x04);
}


void setupEnvelopePWM() {
  pinMode(PIN_ENV_PWM, OUTPUT);
  TCCR2A = (1 << COM2B1) | (1 << WGM21) | (1 << WGM20);
  TCCR2B = (1 << CS20);
  OCR2B = 0;
}
inline uint32_t calcAD9850FTW(uint32_t freqHz) {
  return (uint32_t)(((uint64_t)freqHz << 32) / AD9850_CLOCK_HZ);
}
void syncOscillatorsToVFO() {
  uint32_t freq = radioCfg.vfoFreqHz;
  bool usb = upperSideband;
  uint32_t nextFtw = calcAD9850FTW(freq);
  uint8_t sreg = SREG;
  cli();
  carrier_ftw = nextFtw;
  isr_usb = usb;
  SREG = sreg;
  if (!txActive) {
    updateSi5351Quadrature(freq);
  }
}
void resetTransmitterDSP() {
  txDcEst = 2048L << 8;
  txPrevPhase = 0;
  txHead = 0;
  txTail = 0;
  txOverruns = 0;
}
void setTransceiverMode(bool transmit) {
  cli();
  while (ADCSRA & (1 << ADSC))
    ;
  txActive = transmit;
  sampleIdx = 0;
  blockReady = false;
  txHead = 0;
  txTail = 0;
  if (transmit) {
    OCR3A = 512;
    OCR3B = 512;
    ADMUX = ADC_MIC_CHAN;
    ADCSRA |= (1 << ADSC);
  } else {
    OCR2B = 0;
    ADMUX = ADC_I_CHAN;
    ADCSRA |= (1 << ADSC);
  }
  sei();  // Explicitly re-enable global interrupts (Timer0 millis, Timer1 DSP clock, I2C)
  // Flush shared Hilbert history when switching between RX and TX
  hilbertFilter.reset();
  if (transmit) {
    resetTransmitterDSP();
    if (si5351Present) si5351WriteReg(SI5351_REG_CLK_EN, 0xFF);
  } else {
    memset(delayI, 0, sizeof(delayI));
    ad9850WriteFast(0, 0x04);
    lastQuadDiv = 0;
    updateSi5351Quadrature(radioCfg.vfoFreqHz);
  }
  displayDirty = true;
}
void servicePTT() {
  static bool debouncedPtt = false;
  static uint8_t stableCount = 0;
  bool rawPtt = (digitalRead(PTT_PIN) == LOW);
  if (rawPtt == debouncedPtt) {
    stableCount = 0;
  } else {
    if (++stableCount >= 50) {  // Must stay in new state for 50 consecutive checks
      stableCount = 0;
      debouncedPtt = rawPtt;
      setTransceiverMode(debouncedPtt);
      updateDisplayBuffers();
    }
  }
}
// ============================================================================
// 9. Rotary Encoder & User Interface State Machine
// ============================================================================
void setupEncoderAndFRAM() {
  Wire.begin();
  Wire.setClock(100000UL);
  pinMode(ENC_PIN_SW, INPUT_PULLUP);
  pinMode(PTT_PIN, INPUT_PULLUP);
  loadSettingsFromFRAM();
}
const int8_t ENCODER_STATES[] PROGMEM = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
uint8_t encoderBuffer = 0;
inline void pollEncoder() {
  encoderBuffer <<= 2;
  uint8_t raw_port_f = PINF;
  uint8_t pinA = (raw_port_f & (1 << PINF3)) ? 2 : 0;
  uint8_t pinB = (raw_port_f & (1 << PINF4)) ? 1 : 0;
  encoderBuffer |= (pinA | pinB);
  int8_t rotationDirection = (int8_t)pgm_read_byte(&ENCODER_STATES[(encoderBuffer & 0x0F)]);
  encDelta += rotationDirection;
  lastEncState = encoderBuffer;
}
void handleUserInterface() {
  pollEncoder();
  static uint32_t btnDownMs = 0;
  static uint32_t lastClickMs = 0;
  static uint8_t clickCount = 0;
  static bool btnHandled = false;
  bool pressed = (digitalRead(ENC_PIN_SW) == LOW);
  uint32_t now = millis();
  int8_t steps = encDelta / 4;
  if (steps != 0) {
    encDelta -= (steps * 4);
    lastTuneMs = now;
    if (pressed && currentUIMode == UI_TUNE) {
      btnHandled = true;
      clickCount = 0;
      if (steps > 0) {
        radioCfg.stepHz = (radioCfg.stepHz >= 100000UL) ? 10UL : (radioCfg.stepHz * 10UL);
      } else {
        radioCfg.stepHz = (radioCfg.stepHz <= 10UL) ? 100000UL : (radioCfg.stepHz / 10UL);
      }
      framDirty = true;
    } else if (currentUIMode == UI_TUNE) {
      int32_t nextFreq = (int32_t)radioCfg.vfoFreqHz + (int32_t)steps * (int32_t)radioCfg.stepHz;
      if (nextFreq < 100000L) nextFreq = 100000L;
      if (nextFreq > 30000000L) nextFreq = 30000000L;
      radioCfg.vfoFreqHz = (uint32_t)nextFreq;
      vfoDirty = true;
      framDirty = true;
    } else if (!txActive && currentUIMode == UI_CAL_GAIN) {
      iqGainTrim = constrain(iqGainTrim + steps * 16, 13000, 19500);
    } else if (!txActive && currentUIMode == UI_CAL_PHASE) {
      iqPhaseTrim = constrain(iqPhaseTrim + steps * 16, -2500, 2500);
    } else if (!txActive && currentUIMode == UI_CAL_XTAL) {
      int32_t calStep = pressed ? 100L : 10L;
      if (pressed) {
        btnHandled = true;
        clickCount = 0;
      }
      radioCfg.xtalCalHz = constrain(radioCfg.xtalCalHz + (int32_t)steps * calStep, -50000L, 50000L);
      vfoDirty = true;
    } else if (!txActive && currentUIMode == UI_CAL_VOX) {
      int32_t voxStep = pressed ? 50L : 5L;
      if (pressed) {
        btnHandled = true;
        clickCount = 0;
      }
      voxSquelchEnv = (uint16_t)constrain((int32_t)voxSquelchEnv + (int32_t)steps * voxStep, 0L, 2047L);
    }
  }
  if (!txActive) {
    if (pressed) {
      if (btnDownMs == 0) {
        btnDownMs = now;
        btnHandled = false;
      } else if (!btnHandled && (now - btnDownMs > 800)) {
        btnHandled = true;
        clickCount = 0;
        if (currentUIMode == UI_TUNE) {
          currentUIMode = UI_CAL_GAIN;
          ssbAGC.gain = AGC_NOMINAL_GAIN;
        } else {
          currentUIMode = UI_TUNE;
          hilbertFilter.reset();
          saveSettingsToFRAM();
          framDirty = false;
        }
      }
    } else {
      if (btnDownMs != 0 && !btnHandled && (now - btnDownMs > 25)) {
        clickCount++;
        lastClickMs = now;
      }
      btnDownMs = 0;
    }
    if (clickCount > 0 && (now - lastClickMs > 300)) {
      if (currentUIMode == UI_TUNE) {
        if (clickCount >= 2) {
          radioCfg.bandwidthMode = (radioCfg.bandwidthMode + 1) % 3;
          setReceiverBandwidth((FilterBandwidth)radioCfg.bandwidthMode);
        } else {
          upperSideband = !upperSideband;
          radioCfg.upperSideband = upperSideband ? 1 : 0;
          vfoDirty = true;
        }
        framDirty = true;
      } else {
        if (currentUIMode == UI_CAL_GAIN) currentUIMode = UI_CAL_PHASE;
        else if (currentUIMode == UI_CAL_PHASE) currentUIMode = UI_CAL_XTAL;
        //else currentUIMode = UI_CAL_GAIN;
        else if (currentUIMode == UI_CAL_XTAL) {
          currentUIMode = UI_CAL_VOX;
          calMicPeakEnv = 0;
          txDcEst = 2048L << 8;
        } else {
          currentUIMode = UI_CAL_GAIN;
          hilbertFilter.reset();
        }
      }
      clickCount = 0;
    }
  }
}
// ============================================================================
// 10. Unified ADC, RX Timer3 PWM & 15.625 kHz Timer1 Sample Clock
// ============================================================================
void setupUnifiedADC() {
  DIDR0 = (1 << ADC2D) | (1 << ADC1D) | (1 << ADC0D);
  ADMUX = ADC_I_CHAN;
  ADCSRB = 0;
  ADCSRD |= (1 << 2);
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADSC);
}
// void setupDualPWM() {
//   MCUSR |= (1 << SWDD);
//   MCUSR |= (1 << SWDD);
//   PMX0 = (1 << WCE);
//   PMX1 = (1 << C3AC);
//   PMX0 = (1 << WCE);
//   PMX2 |= (1 << 1);
//   DDRE |= (1 << DDE3);
//   DDRF |= (1 << DDF2);
//   TCCR3A = 0;
//   TCCR3B = 0;
//   TCNT3 = 0;
//   TCCR3A |= (1 << WGM31);
//   TCCR3B |= (1 << WGM33) | (1 << WGM32);
//   ICR3 = PWM_TOP;
//   OCR3A = 511;
//   OCR3B = 511;
//   TCCR3A |= (1 << COM3A1) | (1 << COM3B1);
//   TCCR3B |= (1 << CS30);
// }

void setupDualPWM() {
  MCUSR |= (1 << SWDD);
  MCUSR |= (1 << SWDD);
  PMX0 = (1 << WCE);
  PMX1 = (1 << C3AC);
  PMX0 = (1 << WCE);
  PMX2 |= (1 << 1);
  DDRE |= (1 << DDE3);
  DDRF |= (1 << DDF2);
  TCCR3A = 0;
  TCCR3B = 0;
  TCNT3 = 0;
  TCCR3A |= (1 << WGM31);
  TCCR3B |= (1 << WGM33) | (1 << WGM32);
  ICR3 = PWM_TOP;
  OCR3A = 511;
  OCR3B = 511;
  TCCR3A |= (1 << COM3A1) | (1 << COM3B1);
  TCCR3B |= (1 << CS30);
}

void setupTimer1SampleClock() {
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = 2047;  // 32 MHz / 2048 = 15,625 Hz sample rate
  TCCR1B = (1 << WGM12) | (1 << CS10);
  TIMSK1 = (1 << OCIE1A);
}
ISR(TIMER1_COMPA_vect) {
  if (!txActive) {
    uint8_t idx = sampleIdx;
    int16_t pwmI = (isrBufI[idx] >> 2) + 512;
    if (pwmI < 0) pwmI = 0;
    if (pwmI > 1023) pwmI = 1023;
    OCR3A = 512; //(uint16_t)pwmI;
    int16_t rawI = (int16_t)ADC - 2048;
    ADMUX = ADC_Q_CHAN;
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC))
      ;
    int16_t rawQ = (int16_t)ADC - 2048;
    ADMUX = ADC_I_CHAN;
    ADCSRA |= (1 << ADSC);
    isrBufI[idx] = rawI;
    isrBufQ[idx] = rawQ;
    idx++;
    if (idx >= BUF_LEN) {
      idx = 0;
      if (blockReady) {
        overrun = true;
      } else {
        volatile int16_t *tmpI = isrBufI;
        volatile int16_t *tmpQ = isrBufQ;
        isrBufI = procBufI;
        procBufI = (int16_t *)tmpI;
        isrBufQ = procBufQ;
        procBufQ = (int16_t *)tmpQ;
        blockReady = true;
      }
    }
    sampleIdx = idx;
  } else {
    int16_t rawMic = (int16_t)ADC;
    ADMUX = ADC_MIC_CHAN;
    ADCSRA |= (1 << ADSC);
    uint8_t nextHead = (txHead + 1) & TX_FIFO_MASK;
    if (nextHead != txTail) {
      txFifo[txHead] = rawMic;
      txHead = nextHead;
    } else {
      txOverruns++;
    }
  }
}
// ============================================================================
// 11. RX & TX DSP Processing + Main Loop
// ============================================================================
inline void applyIQBalance(const int16_t *bufI, int16_t *bufQ, uint8_t len) {
  int32_t gTrim = iqGainTrim;
  int32_t pTrim = iqPhaseTrim;
  for (uint8_t i = 0; i < len; i++) {
    int32_t acc = (gTrim * bufQ[i]) + (pTrim * bufI[i]) + 8192;
    int32_t qCorr = acc >> 14;
    if (qCorr > 2047) qCorr = 2047;
    if (qCorr < -2047) qCorr = -2047;
    bufQ[i] = (int16_t)qCorr;
  }
}
static int32_t dcSumI = 0, dcSumQ = 0;
static int16_t dcOffsetI = 0, dcOffsetQ = 0;
static uint8_t dcBlockCnt = 0;
void processReceiverBlock() {
  for (uint8_t i = 0; i < BUF_LEN; i++) {
    dcSumI += procBufI[i];
    dcSumQ += procBufQ[i];
    procBufI[i] -= dcOffsetI;
    procBufQ[i] -= dcOffsetQ;
  }
  if (++dcBlockCnt >= 8) {
    dcOffsetI = (int16_t)((dcSumI + 128) >> 8);
    dcOffsetQ = (int16_t)((dcSumQ + 128) >> 8);
    dcSumI = 0;
    dcSumQ = 0;
    dcBlockCnt = 0;
  }
  applyIQBalance(procBufI, procBufQ, BUF_LEN);
  biquadI.processBlock(procBufI, BUF_LEN);
  biquadQ.processBlock(procBufQ, BUF_LEN);
  hilbertFilter.processBlock(procBufQ, BUF_LEN, 15);
  // In-place reverse-pass I-channel delay (eliminates static tempI buffer)
  int16_t nextDelayI[I_DELAY];
  memcpy(nextDelayI, &procBufI[BUF_LEN - I_DELAY], I_DELAY * sizeof(int16_t));
  if (upperSideband) {
    for (int8_t i = BUF_LEN - 1; i >= I_DELAY; i--) {
      procBufI[i] = (procBufI[i - I_DELAY] - procBufQ[i]) >> 1;
    }
    for (int8_t i = I_DELAY - 1; i >= 0; i--) {
      procBufI[i] = (delayI[i] - procBufQ[i]) >> 1;
    }
  } else {
    for (int8_t i = BUF_LEN - 1; i >= I_DELAY; i--) {
      procBufI[i] = (procBufI[i - I_DELAY] + procBufQ[i]) >> 1;
    }
    for (int8_t i = I_DELAY - 1; i >= 0; i--) {
      procBufI[i] = (delayI[i] + procBufQ[i]) >> 1;
    }
  }
  memcpy(delayI, nextDelayI, I_DELAY * sizeof(int16_t));
  if (currentUIMode == UI_TUNE) {
    ssbAGC.processBlock(procBufI, BUF_LEN);
  }
}
// Fast speech compressor / soft-knee limiter (Q8 gain, 15.625 kSPS)
static uint16_t micEnv = 0;
static uint16_t micGainQ8 = 512;  // 2.0x nominal makeup gain (256 = 1.0x)
inline int16_t compressMicSample(int16_t x) {
  uint16_t mag = (x < 0) ? (uint16_t)(-x) : (uint16_t)x;
  // 1. Fast attack (~2 ms), slow release (~80 ms) envelope detector
  if (mag > micEnv) {
    micEnv += (mag - micEnv) >> 4;  // Fast attack
  } else {
    micEnv -= (micEnv - mag) >> 10;  // Slow release
  }
  // 2. Target peak ~1500 (leaves headroom below 2047 before Hilbert overshoot)
  // Max makeup gain = 768 (3.0x), min gain = 64 (0.25x)
  uint16_t targetGain = 768;
  if (micEnv > 500) {
    targetGain = (uint16_t)(384000UL / micEnv);  // 1500 * 256 = 384000
    if (targetGain < 64) targetGain = 64;
  }
  // Smooth gain changes to prevent audio pumping/clicks
  if (targetGain < micGainQ8) {
    micGainQ8 -= ((micGainQ8 - targetGain) >> 3) + 1;
  } else if (targetGain > micGainQ8) {
    micGainQ8 += ((targetGain - micGainQ8) >> 7) + 1;
  }
  // 3. Apply gain + cubic soft-clipper above +/-1600 to tame Hilbert peaks
  int32_t y = ((int32_t)x * micGainQ8) >> 8;
  if (y > 1950) y = 1950;
  if (y < -1950) y = -1950;
  return (int16_t)y;
}

void sampleMicEnvelopeForCal() {
  uint8_t sreg = SREG;
  cli();
  while (ADCSRA & (1 << ADSC))
    ;
  ADMUX = ADC_MIC_CHAN;
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC))
    ;
  int16_t raw = (int16_t)ADC;
  ADMUX = ADC_I_CHAN;
  ADCSRA |= (1 << ADSC);
  SREG = sreg;

  txDcEst += raw - (txDcEst >> 8);
  int16_t x = raw - (int16_t)(txDcEst >> 8);
  x = compressMicSample(x);
  int16_t i_val = 0;
  int16_t q_val = (int16_t)(hilbertFilter.update(x, &i_val) >> 15);
  uint16_t env = dsu_mag(i_val, q_val);
  if (env > calMicPeakEnv) {
    calMicPeakEnv = env;
  }
}

void processTransmitterSample(int16_t raw) {
  uint8_t sreg = SREG;
  cli();
  uint32_t base_ftw = carrier_ftw;
  bool usb = isr_usb;
  SREG = sreg;
  txDcEst += raw - (txDcEst >> 8);
  int16_t x = raw - (int16_t)(txDcEst >> 8);
  x = compressMicSample(x);
  int16_t i_val = 0;
  int16_t q_val = (int16_t)(hilbertFilter.update(x, &i_val) >> 15);
  uint16_t env = dsu_mag(i_val, q_val);
  uint16_t phase = dsu_atan2(q_val, i_val);
  int16_t delta_phase = (int16_t)(phase - txPrevPhase);
  txPrevPhase = phase;
  //if (env >= VOX_SQUELCH_ENV) {
  if (env >= voxSquelchEnv) {
    int32_t df_ftw = ((int32_t)delta_phase * 8389L) >> 10;
    if (df_ftw > 137439L) df_ftw = 137439L;
    if (df_ftw < -137439L) df_ftw = -137439L;
    uint32_t tx_ftw = usb
                        ? (base_ftw + (uint32_t)df_ftw)
                        : (base_ftw - (uint32_t)df_ftw);
    ad9850WriteFast(tx_ftw, 0x00);
    uint16_t pwm = env >> 3;
    OCR2B = (pwm > 255) ? 255 : (uint8_t)pwm;
    last_df_ftw = df_ftw;
  } else {
    ad9850WriteFast(0, 0x04);
    OCR2B = 0;
    last_df_ftw = 0;
  }
  last_env = env;
}
void setup() {
  dsu_init(DSU_MM_FAST);
  memset(bufI_A, 0, sizeof(bufI_A));
  memset(bufI_B, 0, sizeof(bufI_B));
  memset(bufQ_A, 0, sizeof(bufQ_A));
  memset(bufQ_B, 0, sizeof(bufQ_B));
  biquadI.begin(false);
  biquadQ.begin(false);
  hilbertFilter.begin(true);
  setupEncoderAndFRAM();
  setupDisplay();
  setupSi5351Quadrature();
  setupAD9850();
  setupEnvelopePWM();
  syncOscillatorsToVFO();
  updateDisplayBuffers();
  cli();
  DDRF &= ~((1 << DDF3) | (1 << DDF4));
  PORTF |= (1 << PORTF3) | (1 << PORTF4);
  uint8_t start_port = PINF;
  uint8_t pinA = (start_port & (1 << PINF3)) ? 2 : 0;
  uint8_t pinB = (start_port & (1 << PINF4)) ? 1 : 0;
  encoderBuffer = (pinA | pinB);
  setupUnifiedADC();
  setupDualPWM();
  setupTimer1SampleClock();
  sei();
}
void loop() {
  if (!txActive) {
    if (blockReady) {
      processReceiverBlock();
      blockReady = false;
    }
    if (currentUIMode == UI_CAL_VOX) {
      static uint32_t lastCalMicMs = 0;
      uint32_t nowMic = millis();
      if (nowMic != lastCalMicMs) {
        lastCalMicMs = nowMic;
        sampleMicEnvelopeForCal();
      }
    }
  } else {
    if (txTail != txHead) {
      int16_t sample = txFifo[txTail];
      txTail = (txTail + 1) & TX_FIFO_MASK;
      processTransmitterSample(sample);
    }
  }
  servicePTT();
  handleUserInterface();
  uint32_t nowMs = millis();
  if (!txActive) {
    static uint32_t lastLcdRefreshMs = 0;
    if (nowMs - lastLcdRefreshMs >= 100) {
      lastLcdRefreshMs = nowMs;
      updateDisplayBuffers();
    }
    if (framDirty && (nowMs - lastTuneMs > 500)) {
      saveSettingsToFRAM();
      framDirty = false;
    }
  }
  serviceDisplayIncremental();
  if (vfoDirty) {
    vfoDirty = false;
    syncOscillatorsToVFO();
  }
}