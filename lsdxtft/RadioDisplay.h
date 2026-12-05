// RadioDisplay.h
#pragma once
#include <Arduino.h>

//#define USE_TFT_DISPLAY

enum UIMode : uint8_t {
  UI_TUNE = 0,
  UI_CAL_GAIN = 1,
  UI_CAL_PHASE = 2,
  UI_CAL_XTAL = 3,
  UI_CAL_VOX = 4
};

enum FilterBandwidth : uint8_t {
  BW_CW_400HZ = 0,
  BW_SSB_NARROW = 1,
  BW_SSB_WIDE = 2
};

struct __attribute__((packed)) RadioSettings {
  uint32_t magic;
  uint32_t vfoFreqHz;
  uint32_t stepHz;
  int16_t iqGainTrim;
  int16_t iqPhaseTrim;
  int32_t xtalCalHz;
  uint16_t voxSquelchEnv;
  uint8_t bandwidthMode;
  uint8_t upperSideband;
  uint16_t checksum;
};

// Shared transceiver state read by the display driver
extern RadioSettings radioCfg;
extern UIMode currentUIMode;
extern volatile bool txActive;
extern volatile bool upperSideband;
extern volatile int16_t iqGainTrim;
extern volatile int16_t iqPhaseTrim;
extern volatile uint16_t voxSquelchEnv;
extern volatile uint16_t last_env;
extern volatile uint16_t calMicPeakEnv;
extern volatile bool overrun;
extern volatile uint16_t txOverruns;
extern volatile bool displayDirty;

// Helper to pass AGC state without exposing the whole DigitalAGC struct
uint16_t getAgcGain();
uint16_t getAgcPeakEnv();

// Unified Display Interface (implemented by either Display_TFT.cpp or Display_LCD.cpp)
void setupDisplay();
void updateDisplayBuffers();
void serviceDisplayIncremental();
