#pragma once

#include <Arduino.h>
#include "DynoModel.hpp"

// Hardware pins
constexpr uint8_t ADS1220_CS_PIN = 10;
constexpr uint8_t ADS1220_DRDY_PIN = 9;
constexpr uint8_t PIN_ENC_A = 0;
constexpr uint8_t PIN_ENC_B = 1;
constexpr uint8_t PIN_ENC_Z = 2;
constexpr uint8_t RS485_DE = 6;
constexpr uint8_t ESTOP_PIN = 20;

// Load-cell and encoder calibration
constexpr float LOAD_SCALE = 0.0004657F;
constexpr int ENC_PPR = 2048;
constexpr int ENC_COUNTS_PER_REV = ENC_PPR * 4;  // 8192 CPR
// Encoder is on the motor: verify 20 motor turns per crank turn.
constexpr int MOTOR_REVS_PER_CRANK_REV = 20;
constexpr int ENC_COUNTS_PER_CRANK_REV = ENC_COUNTS_PER_REV * MOTOR_REVS_PER_CRANK_REV;
constexpr float DEG_PER_COUNT = 360.0F / ENC_COUNTS_PER_REV;
constexpr float RAD_PER_COUNT = TWO_PI / ENC_COUNTS_PER_REV;
// Verify clockwise-positive counts by jogging after setting the physical zero.
constexpr int ENCODER_DIRECTION = 1;  // Set to -1 if clockwise decreases counts.
constexpr float CRANK_PHASE_OFFSET_DEG = 0.0F;
// ADS1220 digital-filter delay relative to DRDY. Measure this at the configured
// data rate before enabling compensation; zero does not claim synchronization.
constexpr float FORCE_SAMPLE_DELAY_US = 0.0F;

// VFD / Modbus
constexpr uint8_t VFD_ADDR = 0x01;
constexpr float SLIDER_MIN_HZ = 0.0F;
constexpr float SLIDER_MAX_HZ = 30.0F;
constexpr float JOG_HZ = 2.0F;
constexpr uint16_t RUN_FWD_COIL = 0x0049;
constexpr uint16_t RUN_REV_COIL = 0x004A;
constexpr uint16_t STOP_COIL = 0x004B;
constexpr uint16_t FREQ_REG = 0x0201;

// Test, geometry, and display settings
constexpr float LOW_SPEED_HZ = 10.0F;
constexpr float HIGH_SPEED_HZ = 30.0F;
constexpr unsigned long PRESET_TEST_DURATION_MS = 30000;
constexpr unsigned long SWEEP_UPDATE_INTERVAL_MS = 500;
constexpr float CRANK_RADIUS_IN = 2.0F;
// REQUIRED measured dimensions; the video cannot supply a calibrated scale.
// The fixed upper assembly pivot is measured from the shaft (right/up positive).
// User-confirmed centered mounting and approximate height; measure precisely.
constexpr float UPPER_PIVOT_OFFSET_IN = 0.0F;  // User-confirmed centered upper heim.
constexpr float UPPER_PIVOT_HEIGHT_IN = 28.0F;  // User estimate; measure precisely for calibrated velocity.
// User-confirmed inline cell with a heim joint at either end: already axial.
constexpr dyno::LoadCellAxis LOAD_CELL_AXIS = dyno::LoadCellAxis::ShockAligned;
constexpr float LOAD_CELL_FIXED_AXIS_DEG = 0.0F;  // 0 = vertical.
constexpr float MIN_FORCE_PROJECTION_COSINE = 0.1F;
constexpr unsigned long RPM_WINDOW_US = 5000;
static_assert(ENCODER_DIRECTION == 1 || ENCODER_DIRECTION == -1,
              "Encoder direction must be +1 or -1");
constexpr float FORCE_WAVEFORM_RANGE = 200.0F;
constexpr unsigned long UI_TICK_MS = 75;  // Prevents garbled Nextion text.
constexpr unsigned long WAVEFORM_MS = 100;
constexpr unsigned long SLIDER_DEBOUNCE = 75;
constexpr uint16_t COLOR_FLASH = 65504;
constexpr uint16_t COLOR_GREEN = 2016;
constexpr uint16_t COLOR_RED = 63488;
constexpr uint16_t COLOR_WHITE = 65535;
constexpr uint8_t WAVEFORM_ID = 9;
