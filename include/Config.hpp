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
// 0.0004657 is the datasheet value for a 1000 lbf, 2.000 mV/V cell read
// ratiometrically at PGA 128: 1000*2/(0.002*128*2^24). Replace it with the
// cell's certificate sensitivity, or better, an in-situ known-weight check.
constexpr float LOAD_SCALE = 0.0004657F;
// Whiffle-tree lever: the floating brace is pinned at one end, so the cell
// reads F_shock_vertical * (x_shock / x_cell), measured from the brace pivot pin.
// Ratio = x_cell / x_shock. Leave 1.0 if the cell sits directly over the shock
// tabs, or if LOAD_SCALE was calibrated with weights hung from the shock clevis.
constexpr float LOAD_CELL_LEVER_RATIO = 1.0F;
constexpr int ENC_PPR = 2048;
constexpr int ENC_COUNTS_PER_REV = ENC_PPR * 4;  // 8192 CPR
// Encoder is on the motor. The gearbox is sold as 20:1, but the logs show the
// force pattern repeats every ~159745 counts in all 36 runs (six longest:
// 19.501 +/- 0.002), so the effective ratio is 19.5:1. Logged motor speed
// (29.7 rpm/Hz, just under 30 rpm/Hz synchronous) confirms the 8192 CPR is
// right. With 20:1, crank phase drifted ~9 deg/rev and velocity read 2.5% low.
// Integer counts keep the phase modulo exact; set this to a measured count.
constexpr int ENC_COUNTS_PER_CRANK_REV = 159744;  // 8192 * 19.5
constexpr float MOTOR_REVS_PER_CRANK_REV =
    static_cast<float>(ENC_COUNTS_PER_CRANK_REV) / ENC_COUNTS_PER_REV;  // 19.5
constexpr float DEG_PER_COUNT = 360.0F / ENC_COUNTS_PER_REV;
constexpr float RAD_PER_COUNT = TWO_PI / ENC_COUNTS_PER_REV;
// Verify clockwise-positive counts by jogging after setting the physical zero.
// The 2026-05-13 video shows a FORWARD run turns the crank COUNTERCLOCKWISE seen
// from the front, so with front-view coordinates Crank_Phase_rad should DECREASE
// in a forward run. Velocity and force are unaffected by this sign (a=0); only
// the Shock_Angle_deg sign and the left/right meaning of theta depend on it.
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
// Upper pivot = the SHOCK'S OWN TOP EYE BOLT (in the floating whiffle-tree
// brace tabs), measured from the crank (gearbox output) shaft center. The shock
// swings about that eye; the S-type cell and its heims sit above it and do not
// swing with the shock. Video tracking (2026-05-13) gives d/r = 9.78
// (range 9.7-9.8): 9.75 * 2.0 in = 19.5 in. The old 28 in estimate gives
// d/r = 14, which shifts velocity by up to 1.7% of peak.
// RE-MEASURE whenever the upper mount is moved (rail holes are 2 in apart).
// Offset is 0 by construction when the zero is set at true full compression
// (pin on the line from the crank center to the top eye); see zero_crank_angle().
constexpr float UPPER_PIVOT_OFFSET_IN = 0.0F;
constexpr float UPPER_PIVOT_HEIGHT_IN = 19.5F;  // From video ratio; verify with a tape.
// Progress report Sec. 8.2.3: the cell stands VERTICALLY between the fixed top
// brace and the floating lower brace, so it reads F_axial*cos(shock angle).
// FixedAxis divides that back out (max 0.53% at peak velocity). The display
// falls back to the raw cell reading until the crank zero is set.
constexpr dyno::LoadCellAxis LOAD_CELL_AXIS = dyno::LoadCellAxis::FixedAxis;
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
