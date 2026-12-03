#pragma once

#include <Arduino.h>
#include "DynoModel.hpp"

// Load-cell conversion and zeroing.
bool adc_sample_valid(int32_t raw);
float raw_to_lbf(int32_t raw);
bool do_tare(int samples);

// Encoder and crank-geometry calculations.
float counts_to_degrees(long counts);
float counts_to_radians(long counts);
float counts_to_revolutions(long counts);
float compute_rpm(int32_t now, int32_t previous, uint32_t elapsedUs);
float counts_to_crank_radians(int32_t rawCounts);
dyno::Measurement compute_shock_measurement(float angleRadians, float rpm,
                                          float measuredForceLbf);
bool zero_crank_angle();
