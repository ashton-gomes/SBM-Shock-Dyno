#pragma once

#include <Arduino.h>

// Modbus RTU primitives.
uint16_t crc16(uint8_t* buffer, uint8_t length);
bool write_reg(uint16_t reg, uint16_t value);
bool write_coil(uint16_t address, bool on);

// High-level VFD commands.
bool vfd_run(float hz);
bool vfd_run_reverse(float hz);
bool vfd_stop();
