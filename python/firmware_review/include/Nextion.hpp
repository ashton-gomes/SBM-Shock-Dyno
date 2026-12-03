#pragma once

#include <Arduino.h>

// Configure the persistent RX buffer before initializing EasyNex.
void configure_nextion_rx_buffer();
void service_nextion_inputs();
void service_control_inputs();
void control_delay(uint32_t durationMs);
void nex_print_input_diagnostics();

// Low-level and reusable display operations.
void nex_send_raw(const char* command);
void nex_set_color(const char* component, int color);
void nex_status(const String& message);
void nex_flash(const char* component);
void nex_add_waveform(uint8_t channel, uint8_t value);
void nex_clear_waveform();
bool nex_set_text_cached(const char* component,
                         const String& value,
                         String& cachedValue);
bool nex_set_val_cached(const char* component, int value, int& cachedValue);
