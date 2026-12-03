#include "Config.hpp"
#include "Nextion.hpp"
#include "State.hpp"
#include "Vfd.hpp"

uint16_t crc16(uint8_t* buffer, uint8_t length) {
    uint16_t crc = 0xFFFF;

    for (uint8_t i = 0; i < length; ++i) {
        crc ^= buffer[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
        }
    }

    return crc;
}

namespace {

// Append a Modbus RTU CRC and transmit a complete frame over RS-485.
void modbus_send(uint8_t (&frame)[8]) {
    const uint16_t crc = crc16(frame, 6);
    frame[6] = crc & 0xFF;
    frame[7] = crc >> 8;

    // Discard a stale response before starting the next transaction.
    while (Serial2.available()) {
        Serial2.read();
    }

    digitalWrite(RS485_DE, HIGH);
    delayMicroseconds(200);
    Serial2.write(frame, sizeof(frame));
    Serial2.flush();
    delayMicroseconds(500);
    digitalWrite(RS485_DE, LOW);
}

// Continue listening for touch events while the VFD is replying.
bool wait_modbus_response(uint8_t expectedBytes, uint32_t timeoutMs) {
    const uint32_t started = millis();
    while (Serial2.available() < expectedBytes && millis() - started < timeoutMs) {
        service_control_inputs();
    }
    return Serial2.available() >= expectedBytes;
}

// The VFD expects frequency in tenths of a hertz. Clearing first is retained
// from the original control sequence to make frequency transitions predictable.
bool set_frequency(float hz) {
    if (control_stop_requested()) return false;
    if (!write_reg(FREQ_REG, 0)) return false;
    control_delay(50);
    if (control_stop_requested()) return false;
    if (!write_reg(FREQ_REG, static_cast<uint16_t>(hz * 10.0F))) return false;
    control_delay(50);
    return !control_stop_requested();
}

bool response_valid(const uint8_t* frame, uint8_t* response) {
    for (int i = 0; i < 6; ++i) if (response[i] != frame[i]) return false;
    const uint16_t expectedCrc = crc16(response, 6);
    return response[6] == (expectedCrc & 0xff) && response[7] == (expectedCrc >> 8);
}

}  // namespace

bool write_reg(uint16_t reg, uint16_t value) {
    uint8_t frame[8] = {
        VFD_ADDR, 0x06, static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg),
        static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value),
    };

    modbus_send(frame);
    if (!wait_modbus_response(8, 200)) {
        return false;
    }

    uint8_t response[8];
    Serial2.readBytes(response, sizeof(response));

    return response_valid(frame, response);
}

bool write_coil(uint16_t address, bool on) {
    uint8_t frame[8] = {
        VFD_ADDR, 0x05, static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address),
        static_cast<uint8_t>(on ? 0xFF : 0x00), 0x00,
    };

    modbus_send(frame);
    if (!wait_modbus_response(8, 200)) {
        return false;
    }

    uint8_t response[8];
    Serial2.readBytes(response, sizeof(response));

    // Function 0x05 echoes the first six request bytes on success.
    return response_valid(frame, response);
}

bool vfd_run(float hz) {
    hz = constrain(hz, 0.0F, SLIDER_MAX_HZ);
    if (!set_frequency(hz) || !write_coil(RUN_FWD_COIL, true)) {
        if (!control_stop_requested()) nex_status("VFD comm error");
        return false;
    }
    if (control_stop_requested()) return false;

    vfdRunning = true;
    currentFreq = hz;
    nex_set_color("btnRun", COLOR_GREEN);
    nex_set_color("btnStop", COLOR_RED);
    nex_status("Running");
    Serial.printf("[VFD] Running fwd at %.1f Hz\n", hz);
    return true;
}

bool vfd_run_reverse(float hz) {
    hz = constrain(hz, 0.0F, SLIDER_MAX_HZ);
    if (!set_frequency(hz) || !write_coil(RUN_REV_COIL, true)) {
        if (!control_stop_requested()) nex_status("VFD comm error");
        return false;
    }
    if (control_stop_requested()) return false;

    vfdRunning = true;
    currentFreq = hz;
    Serial.printf("[VFD] Running rev at %.1f Hz\n", hz);
    return true;
}

bool vfd_stop() {
    // Send twice to retain the original VFD stop behavior.
    const bool firstAcknowledged = write_coil(STOP_COIL, true);
    control_delay(100);
    const bool secondAcknowledged = write_coil(STOP_COIL, true);
    if (!firstAcknowledged && !secondAcknowledged) {
        nex_status("VFD stop unconfirmed");
        return false;
    }

    vfdRunning = false;
    currentFreq = 0.0F;
    nex_set_color("btnRun", COLOR_WHITE);
    nex_set_color("btnStop", COLOR_RED);
    nex_status("Stopped");

    // Force the slider to redraw at zero on its next UI update.
    cache.hPos = -1;
    nex_set_val_cached("h0", 0, cache.hPos);
    Serial.println("[VFD] Stopped.");
    return true;
}
