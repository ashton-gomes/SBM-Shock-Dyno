#include "Config.hpp"
#include "Nextion.hpp"
#include "NextionProtocol.hpp"
#include "State.hpp"

void trigger1(); void trigger2(); void trigger3(); void trigger4();
void trigger5(); void trigger7(); void trigger8(); void trigger9();
void trigger10(); void trigger11(); void trigger12(); void trigger13(); void trigger14();

namespace {

nextion::Parser inputParser;

void dispatch_trigger(uint8_t id) {
    switch (id) {
        case 1: trigger1(); break; case 2: trigger2(); break;
        case 3: trigger3(); break; case 4: trigger4(); break;
        case 5: trigger5(); break; case 7: trigger7(); break;
        case 8: trigger8(); break; case 9: trigger9(); break;
        case 10: trigger10(); break; case 11: trigger11(); break;
        case 12: trigger12(); break; case 13: trigger13(); break;
        case 14: trigger14(); break;
    }
}

// Every Nextion instruction ends with three 0xFF bytes.
void terminate_command() {
    Serial3.write(0xFF);
    Serial3.write(0xFF);
    Serial3.write(0xFF);
}

void set_text(const char* component, const String& value) {
    Serial3.print(component);
    Serial3.print(".txt=\"");
    Serial3.print(value);
    Serial3.print("\"");
    terminate_command();
}

void set_value(const char* component, int value) {
    Serial3.print(component);
    Serial3.print(".val=");
    Serial3.print(value);
    terminate_command();
}

}  // namespace

void service_nextion_inputs() {
    // Limit one pass so a continuously dragged slider cannot starve acquisition.
    for (unsigned i = 0; i < 256 && Serial3.available(); ++i) {
        nextion::Event event;
        if (!inputParser.feed(static_cast<uint8_t>(Serial3.read()), millis(), event)) continue;
        if (event.type == nextion::EventType::Trigger) {
            dispatch_trigger(event.id);
        } else if (event.type == nextion::EventType::Slider) {
            if (!control_stop_requested()) {
                sliderPendingValue = event.value;
                sliderPending = true;
                sliderPendingTime = millis();
            }
        } else {
            myNex.lastCurrentPageId = myNex.currentPageId;
            myNex.currentPageId = event.id;
            cache = {"", "", "", "", "", "", "", "", -1, -1};
        }
    }
    if (!Serial3.available()) inputParser.expire(millis());
}

void service_control_inputs() {
    service_nextion_inputs();
    if (estopPressed) {
        estopPressed = false;
        enqueue_command(CMD_STOP_ALL);
    }
}

void control_delay(uint32_t durationMs) {
    const uint32_t started = millis();
    while (millis() - started < durationMs) {
        service_control_inputs();
        delay(1);
    }
}

void nex_print_input_diagnostics() {
    Serial.printf("[INPUT] frames=%lu malformed=%lu timeouts=%lu native=%lu "
                  "queue_overflow=%lu cancelled=%lu csv_skipped=%lu\n",
                  inputParser.accepted, inputParser.malformed, inputParser.timeouts,
                  inputParser.nativePackets, commandQueue.overflow,
                  commandQueue.cancelled, droppedCsvRows);
}

void nex_send_raw(const char* command) {
    Serial3.print(command);
    terminate_command();
}

void nex_set_color(const char* component, int color) {
    Serial3.print(component);
    Serial3.print(".bco=");
    Serial3.print(color);
    terminate_command();
}

void nex_status(const String& message) {
    cache.tStatus = message;
    set_text("tStatus", message);
}

void nex_flash(const char* component) {
    nex_set_color(component, COLOR_FLASH);
}

bool nex_set_text_cached(const char* component,
                         const String& value,
                         String& cachedValue) {
    if (value == cachedValue) {
        return false;
    }

    cachedValue = value;
    set_text(component, value);
    return true;
}

bool nex_set_val_cached(const char* component, int value, int& cachedValue) {
    if (value == cachedValue) {
        return false;
    }

    cachedValue = value;
    set_value(component, value);
    return true;
}

void nex_add_waveform(uint8_t channel, uint8_t value) {
    Serial3.print("add ");
    Serial3.print(WAVEFORM_ID);
    Serial3.print(",");
    Serial3.print(channel);
    Serial3.print(",");
    Serial3.print(constrain(static_cast<int>(value), 0, 100));
    terminate_command();
}

void nex_clear_waveform() {
    Serial3.print("cle ");
    Serial3.print(WAVEFORM_ID);
    Serial3.print(",255");  // Clear every waveform channel.
    terminate_command();
}
