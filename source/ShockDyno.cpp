// Stony Brook Motorsports - Shock Dynamometer
// Application entry point: initialization, operator input, sampling, and tests.

#include "Config.hpp"
#include "Nextion.hpp"
#include "Sensors.hpp"
#include "State.hpp"
#include "Vfd.hpp"

// Defined near the end of this file; the keyboard backup calls them directly.
void trigger1(); void trigger2(); void trigger3(); void trigger4(); void trigger5();
void trigger7(); void trigger8(); void trigger9(); void trigger10(); void trigger11();
void trigger12(); void trigger13(); void trigger14();

namespace {

// Latch angle at the ADC's data-ready edge, before UI/Modbus/USB work can delay
// the main loop. A sequence check rejects a read interrupted by a new conversion.
volatile int32_t readyEncoderCounts = 0;
volatile uint32_t readyMicros = 0;
volatile uint32_t readyMillis = 0;
volatile uint32_t readySequence = 0;
uint32_t consumedSequence = 0;

void adc_ready_isr() {
    readyMicros = micros();
    readyMillis = millis();
    readyEncoderCounts = amtEncoder.read();
    ++readySequence;
}

// -----------------------------------------------------------------------------
// Test-session lifecycle
// -----------------------------------------------------------------------------

void start_test() {
    if (!tared) {
        nex_status("Tare first!");
        Serial.println("[TEST] Cannot start - load cell not tared.");
        return;
    }

    testRunning = true;
    jogActive = false;
    testStartTime = millis();
    noInterrupts();
    consumedSequence = readySequence;  // Only log conversions after test start.
    interrupts();
    nex_clear_waveform();
    nex_status("Test running");

    // The serial monitor can capture this block directly as CSV.
    Serial.println("CSV DATA START");
    Serial.println("Time_ms,Elapsed_ms,Enc_Raw,Enc_Deg,Enc_Rad,"
                   "Revolutions,RPM,ADC_Raw,Force_lbf,"
                   "Force_Corrected_lbf,VFD_Freq_Setting,"
                   "Crank_Phase_rad,Shock_Angle_deg,Eye_Distance_in,"
                   "Extension_From_Zero_in,Axial_Velocity_in_s,"
                   "Projection_Cosine,Motion_Valid,Axial_Force_Valid,"
                   "Sample_Time_us,ADC_Sequence");
    Serial.printf("[MODEL] Motor encoder: %d CPR; %.4f:1 motor/crank ratio (%d counts/crank rev).\n",
                  ENC_COUNTS_PER_REV, MOTOR_REVS_PER_CRANK_REV, ENC_COUNTS_PER_CRANK_REV);
    Serial.printf("[MODEL] r=%.3f in, h=%.3f in (d/r=%.2f), offset=%.3f in, lever=%.4f.\n",
                  CRANK_RADIUS_IN, UPPER_PIVOT_HEIGHT_IN,
                  UPPER_PIVOT_HEIGHT_IN / CRANK_RADIUS_IN, UPPER_PIVOT_OFFSET_IN,
                  LOAD_CELL_LEVER_RATIO);
    Serial.println(LOAD_CELL_AXIS == dyno::LoadCellAxis::FixedAxis
        ? "[MODEL] Vertical cell: Force_Corrected_lbf = lever*Force_lbf/cos(shock angle)."
        : "[MODEL] Shock-aligned cell: Force_Corrected_lbf = lever*Force_lbf.");
    Serial.println("[MODEL] theta=0 at full compression; velocity + = extension (rebound).");
    if (!crankAngleZeroed || !isfinite(UPPER_PIVOT_HEIGHT_IN)
        || !isfinite(UPPER_PIVOT_OFFSET_IN)) {
        Serial.println("[MODEL] Motion unavailable: measure pivot geometry and set physical zero.");
    }
    Serial.println("[TEST] Started.");
}

void stop_test() {
    testRunning = false;
    presetMode = PRESET_NONE;
    const bool stopped = vfd_stop();

    Serial.println("CSV DATA END");
    if (stopped) nex_status("Test complete");
    Serial.println(stopped ? "[TEST] Stopped." : "[TEST] Capture ended; VFD stop unconfirmed.");
}

// Keep this ISR intentionally small; loop() carries out the Modbus stop.
void estop_isr() {
    estopPressed = true;
}

// -----------------------------------------------------------------------------
// Nextion callbacks
//
// Each callback queues slow work for loop() to perform. This prevents Modbus
// delays from causing rapid Nextion touches to be dropped.
// -----------------------------------------------------------------------------

void bump_hz(float delta) {
    const float baseHz = targetHzPending ? targetHzValue : currentFreq;
    targetHzValue = constrain(baseHz + delta, SLIDER_MIN_HZ, SLIDER_MAX_HZ);

    if (!vfdRunning) {
        currentFreq = targetHzValue;
        nex_status("Set: " + String(currentFreq, 1) + "Hz");
    } else if (targetHzValue < 1.0F) {
        targetHzPending = false;
        enqueue_command(CMD_STOP_ALL);
    } else {
        targetHzPending = true;
    }
}

void process_slider() {
    if (control_stop_requested()) { sliderPending = false; return; }
    if (!sliderPending || millis() - sliderPendingTime < SLIDER_DEBOUNCE) {
        return;
    }

    sliderPending = false;
    const float hz = SLIDER_MIN_HZ
                   + (sliderPendingValue / 100.0F) * (SLIDER_MAX_HZ - SLIDER_MIN_HZ);

    if (!vfdRunning) {
        currentFreq = constrain(hz, SLIDER_MIN_HZ, SLIDER_MAX_HZ);
        nex_status("Set: " + String(currentFreq, 1) + "Hz");
    } else if (hz < 1.0F) {
        enqueue_command(CMD_STOP_ALL);
    } else {
        targetHzValue = hz;
        targetHzPending = true;
    }
}

// -----------------------------------------------------------------------------
// Display updates
//
// One display field is updated per tick. The cache prevents repeated serial
// writes, keeping the display responsive alongside the data stream.
// -----------------------------------------------------------------------------

void ui_tick() {
    switch (uiSlot) {
        case 0:
            if (isfinite(lastForce)) {
                nex_set_text_cached("tForce", String(lastForce, 1) + " lbf", cache.tForce);
                const int bar = static_cast<int>(constrain(fabsf(lastForce) / 10.0F,
                                                           0.0F, 100.0F));
                nex_set_val_cached("jForce", bar, cache.jForce);
            } else {
                nex_set_text_cached("tForce", "Axial N/A", cache.tForce);
                nex_set_val_cached("jForce", 0, cache.jForce);
            }
            break;

        case 1:
            if (fabsf(lastDegrees) < 360000.0F) {
                nex_set_text_cached("tDeg", String(lastDegrees, 1) + " deg", cache.tDeg);
            }
            break;

        case 2:
            if (fabsf(lastRadians) < 1e6F) {
                nex_set_text_cached("tRad", String(lastRadians, 2) + " rad", cache.tRad);
            }
            break;

        case 3:
            nex_set_text_cached("tFreq", String(currentFreq, 1) + " Hz", cache.tFreq);
            break;

        case 4:
            nex_set_text_cached("tRPM", String(currentRPM, 0) + " RPM", cache.tRPM);
            break;

        case 5:
            nex_set_text_cached("tVel", isfinite(currentVelocity)
                ? String(currentVelocity, 2) + " in/s" : String("Motion N/A"), cache.tVel);
            break;

        case 6:
            if (testRunning) {
                const float elapsedSeconds = (millis() - testStartTime) / 1000.0F;
                nex_set_text_cached("tElapsed", String(elapsedSeconds, 1) + " s", cache.tElapsed);
            }
            break;

        case 7: {
            const int position = constrain(
                static_cast<int>((currentFreq / SLIDER_MAX_HZ) * 100.0F), 0, 100);
            nex_set_val_cached("h0", position, cache.hPos);
            break;
        }
    }

    uiSlot = (uiSlot + 1) % 8;
}

// -----------------------------------------------------------------------------
// Command and test-profile processing
// -----------------------------------------------------------------------------

void process_command() {
    const PendingCommand command = commandQueue.pop();

    switch (command) {
        case CMD_START_TEST:
            if (testRunning) { nex_status("Test running"); break; }
            if (!tared) {
                nex_status("Tare first!");
                break;
            }
            if (vfd_run(currentFreq > 0.5F ? currentFreq : 5.0F)) start_test();
            break;

        case CMD_STOP_ALL:
            if (testRunning) {
                stop_test();
            } else {
                if (vfd_stop()) jogActive = false;
            }
            commandQueue.complete_stop();
            break;

        case CMD_JOG_FWD:
            if (testRunning) { nex_status("Stop test to jog"); break; }
            // Track a pending jog as active so its release can cancel startup.
            jogActive = true;
            if (vfd_run(JOG_HZ)) nex_status("Jog FWD");
            else if (!vfdRunning) jogActive = false;
            break;

        case CMD_JOG_REV:
            if (testRunning) { nex_status("Stop test to jog"); break; }
            jogActive = true;
            if (vfd_run_reverse(JOG_HZ)) nex_status("Jog REV");
            else if (!vfdRunning) jogActive = false;
            break;

        case CMD_JOG_STOP:
            if (!testRunning && vfd_stop()) {
                jogActive = false;
                nex_status("Ready");
            }
            commandQueue.complete_stop();
            break;

        case CMD_PRESET_15:
            if (!tared) {
                nex_status("Tare first!");
                break;
            }
            if (vfd_run(15.0F) && !testRunning) {
                start_test();
            }
            break;

        case CMD_PRESET_LOW:
            if (!tared) {
                nex_status("Tare first!");
                break;
            }
            if (vfd_run(LOW_SPEED_HZ)) {
                presetMode = PRESET_LOW;
                start_test();
                nex_status("Low Speed Test");
            }
            break;

        case CMD_PRESET_HIGH:
            if (!tared) {
                nex_status("Tare first!");
                break;
            }
            if (vfd_run(HIGH_SPEED_HZ)) {
                presetMode = PRESET_HIGH;
                start_test();
                nex_status("High Speed Test");
            }
            break;

        case CMD_PRESET_SWEEP:
            if (!tared) {
                nex_status("Tare first!");
                break;
            }
            if (vfd_run(LOW_SPEED_HZ)) {
                presetMode = PRESET_SWEEP;
                lastSweepUpdate = millis();
                start_test();
                nex_status("Sweep Test");
            }
            break;

        case CMD_TARE:
            do_tare(32);
            break;

        case CMD_ZERO_ENCODER:
            zero_crank_angle();
            break;
        case CMD_ZERO_AND_TARE:
            if (zero_crank_angle()) do_tare(32);
            break;
        case CMD_INCREASE_HZ:
            nex_flash("b11");
            bump_hz(1.0F);
            break;
        case CMD_DECREASE_HZ:
            nex_flash("b12");
            bump_hz(-1.0F);
            break;

        case CMD_NONE:
            break;
    }
}

void process_preset() {
    if (!testRunning || presetMode == PRESET_NONE || control_stop_requested()) {
        return;
    }

    const unsigned long now = millis();
    const unsigned long elapsed = now - testStartTime;

    if (elapsed >= PRESET_TEST_DURATION_MS) {
        enqueue_command(CMD_STOP_ALL);
        return;
    }

    if (presetMode != PRESET_SWEEP
        || now - lastSweepUpdate < SWEEP_UPDATE_INTERVAL_MS) {
        return;
    }

    lastSweepUpdate = now;
    const float progress = static_cast<float>(elapsed) / PRESET_TEST_DURATION_MS;
    const float sweepHz = constrain(
        LOW_SPEED_HZ + progress * (HIGH_SPEED_HZ - LOW_SPEED_HZ),
        LOW_SPEED_HZ,
        HIGH_SPEED_HZ);
    if (write_reg(FREQ_REG, static_cast<uint16_t>(sweepHz * 10.0F))) {
        currentFreq = sweepHz;
    } else nex_status("VFD comm error");
}

void apply_pending_frequency() {
    if (!targetHzPending || control_stop_requested()) {
        return;
    }

    const float requestedHz = targetHzValue;
    targetHzPending = false;
    if (write_reg(FREQ_REG, static_cast<uint16_t>(requestedHz * 10.0F))) {
        currentFreq = requestedHz;
        if (!control_stop_requested()) nex_status("Running");
    } else nex_status("VFD comm error");
}

// -----------------------------------------------------------------------------
// Serial input and sensor acquisition
// -----------------------------------------------------------------------------

// Keyboard backup for every Nextion button. Each key calls the same trigger
// function the screen would, so behavior is identical. Keys act immediately
// (no Enter needed in `pio device monitor`); newlines are ignored, so line-mode
// monitors work too.
struct KeyBinding {
    char key;
    void (*action)();
    const char* description;
};

const KeyBinding keyBindings[] = {
    {'s', trigger1,  "Start test (trigger1)"},
    {'p', trigger2,  "Start 15 Hz test (trigger2)"},
    {'e', trigger3,  "STOP all (trigger3)"},
    {' ', trigger3,  "STOP all (trigger3)"},
    {'t', trigger4,  "Tare load cell (trigger4)"},
    {'z', trigger5,  "Zero encoder at full compression (trigger5)"},
    {'f', trigger7,  "Jog forward - stays on until 'x' (trigger7)"},
    {'v', trigger8,  "Jog reverse - stays on until 'x' (trigger8)"},
    {'x', trigger9,  "Jog stop / release (trigger9)"},
    {'l', trigger10, "Low-speed preset test (trigger10)"},
    {'h', trigger11, "High-speed preset test (trigger11)"},
    {'w', trigger12, "Sweep preset test (trigger12)"},
    {'+', trigger13, "Increase Hz by 1 (trigger13)"},
    {'=', trigger13, "Increase Hz by 1 (trigger13)"},
    {'-', trigger14, "Decrease Hz by 1 (trigger14)"},
};

void print_key_help() {
    Serial.println("[KEYS] Keyboard controls (same actions as the Nextion buttons):");
    for (const KeyBinding& binding : keyBindings) {
        if (binding.key == '=') continue;  // Alias of '+'.
        Serial.printf("[KEYS]   %s : %s\n",
                      binding.key == ' ' ? "space" : String(binding.key).c_str(),
                      binding.description);
    }
    Serial.println("[KEYS]   0-9   : Set speed slider to 0,10,...90% of range (trigger6)");
    Serial.println("[KEYS]   r     : Zero encoder + tare");
    Serial.println("[KEYS]   i     : Print input diagnostics");
    Serial.println("[KEYS]   ?     : This list");
}

void process_serial_commands() {
    while (Serial.available()) {
        const char character = static_cast<char>(tolower(Serial.read()));
        if (character == '\n' || character == '\r') continue;

        bool handled = false;
        for (const KeyBinding& binding : keyBindings) {
            if (binding.key != character) continue;
            Serial.printf("[KEY] '%s' -> %s\n",
                          character == ' ' ? "space" : String(character).c_str(),
                          binding.description);
            binding.action();
            handled = true;
            break;
        }
        if (handled) continue;

        if (character >= '0' && character <= '9') {
            const int percent = (character - '0') * 10;
            Serial.printf("[KEY] '%c' -> Speed slider %d%% (trigger6)\n", character, percent);
            if (!control_stop_requested()) {
                sliderPendingValue = percent;
                sliderPending = true;
                sliderPendingTime = millis();
            }
        } else if (character == 'r') {
            Serial.println("[KEY] 'r' -> Zero encoder + tare");
            enqueue_command(CMD_ZERO_AND_TARE);
        } else if (character == 'i') {
            Serial.println("[KEY] 'i' -> Input diagnostics");
            nex_print_input_diagnostics();
        } else if (character == '?') {
            print_key_help();
        } else {
            Serial.printf("[KEY] '%c' unmapped - press '?' for the key list\n", character);
        }
    }
}

void sample_sensors() {
    if (digitalRead(ADS1220_DRDY_PIN) != LOW) {
        return;
    }

    noInterrupts();
    const uint32_t sequence = readySequence;
    const uint32_t sampleUs = readyMicros;
    const uint32_t now = readyMillis;
    const int32_t rawCounts = readyEncoderCounts;
    interrupts();
    if (sequence == consumedSequence) {
        return;
    }
    pc_ads1220.Read_Data();
    const int32_t rawAdc = pc_ads1220.DataToInt();
    if (readySequence != sequence) {
        return;  // ADC updated during SPI read; do not pair different samples.
    }
    consumedSequence = sequence;
    adc_data = rawAdc;
    if (static_cast<int32_t>(sampleUs - prevCountsTs) < 0) {
        return;  // A physical-zero command occurred after this conversion.
    }
    const unsigned long elapsed = testRunning ? now - testStartTime : 0;
    const long counts = static_cast<long>(dyno::count_delta(
        static_cast<uint32_t>(rawCounts), static_cast<uint32_t>(encOffset)));
    const float degrees = counts_to_degrees(counts);
    const float radians = counts_to_radians(counts);
    const float force = tared ? raw_to_lbf(adc_data) : NAN;

    // Short microsecond window follows shaft speed changes without millisecond
    // timestamp quantization. Raw counts are independent of physical zero.
    if (sampleUs - prevCountsTs >= RPM_WINDOW_US) {
        currentRPM = compute_rpm(rawCounts, prevCounts, sampleUs - prevCountsTs);
        prevCounts = rawCounts;
        prevCountsTs = sampleUs;
    }

    const float omega = (currentRPM / MOTOR_REVS_PER_CRANK_REV) * (TWO_PI / 60.0F);
    const float theta = counts_to_crank_radians(rawCounts)
                      - omega * FORCE_SAMPLE_DELAY_US * 1e-6F;
    const bool adcValid = adc_sample_valid(adc_data);
    const dyno::Measurement measurement = compute_shock_measurement(
        theta, currentRPM, adcValid ? force : NAN);
    const float correctedForce = measurement.axialForceLbf;

    currentVelocity = measurement.axialVelocityInPerSec;
    // The vertical-cell correction needs the crank zero. Until then, show the
    // lever-scaled cell reading (within 0.53% of axial) instead of "N/A".
    lastForce = measurement.forceValid ? correctedForce
              : (adcValid ? force * LOAD_CELL_LEVER_RATIO : NAN);
    lastDegrees = degrees;
    lastRadians = radians;

    if (testRunning) {
        char csvLine[384];
        const int length = snprintf(csvLine, sizeof(csvLine),
                      "%lu,%lu,%ld,%.2f,%.4f,%.4f,%.2f,%ld,%.4f,%.4f,%d,"
                      "%.6f,%.4f,%.5f,%.5f,%.5f,%.6f,%d,%d,%lu,%lu\n",
                      now,
                      elapsed,
                      counts,
                      degrees,
                      radians,
                      counts_to_revolutions(counts),
                      currentRPM,
                      adc_data,
                      force,
                      correctedForce,
                      static_cast<int>(currentFreq * 10.0F),
                      theta,
                      measurement.shockAngleRad * (180.0F / dyno::PI_F),
                      measurement.eyeDistanceIn,
                      measurement.extensionFromZeroIn,
                      currentVelocity,
                      measurement.projectionCosine,
                      measurement.motionValid ? 1 : 0,
                      measurement.forceValid ? 1 : 0,
                      sampleUs,
                      sequence);
        // USB backpressure must not stall touch processing or acquisition.
        if (length > 0 && length < static_cast<int>(sizeof(csvLine)) && Serial
            && Serial.availableForWrite() >= length) {
            Serial.write(reinterpret_cast<const uint8_t*>(csvLine), length);
        } else ++droppedCsvRows;
    }

    if (now - lastWaveform >= WAVEFORM_MS) {
        lastWaveform = now;
        const int frequencyWave = constrain(
            static_cast<int>((currentFreq / SLIDER_MAX_HZ) * 100.0F), 0, 100);
        if (isfinite(lastForce)) {
            const int forceWave = static_cast<int>(constrain(
                (lastForce / FORCE_WAVEFORM_RANGE) * 50.0F + 50.0F, 0.0F, 100.0F));
            nex_add_waveform(0, forceWave);
        }
        nex_add_waveform(1, frequencyWave);
    }
}

}  // namespace

// Nextion trigger names are required by EasyNextionLibrary.
void trigger1() {
    enqueue_command(CMD_START_TEST);
}

void trigger2() {
    enqueue_command(CMD_PRESET_15);
}

void trigger3() {
    enqueue_command(CMD_STOP_ALL);
}

void trigger4() {
    enqueue_command(CMD_TARE);
}

void trigger5() {
    enqueue_command(CMD_ZERO_ENCODER);
}

void trigger6() {
    // Slider values are assembled atomically by service_nextion_inputs().
}

void trigger7() {
    enqueue_command(CMD_JOG_FWD);
}

void trigger8() {
    enqueue_command(CMD_JOG_REV);
}

void trigger9() {
    if (!testRunning || jogActive || commandQueue.has_jog()) enqueue_command(CMD_JOG_STOP);
}

void trigger10() {
    enqueue_command(CMD_PRESET_LOW);
}

void trigger11() {
    enqueue_command(CMD_PRESET_HIGH);
}

void trigger12() {
    enqueue_command(CMD_PRESET_SWEEP);
}

void trigger13() {
    enqueue_command(CMD_INCREASE_HZ);
}

void trigger14() {
    enqueue_command(CMD_DECREASE_HZ);
}

void setup() {
    Serial.begin(115200);
    delay(3000);

    pinMode(ESTOP_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), estop_isr, FALLING);

    pinMode(RS485_DE, OUTPUT);
    digitalWrite(RS485_DE, LOW);
    Serial2.begin(19200, SERIAL_8N1);

    pinMode(PIN_ENC_Z, INPUT);
    amtEncoder.setInitConfig();
    amtEncoder.init();
    encOffset = amtEncoder.read();
    prevCounts = encOffset;
    prevCountsTs = micros();

    // Configure the ADS1220 for the amplified differential load-cell input.
    pinMode(ADS1220_CS_PIN, OUTPUT);
    pinMode(ADS1220_DRDY_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(ADS1220_DRDY_PIN), adc_ready_isr, FALLING);
    digitalWrite(ADS1220_CS_PIN, HIGH);
    pc_ads1220.begin(ADS1220_CS_PIN, ADS1220_DRDY_PIN);
    pc_ads1220.select_mux_channels(MUX_AIN0_AIN1);
    pc_ads1220.set_pga_gain(PGA_GAIN_128);
    pc_ads1220.set_VREF(VREF_ANALOG);
    pc_ads1220.set_data_rate(DR_330SPS);
    pc_ads1220.set_conv_mode_continuous();
    pc_ads1220.Start_Conv();

    configure_nextion_rx_buffer();
    myNex.begin(115200);
    delay(500);
    nex_send_raw("bkcmd=0");  // Disable display acknowledgements.
    while (Serial3.available()) {
        Serial3.read();
    }
    nex_status("Booting...");

    Serial.println("Stony Brook Motorsports - Shock Dynamometer");
    Serial.println("Keyboard backup controls enabled - press '?' for the key list.");
    print_key_help();
    Serial.println("Set z only when stopped at full compression (pin at top, minimum exposed shaft).");
    Serial.println("Motion uses UPPER_PIVOT_HEIGHT_IN = crank center to shock top eye; re-measure if the mount moves.");

    write_reg(FREQ_REG, 0);
    Serial.println("[CAL] Unloaded tare is required for absolute axial force; installed preload is subtracted.");
    if (do_tare(32)) {
        nex_status("Ready");
        Serial.println("System ready.");
    } else {
        // Preserve the tare failure message; do not replace it with "Ready".
        Serial.println("System initialized; valid tare required before testing.");
    }
}

void loop() {
    service_control_inputs();
    process_serial_commands();
    process_slider();

    if (!commandQueue.empty()) {
        process_command();
    }

    apply_pending_frequency();
    process_preset();
    sample_sensors();

    if (millis() - lastUiTick >= UI_TICK_MS) {
        lastUiTick = millis();
        ui_tick();
    }
}
