#include "Config.hpp"
#include "Nextion.hpp"
#include "Sensors.hpp"
#include "State.hpp"

bool adc_sample_valid(int32_t raw) {
    // ADS1220 signed 24-bit rails indicate a clipped or unusable measurement.
    return raw > -8388608L && raw < 8388607L;
}

float raw_to_lbf(int32_t raw) {
    return static_cast<float>(static_cast<int64_t>(raw) - tareValue) * LOAD_SCALE;
}

bool do_tare(int samples) {
    if (samples <= 0 || vfdRunning || testRunning || jogActive) {
        nex_status("Stop before tare");
        return false;
    }
    nex_status("Taring...");
    Serial.printf("Taring (%d samples)...\n", samples);

    int64_t sum = 0;
    int count = 0;
    const uint32_t started = millis();

    // Stop after five seconds so a disconnected ADC cannot stall the UI.
    while (count < samples && millis() - started < 5000) {
        if (digitalRead(ADS1220_DRDY_PIN) == LOW) {
            pc_ads1220.Read_Data();
            const int32_t raw = pc_ads1220.DataToInt();
            if (!adc_sample_valid(raw)) {
                // Preserve the previous zero instead of calibrating to a rail.
                nex_status("Tare ADC clipped");
                Serial.println("Tare FAILED: ADC saturated; previous zero retained.");
                return false;
            }
            sum += raw;
            ++count;
        }

        // Keep screen input responsive while waiting for ADC conversions.
        service_control_inputs();
        if (control_stop_requested()) {
            nex_status("Tare cancelled");
            return false;
        }
    }

    if (count < samples) {
        nex_status("Tare FAIL");
        Serial.println("Tare FAILED.");
        return false;
    }

    tareValue = sum / count;
    tared = true;
    nex_status("Ready");
    Serial.printf("Tare OK. Zero = %ld\n", tareValue);
    return true;
}

float counts_to_degrees(long counts) {
    return counts * DEG_PER_COUNT;
}

float counts_to_radians(long counts) {
    return counts * RAD_PER_COUNT;
}

float counts_to_revolutions(long counts) {
    return static_cast<float>(counts) / ENC_COUNTS_PER_REV;
}

float compute_rpm(int32_t now, int32_t previous, uint32_t elapsedUs) {
    if (elapsedUs == 0) {
        return 0.0F;
    }

    const float revolutions = static_cast<float>(dyno::count_delta(
        static_cast<uint32_t>(now), static_cast<uint32_t>(previous)))
        * ENCODER_DIRECTION / ENC_COUNTS_PER_REV;
    return (revolutions / elapsedUs) * 60000000.0F;
}

float counts_to_crank_radians(int32_t rawCounts) {
    if (!crankAngleZeroed) {
        return NAN;
    }
    const int64_t counts = dyno::count_delta(static_cast<uint32_t>(rawCounts),
                                           static_cast<uint32_t>(encOffset));
    // Reduce integer counts BEFORE converting to float, preserving phase
    // resolution over long runs and during reverse jogging.
    float theta = (counts % ENC_COUNTS_PER_CRANK_REV) * (TWO_PI / ENC_COUNTS_PER_CRANK_REV) * ENCODER_DIRECTION
                + CRANK_PHASE_OFFSET_DEG * (dyno::PI_F / 180.0F);
    theta = fmodf(theta, TWO_PI);
    return theta < 0.0F ? theta + TWO_PI : theta;
}

dyno::Measurement compute_shock_measurement(float angleRadians, float rpm,
                                          float measuredForceLbf) {
    const dyno::Geometry geometry = {
        CRANK_RADIUS_IN, UPPER_PIVOT_OFFSET_IN, UPPER_PIVOT_HEIGHT_IN,
        LOAD_CELL_AXIS, LOAD_CELL_FIXED_AXIS_DEG * (dyno::PI_F / 180.0F),
        MIN_FORCE_PROJECTION_COSINE,
    };
    // Convert the cell reading to the vertical force at the shock eye first.
    return dyno::evaluate(geometry, angleRadians, (rpm / MOTOR_REVS_PER_CRANK_REV) * (TWO_PI / 60.0F),
                          measuredForceLbf * LOAD_CELL_LEVER_RATIO);
}

bool zero_crank_angle() {
    if (vfdRunning || testRunning || jogActive) {
        nex_status("Stop before zero");
        return false;
    }
    // Operator must first jog to FULL COMPRESSION: crank pin at the top, on the
    // line from the crank center to the shock top eye. Find it as the minimum
    // exposed shaft length (calipers/dial indicator), not by eye: 1 deg of zero
    // error is ~1.7% of peak velocity near the stroke reversals.
    noInterrupts();
    encOffset = amtEncoder.read();  // Protect the encoder's shared snapshot regs.
    interrupts();
    crankAngleZeroed = true;
    // RPM uses raw counts, independently of the physical angle reference.
    prevCounts = static_cast<int32_t>(encOffset);
    prevCountsTs = micros();
    currentRPM = 0.0F;
    lastForce = NAN;
    currentVelocity = NAN;
    nex_status("Crank zero set");
    Serial.println("[ENC] Physical zero set: full compression (pin at top), theta=0.");
    return true;
}
