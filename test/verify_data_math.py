"""Temporary host verification; compiles the actual firmware model and Sensors.cpp."""
from pathlib import Path
import json
import os
import subprocess
import sys
import re

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT / '.pio/data-verification'
WORK.mkdir(parents=True, exist_ok=True)
STUBS = WORK / 'stubs'
STUBS.mkdir(exist_ok=True)

mocks = {
    'Arduino.h': r'''
#pragma once
#include <stdint.h>
#include <math.h>
#define TWO_PI 6.283185307179586476925286766559
#define LOW 0
class String { public: String(const char* = "") {} };
struct FakeSerial {
    template<typename... A> void printf(const char*, A...) {}
    void println(const char*) {}
};
extern FakeSerial Serial;
extern uint32_t fakeTimeUs;
inline uint32_t micros() { return fakeTimeUs; }
inline uint32_t millis() { fakeTimeUs += 1000; return fakeTimeUs / 1000; }
inline int digitalRead(uint8_t) { return LOW; }
inline void noInterrupts() {}
inline void interrupts() {}
''',
    'EasyNextionLibrary.h': r'''
#pragma once
struct EasyNex { void NextionListen() {} };
''',
    'QuadEncoder.h': r'''
#pragma once
#include <stdint.h>
struct QuadEncoder { int32_t value = 0; int32_t read() { return value; } };
''',
    'Protocentral_ADS1220.h': r'''
#pragma once
#include <stdint.h>
struct Protocentral_ADS1220 {
    int32_t value = 0;
    void Read_Data() {}
    int32_t DataToInt() { return value; }
};
''',
}
for name, contents in mocks.items():
    (STUBS / name).write_text(contents, encoding='utf-8')

# Synthetic dimensions ONLY for exercising the actual Sensors.cpp adapter.
config = (ROOT/'include/Config.hpp').read_text()
config = re.sub(r'UPPER_PIVOT_OFFSET_IN = [^;]+;', 'UPPER_PIVOT_OFFSET_IN = 3.0F;', config)
config = re.sub(r'UPPER_PIVOT_HEIGHT_IN = [^;]+;', 'UPPER_PIVOT_HEIGHT_IN = 22.0F;', config)
(STUBS/'Config.hpp').write_text(config)
source = r'''
#include "Config.hpp"
#include "Sensors.hpp"
#include "State.hpp"
#include <stdio.h>
#include <stdlib.h>

FakeSerial Serial;
uint32_t fakeTimeUs = 0;
EasyNex myNex;
Protocentral_ADS1220 pc_ads1220;
QuadEncoder amtEncoder;
int32_t tareValue = 0;
long encOffset = 0;
int32_t prevCounts = 0;
uint32_t prevCountsTs = 0;
bool crankAngleZeroed = false, tared = false;
bool vfdRunning = false, testRunning = false, jogActive = false;
float currentRPM = 0, lastForce = 0, currentVelocity = 0;
void nex_status(const String&) {}
void service_control_inputs() {}
bool control_stop_requested() { return false; }

static uint32_t rng = 0x4a31f927U;
static uint32_t random32() {
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng;
}
static float uniform(float low, float high) {
    return low + (high - low) * (random32() / 4294967295.0);
}
static unsigned checks = 0;
static void check(bool ok, const char* label) {
    ++checks;
    if (!ok) { fprintf(stderr, "FAIL: %s\n", label); exit(2); }
}
static double distance(const dyno::Geometry& g, double theta) {
    return hypot(g.upperPivotOffsetIn - g.crankRadiusIn * sin(theta),
                 g.upperPivotHeightIn - g.crankRadiusIn * cos(theta));
}

int main() {
    double maxVelocityError = 0, maxTypicalVelocityError = 0;
    double maxForceError = 0, maxPowerRelativeError = 0;
    double maxADCError = 0, maxPhaseError = 0;
    unsigned validFixedAxis = 0, rejectedFixedAxis = 0;
    for (unsigned i = 0; i < 50000; ++i) {
        // Stress dimensions are synthetic; NONE substitutes for measured geometry.
        dyno::Geometry g = {2.0F, uniform(-15,15), uniform(2.01F,80),
            dyno::LoadCellAxis::ShockAligned, 0, 0.1F};
        const float theta = uniform(0, dyno::TWO_PI_F);
        const float omega = uniform(-60,60);
        const float trueForce = uniform(-1000,1000);
        const double dx = g.upperPivotOffsetIn - g.crankRadiusIn * sin(theta);
        const double dy = g.upperPivotHeightIn - g.crankRadiusIn * cos(theta);
        const double length = hypot(dx,dy);
        const double ux = dx / length, uy = dy / length;
        // Independent vector projection of a known load onto the moving axis.
        const double fx = trueForce * ux, fy = trueForce * uy;
        const float sensor = fx * ux + fy * uy;
        const auto m = dyno::evaluate(g,theta,omega,sensor);
        check(m.motionValid && m.forceValid,"random inline sample valid");
        check(fabs(m.axialForceLbf - trueForce) <= 0.00013,"inline vector projection");
        maxForceError = fmax(maxForceError, fabs(m.axialForceLbf - trueForce));
        const double step = 0.000001;
        const double numericVelocity = omega
            * (distance(g, theta+step) - distance(g, theta-step)) / (2*step);
        const double velocityError = fabs(m.axialVelocityInPerSec - numericVelocity);
        maxVelocityError = fmax(maxVelocityError, velocityError);
        if (g.upperPivotHeightIn >= 8) {
            maxTypicalVelocityError = fmax(maxTypicalVelocityError, velocityError);
        }
        check(velocityError < 0.002 + 0.000005*fabs(numericVelocity),"random numerical velocity");
        // Independent torque from the force vector at the crank pin.
        const double px = g.crankRadiusIn * sin(theta);
        const double py = g.crankRadiusIn * cos(theta);
        const double torqueCW = py * fx - px * fy;
        const double powerResidual = torqueCW*omega + trueForce*m.axialVelocityInPerSec;
        const double powerScale = fmax(1.0, fabs(trueForce)*g.crankRadiusIn*fabs(omega));
        const double powerError = fabs(powerResidual)/powerScale;
        maxPowerRelativeError = fmax(maxPowerRelativeError,powerError);
        check(powerError < 0.00002,"virtual-work power balance");

        // Change to a fixed sensing axis, projecting the SAME vector onto it.
        g.loadCellAxis = dyno::LoadCellAxis::FixedAxis;
        g.fixedSensorAngleRad = uniform(-dyno::PI_F,dyno::PI_F);
        const double nx = sin(g.fixedSensorAngleRad), ny = cos(g.fixedSensorAngleRad);
        const double cosine = ux*nx + uy*ny;
        const float component = fx*nx + fy*ny;
        const auto fixed = dyno::evaluate(g,theta,omega,component);
        if (fabs(cosine) > 0.10001) {
            ++validFixedAxis;
            check(fixed.forceValid,"fixed vector projection valid");
            const double error = fabs(fixed.axialForceLbf-trueForce);
            maxForceError = fmax(maxForceError,error);
            check(error < 0.004,"fixed vector projection recovers true force");
        } else if (fabs(cosine) < 0.09999) {
            ++rejectedFixedAxis;
            check(!fixed.forceValid,"near-perpendicular projection rejected");
        }
    }

    // Actual compiled Sensors.cpp ADC conversion, including maximum 24-bit span.
    for (unsigned i=0;i<100000;++i) {
        const int32_t raw = static_cast<int32_t>(random32()%16777214U)-8388607;
        tareValue = static_cast<int32_t>(random32()%16777214U)-8388607;
        const double expected = (static_cast<int64_t>(raw)-tareValue)*double(LOAD_SCALE);
        const double error = fabs(raw_to_lbf(raw)-expected);
        maxADCError = fmax(maxADCError,error);
        check(error < 0.0005,"ADC conversion agrees with double-precision calibration");
    }

    // Actual encoder phase conversion, every encoder position plus count wrap.
    crankAngleZeroed = true;
    const uint32_t zeroPositions[] = {0U,0x7ffffffeU,0xfffffffeU};
    for (uint32_t zero : zeroPositions) {
        encOffset = static_cast<int32_t>(zero);
        for (int offset=-ENC_COUNTS_PER_CRANK_REV;offset<=ENC_COUNTS_PER_CRANK_REV;offset+=7) {
            const int32_t raw = static_cast<int32_t>(zero + static_cast<uint32_t>(offset));
            const double expected = offset*6.2831853071795864769/159744.0;  // 8192*19.5
            const double actual = counts_to_crank_radians(raw);
            const double error = fabs(atan2(sin(actual-expected),cos(actual-expected)));
            maxPhaseError = fmax(maxPhaseError,error);
            check(error < 0.000001,"encoder phase and wrap");
        }
    }
    check(compute_rpm(8192,0,1000000)==60,"one-revolution RPM conversion");
    check(compute_rpm(0,8192,1000000)==-60,"reverse RPM conversion");
    check(compute_rpm(2,-2,1000000)>0,"RPM wraps raw hardware count");
    check(compute_rpm(8192,0,0)==0,"zero time window");
    crankAngleZeroed = false;
    check(isnan(counts_to_crank_radians(123)),"unhomed angle remains unavailable");
    const auto noGeometry = compute_shock_measurement(NAN,0,100);
    if (LOAD_CELL_AXIS == dyno::LoadCellAxis::ShockAligned) {
        check(noGeometry.forceValid && noGeometry.axialForceLbf==100.0F*LOAD_CELL_LEVER_RATIO,
              "inline force without motion geometry");
    } else {
        check(!noGeometry.forceValid && isnan(noGeometry.axialForceLbf),
              "vertical-cell projection needs crank phase");
    }
    check(!noGeometry.motionValid,"unset geometry remains invalid");
    for (int rpm=-600; rpm<=600; rpm+=600) {
        const double theta = 1.2;
        const double omega = rpm / 19.5 * 6.283185307179586 / 60.0;
        const double eps = 1e-5;
        const double dp = hypot(3-2*sin(theta+omega*eps),22-2*cos(theta+omega*eps));
        const double dm = hypot(3-2*sin(theta-omega*eps),22-2*cos(theta-omega*eps));
        const auto motorResult = compute_shock_measurement(theta,rpm,-37.5F);
        check(motorResult.motionValid,"synthetic geometry valid");
        check(fabs(motorResult.axialVelocityInPerSec-(dp-dm)/(2*eps))<0.00002,"actual Sensors.cpp motor/crank velocity reduction");
        // Independent double-precision force expectation for the configured cell.
        const double dx = 3-2*sin(theta), dy = 22-2*cos(theta);
        const double projection = LOAD_CELL_AXIS == dyno::LoadCellAxis::ShockAligned
            ? 1.0 : dy/hypot(dx,dy);
        const double expectedForce = -37.5*LOAD_CELL_LEVER_RATIO/projection;
        check(motorResult.forceValid
              && fabs(motorResult.axialForceLbf-expectedForce)<0.0005,
              "adapter applies lever ratio and cell projection");
    }


    // 512 high-code samples overflowed a 32-bit accumulator in the old code.
    pc_ads1220.value = 8000000;
    check(do_tare(512),"large tare sample set");
    check(tareValue==8000000,"64-bit tare sum");
    check(raw_to_lbf(8000000)==0,"tare zero");
    const int32_t previousTare = tareValue;
    vfdRunning = true;
    check(!do_tare(32) && tareValue==previousTare,"running tare rejected");
    vfdRunning = false;
    check(!do_tare(0),"empty tare rejected");
    check(!adc_sample_valid(8388607),"positive ADC rail invalid");
    check(!adc_sample_valid(-8388608),"negative ADC rail invalid");
    check(!adc_sample_valid(8388608),"out-of-range positive ADC invalid");
    check(!adc_sample_valid(-8388609),"out-of-range negative ADC invalid");
    check(adc_sample_valid(8388606) && adc_sample_valid(-8388607),"adjacent ADC codes valid");

    printf("max_velocity_error_in_s=%.12g\n",maxVelocityError);
    printf("max_typical_velocity_error_in_s=%.12g\n",maxTypicalVelocityError);
    printf("max_force_projection_error_lbf=%.12g\n",maxForceError);
    printf("max_power_scaled_error=%.12g\n",maxPowerRelativeError);
    printf("max_ADC_roundoff_lbf=%.12g\n",maxADCError);
    printf("max_phase_error_rad=%.12g\n",maxPhaseError);
    printf("valid_fixed_axis_cases=%u\n",validFixedAxis);
    printf("rejected_fixed_axis_cases=%u\n",rejectedFixedAxis);
    fflush(stdout);

    pc_ads1220.value=8388607;
    check(!do_tare(32) && tareValue==previousTare,"saturated positive tare rejected");
    pc_ads1220.value=-8388608;
    check(!do_tare(32) && tareValue==previousTare,"saturated negative tare rejected");
    pc_ads1220.value=100;
    check(do_tare(32) && tareValue==100,"valid tare works after rejected clipping");
    printf("checks=%u\n",checks);
    printf("result=PASS\n");
}
'''
(WORK / 'probe.cpp').write_text(source, encoding='utf-8')
# Select the synthetic configuration explicitly in this isolated native harness.
sensor_source = (ROOT/'source/Sensors.cpp').read_text()
sensor_source = sensor_source.replace('#include "Config.hpp"', '#include "'+(STUBS/'Config.hpp').as_posix()+'"')
(WORK/'Sensors_under_test.cpp').write_text(sensor_source)
compiler = ROOT / '.pio/native-tools/ziglang/zig.exe'
env = os.environ.copy()
env['ZIG_GLOBAL_CACHE_DIR'] = str(ROOT / '.pio/zig-cache')
command = [str(compiler), 'c++', '-std=c++11', '-O2', '-nostdlib++',
           '-Wall', '-Wextra', '-I'+str(STUBS), '-I'+str(ROOT/'include'),
           str(WORK/'probe.cpp'), str(WORK/'Sensors_under_test.cpp'),
           '-o', str(WORK/'probe.exe')]
subprocess.run(command, cwd=ROOT, env=env, check=True)
run = subprocess.run([str(WORK/'probe.exe')], cwd=ROOT, text=True, capture_output=True)
print(run.stdout, end='')
print(run.stderr, end='', file=sys.stderr)
(WORK/'results.txt').write_text(run.stdout+run.stderr, encoding='utf-8')
metrics = dict(line.split('=',1) for line in run.stdout.splitlines() if '=' in line)
metrics['exit_code'] = run.returncode
(WORK/'results.json').write_text(json.dumps(metrics, indent=2), encoding='utf-8')
sys.exit(run.returncode)
