// Standalone numerical checks of the actual firmware geometry implementation.
// Compile with any host C++11 compiler: c++ -std=c++11 -Iinclude
// test/test_dyno_model.cpp -o test_dyno_model
#include "DynoModel.hpp"
#include <stdio.h>
#include <stdlib.h>

static int checks = 0;

static void require(bool condition, const char* message) {
    ++checks;
    if (!condition) {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static bool near(double actual, double expected, double tolerance = 0.0002) {
    return fabs(actual - expected) <= tolerance;
}

// Independent double-precision vector distance, used to numerically
// differentiate motion rather than repeat the analytic velocity equation.
static double distance(const dyno::Geometry& g, double theta) {
    const double x = g.crankRadiusIn * sin(theta);
    const double y = g.crankRadiusIn * cos(theta);
    return hypot(g.upperPivotOffsetIn - x, g.upperPivotHeightIn - y);
}

int main() {
    // These are synthetic test dimensions, NOT measured hardware dimensions.
    dyno::Geometry g = {2.0F, 0.0F, 20.0F,
        dyno::LoadCellAxis::ShockAligned, 0.0F, 0.1F};
    auto top = dyno::evaluate(g, 0.0F, 10.0F, 100.0F);
    auto bottom = dyno::evaluate(g, dyno::PI_F, 10.0F, -100.0F);
    require(top.motionValid && top.forceValid, "valid centered mounting");
    require(near(top.eyeDistanceIn, 18.0), "distance at upper dead center");
    require(near(bottom.eyeDistanceIn, 22.0), "distance at lower dead center");
    require(near(bottom.extensionFromZeroIn, 4.0), "stroke equals 2r");
    require(near(top.axialVelocityInPerSec, 0.0), "zero velocity at top");
    require(near(bottom.axialVelocityInPerSec, 0.0), "zero velocity at bottom");
    require(near(bottom.axialForceLbf, -100.0), "inline compression sign preserved");

    const float offsets[] = {-3.0F, 0.0F, 4.0F};
    const float speeds[] = {-15.0F, 0.0F, 15.0F};
    const float forces[] = {-250.0F, 0.0F, 250.0F};
    for (float offset : offsets) {
        g.upperPivotOffsetIn = offset;
        for (int i = 0; i < 1440; ++i) {
            const float theta = static_cast<float>(i * 2.0 * dyno::PI_F / 1440.0);
            for (float omega : speeds) {
                const auto m = dyno::evaluate(g, theta, omega, -123.0F);
                require(m.motionValid && m.forceValid, "cycle sample valid");
                const double step = 0.00001;
                const double numericalVelocity = omega
                    * (distance(g, theta + step) - distance(g, theta - step)) / (2.0 * step);
                require(near(m.axialVelocityInPerSec, numericalVelocity, 0.00002),
                        "analytic velocity agrees with independent finite difference");
                require(near(m.axialForceLbf, -123.0), "inline force independent of tilt");
                require(near(m.projectionCosine, 1.0), "inline projection always unity");
            }

            // Emulate a truly fixed-axis cell and recover the original axial
            // load from its projected component for both force signs.
            g.loadCellAxis = dyno::LoadCellAxis::FixedAxis;
            g.fixedSensorAngleRad = 0.2F;
            const double shockAngle = atan2(g.upperPivotOffsetIn - g.crankRadiusIn * sin(theta),
                                           g.upperPivotHeightIn - g.crankRadiusIn * cos(theta));
            for (float axialForce : forces) {
                const float component = axialForce * cos(shockAngle - g.fixedSensorAngleRad);
                const auto m = dyno::evaluate(g, theta, 15.0F, component);
                require(m.forceValid, "fixed-axis force valid");
                require(near(m.axialForceLbf, axialForce, 0.0001),
                        "division by projection recovers axial force");
            }
            g.loadCellAxis = dyno::LoadCellAxis::ShockAligned;
        }
    }

    g.upperPivotOffsetIn = 0.0F;
    g.fixedSensorAngleRad = 0.0F;
    auto extension = dyno::evaluate(g, dyno::PI_F / 2.0F, 10.0F, 100.0F);
    auto compression = dyno::evaluate(g, 3.0F * dyno::PI_F / 2.0F, 10.0F, 100.0F);
    require(extension.axialVelocityInPerSec > 0.0F, "positive extension velocity");
    require(compression.axialVelocityInPerSec < 0.0F, "negative compression velocity");
    require(near(extension.axialForceLbf, 100.0), "quarter turn never zeros inline force");
    const auto stationary = dyno::evaluate(g, 0.7F, 0.0F, 42.0F);
    require(near(stationary.axialVelocityInPerSec, 0.0), "stationary crank");

    g.upperPivotOffsetIn = NAN;
    g.upperPivotHeightIn = NAN;
    const auto missing = dyno::evaluate(g, NAN, 10.0F, 80.0F);
    require(!missing.motionValid && isnan(missing.eyeDistanceIn), "missing calibration invalidates motion");
    require(missing.forceValid && near(missing.axialForceLbf, 80.0),
            "inline force valid without geometry or zero");
    g.loadCellAxis = dyno::LoadCellAxis::FixedAxis;
    const auto fixedMissing = dyno::evaluate(g, 0.7F, 10.0F, 80.0F);
    require(!fixedMissing.forceValid && isnan(fixedMissing.axialForceLbf),
            "fixed-axis force requires geometry");

    g.upperPivotOffsetIn = 0.0F;
    g.upperPivotHeightIn = 20.0F;
    g.fixedSensorAngleRad = dyno::PI_F / 2.0F;
    const auto perpendicular = dyno::evaluate(g, 0.0F, 10.0F, 0.0F);
    require(perpendicular.motionValid && !perpendicular.forceValid,
            "near-perpendicular projection rejected without destroying motion");
    g.minProjectionCosine = 0.0F;
    require(!dyno::evaluate(g, 1.0F, 10.0F, 100.0F).forceValid, "invalid projection threshold rejected");
    g.loadCellAxis = dyno::LoadCellAxis::ShockAligned;
    require(!dyno::evaluate(g, 1.0F, 10.0F, NAN).forceValid, "invalid ADC/tare force rejected");
    g.crankRadiusIn = -2.0F;
    require(!dyno::evaluate(g, 1.0F, 10.0F, 100.0F).motionValid, "negative radius rejected");
    g.crankRadiusIn = 2.0F;
    g.upperPivotHeightIn = 1.0F;
    require(!dyno::evaluate(g, 1.0F, 10.0F, 100.0F).motionValid, "incompatible mounting rejected");

    require(dyno::count_delta(0x80000002U, 0x7ffffffeU) == 4, "encoder sign boundary forward");
    require(dyno::count_delta(0x7ffffffeU, 0x80000002U) == -4, "encoder sign boundary reverse");
    require(dyno::count_delta(2U, 0xfffffffeU) == 4, "encoder unsigned wrap forward");
    require(dyno::count_delta(0xfffffffeU, 2U) == -4, "encoder unsigned wrap reverse");
    printf("PASS: %d model checks (motion finite differences, projections, missing calibration, wrap).\n", checks);
    return 0;
}
