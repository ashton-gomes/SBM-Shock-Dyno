#pragma once

#include <math.h>
#include <stdint.h>

// Planar, pin-mounted shock: fixed upper eye U=(offset,height), rotating lower
// eye P=(r*sin(theta),r*cos(theta)). Coordinates are inches, right and up.
// theta=0 means crank pin vertically above the shaft; positive is clockwise.
namespace dyno {

constexpr float PI_F = 3.14159265358979323846F;
constexpr float TWO_PI_F = 2.0F * PI_F;

enum class LoadCellAxis {
    Unconfigured,
    FixedAxis,     // Measures the force component along a fixed sensing axis.
    ShockAligned,  // Cell pivots with the shock and already measures axial force.
};

struct Geometry {
    float crankRadiusIn;
    float upperPivotOffsetIn;
    float upperPivotHeightIn;
    LoadCellAxis loadCellAxis;
    float fixedSensorAngleRad;  // Clockwise from vertical toward the right.
    float minProjectionCosine;
};

struct Measurement {
    float eyeDistanceIn;
    float extensionFromZeroIn;
    float shockAngleRad;
    float axialVelocityInPerSec;  // Positive extension, negative compression.
    float projectionCosine;
    float axialForceLbf;
    bool motionValid;
    bool forceValid;
};

inline bool geometry_valid(const Geometry& g) {
    // The upper eye must stay above the entire crank circle for this mounting.
    return isfinite(g.crankRadiusIn) && g.crankRadiusIn > 0.0F
        && isfinite(g.upperPivotOffsetIn)
        && isfinite(g.upperPivotHeightIn)
        && g.upperPivotHeightIn > g.crankRadiusIn;
}

inline Measurement evaluate(const Geometry& g, float theta, float omega,
                            float measuredForceLbf) {
    Measurement result = {NAN, NAN, NAN, NAN, NAN, NAN, false, false};
    // An inline cell needs neither geometry nor encoder zero to report axial
    // force. Missing motion calibration must not invalidate this measurement.
    if (g.loadCellAxis == LoadCellAxis::ShockAligned) {
        result.projectionCosine = 1.0F;
        result.axialForceLbf = measuredForceLbf;
        result.forceValid = isfinite(measuredForceLbf);
    }
    if (!geometry_valid(g) || !isfinite(theta) || !isfinite(omega)) {
        return result;
    }

    const float sine = sinf(theta);
    const float cosine = cosf(theta);
    const float dx = g.upperPivotOffsetIn - g.crankRadiusIn * sine;
    const float dy = g.upperPivotHeightIn - g.crankRadiusIn * cosine;
    const float distance = hypotf(dx, dy);
    if (!isfinite(distance) || distance <= 0.0F) {
        return result;
    }

    result.eyeDistanceIn = distance;
    result.extensionFromZeroIn = distance - hypotf(
        g.upperPivotOffsetIn, g.upperPivotHeightIn - g.crankRadiusIn);
    result.shockAngleRad = atan2f(dx, dy);
    // Exact derivative of |U-P|; omega is measured at the crank, not the VFD.
    result.axialVelocityInPerSec = g.crankRadiusIn * omega
        * (g.upperPivotHeightIn * sine - g.upperPivotOffsetIn * cosine)
        / distance;
    result.motionValid = isfinite(result.axialVelocityInPerSec);

    if (g.loadCellAxis == LoadCellAxis::ShockAligned) {
        return result;
    } else if (g.loadCellAxis == LoadCellAxis::FixedAxis
               && isfinite(g.fixedSensorAngleRad)) {
        result.projectionCosine = (dx * sinf(g.fixedSensorAngleRad)
                                 + dy * cosf(g.fixedSensorAngleRad)) / distance;
    } else {
        return result;
    }

    // A component measurement is F_sensor=F_axial*cos(delta). Never clamp an
    // impossible or near-perpendicular geometry into an apparently valid force.
    if (!isfinite(measuredForceLbf) || !isfinite(g.minProjectionCosine)
        || g.minProjectionCosine <= 0.0F || g.minProjectionCosine > 1.0F
        || !isfinite(result.projectionCosine)
        || fabsf(result.projectionCosine) < g.minProjectionCosine) {
        return result;
    }
    result.axialForceLbf = measuredForceLbf / result.projectionCosine;
    result.forceValid = isfinite(result.axialForceLbf);
    return result;
}

// Subtract as unsigned 32-bit values so the hardware counter can wrap without
// signed-overflow undefined behavior. Assumes <2^31 counts between readings.
inline int64_t count_delta(uint32_t now, uint32_t previous) {
    const uint32_t delta = now - previous;
    return delta <= 0x7fffffffU ? static_cast<long long>(delta)
                             : static_cast<long long>(delta) - 0x100000000LL;
}

}  // namespace dyno
