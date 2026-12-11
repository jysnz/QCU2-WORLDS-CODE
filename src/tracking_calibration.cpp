#include "tracking_calibration.hpp"

#include "motors.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

extern lemlib::TrackingWheel verticalTracking;
extern lemlib::TrackingWheel horizontalTracking;

namespace {
constexpr double PI = 3.141592653589793;
constexpr double TARGET = 24;
constexpr double MAX_TURN = 2;
constexpr unsigned LINK_TIMEOUT = 1500;
constexpr unsigned FORWARD_STALL_TIMEOUT = 1000;
constexpr double MIN_FORWARD_RPM = 8;
constexpr double MAX_FORWARD_RPM = 40;
constexpr double FORWARD_RPM_PER_INCH = 6;
bool validDiameter(double value) { return std::isfinite(value) && value >= 0.25 && value <= 12; }
}

std::int32_t CalibratedRotation::get_position() const {
    mutex.take();
    const auto raw = rawPosition();
    const std::uint32_t now = pros::millis();
    if (raw != PROS_ERR) {
        if (primed) {
            // Most the robot can roll since the last reading (never less than one 20 ms step), in
            // sensor centidegrees. 250 in/s = the run log's "jump" limit (5 in / 20 ms).
            constexpr double MAX_IN_PER_S = 250;
            const double dt = std::max<std::uint32_t>(now - lastAt, 20) / 1000.0;
            const double limit = MAX_IN_PER_S * dt / (PI * nominal) * 36000.0 * ratio;
            if (std::abs(static_cast<double>(raw) - lastRaw) > limit) {
                glitches++;
                rawAnchor += raw - lastRaw; // skip the jump, keep counting real travel after it
            }
        }
        primed = true;
        lastAt = now;
        lastRaw = raw;
        const double position = scaledAnchor + (raw - rawAnchor) * diameter / nominal;
        lastPosition = static_cast<std::int32_t>(std::lround(std::clamp(
            position, -2147483648.0, 2147483646.0)));
    }
    const auto position = lastPosition;
    mutex.give();
    return position;
}

std::int32_t CalibratedRotation::reset_position() const {
    mutex.take();
    const auto result = pros::Rotation::reset_position();
    if (result != PROS_ERR) {
        rawAnchor = scaledAnchor = lastRaw = lastPosition = 0;
        // A sensor that still reports its old position for a moment is then caught as a jump.
        primed = true;
        lastAt = pros::millis();
    }
    mutex.give();
    return result;
}

void CalibratedRotation::installDiameter(double value) {
    mutex.take();
    const auto raw = rawPosition();
    if (raw != PROS_ERR) lastRaw = raw;
    scaledAnchor += (lastRaw - rawAnchor) * diameter / nominal;
    rawAnchor = lastRaw;
    diameter = value;
    mutex.give();
}

double CalibratedRotation::wheelTurns(double sensorDegrees) const {
    return std::abs(sensorDegrees) / (360 * ratio);
}

double CalibratedRotation::inches(double sensorDegrees) const {
    return std::copysign(PI * diameter * wheelTurns(sensorDegrees), sensorDegrees);
}
