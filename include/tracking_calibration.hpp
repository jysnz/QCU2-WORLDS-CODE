#pragma once

#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

// LemLib reads Rotation::get_position() virtually. Scale changes are anchored
// at the current position so they never rescale distance already integrated.
// Glitch guard: a reading that moves the wheel further than the robot can travel since the last
// one (MAX_IN_PER_S) is not counted. The jump is folded into the anchor, so the position carries
// on from where it was and only real travel after it adds up (a sensor that re-zeroes after a
// knock does not throw the pose across the field).
class CalibratedRotation : public pros::Rotation {
public:
    CalibratedRotation(int port, double diameter, double gearRatio)
        : pros::Rotation(port), nominal(diameter), ratio(gearRatio), diameter(diameter) {}
    std::int32_t rawPosition() const { return pros::Rotation::get_position(); }
    std::int32_t get_position() const override;
    std::int32_t reset_position() const override;
    void installDiameter(double value);
    double wheelDiameter() const { return diameter; }
    double wheelTurns(double sensorDegrees) const;
    double inches(double sensorDegrees) const;
    int glitchCount() const { return glitches; } // readings the guard did not count

private:
    const double nominal, ratio;
    double diameter;
    mutable pros::Mutex mutex;
    mutable double rawAnchor = 0, scaledAnchor = 0;
    mutable std::int32_t lastRaw = 0, lastPosition = 0;
    mutable bool primed = false;      // a reading has been taken since start-up / reset
    mutable std::uint32_t lastAt = 0;
    mutable int glitches = 0;
};

void trackingCalibrationInitialize(double previousVertical, double previousHorizontal);
void trackingCalibrationOpen();
void trackingCalibrationClose();
void trackingCalibrationHandleLine(const char *line);
// Returns true while a laptop trial owns the Odometry Setup controls.
bool trackingCalibrationTick(bool brainDiagnosticActive);
