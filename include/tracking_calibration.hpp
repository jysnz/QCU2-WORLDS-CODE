#pragma once

#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "sensor_filter.hpp"

// LemLib reads Rotation::get_position() virtually. Scale changes are anchored
// at the current position so they never rescale distance already integrated.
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

private:
    const double nominal, ratio;
    double diameter;
    mutable pros::Mutex mutex;
    mutable double rawAnchor = 0, scaledAnchor = 0;
    mutable std::int32_t lastRaw = 0, lastPosition = 0;
    mutable MedianAverageFilter<5, 3> filter; // median of 5 raw samples, then mean of 3 medians
};

void trackingCalibrationInitialize(double previousVertical, double previousHorizontal);
void trackingCalibrationOpen();
void trackingCalibrationClose();
void trackingCalibrationHandleLine(const char *line);
// Returns true while a laptop trial owns the Odometry Setup controls.
bool trackingCalibrationTick(bool brainDiagnosticActive);
