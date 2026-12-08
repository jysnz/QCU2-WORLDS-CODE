#pragma once
#include "dashboard.hpp"
#include "pros/abstract_motor.hpp"
#include <functional>
#include <string>
#include <vector>

// Runs the thermal dashboard on the brain screen: reads the motors, handles touch
// (VEXNET switch, stress alert, AUTONS page) and redraws only when something changed.
namespace dashboard {

// Tiles for a motor group, one per motor: labeled by port ("P3"), named "<prefix> P3".
std::vector<MotorReading> readMotors(const pros::AbstractMotor &motors, const char *prefix);
// One tile for a single motor: labeled "<label> P8", named "<name> P8".
MotorReading readMotor(const pros::AbstractMotor &motor, const char *label, const char *name);

struct ScreenConfig {
    // Fills leftDrive / rightDrive / centerLeft / centerRight with fresh readings.
    std::function<void(State &)> readMotors;
    // Optional: fills the three distance sensor codes shown on the dashboard during driver control.
    std::function<void(char (&)[4])> readDistance;
    // True while something else (PID tuner, point planner) owns the brain screen.
    std::function<bool()> screenBusy = [] { return false; };

    std::function<bool()> driverMenuAvailable = [] { return false; };
    std::function<void()> onDriverMenuTap = [] {};

    // Optional autonomous selector, shown while the driver menu is available (driver
    // control). selectAuton runs when a routine is tapped and returns whether the
    // choice was saved.
    const std::vector<AutonChoice> *autons = nullptr;
    std::function<int()> selectedAuton = [] { return 0; };
    std::function<bool(int)> selectAuton = [](int) { return false; };
};

void startScreenTask(ScreenConfig config);

} // namespace dashboard
