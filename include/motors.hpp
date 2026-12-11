#pragma once

#include <algorithm>
#include <cmath>
#include "pros/rtos.hpp"

#include "lemlib/api.hpp"
#include "pros/adi.hpp"
#include "pros/imu.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "tracking_calibration.hpp"

// ─── Motors ──────────────────────────────────────────────────────────────────
extern pros::MotorGroup left_motor_group;
extern pros::MotorGroup right_motor_group;
extern pros::MotorGroup intake2;
extern pros::MotorGroup lift;
extern pros::Motor claw_arm; // port 19: Y = forward, RIGHT = backward

// ─── Pneumatics ──────────────────────────────────────────────────────────────
extern pros::adi::Pneumatics lift_arm_orientation; // no driver button now (RIGHT moves the arm)
extern pros::adi::Pneumatics claw_piston;          // B toggles it (the claw is pneumatic only)
extern pros::adi::DigitalIn lift_limit_switch;     // bottom of lift travel

// ─── Sensors ─────────────────────────────────────────────────────────────────
// IMU whose readings are scaled by 360 / scale, so a turn that reads `scale` degrees counts
// as exactly 360 (same idea as mikLib's inertial scale). LemLib reads heading through
// get_rotation(), so the correction reaches odometry without patching LemLib.
//
// Glitch guard: once the IMU has given a good reading, a reading that is not a number (cable out)
// or moves faster than any robot turns (MAX_DEG_PER_S) is not passed on. The last good rotation is
// returned instead, and a jump is folded into `offset` so the heading carries on from where it was
// (an IMU that comes back reading ~0 does not throw the pose around). While it calibrates the raw
// reading passes through untouched, so code that waits for a finite rotation still works.
class ScaledImu : public pros::Imu {
  double scale;
  static constexpr double MAX_DEG_PER_S = 1500; // same limit as the run log's "imujump" (30 deg / 20 ms)
  mutable pros::Mutex guard;
  mutable double offset = 0, lastGood = 0;
  mutable bool haveGood = false;
  mutable std::uint32_t lastAt = 0;
  mutable int glitches = 0;

public:
  ScaledImu(std::uint8_t port, double scale) : pros::Imu(port), scale(scale) {}
  double get_rotation() const override {
    const double raw = pros::Imu::get_rotation();
    const std::uint32_t now = pros::millis();
    guard.take();
    double out;
    if (!haveGood) {
      out = raw * 360.0 / scale;
      if (std::isfinite(raw) && !is_calibrating()) {
        haveGood = true;
        offset = 0;
        lastGood = out;
      }
    } else if (!std::isfinite(raw)) {
      if (is_calibrating()) { // a deliberate recalibration: start over, pass the raw value through
        haveGood = false;
        out = raw;
      } else {
        glitches++;
        out = lastGood;
      }
    } else {
      out = raw * 360.0 / scale + offset;
      const double dt = std::max<std::uint32_t>(now - lastAt, 20) / 1000.0;
      if (std::fabs(out - lastGood) > MAX_DEG_PER_S * dt) {
        glitches++;
        offset += lastGood - out; // ignore the jump, keep following the turns after it
        out = lastGood;
      }
      lastGood = out;
    }
    lastAt = now;
    guard.give();
    return out;
  }
  int glitchCount() const { return glitches; } // readings the guard did not pass on
  double get_heading() const override {
    double h = std::fmod(pros::Imu::get_heading() * 360.0 / scale, 360.0);
    return h < 0 ? h + 360.0 : h; // scaling can push a reading outside 0..360
  }
  double rawRotation() const { return pros::Imu::get_rotation(); } // unscaled, for calibration
  double getScale() const { return scale; }
  void setScale(double newScale) { scale = newScale; } // IMU CALIBRATION page, and the saved value at start-up
};
extern ScaledImu imu;
extern CalibratedRotation verticalRotation;
extern CalibratedRotation horizontalRotation;
extern pros::Controller controller;

// ─── LemLib chassis ──────────────────────────────────────────────────────────
extern lemlib::Chassis chassis;
// The drive sides as LemLib sees them (autonomous front): DriveSide::LEFT is chassisLeft. Only for
// code that drives like a LemLib motion (the swing turns in functions.cpp).
extern pros::MotorGroup chassisLeft;
extern pros::MotorGroup chassisRight;

// Zeroes the odometry pose and makes sure it stays a real number. While the IMU recalibrates its
// rotation reads infinite, and the first odometry update after it settles adds (finite - inf) =
// -inf to the pose, which stays NaN until it is reset. Resetting again once the IMU has settled
// clears it. Returns false if the pose is still invalid after all attempts. (From the debi branch.)
inline bool resetPoseAfterCalibration() {
    for (int attempt = 0; attempt < 10; attempt++) {
        chassis.setPose(0, 0, 0);
        pros::delay(60);
        lemlib::Pose p = chassis.getPose();
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.theta)) return true;
    }
    return false;
}
