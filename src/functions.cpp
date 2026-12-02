#include "claw_auto.hpp"
#include "run_log.hpp"
#include "distance_diag.hpp"
#include "driver_menu.hpp"
#include "fieldctl/fieldctl.hpp"
#include "functions.hpp"
#include "lift_tuning.hpp"
#include "motors.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <utility>
#include <vector>

namespace {
// An angle folded into -180..180 degrees.
float wrap180(float a) {
  a = std::fmod(a + 180.0f, 360.0f);
  if (a < 0) a += 360.0f;
  return a - 180.0f;
}
} // namespace

// goToPin, with the claw sensor (VL53L0X) driving the last few inches:
//   1. turn to face the pin (odometry), then drive at it (odometry), watching the sensor.
//   2. LOCK ON: once the sensor sees something LOCK_MM or closer that is where odometry says the pin is
//      (same distance within LOCK_MATCH_IN, robot pointing within LOCK_BEARING_DEG of it), it stops following
//      odometry and drives straight ahead, slowly, at what the sensor sees.
//   3. STALL: locked on, if the reading stops falling (pushing the pin, blocked) or the pin drops out of the
//      beam, it backs off BACKOFF_IN, turns in place to face the pin (odometry), and drives at it again --
//      up to MAX_REAIMS times.
//   4. As soon as the pin is in the claw (0..ClawAutoGrab::MAX_MM for PIN_CONFIRM_MS), anywhere on a forward
//      drive: stop, close the claw, send the lift to `level` and return, so the routine moves on.
bool goToPin(float x, float y, int level, int timeoutMs, int maxSpeed, bool forwards,
             float reach, float /*decelRange*/, float decelSpeed, bool wallPin, bool /*useVision*/,
             bool useIR, bool usePose, float /*earlyExitRange*/, bool (*cancelled)()) {
  // decelRange and earlyExitRange are no longer used: the approach is one motion (no slow-down leg to hand
  // over to). decelSpeed still sets the lock-on and re-aim speed.
  // ── tuning ──
  // The sensor only counts on forward drives (the claw leads), never during a turn (it sweeps past other
  // pins), and not until the claw has opened (its fingers swinging past the sensor read as a pin). An empty
  // claw reads just above MAX_MM, so a reading has to hold for PIN_CONFIRM_MS before it counts.
  constexpr uint32_t CLAW_OPEN_SETTLE_MS = 250;
  constexpr uint32_t PIN_CONFIRM_MS = 40;      // ~2 frames at the ESP32's 50 Hz
  constexpr int LOCK_MM = 250;                 // lock on from this close (calibrated mm, ~10 in)
  constexpr float LOCK_MATCH_IN = 4.0f;        // sensor and odometry must agree this well on the distance
  constexpr float LOCK_BEARING_DEG = 20.0f;    // and the robot must point this close to the pin
  constexpr uint32_t LOCK_CONFIRM_MS = 60;     // ~3 frames
  constexpr int STALL_DROP_MM = 8;             // locked on, the reading must fall this much ...
  constexpr uint32_t STALL_MS = 300;           // ... every this long, or the approach has stalled
  constexpr int LOST_MARGIN_MM = 80;           // locked on, a reading past LOCK_MM + this (or none) ...
  constexpr uint32_t LOST_MS = 120;            // ... for this long means the pin left the beam
  constexpr int MAX_REAIMS = 2;
  constexpr float BACKOFF_IN = 1.5f;           // back up before re-aiming so the open claw does not swipe
                                               // the pin away while turning (0 = turn where it stands)
  constexpr float degrees = 57.2957795f;

  const auto start = chassis.getPose();
  const float dx = x - start.x, dy = y - start.y;
  const float distance = std::hypot(dx, dy);
  auto stopped = [&] { return cancelled && cancelled(); };
  if (!std::isfinite(distance) || timeoutMs <= 0 || stopped()) return false;
  const bool sensing = useIR && forwards;
  if (sensing) distanceStartReader();
  setClawPiston(true); // ON = open, ready to take the pin
  const auto began = pros::millis();
  auto remaining = [&] { return std::max(0, timeoutMs - int(pros::millis() - began)); };

  const float heading = wallPin && forwards
      ? (std::abs(x) > std::abs(y) ? std::copysign(90.0f, x) : (y >= 0 ? 0.0f : 180.0f))
      : std::atan2(dx, dy) * degrees;
  const float ux = std::sin(heading / degrees), uy = std::cos(heading / degrees);
  const float offset = forwards ? std::max(0.0f, reach) : 0;
  const float endX = x - ux * offset, endY = y - uy * offset;
  const int speed = std::clamp(maxSpeed, 1, 127);
  const int slow = std::clamp(int(decelSpeed), 1, speed);
  const int lockSpeed = std::clamp(slow, 30, 60);
  runlog::event("pin target x=%.1f y=%.1f reach=%.2f", x, y, offset);

  // Is a sensor reading of mm the pin we are going for (and not a wall, a goal or another pin)?
  auto pinAhead = [&](int mm) {
    if (mm <= ClawAutoGrab::MAX_MM || mm > LOCK_MM) return false;
    const auto p = chassis.getPose();
    const float odomIn = std::hypot(x - p.x, y - p.y) - offset;
    const float bearing = wrap180(std::atan2(x - p.x, y - p.y) * degrees - p.theta);
    return std::fabs(mm / 25.4f - odomIn) <= LOCK_MATCH_IN && std::fabs(bearing) <= LOCK_BEARING_DEG;
  };

  enum class Watch { None, Approach, Locked };
  enum class Stop { Done, Grabbed, Lock, Stall, Out };
  bool detected = false;
  int lockMm = 0;
  // Waits out the running motion, watching the sensor as `watch` says. Cancels the motion on any stop.
  auto waitMotion = [&](Watch watch) -> Stop {
    bool zone = false, lockSeen = false, lost = false;
    uint32_t zoneSince = 0, lockSince = 0, lostSince = 0, bestAt = pros::millis();
    int best = 1 << 30;
    pros::delay(10);
    while (true) {
      const uint32_t now = pros::millis();
      Stop why = Stop::Done;
      bool stop = false;
      if (watch != Watch::None && sensing && now - began >= CLAW_OPEN_SETTLE_MS) {
        const int mm = distanceReadRawMm(0);
        const bool inClaw = mm >= 0 && mm <= ClawAutoGrab::MAX_MM;
        if (inClaw && !zone) zoneSince = now;
        zone = inClaw;
        if (zone && now - zoneSince >= PIN_CONFIRM_MS) {
          detected = true;
          why = Stop::Grabbed;
          stop = true;
        } else if (watch == Watch::Approach) {
          const bool match = pinAhead(mm);
          if (match && !lockSeen) lockSince = now;
          lockSeen = match;
          if (lockSeen && now - lockSince >= LOCK_CONFIRM_MS) {
            lockMm = mm;
            why = Stop::Lock;
            stop = true;
          }
        } else if (watch == Watch::Locked) {
          if (mm >= 0 && mm < best - STALL_DROP_MM) {
            best = mm;
            bestAt = now;
          }
          const bool gone = mm < 0 || mm > LOCK_MM + LOST_MARGIN_MM;
          if (gone && !lost) lostSince = now;
          lost = gone;
          if ((lost && now - lostSince >= LOST_MS) || now - bestAt >= STALL_MS) {
            why = Stop::Stall;
            stop = true;
          }
        }
      }
      if (!stop && (stopped() || remaining() == 0)) {
        why = Stop::Out;
        stop = true;
      }
      if (stop) {
        chassis.cancelMotion();
        return why;
      }
      // Locked on and arrived without the pin in the claw: it is not where the sensor said, so re-aim.
      if (!chassis.isInMotion()) return watch == Watch::Locked ? Stop::Stall : Stop::Done;
      pros::delay(10);
    }
  };

  auto drive = [&](float tx, float ty, int cap) -> Stop {
    if (detected) return Stop::Grabbed;
    if (stopped() || remaining() == 0) return Stop::Out;
    if ((usePose || wallPin) && forwards)
      chassis.moveToPose(tx, ty, heading, remaining(), {.maxSpeed = float(cap)}, true);
    else
      chassis.moveToPoint(tx, ty, remaining(), {.forwards = forwards, .maxSpeed = float(cap)}, true);
    return waitMotion(Watch::Approach);
  };

  // Locked on: straight ahead along the current heading, slowly, a little past where the sensor sees it.
  auto straight = [&]() -> Stop {
    if (stopped() || remaining() == 0) return Stop::Out;
    const auto p = chassis.getPose();
    const float ahead = lockMm / 25.4f + 3.0f;
    runlog::event("pin locked on %d mm ahead", lockMm);
    chassis.moveToPoint(p.x + std::sin(p.theta / degrees) * ahead, p.y + std::cos(p.theta / degrees) * ahead,
                        remaining(), {.forwards = true, .maxSpeed = float(lockSpeed)}, true);
    return waitMotion(Watch::Locked);
  };

  int reaims = 0;
  // Stalled: back off a little, then turn in place to face the pin. False when it may not try again.
  auto reaim = [&]() -> bool {
    if (++reaims > MAX_REAIMS || stopped() || remaining() == 0) return false;
    runlog::event("pin stalled: re-aim %d", reaims);
    if (BACKOFF_IN > 0) {
      const auto p = chassis.getPose();
      chassis.moveToPoint(p.x - std::sin(p.theta / degrees) * BACKOFF_IN,
                          p.y - std::cos(p.theta / degrees) * BACKOFF_IN, std::min(remaining(), 400),
                          {.forwards = false, .maxSpeed = 60}, true);
      if (waitMotion(Watch::None) == Stop::Out) return false;
    }
    chassis.turnToPoint(x, y, std::min(remaining(), 700), {}, true);
    return waitMotion(Watch::None) != Stop::Out;
  };

  Stop r = Stop::Done;
  if (distance > offset) {
    if (forwards && !usePose && offset > 0 && !wallPin) {
      // Capped, and handed on within a few degrees: a turn that will not settle (against a pin or the wall)
      // used to use up the whole timeout, leaving nothing for the drive.
      const int turnMs = std::min(remaining(), std::max(500, remaining() * 45 / 100));
      chassis.turnToHeading(heading, turnMs, {.minSpeed = 15, .earlyExitRange = 3}, true);
      r = waitMotion(Watch::None);
    }
    // One forward motion, straight to the end point. (There used to be two: a full-speed leg to decelRange
    // short of it, then a slow leg. Near the pin, the sensor's lock-on now does the slowing down.)
    if (r == Stop::Done) r = drive(endX, endY, speed);
  }
  while (r == Stop::Lock || r == Stop::Stall) {
    if (r == Stop::Lock) r = straight();
    if (r == Stop::Stall) {
      if (!reaim()) break;
      r = drive(endX, endY, slow); // at it again: it can lock on again from here
    }
  }

  const auto end = chassis.getPose();
  if (detected)
    runlog::event("pin seen in the claw at (%.1f %.1f) %.1f in short of the end point", end.x, end.y,
                  std::hypot(endX - end.x, endY - end.y));
  runlog::event("pin drive ended seen=%d", detected ? 1 : 0);
  // Without a detection, only grab after arriving within the chassis settling band.
  if (stopped() || (!detected && distance > offset &&
      !(std::hypot(endX - end.x, endY - end.y) <= 3.0f))) {
    if (!stopped()) runlog::event("pin missed: %.1f in from the end point", std::hypot(endX - end.x, endY - end.y));
    return false;
  }
  setClawPiston(false); // OFF = close on the pin
  runlog::event("pin claws closed");
  pros::delay(80);
  if (stopped()) return false;
  // The lift goes to its level on its own task, so the routine moves straight on to its next position.
  liftGoToLevel(level, true);
  return true;
}

void moveToPointDecel(float x, float y, int timeoutMs, lemlib::MoveToPointParams params,
                      float decelRange, float decelSpeed, bool async) {
  moveToPointSmooth(x, y, timeoutMs, params, decelRange, decelSpeed, async, 1);
}

void moveToPointSmooth(float x, float y, int timeoutMs, lemlib::MoveToPointParams params,
                       float decelRange, float decelSpeed, bool async, int steps) {
  lemlib::Pose pose = chassis.getPose();
  float dist = std::hypot(x - pose.x, y - pose.y);
  if (decelRange <= 0 || decelSpeed >= params.maxSpeed || dist <= decelRange * 1.25f) {
    chassis.moveToPoint(x, y, timeoutMs, params, async);
    return;
  }
  steps = std::clamp(steps, 1, 8);
  float ux = (x - pose.x) / dist, uy = (y - pose.y) / dist;
  // speed cap of stage i (1..steps): falls evenly to decelSpeed on the last one
  auto stageSpeed = [&](int i) {
    return decelSpeed + (params.maxSpeed - decelSpeed) * float(steps - i) / float(steps);
  };
  // cruise at full speed to decelRange short of the point, handed on without stopping
  lemlib::MoveToPointParams cruise = params;
  cruise.minSpeed = std::max(params.minSpeed, stageSpeed(1));
  cruise.earlyExitRange = 2;
  chassis.moveToPoint(x - ux * decelRange, y - uy * decelRange, timeoutMs, cruise, true);
  for (int i = 1; i <= steps; i++) {
    float left = decelRange * float(steps - i) / float(steps);  // inches still to go at its end
    lemlib::MoveToPointParams stage = params;
    stage.maxSpeed = stageSpeed(i);
    if (i < steps) {
      stage.minSpeed = stageSpeed(i + 1);
      stage.earlyExitRange = 1.5f;
    }  // the last stage keeps the caller's minSpeed / earlyExitRange
    chassis.moveToPoint(x - ux * left, y - uy * left, timeoutMs, stage, true);
  }
  if (!async)
    chassis.waitUntilDone();
}

bool pinPickup(bool fromIntake, int waitMs, bool useSensor, bool stopIfNoPin, bool waitRaise,
               bool (*cancelled)()) {
  auto stopped = [&] { return cancelled && cancelled(); };
  // A lift still being homed (or sent to a level) on its own task has to finish first.
  if (!liftWaitDone(5000, cancelled)) {
    runlog::event("pickup failed: lift still busy after 5 s");
    setClawPiston(false);
    return false;
  }
  // Same rule as the driver's auto-grab: only with the lift zeroed and down, where the claw can take a pin.
  if (stopped() || !liftInClawPickupRange()) {
    runlog::event("pickup failed: lift %.1f deg homed %d", liftPositionDeg(), (int)liftIsHomed());
    setClawPiston(false);
    return false;
  }
  const bool sensing = useSensor && !fromIntake;
  if (!fromIntake && !useSensor) waitMs = 0; // nothing to wait for
  if (sensing) distanceStartReader();
  setClawPiston(true); // open
  if (fromIntake) intake2.move_velocity(-600); // inward, as L1
  bool detected = false;
  const uint32_t began = pros::millis();
  while (!stopped() && !detected && pros::millis() - began < static_cast<uint32_t>(std::max(0, waitMs))) {
    if (sensing) {
      const int mm = distanceReadRawMm(0);
      detected = mm >= 0 && mm <= ClawAutoGrab::MAX_MM;
    }
    if (!detected) pros::delay(10);
  }
  if (fromIntake) intake2.brake();
  setClawPiston(false); // close: grabs the pin, and is where the claw rests if there is none
  if (stopped() || (sensing && stopIfNoPin && !detected)) return false;
  pros::delay(150); // let the claw close before the lift moves
  const double target = std::max(0.0, liftPositionDeg()) + ClawAutoGrab::RAISE_DEG;
  liftTuningCancelTarget();
  lift.move_absolute(target, 200);
  const uint32_t raised = pros::millis();
  while (waitRaise && !stopped() && std::fabs(liftPositionDeg() - target) >= 3.0 &&
         pros::millis() - raised < ClawAutoGrab::RAISE_TIMEOUT_MS)
    pros::delay(10);
  return !stopped();
}

// Spins a single fresh, non-reversed handle on rawPort for a moment and
// reports which way it physically turned, alongside how it's currently
// configured (reversed or not) - shared by both the MotorGroup and
// individual-motor variants below.
static void printMotorDirectionLine(const char *name, std::uint8_t rawPort,
                                     bool configuredReversed, int &y) {
  pros::Motor testMotor(rawPort);
  testMotor.move_voltage(6000);
  pros::delay(300);
  double velocity = testMotor.get_actual_velocity();
  testMotor.move_voltage(0);
  pros::delay(200); // let it coast to a stop before testing the next one

  const char *spinDirection =
      (velocity > 1)    ? "+"
      : (velocity < -1) ? "-"
                         : "? (no movement)";
  const char *configuredAs = configuredReversed ? "-" : "+";

  pros::screen::print(pros::E_TEXT_SMALL, 10, y,
                       "%s (port %2d): spins %s | configured %s", name,
                       (int)rawPort, spinDirection, configuredAs);
  y += 16;
}

static void testMotorGroupDirections(const char *label,
                                      pros::MotorGroup &group, int &y) {
  pros::screen::set_pen(0xFFFFFF);
  pros::screen::print(pros::E_TEXT_MEDIUM, 10, y, "%s", label);
  y += 20;

  std::vector<std::int8_t> ports = group.get_port_all();

  for (int i = 0; i < group.size(); i++) {
    std::int8_t configuredPort = ports[i]; // negative = reversed in code
    std::uint8_t rawPort = std::abs(configuredPort);
    char name[8];
    snprintf(name, sizeof(name), "#%d", i + 1);
    // Fresh, non-reversed handle on the raw port so the result reflects the
    // motor's actual wiring, not the sign already applied by the group.
    printMotorDirectionLine(name, rawPort, configuredPort < 0, y);
  }

  y += 10;
}

// Same idea as testMotorGroupDirections(), but for a labeled group of
// standalone pros::Motor instances (intake2, arm, etc.)
// rather than a MotorGroup - each entry is {display name, motor}.
static void
testMotorsDirections(const char *label,
                      std::vector<std::pair<const char *, pros::Motor *>>
                          motors,
                      int &y) {
  pros::screen::set_pen(0xFFFFFF);
  pros::screen::print(pros::E_TEXT_MEDIUM, 10, y, "%s", label);
  y += 20;

  for (auto &entry : motors) {
    const char *name = entry.first;
    pros::Motor *motor = entry.second;
    std::uint8_t rawPort = std::abs(motor->get_port());
    printMotorDirectionLine(name, rawPort, motor->is_reversed(), y);
  }

  y += 10;
}

// Runs the spin-direction test on every motor on the robot, grouped by
// subsystem, and reports the results on the brain screen. Run this on its
// own (e.g. as the selected autonomous routine) - do not run it at the same
// time as jawheadControl(), since both drive the motors.
void testAllMotorDirections() {
  pros::screen::erase();
  int y = 10;
  testMotorGroupDirections("LEFT DRIVE", left_motor_group, y);
  testMotorGroupDirections("RIGHT DRIVE", right_motor_group, y);
  testMotorGroupDirections("LIFT", lift, y);
  testMotorGroupDirections("INTAKE", intake2, y);
  testMotorsDirections("CLAW ARM", {{"Arm", &claw_arm}}, y);
}

// --- Pistons ---
static bool clawPistonOut = false;
static bool liftOrientationOut = false;

void setClawPiston(bool extended) {
  clawPistonOut = extended;
  if (extended) claw_piston.extend(); else claw_piston.retract();
}
void toggleClawPiston() { setClawPiston(!clawPistonOut); }
bool clawPistonExtended() { return clawPistonOut; }

void setLiftArmOrientation(bool extended) {
  liftOrientationOut = extended;
  if (extended) lift_arm_orientation.extend(); else lift_arm_orientation.retract();
}
void toggleLiftArmOrientation() { setLiftArmOrientation(!liftOrientationOut); }
bool liftArmOrientationExtended() { return liftOrientationOut; }

void drivetrainReset(){
  left_motor_group.tare_position();
  right_motor_group.tare_position();
}

static void driveSide(pros::MotorGroup &side, int power, int device) {
  if (power != 0) {
    side.move(power);
  } else if (!liftTuningDeviceBusy(device)) { // a combo step may be running this side
    side.brake(); // applies the brake mode, which is COAST here: the wheels spin freely
  }
}

void driveByHand(int left, int right) {
  left_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  right_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
  driveSide(left_motor_group, left, LIFT_DEV_LEFT_DRIVE);
  driveSide(right_motor_group, right, LIFT_DEV_RIGHT_DRIVE);
}

// ─── Lift homing ─────────────────────────────────────────────────────────────
static bool liftHomed = false;

bool liftIsHomed() { return liftHomed; }

bool liftZeroHere() {
  // brake() first: it drops any target angle. A target kept across the change of zero would drive the lift.
  lift.brake();
  const bool ok = lift.tare_position_all() == 1;
  if (ok) liftHomed = true; // this is the zero now: homing and the start position must not replace it
  return ok;
}

bool updateLiftLimitSwitch() {
  static pros::Mutex switchMtx; // the watcher task and the drive loops both get here
  static bool zeroedOnPress = false;
  // The lift hits the switch while moving, then bounces or sinks a little. So the zero set on contact is
  // only a first one: it is set again once the lift is still.
  const double STILL_BAND_DEG = 0.3;  // moving less than this...
  const uint32_t STILL_MS = 150;      // ...for this long = at rest
  const uint32_t BOUNCE_WAIT_MS = 1000; // how long after a hit a rest off the switch still counts
  const double BOUNCE_MAX_DEG = 20.0; // further from zero than this is not a bounce
  static uint32_t hitMs = 0;          // when the switch was last hit; 0 = no bounce being followed
  static double stillPos = 0;
  static uint32_t stillSinceMs = 0;

  switchMtx.take();
  const auto state = lift_limit_switch.get_value();
  const uint32_t now = pros::millis();
  if (state == 0) zeroedOnPress = false;
  if (state == 1 && !zeroedOnPress) {
    liftHomed = lift.tare_position_all() == 1;
    zeroedOnPress = liftHomed;
    if (zeroedOnPress) {
      hitMs = now;
      stillPos = 0;
      stillSinceMs = now;
    }
  }

  const double pos = liftPositionDeg();
  if (std::fabs(pos - stillPos) > STILL_BAND_DEG) {
    stillPos = pos;
    stillSinceMs = now;
  }
  const bool still = now - stillSinceMs >= STILL_MS;
  // A lift driven well away, or one that has taken too long, is no longer bouncing.
  if (hitMs && (std::fabs(pos) > BOUNCE_MAX_DEG || now - hitMs > BOUNCE_WAIT_MS)) hitMs = 0;
  if (still && (state == 1 || hitMs) && std::fabs(pos) <= BOUNCE_MAX_DEG) {
    if (std::fabs(pos) > 0.5 && lift.tare_position_all() == 1) {
      stillPos = 0;
      stillSinceMs = now;
    }
    hitMs = 0; // at rest and zeroed: this hit is dealt with
  }
  switchMtx.give();
  return state == 1;
}

void startLiftLimitSwitchWatcher() {
  static pros::Task watcher([] {
    while (true) {
      updateLiftLimitSwitch();
      pros::delay(5);
    }
  });
}

// The lift's angle in degrees: the average of the motors that answer. (lift.get_position() reads only the
// first motor, so one motor with a little backlash against the other made the lift look a few degrees off.)
double liftPositionDeg() {
  double sum = 0;
  int n = 0;
  for (double p : lift.get_position_all())
    if (std::isfinite(p) && std::fabs(p) < 1e6) {
      sum += p;
      n++;
    }
  return n ? sum / n : lift.get_position();
}

bool liftAtFloor() {
  const bool pressed = updateLiftLimitSwitch(); // first, so a new press zeroes the angle
  return pressed || liftPositionDeg() <= LIFT_FLOOR_DEG + LIFT_STOP_MARGIN_DEG;
}

void stopLift() {
  if (liftPositionDeg() < LIFT_FLOOR_DEG - 1.0) {
    lift.move_absolute(LIFT_FLOOR_DEG, 80);
  } else {
    lift.move_velocity(0);
  }
}

int liftDownRpm(int requested) {
  const double RPM_PER_DEG = 1.5; // full speed (200 rpm) only above about 133 degrees
  const int CREEP_RPM = 10;       // slowest approach, so it still gets there
  if (liftAtFloor()) return 0;
  const int allowed = std::max(CREEP_RPM, static_cast<int>(liftPositionDeg() * RPM_PER_DEG));
  return std::min(requested, allowed);
}

static constexpr double CLAW_PICKUP_MAX_DEG = 20.0;
// A lift resting at the bottom often reads a fraction below 0: that is still down, so it can take a pin.
static constexpr double CLAW_PICKUP_BELOW_ZERO_DEG = 5.0;

bool liftInClawPickupRange() {
  if (!liftHomed) return false;
  const double angle = liftPositionDeg();
  return angle >= LIFT_FLOOR_DEG - CLAW_PICKUP_BELOW_ZERO_DEG && angle <= CLAW_PICKUP_MAX_DEG;
}

void homeLift(bool force, bool (*cancelled)()) {
  if (cancelled && cancelled()) return;
  bool atHome = updateLiftLimitSwitch();
  if (atHome) {
    lift.move_velocity(0);
    return;
  }
  if (liftHomed && !force) return;
  const int HOME_RPM = 100;
  const uint32_t TIMEOUT_MS = 4000;
  controller.print(1, 0, "Homing lift...  ");
  lift.move_velocity(-HOME_RPM);
  const uint32_t start = pros::millis();
  while (pros::millis() - start < TIMEOUT_MS && !(cancelled && cancelled())) {
    atHome = updateLiftLimitSwitch();
    if (atHome) break;
    pros::delay(10);
  }
  lift.move_velocity(0);
  // The switch set 0 while the lift was still moving down: bring back whatever it travelled past that.
  const bool homed = atHome && liftHomed;
  if (homed) lift.move_absolute(LIFT_FLOOR_DEG, 60);
  controller.rumble(homed ? "." : "--");
}

void homeLiftArm(bool (*cancelled)(), bool allowAutonomous) {
  constexpr int HOME_MV = 3000;
  constexpr double STALL_RPM = 2.0;
  constexpr uint32_t STARTUP_MS = 200, STALL_MS = 150, TIMEOUT_MS = 2500, SAMPLE_MS = 10;
  auto canHome = [cancelled, allowAutonomous] {
    const bool driver = !pros::competition::is_autonomous() && fieldctl::driverAllowed();
    const bool autonomous = allowAutonomous &&
        (fieldctl::engaged() ? fieldctl::autonomousAllowed() : pros::competition::is_autonomous());
    return !pros::competition::is_disabled() && (driver || autonomous) && !(cancelled && cancelled());
  };
  if (!canHome() || !std::isfinite(claw_arm.get_actual_velocity())) return;

  controller.print(1, 0, "Homing lift arm");
  if (claw_arm.move_voltage(HOME_MV) != 1) return;
  const uint32_t start = pros::millis();
  uint32_t stillSince = start;
  bool stalled = false;
  while (pros::millis() - start < TIMEOUT_MS && canHome()) {
    const uint32_t now = pros::millis();
    const double velocity = claw_arm.get_actual_velocity();
    if (!std::isfinite(velocity)) break;
    if (now - start < STARTUP_MS || std::fabs(velocity) > STALL_RPM) stillSince = now;
    else if (now - stillSince >= STALL_MS) {
      stalled = true;
      break;
    }
    pros::delay(SAMPLE_MS);
  }
  const bool stopped = claw_arm.brake() == 1;
  const bool homed = stalled && stopped && canHome() && claw_arm.tare_position() == 1;
  controller.rumble(homed ? "." : "--");
}


// ─── Operator control ────────────────────────────────────────────────────────
void jawheadControl(bool (*takeDriverMenuRequest)()) {
  // false = arcade: left stick Y drives forward/back, right stick X turns left/right.
  // true = tank (left stick -> left side, right stick -> right side), for testing each side.
  const bool kTankDrive = false;
  const int MAX_SPEED = 127;
  const double IMU_CORRECTION_KP = 0.8;
  const int INU_CORRECTION_MIN_MOVE = 15;
  const int IMU_CORRECTION_MAX_TURN = 5;
  const double IMU_CORRECTION_THRESHOLD = 1.0;

  // When true, the IMU corrects drivetrain drift during driver control.
  static bool imu_status = false;
  static double targetHeading = 0.0;
  static bool headingLocked = false;
  const uint32_t BUTTON_DEBOUNCE_MS = 300;
  bool wasClawPistonBtn = false, wasOrientBtn = false;
  uint32_t lastClawPistonMs = 0, lastOrientMs = 0;
  // DOWN toggles an inverted drivetrain: what was forward becomes backward. Starts normal every time.
  bool driveInverted = false, wasInvertBtn = false;
  uint32_t lastInvertMs = 0;
  // Tapping B (the claw) also raises the lift, so it clears whatever the claw just took.
  bool nudgeActive = false;
  double nudgeTarget = 0.0;
  uint32_t nudgeUntilMs = 0;
  // Auto-grab closes the claw and raises the lift when the sensor detects an object in pickup range.
  // The claw rests closed: piston ON opens it, OFF closes it on the object.
  const bool CLAW_AUTO_GRAB = true;
  ClawAutoGrab autoGrab;
  int autoGrabMm = -1; // the last calibrated sensor reading, shown on the controller
  // Raises the lift by ClawAutoGrab::RAISE_DEG from its current position.
  auto raiseLift = [&](uint32_t now) {
    nudgeTarget = std::max(0.0, liftPositionDeg()) + ClawAutoGrab::RAISE_DEG; // from a negative reading it is counted from 0
    nudgeUntilMs = now + ClawAutoGrab::RAISE_TIMEOUT_MS;
    nudgeActive = true;
    liftTuningCancelTarget();
    lift.move_absolute(nudgeTarget, 200);
  };

  // Applies the lift tuner's START POSITION (if enabled) before the driver takes over.
  liftTuningBeginDriver();
  distanceStartReader(); // the claw auto-grab reads the distance sensor
  homeLift();

  while (true) {
    if (takeDriverMenuRequest()) {
      liftTuningResetDriverActions();
      driveByHand(0, 0);
      lift.brake();
      intake2.brake();
      claw_arm.brake();
      nudgeActive = false;
      headingLocked = false;
      driverMenuControl();
      wasClawPistonBtn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
      wasOrientBtn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
      wasInvertBtn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
    }

    bool intakeIn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);   // L1 = intake
    bool intakeOut = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);  // L2 = outtake
    uint32_t nowMs = pros::millis();

    bool liftForward = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);   // R1 = lift forward
    bool liftBackward = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);  // R2 = lift backward
    const bool liftInPickupRange = liftInClawPickupRange();

    // Show lift position on the controller while tuning LIFT_FORWARD_LIMIT.
    // The controller screen only updates about every 50ms, so print every
    // 100ms. Row 1 keeps clear of fieldctl's status on row 0.
    static uint32_t lastLiftPrintMs = 0;
    static bool printDriveDiag = false;
    if (nowMs - lastLiftPrintMs >= 100) {
      lastLiftPrintMs = nowMs;
      if (!printDriveDiag) {
        controller.print(1, 0, "Lift:%6.0f %-5s", liftPositionDeg(), liftTuningArmed() ? "ARMED" : "");
      } else {
        // Row 2: which way the drivetrain is facing (DOWN flips it).
        // and the claw sensor: D = the calibrated reading in mm (-1 no target, -2 sensor dead), GRAB = armed.
        // Every condition the auto-grab needs, so a grab that does not fire can be explained at a glance:
        //   D = reading in mm, A = armed, Z = lift in pickup range, C = claw extended (open), B = busy.
        controller.print(2, 0, "%c D%-3d A%dZ%dC%dB%d", driveInverted ? 'R' : 'f', autoGrabMm, autoGrab.armed ? 1 : 0,
                         liftInPickupRange ? 1 : 0, clawPistonExtended() ? 1 : 0,
                         (nudgeActive || liftTuningManualLiftBlocked()) ? 1 : 0);
      }
      printDriveDiag = !printDriveDiag;
    }

    // B toggles the claw piston, RIGHT toggles the lift-arm orientation (edge-detected + debounced).
    bool clawPistonHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
    if (clawPistonHeld && !wasClawPistonBtn && nowMs - lastClawPistonMs >= BUTTON_DEBOUNCE_MS) {
      lastClawPistonMs = nowMs;
      toggleClawPiston();
      if (liftPositionDeg() <= CLAW_PICKUP_MAX_DEG) raiseLift(nowMs);
    }
    wasClawPistonBtn = clawPistonHeld;
    if (CLAW_AUTO_GRAB) {
      bool busy = nudgeActive || liftTuningManualLiftBlocked();
      autoGrabMm = distanceReadRawMm(0); // raw: the filtered value lags
      if (autoGrab.update(autoGrabMm, liftInPickupRange, !clawPistonExtended(), busy, nowMs)) {
        setClawPiston(false); // OFF = close on the object
        raiseLift(nowMs);
        controller.rumble(".");
      }
    }
    bool orientHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
    if (orientHeld && !wasOrientBtn && nowMs - lastOrientMs >= BUTTON_DEBOUNCE_MS) {
      lastOrientMs = nowMs;
      toggleLiftArmOrientation();
    }
    wasOrientBtn = orientHeld;
    bool invertHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
    if (invertHeld && !wasInvertBtn && nowMs - lastInvertMs >= BUTTON_DEBOUNCE_MS) {
      lastInvertMs = nowMs;
      driveInverted = !driveInverted;
      controller.rumble(driveInverted ? "-" : "."); // long = reversed, short = back to normal
    }
    wasInvertBtn = invertHeld;

    auto stick = [](pros::controller_analog_e_t axis) {
      const int value = controller.get_analog(axis);
      return std::abs(value) <= DRIVE_STICK_DEADBAND ? 0 : value;
    };
    int move = stick(pros::E_CONTROLLER_ANALOG_LEFT_Y) * (driveInverted ? -1 : 1);
    int turn = stick(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    if (!kTankDrive && imu_status && std::abs(move) > INU_CORRECTION_MIN_MOVE &&
        std::abs(turn) < IMU_CORRECTION_MAX_TURN) {
      if (!headingLocked) {
        targetHeading = imu.get_heading();
        headingLocked = true;
      }
      double currentHeading = imu.get_heading();
      double headingError = targetHeading - currentHeading;
      while (headingError > 180.0)
        headingError -= 360.0;
      while (headingError < -180.0)
        headingError += 360.0;

      if (std::abs(headingError) > IMU_CORRECTION_THRESHOLD) {
        int correction = (int)(headingError * IMU_CORRECTION_KP);
        correction = std::clamp(correction, -20, 20);
        turn += correction;
      }
    } else {
      headingLocked = false;
    }

    liftTuningManualControl(LIFT_DEV_LEFT_DRIVE, move != 0 || turn != 0);
    liftTuningManualControl(LIFT_DEV_RIGHT_DRIVE, move != 0 || turn != 0);
    liftTuningManualControl(LIFT_DEV_LIFT, liftForward || liftBackward);

    if (kTankDrive) {
      // Tank drive for testing: left stick Y drives the left side, right stick Y the right side.
      // Inverted: the sides swap and flip, so the robot drives the other way round.
      int leftY = stick(pros::E_CONTROLLER_ANALOG_LEFT_Y);
      int rightY = stick(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
      driveByHand(driveInverted ? -rightY : leftY, driveInverted ? -leftY : rightY);
    } else {
      driveByHand(std::clamp(move + turn, -MAX_SPEED, MAX_SPEED), std::clamp(move - turn, -MAX_SPEED, MAX_SPEED));
    }

    // R1 raises the lift. R2 lowers it as far as 0 (or the bottom switch), never below.
    // Taking over by hand cancels a drive-to-level; with neither held, a level target keeps holding.
    // While an angle combo that moves the lift is running (or R1/R2 are still held after it), the
    // buttons are ignored; liftTuningStep() below drives the lift for the combo.
    if (liftTuningManualLiftBlocked()) {
      nudgeActive = false;
      lift.move_velocity(0);
    } else if (liftForward) {
      nudgeActive = false; // taking over by hand cancels the claw-tap lift
      liftTuningCancelTarget();
      lift.move_velocity(200);
    } else if (liftBackward) {
      nudgeActive = false;
      liftTuningCancelTarget();
      const int downRpm = liftDownRpm(200);
      if (downRpm > 0) {
        lift.move_velocity(-downRpm);
      } else {
        stopLift();
      }
    } else if (nudgeActive) {
      // move_absolute() is already running; stop (and hold, brake HOLD) once it arrives or times out.
      if (std::fabs(liftPositionDeg() - nudgeTarget) < 3.0 || (int32_t)(nowMs - nudgeUntilMs) >= 0) {
        nudgeActive = false;
        stopLift();
      }
    } else if (!liftTuningTargetActive()) {
      stopLift();
    }

    // Claw arm (port 19): hold X for forward, hold A for backward. Released = it holds (brake HOLD).
    // If it moves the wrong way, flip the sign of the port in main.cpp: pros::Motor claw_arm(-19).
    const int CLAW_ARM_SPEED = 100;  // rpm (green gearset max is 200)
    liftTuningManualControl(LIFT_DEV_CLAW_ARM, controller.get_digital(pros::E_CONTROLLER_DIGITAL_X) ||
                                                   controller.get_digital(pros::E_CONTROLLER_DIGITAL_A));
    liftTuningManualControl(LIFT_DEV_INTAKE, intakeIn || intakeOut);
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
      claw_arm.move_velocity(CLAW_ARM_SPEED);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
      claw_arm.move_velocity(-CLAW_ARM_SPEED);
    } else if (!liftTuningDeviceBusy(LIFT_DEV_CLAW_ARM)) {
      claw_arm.move_velocity(0);
    }

    if (intakeIn) {
      intake2.move_velocity(-600);
    } else if (intakeOut) {
      intake2.move_velocity(600);
    } else if (!liftTuningDeviceBusy(LIFT_DEV_INTAKE)) {
      intake2.move_velocity(0);
    }

    // Lift tuner motor functions (angle triggers + scoring combos) -- after the manual controls
    // above so a firing function wins for its duration.
    liftTuningStep();

    pros::delay(10);
  }
}
