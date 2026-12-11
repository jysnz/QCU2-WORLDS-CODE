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
#include <atomic>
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

// ── swing turns ──
// The planned turn rate falls off as sqrt(2 * SWING_DECEL * degrees left), so at every moment the robot can
// still stop by the target; a rate loop holds it to that plan (the IMU heading, measured over ~30 ms).
// tools/planner_core.py (sim_swing) simulates exactly this: keep the two in step.
constexpr float SWING_FULL_RATE = 400;  // deg/s a swing makes at power 127 (450 rpm 3.25" wheel, 10.74" track)
constexpr float SWING_DECEL = 1000;     // deg/s^2 it plans to slow at. Overshoots: lower it. Slow: raise it
constexpr float SWING_K_RATE = 0.6f;    // power per deg/s it is off the planned rate
constexpr float SWING_LOOKAHEAD = 0.08f; // s: the drive lags, so it plans from where the heading will be by then
constexpr float SWING_K_STATIC = 12;    // power that gets one side moving (pushes through the last degrees)
constexpr float SWING_DONE_DEG = 1.0f;  // settled: this close ...
constexpr float SWING_DONE_RATE = 15;   // ... turning slower than this (deg/s) ...
constexpr uint32_t SWING_DONE_MS = 60;  // ... for this long
constexpr float SWING_NEAR_DEG = 20;    // a forced CW/CCW direction only counts until this close

// target(pose) gives the heading to swing to (it moves with the robot for swingToPoint).
template <class Target>
bool swingCore(Target target, lemlib::DriveSide lockedSide, int timeoutMs, lemlib::AngularDirection direction,
               float maxSpeed, float minSpeed, float earlyExit, bool (*cancelled)(), const char *what) {
  chassis.waitUntilDone(); // never fight a LemLib motion still running
  if (timeoutMs <= 0 || (cancelled && cancelled())) return false;
  pros::MotorGroup &held = lockedSide == lemlib::DriveSide::LEFT ? chassisLeft : chassisRight;
  pros::MotorGroup &free = lockedSide == lemlib::DriveSide::LEFT ? chassisRight : chassisLeft;
  const auto heldMode = held.get_brake_mode(0), freeMode = free.get_brake_mode(0);
  held.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  held.brake();

  maxSpeed = std::clamp(std::fabs(maxSpeed), 1.0f, 127.0f);
  minSpeed = std::clamp(std::fabs(minSpeed), 0.0f, maxSpeed);
  const bool chained = minSpeed > 0;
  const float maxRate = SWING_FULL_RATE * maxSpeed / 127, minRate = SWING_FULL_RATE * minSpeed / 127;
  const float kV = 127 / SWING_FULL_RATE;

  auto errorTo = [&](const lemlib::Pose &p, bool near) {
    float e = wrap180(target(p) - p.theta);
    if (!near && direction == lemlib::AngularDirection::CW_CLOCKWISE && e < 0) e += 360;
    if (!near && direction == lemlib::AngularDirection::CCW_COUNTERCLOCKWISE && e > 0) e -= 360;
    return e;
  };

  const uint32_t start = pros::millis();
  constexpr int HISTORY = 4; // heading samples, 10 ms apart: the rate is taken over ~30 ms
  float hist[HISTORY];
  uint32_t histAt[HISTORY];
  const float firstHeading = chassis.getPose().theta;
  for (int i = 0; i < HISTORY; i++) hist[i] = firstHeading, histAt[i] = start - (HISTORY - 1 - i) * 10;
  bool near = direction == lemlib::AngularDirection::AUTO;
  float startErr = 0, worstPast = 0, err = 0;
  uint32_t settledSince = 0;
  bool settled = false, ok = false;
  for (int loop = 0;; loop++) {
    const uint32_t now = pros::millis();
    const lemlib::Pose p = chassis.getPose();
    if (!near && std::fabs(wrap180(target(p) - p.theta)) < SWING_NEAR_DEG) near = true;
    err = errorTo(p, near);
    if (loop == 0) startErr = err;
    if (startErr != 0 && (err > 0) != (startErr > 0)) worstPast = std::max(worstPast, std::fabs(err));

    for (int i = 0; i + 1 < HISTORY; i++) hist[i] = hist[i + 1], histAt[i] = histAt[i + 1];
    hist[HISTORY - 1] = p.theta, histAt[HISTORY - 1] = now;
    const float span = std::max<uint32_t>(1, now - histAt[0]) / 1000.0f;
    const float rate = wrap180(hist[HISTORY - 1] - hist[0]) / span; // deg/s, clockwise +

    if (cancelled && cancelled()) break;
    if (int(now - start) >= timeoutMs) break;
    if (chained && (std::fabs(err) < earlyExit || (err > 0) != (startErr > 0))) { ok = true; break; }
    if (!chained) {
      if (std::fabs(err) < SWING_DONE_DEG && std::fabs(rate) < SWING_DONE_RATE) {
        if (!settled) settledSince = now;
        settled = true;
        if (now - settledSince >= SWING_DONE_MS) { ok = true; break; }
      } else {
        settled = false;
      }
    }

    // the planned rate: as fast as allowed, but never faster than it can still stop from
    const float coming = std::max(0.0f, std::copysign(1.0f, err) * rate * SWING_LOOKAHEAD); // deg still to come
    const float left = std::max(0.0f, std::fabs(err) - 0.25f - coming);
    float want = std::min(maxRate, std::sqrt(2 * SWING_DECEL * left));
    if (chained) want = std::max(want, minRate);
    want = std::copysign(want, err);
    float power = kV * want + SWING_K_RATE * (want - rate);
    if (std::fabs(err) > SWING_DONE_DEG * 0.5f) power += std::copysign(SWING_K_STATIC, err);
    power = std::clamp(power, -maxSpeed, maxSpeed);
    // turning clockwise (+) = left side forwards / right side backwards
    held.brake();
    free.move(int(lockedSide == lemlib::DriveSide::LEFT ? -power : power));
    pros::delay(10);
  }

  if (chained) {
    free.move(0); // like LemLib: the next motion takes over the speed
  } else {
    free.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    free.brake();
    pros::delay(60); // hold both sides still a moment so it does not drift off the heading
  }
  held.set_brake_mode_all(heldMode);
  free.set_brake_mode_all(freeMode);
  held.move(0);
  free.move(0);
  runlog::event("%s %s: %.1f deg off, went %.1f past, %d ms", what, ok ? "done" : "timed out", err, worstPast,
                int(pros::millis() - start));
  return ok;
}
} // namespace

bool swingToHeading(float theta, lemlib::DriveSide lockedSide, int timeoutMs, lemlib::SwingToHeadingParams params,
                    bool (*cancelled)()) {
  return swingCore([theta](const lemlib::Pose &) { return theta; }, lockedSide, timeoutMs, params.direction,
                   params.maxSpeed, params.minSpeed, params.earlyExitRange, cancelled, "swing");
}

bool swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeoutMs, lemlib::SwingToPointParams params,
                  bool (*cancelled)()) {
  const bool forwards = params.forwards;
  // the heading to the point is worked out again every loop: a swing moves the robot's centre
  return swingCore(
      [=](const lemlib::Pose &p) {
        if (std::hypot(x - p.x, y - p.y) < 0.5f) return p.theta; // on the point: nothing to face
        return std::atan2(x - p.x, y - p.y) * 57.2957795f + (forwards ? 0.0f : 180.0f);
      },
      lockedSide, timeoutMs, params.direction, params.maxSpeed, params.minSpeed, params.earlyExitRange, cancelled,
      "swing to point");
}

namespace {
constexpr float MOTOR_RPM = 200; // the drive motors are green

// LemLib's motion queue (requestMotionStart / endMotion / motionRunning are protected). Holding it makes
// a drive of our own a LemLib motion: chassis.isInMotion() is true while it runs, a moveToPoint started
// after it waits its turn, and chassis.cancelMotion() stops it.
struct MotionGate : lemlib::Chassis {
  static void start() { (chassis.*&MotionGate::requestMotionStart)(); }
  static void end() { (chassis.*&MotionGate::endMotion)(); }
  static bool running() { return chassis.*&MotionGate::motionRunning; }
  static void travelled(float in) { chassis.*&MotionGate::distTraveled = in; }
};
} // namespace

// ── turn and hold position ──
bool turnHold(float theta, int timeoutMs, float maxSpeed, bool hold, bool (*cancelled)()) {
  // turn: as lemlib's angular_controller in main.cpp, so it turns like the usual turnToHeading
  constexpr float TURN_KP = 9.5f;      // turn power per degree to go
  constexpr float TURN_KD = 90;        // ... per degree of change in 10 ms
  constexpr float TURN_MIN = 12;       // power that still turns it
  // hold: against the creep along the way the robot faces
  constexpr float HOLD_KP = 8;         // drive power per inch crept. Wobbles: lower it. Still creeps: raise it
  constexpr float HOLD_KD = 40;        // ... per inch of change in 10 ms
  constexpr float HOLD_MAX = 30;       // never more than this: the turn comes first
  constexpr float HOLD_DEADBAND = 0.2f; // in: closer than this is held
  constexpr float HOLD_GIVE_UP = 12;   // in: this far off is bad odometry, not creep: stop correcting
  constexpr float DONE_DEG = 1.0f, DONE_RATE_DEG = 0.2f; // settled: this close, changing less than this per 10 ms
  constexpr float DONE_IN = 0.5f;      // ... and back this close to the spot ...
  constexpr uint32_t DONE_MS = 100;    // ... for this long
  constexpr uint32_t CREEP_MS = 400;   // on the heading this long: done, wherever it is
  constexpr float degrees = 57.2957795f;

  MotionGate::start();
  if (!MotionGate::running()) return false; // every motion was cancelled
  const uint32_t began = pros::millis();
  const float top = std::clamp(std::fabs(maxSpeed), TURN_MIN, 127.0f);
  const lemlib::Pose start = chassis.getPose();
  float prevErr = 0, prevFwd = 0;
  uint32_t onHeadingAt = 0, settledAt = 0;
  bool onHeading = false, settled = false, ok = false;
  for (bool first = true;; first = false) {
    if (!first) pros::delay(10);
    const uint32_t now = pros::millis();
    if ((cancelled && cancelled()) || !MotionGate::running() || int(now - began) >= timeoutMs) break;
    const lemlib::Pose p = chassis.getPose();
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta)) break;
    const float err = wrap180(theta - p.theta);
    const float dErr = first ? 0.0f : err - prevErr;
    prevErr = err;
    // how far it has crept along the way it faces now (+: ahead of the spot)
    const float dx = p.x - start.x, dy = p.y - start.y;
    const float fwd = dx * std::sin(p.theta / degrees) + dy * std::cos(p.theta / degrees);
    const float dFwd = first ? 0.0f : fwd - prevFwd;
    prevFwd = fwd;

    float turn = TURN_KP * err + TURN_KD * dErr;
    if (std::fabs(err) <= DONE_DEG) turn = 0;
    else if (std::fabs(dErr) < DONE_RATE_DEG && std::fabs(turn) < TURN_MIN) turn = std::copysign(TURN_MIN, err);
    float drive = 0;
    if (hold && std::fabs(fwd) > HOLD_DEADBAND && std::hypot(dx, dy) < HOLD_GIVE_UP)
      drive = std::clamp(-HOLD_KP * fwd - HOLD_KD * dFwd, -std::min(HOLD_MAX, top / 2), std::min(HOLD_MAX, top / 2));
    turn = std::clamp(turn, -(top - std::fabs(drive)), top - std::fabs(drive));
    chassisLeft.move(int(std::lround(std::clamp(drive + turn, -127.0f, 127.0f))));
    chassisRight.move(int(std::lround(std::clamp(drive - turn, -127.0f, 127.0f))));

    const bool facing = std::fabs(err) <= DONE_DEG && std::fabs(dErr) < DONE_RATE_DEG;
    if (facing && !onHeading) onHeadingAt = now;
    onHeading = facing;
    const bool there = facing && (!hold || std::fabs(fwd) <= DONE_IN);
    if (there && !settled) settledAt = now;
    settled = there;
    if ((settled && now - settledAt >= DONE_MS) || (onHeading && now - onHeadingAt >= CREEP_MS)) {
      ok = true;
      break;
    }
  }
  const auto leftMode = chassisLeft.get_brake_mode(0), rightMode = chassisRight.get_brake_mode(0);
  chassisLeft.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  chassisRight.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  chassisLeft.brake();
  chassisRight.brake();
  pros::delay(80);
  chassisLeft.set_brake_mode_all(leftMode);
  chassisRight.set_brake_mode_all(rightMode);
  chassisLeft.move(0);
  chassisRight.move(0);
  const lemlib::Pose end = chassis.getPose();
  runlog::event("hold turn to %.1f (hold %s): %s, %.1f deg off, moved x %.2f y %.2f in, %d ms", theta,
                hold ? "on" : "off", ok ? "done" : "not finished", wrap180(theta - end.theta), end.x - start.x,
                end.y - start.y, int(pros::millis() - began));
  MotionGate::end();
  return ok;
}

// ── hold position ──
bool holdPosition(int timeoutMs, float maxSpeed, bool (*cancelled)()) {
  constexpr float BACK_IN = 1.5f;      // pushed further than this from the spot: drive back
  constexpr float THERE_IN = 0.5f;     // ... until it is this close again
  constexpr float DRIVE_KP = 12;       // drive power per inch off the spot. Overshoots: lower it. Too gentle: raise it
  constexpr float SLOW_IN = 3;         // closer than this, steer less (it would spin on the spot)
  constexpr float TURN_KP = 9.5f;      // as turnHold: turn power per degree to go ...
  constexpr float TURN_KD = 90;        // ... per degree of change in 10 ms
  constexpr float TURN_MIN = 12;       // power that still turns it
  constexpr float HEADING_DEG = 2.0f;  // turned further than this: turn back
  constexpr float FACING_DEG = 0.75f;  // ... until this close
  constexpr float GIVE_UP_IN = 36;     // further than this is bad odometry, not a push: stop
  constexpr float degrees = 57.2957795f;

  MotionGate::start();
  if (!MotionGate::running()) return false; // every motion was cancelled
  const uint32_t began = pros::millis();
  const float top = std::clamp(std::fabs(maxSpeed), TURN_MIN, 127.0f);
  const lemlib::Pose spot = chassis.getPose();
  const auto leftMode = chassisLeft.get_brake_mode(0), rightMode = chassisRight.get_brake_mode(0);
  chassisLeft.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD); // standing still it resists a push by itself
  chassisRight.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  bool returning = false, turning = false, braked = false, gaveUp = false;
  int pushes = 0;
  float prevErr = 0;
  for (bool first = true;; first = false) {
    if (!first) pros::delay(10);
    const uint32_t now = pros::millis();
    if ((cancelled && cancelled()) || !MotionGate::running()) break;
    if (timeoutMs > 0 && int(now - began) >= timeoutMs) break;
    if (pros::competition::is_connected() && pros::competition::is_disabled()) break; // the period is over
    const lemlib::Pose p = chassis.getPose();
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta)) break;
    const float dx = spot.x - p.x, dy = spot.y - p.y, dist = std::hypot(dx, dy);
    if (dist > GIVE_UP_IN) {
      gaveUp = true;
      break;
    }
    if (!returning && dist > BACK_IN) returning = true, pushes++;
    else if (returning && dist < THERE_IN) returning = false;

    float drive = 0, turn = 0;
    if (returning) {
      // straight at the spot, forwards or backwards: whichever way it faces it already
      float err = wrap180(std::atan2(dx, dy) * degrees - p.theta);
      const bool backwards = std::fabs(err) > 90;
      if (backwards) err = wrap180(err + 180);
      drive = std::min(DRIVE_KP * dist, top) * std::cos(err / degrees) * (backwards ? -1.0f : 1.0f);
      turn = std::clamp(TURN_KP * err, -top, top) * std::min(1.0f, dist / SLOW_IN);
      prevErr = 0;
      turning = false;
    } else {
      // on the spot: face the way it faced
      const float err = wrap180(spot.theta - p.theta);
      if (!turning && std::fabs(err) > HEADING_DEG) turning = true;
      else if (turning && std::fabs(err) < FACING_DEG) turning = false;
      if (turning) {
        turn = TURN_KP * err + TURN_KD * (first ? 0.0f : err - prevErr);
        if (std::fabs(turn) < TURN_MIN) turn = std::copysign(TURN_MIN, err);
        turn = std::clamp(turn, -top, top);
      }
      prevErr = err;
    }
    if (drive == 0 && turn == 0) {
      if (!braked) { // once: braking again every tick would let a slow push creep it away
        chassisLeft.brake();
        chassisRight.brake();
        braked = true;
      }
      continue;
    }
    braked = false;
    const float scale = std::max(1.0f, (std::fabs(drive) + std::fabs(turn)) / 127.0f);
    chassisLeft.move(int(std::lround((drive + turn) / scale)));
    chassisRight.move(int(std::lround((drive - turn) / scale)));
  }
  chassisLeft.brake();
  chassisRight.brake();
  pros::delay(50);
  chassisLeft.set_brake_mode_all(leftMode);
  chassisRight.set_brake_mode_all(rightMode);
  const lemlib::Pose end = chassis.getPose();
  runlog::event("hold position at (%.1f, %.1f, %.1f): pushed off %d time(s), ended %.2f in / %.1f deg away, %d ms%s",
                spot.x, spot.y, spot.theta, pushes, std::hypot(end.x - spot.x, end.y - spot.y),
                wrap180(spot.theta - end.theta), int(pros::millis() - began),
                gaveUp ? " (gave up: more than 36 in off, odometry?)" : "");
  MotionGate::end();
  return !gaveUp;
}

// ── drive straight ──
// Drives `inches` (negative = backwards) along the heading it starts with: the forward tracking wheel
// measures the distance, the IMU holds the heading. It never steers at a point, so it cannot arc.
// tools/planner_core.py (sim_drive_straight) stands in for it on the map.
extern lemlib::TrackingWheel verticalTracking;

bool driveStraight(float inches, int timeoutMs, float maxSpeed, bool (*cancelled)()) {
  constexpr float POWER_PER_IN = 9;    // drive power per inch still to go (lower: gentler stop)
  constexpr float MIN_POWER = 14;      // power that still moves it
  constexpr float SLEW = 8;            // power it may gain per 10 ms (no wheelie, no slip)
  constexpr float LAG_S = 0.08f;       // the drive lags: it plans the stop from where it will be by then
  constexpr float TURN_KP = 3;         // turn power per degree off the starting heading
  constexpr float TURN_KD = 14;        // ... per degree of change in 10 ms
  constexpr float TURN_MAX = 40;
  constexpr float DONE_IN = 0.3f;
  constexpr uint32_t STALL_MS = 500;   // under STALL_IN of travel in this long: held up, give up
  constexpr float STALL_IN = 0.3f;

  MotionGate::start();
  if (!MotionGate::running()) return false; // every motion was cancelled
  const uint32_t began = pros::millis();
  const float sgn = inches < 0 ? -1.0f : 1.0f;
  const float goal = std::fabs(inches);
  const float top = std::clamp(std::fabs(maxSpeed), MIN_POWER, 127.0f);
  const float heading = chassis.getPose().theta;
  const float zero = verticalTracking.getDistanceTraveled();
  float out = 0, done = 0, prevDone = 0, vel = 0, prevErr = 0, progress = 0;
  uint32_t progressAt = began, last = began;
  bool arrived = false;
  const char *why = "out of time";
  for (bool first = true;; first = false) {
    if (!first) pros::delay(10);
    const uint32_t now = pros::millis();
    if ((cancelled && cancelled()) || !MotionGate::running()) { why = "cancelled"; break; }
    if (int(now - began) >= timeoutMs) break;
    done = sgn * (verticalTracking.getDistanceTraveled() - zero); // inches covered the way it is going
    if (!std::isfinite(done)) { why = "no tracking wheel reading"; break; }
    const float dt = std::max<uint32_t>(1, now - last) / 1000.0f;
    last = now;
    if (!first) vel = 0.5f * vel + 0.5f * (done - prevDone) / dt;
    prevDone = done;
    MotionGate::travelled(std::fabs(done));
    const float left = goal - done - std::max(0.0f, vel) * LAG_S;
    if (left <= DONE_IN) { arrived = true; why = "done"; break; }
    if (std::fabs(done - progress) > STALL_IN) progress = done, progressAt = now;
    else if (now - progressAt >= STALL_MS) { why = "held up"; break; }
    out = std::min({top, POWER_PER_IN * left + MIN_POWER, out + SLEW});
    const float err = wrap180(heading - chassis.getPose().theta);
    const float turn = std::clamp(TURN_KP * err + (first ? 0.0f : TURN_KD * (err - prevErr)), -TURN_MAX, TURN_MAX);
    prevErr = err;
    const float drive = sgn * std::min(out, 127 - std::fabs(turn)); // the steering comes first
    chassisLeft.move(int(std::lround(drive + turn)));
    chassisRight.move(int(std::lround(drive - turn)));
  }
  const auto leftMode = chassisLeft.get_brake_mode(0), rightMode = chassisRight.get_brake_mode(0);
  chassisLeft.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  chassisRight.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  chassisLeft.brake();
  chassisRight.brake();
  pros::delay(80);
  chassisLeft.set_brake_mode_all(leftMode);
  chassisRight.set_brake_mode_all(rightMode);
  chassisLeft.move(0);
  chassisRight.move(0);
  runlog::event("straight %.1f in: %s, went %.1f, heading %.1f off, %d ms", inches, why,
                sgn * (verticalTracking.getDistanceTraveled() - zero),
                wrap180(heading - chassis.getPose().theta), int(pros::millis() - began));
  MotionGate::travelled(-1);
  MotionGate::end();
  return arrived;
}

// ── drive until stall, then reset the odometry ──
// It drives to the reset point (x, y) on odometry -- steering at it, so it still goes there when it starts off
// line or a little off course -- at maxSpeed, slowing to minSpeed over the last WALL_SLOW_IN. Within WALL_AIM_IN
// of the point it stops steering at the point (the way to a point you are on is undefined) and holds the reset
// heading `theta` instead, square to the wall. It keeps pushing at minSpeed, past the point if need be, until
// it stalls; odometry was off by however far that is, and setPose(x, y, theta) puts that right.
// STALL RESET TUNING. After WALL_STALL_GRACE_MS of getting going, EITHER of these counts as stalled:
//   1. the drive motors: turning slower than `stallRpm` (the average of both sides, rpm) for `stallMs` in a row
//      (the wheels are stopped by the wall);
//   2. the odometry: the tracked pose moving less than WALL_ODOM_STILL_IN (and turning less than
//      WALL_ODOM_STILL_DEG) in `stallMs` (the robot is not going anywhere -- also when the drive wheels slip
//      and keep spinning against the wall).
// stallMs and stallRpm are parameters (the planner's "stalled for (ms)" and "stall below (rpm)"). For scale: the
// drive turns power / 127 * 200 rpm (green motors) -- min speed 30 -> 47 rpm on the carpet, near 0 on the wall.
// Stalls too early (on the carpet, before the wall): lower stallRpm / WALL_ODOM_STILL_IN, or raise stallMs.
// Pushes on the wall too long before it calls it: raise stallRpm / lower stallMs.
// A stall further than WALL_MAX_MISS_IN from (x, y) is not the wall it was sent to (a robot, a goal in the way):
// the odometry is left alone then. Once stalled it pushes on at WALL_SETTLE_POWER for WALL_SETTLE_MS so it sits
// square on the wall before the pose is set.
// tools/planner_core.py (the stallReset block, sim_stall_reset) writes and simulates calls to this: keep the
// two in step.
constexpr uint32_t WALL_STALL_GRACE_MS = 300;       // ignore the start: the drive is still spinning up
constexpr float WALL_ODOM_STILL_IN = 0.25f;         // 2. odometry moving less than this (in) ...
constexpr float WALL_ODOM_STILL_DEG = 2.0f;         //    ... and turning less than this (deg), for stallMs
constexpr float WALL_SLOW_IN = 12;                  // slows from maxSpeed to minSpeed over this many in before (x, y)
constexpr float WALL_AIM_IN = 6;                    // closer than this: holds the reset heading, not the point
constexpr float WALL_TURN_KP = 2.5f;                // turn power per degree off where it is heading for
constexpr float WALL_TURN_MAX = 60;
constexpr float WALL_TURN_FIRST_DEG = 45;           // further off than this: turns on the spot before driving on
constexpr float WALL_SLEW = 15;                     // drive power it may gain per 10 ms (no wheelie)
constexpr float WALL_MAX_MISS_IN = 12;              // a stall further than this from (x, y) is not that wall
constexpr float WALL_SETTLE_POWER = 25;             // pushed on this hard once stalled ...
constexpr uint32_t WALL_SETTLE_MS = 150;            // ... for this long, to square up on the wall

bool driveUntilStall(float x, float y, float theta, bool forwards, float maxSpeed, int timeoutMs, float minSpeed,
                     int stallMs, float stallRpm, bool (*cancelled)()) {
  constexpr float deg = 57.2957795f;
  const uint32_t stallFor = uint32_t(std::clamp(stallMs, 20, 5000));  // stalled this long = stalled
  const float stallBelow = std::max(0.0f, stallRpm);                   // the motors slower than this = stalled
  MotionGate::start();
  if (!MotionGate::running()) return false; // every motion was cancelled
  const uint32_t began = pros::millis();
  const uint32_t endBy = began + uint32_t(std::max(0, timeoutMs));
  const float sgn = forwards ? 1.0f : -1.0f;
  const float maxP = std::clamp(std::fabs(maxSpeed), 10.0f, 127.0f);
  const float minP = std::clamp(std::fabs(minSpeed), 10.0f, maxP);
  const auto leftMode = chassisLeft.get_brake_mode(0), rightMode = chassisRight.get_brake_mode(0);
  chassisLeft.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
  chassisRight.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

  const lemlib::Pose start = chassis.getPose();
  runlog::event("stall reset: to (%.1f, %.1f) %s at %.0f..%.0f, stall = under %.0f rpm for %d ms, from "
                "(%.1f, %.1f, %.1f)", x, y, forwards ? "forwards" : "backwards", maxP, minP, stallBelow,
                int(stallFor), start.x, start.y, start.theta);
  lemlib::Pose still = start; // where the odometry last moved (or turned) from ...
  uint32_t stillAt = began;   // ... and when
  uint32_t slowMs = 0;        // how long the motors have been under the stall velocity
  float out = 0;              // drive power, slewed
  bool stalled = false;
  for (bool first = true;; first = false) {
    if (!first) pros::delay(10);
    const uint32_t now = pros::millis();
    if ((cancelled && cancelled()) || !MotionGate::running() || int32_t(endBy - now) <= 0) break;
    const lemlib::Pose p = chassis.getPose();
    const float dx = x - p.x, dy = y - p.y, dist = std::hypot(dx, dy);
    // where it heads: at the point while it is further than WALL_AIM_IN, then the reset heading
    const bool aiming = dist > WALL_AIM_IN;
    const float aim = aiming ? std::atan2(dx, dy) * deg + (forwards ? 0.0f : 180.0f) : theta;
    const float err = wrap180(aim - p.theta);
    // how far it still has to go to the point along the way it is going (< 0: past it, the wall is further on)
    const float th = p.theta / deg;
    const float ahead = aiming ? dist : sgn * (dx * std::sin(th) + dy * std::cos(th));
    const float power = minP + (maxP - minP) * std::clamp(ahead / WALL_SLOW_IN, 0.0f, 1.0f);
    out = std::min(power, out + WALL_SLEW);
    const float drive = std::fabs(err) < WALL_TURN_FIRST_DEG ? out * std::cos(err / deg) : 0.0f;
    const float turn = std::clamp(WALL_TURN_KP * err, -WALL_TURN_MAX, WALL_TURN_MAX);
    const float left = sgn * drive + turn, right = sgn * drive - turn;
    chassisLeft.move(int(std::lround(std::clamp(left, -127.0f, 127.0f))));
    chassisRight.move(int(std::lround(std::clamp(right, -127.0f, 127.0f))));
    // 2. the odometry: has it moved (or turned) since `still`? (counted through the grace too, so a robot that
    //    never gets going is caught as soon as the grace ends)
    if (std::hypot(p.x - still.x, p.y - still.y) >= WALL_ODOM_STILL_IN ||
        std::fabs(wrap180(p.theta - still.theta)) >= WALL_ODOM_STILL_DEG)
      still = p, stillAt = now;
    if (now - began < WALL_STALL_GRACE_MS) continue;
    // 1. the drive motors, against what they are driven at
    const float rpm = float(std::fabs(chassisLeft.get_actual_velocity()) + std::fabs(chassisRight.get_actual_velocity())) / 2;
    const float wantRpm = (std::fabs(left) + std::fabs(right)) / 2 / 127.0f * MOTOR_RPM;
    slowMs = (std::isfinite(rpm) && wantRpm > 0 && rpm < stallBelow) ? slowMs + 10 : 0;
    const bool odomStill = now - stillAt >= stallFor;
    if (slowMs >= stallFor || odomStill) {
      const char *why = slowMs >= stallFor && odomStill ? "motors and odometry stopped"
                        : odomStill                          ? "odometry stopped"
                                                             : "motors stopped";
      runlog::event("stall reset: %s %.1f in from (%.1f, %.1f) (motors %.0f of %.0f rpm)", why, dist, x, y, rpm,
                    wantRpm);
      if (dist > WALL_MAX_MISS_IN) {
        runlog::event("stall reset: stalled %.1f in from the reset point -- not that wall, odometry left alone",
                      dist);
        break;
      }
      stalled = true;
      break;
    }
  }

  if (stalled) { // push on gently so it squares up on the wall, then call this spot (x, y, theta)
    for (uint32_t t = 0; t < WALL_SETTLE_MS && !(cancelled && cancelled()); t += 10) {
      chassisLeft.move(int(sgn * WALL_SETTLE_POWER));
      chassisRight.move(int(sgn * WALL_SETTLE_POWER));
      pros::delay(10);
    }
  }
  chassisLeft.brake();
  chassisRight.brake();
  pros::delay(20);
  chassisLeft.set_brake_mode_all(leftMode);
  chassisRight.set_brake_mode_all(rightMode);
  chassisLeft.move(0);
  chassisRight.move(0);

  const lemlib::Pose was = chassis.getPose();
  const int took = int(pros::millis() - began);
  if (stalled) {
    chassis.setPose(x, y, theta);
    runlog::event("stall reset after %d ms: (%.1f, %.1f, %.1f) -> (%.1f, %.1f, %.1f)", took, was.x, was.y,
                  was.theta, x, y, theta);
  } else {
    runlog::event("stall reset: no reset after %d ms, odometry left alone at (%.1f, %.1f, %.1f)", took, was.x,
                  was.y, was.theta);
  }
  MotionGate::travelled(-1);
  MotionGate::end();
  return stalled;
}

// ─── Odometry reset from the wall sensors ─────────────────────────────────────
// The field walls are at x, y = +-72 in. A sensor's reading (offset applied, DISTANCE_DEFAULT_OFFSETS_MM) is
// taken as the distance from the tracking center to the wall along the beam: the offsets carry the geometry.
constexpr float ODOM_RESET_WALL_IN = 72.0f;
constexpr float ODOM_RESET_MAX_SKEW_DEG = 10.0f; // beam further off square to the wall than this: skipped

// One sensor's fix. beamDeg: the beam's heading on the field (0 = +y, clockwise, like LemLib's theta).
// Sets pose.x or pose.y (whichever wall the beam faces) and returns true, or leaves the pose alone.
static bool odomResetFromSensor(int sensor, float beamDeg, float maxCorrection, lemlib::Pose &pose) {
  const char *name = DISTANCE_SENSOR_NAMES[sensor];
  const float snapped = std::round(beamDeg / 90.0f) * 90.0f;
  const float skew = beamDeg - snapped;
  if (std::fabs(skew) > ODOM_RESET_MAX_SKEW_DEG) {
    runlog::event("odomReset: %s skipped, beam %.1f deg off square to the wall", name, skew);
    return false;
  }
  const float mm = distanceAverageMm(sensor);
  if (mm < 0) {
    runlog::event("odomReset: %s skipped, no steady reading", name);
    return false;
  }
  const float rad = beamDeg * float(M_PI) / 180.0f;
  const float dx = std::sin(rad), dy = std::cos(rad);
  const float reach = mm / 25.4f; // tracking center to the wall, along the beam
  const bool onX = std::fabs(dx) > std::fabs(dy);
  const float wall = (onX ? dx : dy) > 0 ? ODOM_RESET_WALL_IN : -ODOM_RESET_WALL_IN;
  const float fixed = wall - reach * (onX ? dx : dy);
  float &axis = onX ? pose.x : pose.y;
  if (std::fabs(fixed - axis) > maxCorrection) {
    runlog::event("odomReset: %s skipped, %c would move %.1f in (max %.1f): not the wall? (%.0f mm)", name,
                  onX ? 'x' : 'y', fixed - axis, maxCorrection, mm);
    return false;
  }
  runlog::event("odomReset: %s %.0f mm -> %c %.1f -> %.1f", name, mm, onX ? 'x' : 'y', axis, fixed);
  axis = fixed;
  return true;
}

bool odomReset(bool useBack, bool useLeft, float maxCorrection) {
  chassis.waitUntilDone();
  lemlib::Pose pose = chassis.getPose();
  const lemlib::Pose was = pose;
  bool any = false;
  if (useBack) any |= odomResetFromSensor(DISTANCE_BACK, pose.theta + 180.0f, maxCorrection, pose);
  if (useLeft) any |= odomResetFromSensor(DISTANCE_LEFT, pose.theta - 90.0f, maxCorrection, pose);
  if (any) chassis.setPose(pose.x, pose.y, was.theta);
  runlog::event("odomReset: (%.1f, %.1f) -> (%.1f, %.1f)%s", was.x, was.y, pose.x, pose.y, any ? "" : ", left alone");
  return any;
}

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
  constexpr int LOCK_MM = 120;                 // lock on from this close (calibrated mm, ~4.7 in)
  constexpr int SLOW_MM = 120;                 // anything this close (and past the grab zone) slows the drive down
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
  // The pin in front of the claw (the sensor's grab zone): it does not stop there. It drives on slowly at
  // GRAB_CREEP_POWER for GRAB_CREEP_MS, so the pin goes deeper into the claw, then closes the claw while still
  // creeping (GRAB_CLOSE_MS, the claw's closing time), and only then stops. GRAB_CREEP_MS 0 = close at once.
  constexpr int GRAB_CREEP_POWER = 25;         // drive power (of 127) while creeping onto the pin
  constexpr uint32_t GRAB_CREEP_MS = 120;      // creeping before the claw starts to close
  constexpr uint32_t GRAB_CLOSE_MS = 80;       // creeping on while it closes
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
  // A forward drive that stops `reach` short of the pin steers at the pin itself all the way (approach below).
  // With no reach the pin is the stop point, and the way to a point you are on is undefined: LemLib then.
  const bool steered = forwards && !usePose && !wallPin && offset >= 2.0f;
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
  enum class Stop { Done, Grabbed, Lock, Stall, Slow, Out };
  bool detected = false;
  bool slowed = false; // already slowed down for something close ahead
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
        const int mm = distanceReadRawMm(DISTANCE_CLAW);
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
          } else if (!slowed && mm > ClawAutoGrab::MAX_MM && mm <= SLOW_MM) {
            // Something within SLOW_MM, past the grab zone, that odometry does not place at the pin (so no
            // lock-on): still slow down for it. One reading is enough -- slowing for noise costs nothing.
            why = Stop::Slow;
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
    slowed = true;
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

  // ── The approach: its own steering, aimed at the pin itself, all the way in ──
  // LemLib's moveToPoint stops steering in its last 7.5 in (and lifts its speed limit to at least 60 there), and
  // the lock-on drove "straight ahead" on whatever heading it had (up to 20 deg off the pin): the robot drifted off
  // the line in the last inches, the claw closed there, and only the next move steered back. This steers at the
  // pin every 10 ms until it stops. The pin is `offset` (reach) past the stop point, so the way to it never
  // becomes undefined. Speed falls with the distance left (planning the stop from where the drive's lag will carry
  // it), and drops to lockSpeed once the sensor sees something within SLOW_MM. When the sensor sees the pin ahead
  // and odometry stops short of it, it keeps creeping on (up to EXTEND_IN) until the pin is in the claw.
  // Tuned on the planner's robot model (tools/planner_core.py Robot), with one drive side up to 12% weaker.
  constexpr float AP_TURN_KP = 4.0f;    // turn power per degree off the pin
  constexpr float AP_TURN_KD = 16.0f;   // ... per degree the error changed in a loop (damping)
  constexpr float AP_TURN_MAX = 80.0f;
  constexpr float AP_LAT_K = 9.0f;      // drive power per inch left
  constexpr float AP_MIN = 14.0f;       // drive power that still moves it
  constexpr float AP_SLEW = 12.0f;      // power it may gain per loop (no wheelie, no slip)
  constexpr float AP_LOOKAHEAD_S = 0.08f; // the drive's lag: it plans the stop from where it will be by then
  constexpr float AP_DONE_IN = 0.3f;
  constexpr float AP_TURN_FIRST_DEG = 35.0f; // further off than this: turn on the spot before driving on
  constexpr float EXTEND_IN = 3.0f;
  constexpr uint32_t AP_STALL_MS = 400;
  constexpr float AP_STALL_IN = 0.3f;
  auto brakeHere = [] {
    const auto lm = chassisLeft.get_brake_mode(0), rm = chassisRight.get_brake_mode(0);
    chassisLeft.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassisRight.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    chassisLeft.brake();
    chassisRight.brake();
    pros::delay(80);
    chassisLeft.set_brake_mode_all(lm);
    chassisRight.set_brake_mode_all(rm);
    chassisLeft.move(0);
    chassisRight.move(0);
  };
  bool apLogged = false;
  auto approach = [&](int cap) -> Stop {
    if (detected) return Stop::Grabbed;
    chassis.waitUntilDone();
    bool zone = false;
    uint32_t zoneSince = 0;
    float out = 0, prevErr = 0, prevGo = -1, vel = 0;
    bool first = true;
    auto progress = chassis.getPose();
    uint32_t progressAt = pros::millis(), last = pros::millis();
    Stop why = Stop::Done;
    while (true) {
      const uint32_t now = pros::millis();
      if (stopped() || remaining() == 0) { why = Stop::Out; break; }
      const auto p = chassis.getPose();
      const float dPin = std::hypot(x - p.x, y - p.y);
      float go = dPin - offset;
      const float err = wrap180(std::atan2(x - p.x, y - p.y) * degrees - p.theta);
      // (not while turning on the spot: the beam sweeps across other pins then)
      if (sensing && now - began >= CLAW_OPEN_SETTLE_MS && std::fabs(err) < AP_TURN_FIRST_DEG) {
        const int mm = distanceReadRawMm(DISTANCE_CLAW);
        const bool inClaw = mm >= 0 && mm <= ClawAutoGrab::MAX_MM;
        if (inClaw && !zone) zoneSince = now;
        zone = inClaw;
        if (zone && now - zoneSince >= PIN_CONFIRM_MS) { detected = true; why = Stop::Grabbed; break; }
        if (mm > ClawAutoGrab::MAX_MM && mm <= SLOW_MM) {
          if (!slowed) runlog::event("pin slowing down: sensor reads %d mm", mm);
          slowed = true;
          // the pin is ahead (odometry agrees it is the pin) but odometry would stop short: creep on to it
          if (std::fabs(err) <= LOCK_BEARING_DEG && std::fabs(mm / 25.4f - go) <= LOCK_MATCH_IN)
            go = std::max(go, std::min(go + EXTEND_IN, (mm - ClawAutoGrab::MAX_MM / 2.0f) / 25.4f));
        }
      }
      // speed toward the pin (in/s), smoothed, for the look-ahead
      const float dt = std::max<uint32_t>(1, now - last) / 1000.0f;
      if (prevGo >= 0) vel = 0.5f * vel + 0.5f * (prevGo - go) / dt;
      prevGo = go;
      last = now;
      const float goAhead = go - std::max(0.0f, vel) * AP_LOOKAHEAD_S;
      if (goAhead <= AP_DONE_IN) break;
      // no progress for AP_STALL_MS while pushing: blocked (or pushing the pin away)
      if (std::hypot(p.x - progress.x, p.y - progress.y) > AP_STALL_IN || std::fabs(err) > 10) {
        progress = p;
        progressAt = now;
      } else if (now - progressAt >= AP_STALL_MS) {
        why = Stop::Stall;
        break;
      }
      const float top = float(slowed ? std::min(cap, lockSpeed) : cap);
      float want = std::min(top, AP_LAT_K * goAhead + AP_MIN);
      want = std::min(want, out + AP_SLEW);
      out = want;
      const float throttle = std::fabs(err) < AP_TURN_FIRST_DEG ? want * std::cos(err / degrees) : 0.0f;
      const float turn = std::clamp(AP_TURN_KP * err + (first ? 0.0f : AP_TURN_KD * (err - prevErr)), -AP_TURN_MAX,
                                    AP_TURN_MAX);
      prevErr = err;
      first = false;
      if (!apLogged && std::fabs(err) > 3.0f && go < 6.0f) {
        apLogged = true;
        runlog::event("pin steering %.1f deg back onto the pin, %.1f in out", err, go);
      }
      chassis.arcade(int(std::lround(throttle)), int(std::lround(turn)), true);
      pros::delay(10);
    }
    if (why != Stop::Grabbed) brakeHere(); // the pin in front of the claw: it creeps on onto it (below)
    return why;
  };

  Stop r = Stop::Done;
  if (distance > offset) {
    if (forwards && !usePose && offset > 0 && !wallPin) {
      // The turn settles (LemLib ends it once within 1 deg for 100 ms) so the drive starts pointing at the pin
      // and standing still: handing over early, a few degrees off and still turning, made the drive start in an
      // arc and then swing back across the line. Capped so a turn that will not settle (against a pin or the
      // wall) cannot use up the whole timeout and leave nothing for the drive.
      const int turnMs = std::min(remaining(), std::max(700, remaining() * 35 / 100));
      chassis.turnToHeading(heading, turnMs, {}, true);
      r = waitMotion(Watch::None);
      const float off = wrap180(heading - chassis.getPose().theta);
      if (std::fabs(off) > 1.5f) runlog::event("pin turn ended %.1f deg off the pin", off);
    }
    // One forward motion to the pin, steering at it all the way (the approach above). A moveToPose (usePose,
    // wallPin) or a backward drive still goes through LemLib.
    if (r == Stop::Done) r = steered ? approach(speed) : drive(endX, endY, speed);
  }
  if (steered) {
    // Stalled (blocked, or pushing the pin away): back off, face the pin, go again (slowly).
    while (r == Stop::Stall && reaim()) r = approach(slow);
  }
  while (!steered && (r == Stop::Lock || r == Stop::Stall || r == Stop::Slow)) {
    if (r == Stop::Slow) {
      slowed = true;
      runlog::event("pin slowing down: sensor reads %d mm or less", SLOW_MM);
      r = drive(endX, endY, lockSpeed); // same target, slower; it can still lock on or grab from here
      continue;
    }
    if (r == Stop::Lock) r = straight();
    if (r == Stop::Stall) {
      if (!reaim()) break;
      r = drive(endX, endY, slow); // at it again: it can lock on again from here
    }
  }

  // Get the claw onto the pin BEFORE closing it. The drive ends as soon as LemLib counts it as settled (within
  // 3 in), and the timeout can end it sooner, so the robot often arrives a little off the line or short; the
  // claw closed there and the correction only happened afterwards, in the next move. So: still not at the end
  // point and no pin seen? Close the last gap (a short, slow drive), then square up to the pin, and only then
  // close. It has its own small time budget, apart from the timeout. A gap over FINISH_MAX_IN is not a small
  // error (blocked, wrong place): that is left to the checks below.
  if (!detected && !stopped() && forwards && distance > offset) {
    constexpr float FINISH_OK_IN = 0.75f, FINISH_MAX_IN = 6.0f, FINISH_AIM_DEG = 2.5f;
    constexpr int FINISH_MS = 700;
    auto settle = [&](int ms) { // waits for the motion started, up to ms, then stops it
      const uint32_t until = pros::millis() + ms;
      while (chassis.isInMotion() && !stopped() && pros::millis() < until) pros::delay(10);
      if (chassis.isInMotion()) chassis.cancelMotion();
    };
    // (how far from where it should stop: `offset` short of the pin, on whatever line it came in on)
    auto gapLeft = [&] { // > 0: short of the stop (it only drives forward onto the pin, never back)
      const auto p = chassis.getPose();
      return std::hypot(x - p.x, y - p.y) - offset;
    };
    if (offset >= 2.0f) {
      // The approach steers at the pin; LemLib's moveToPoint would not, this close (it stops steering
      // within 7.5 in), so a correction with it only drove along the error.
      for (int pass = 0; pass < 2 && !stopped() && !detected; pass++) {
        const float gap = gapLeft();
        if (gap <= FINISH_OK_IN || gap > FINISH_MAX_IN) break;
        runlog::event("pin correcting %.1f in before closing", gap);
        approach(lockSpeed);
      }
    }
    // Facing the pin itself (not the heading it set off on, which is off the pin once it is off that line).
    const auto q = chassis.getPose();
    const float aim = wrap180(std::atan2(x - q.x, y - q.y) * degrees - q.theta);
    if (!stopped() && !detected && std::fabs(aim) > FINISH_AIM_DEG && std::fabs(aim) < 25.0f) {
      runlog::event("pin correcting %.1f deg before closing", aim);
      chassis.turnToPoint(x, y, FINISH_MS, {}, true);
      settle(FINISH_MS);
    }
  }

  const auto end = chassis.getPose();
  if (detected)
    runlog::event("pin seen in the claw at (%.1f %.1f) %.1f in short of the end point", end.x, end.y,
                  std::hypot(endX - end.x, endY - end.y));
  // how far from the stop: `offset` short of the pin (the approach may come in on a slightly different line
  // than the one planned from the start, and that is fine for the claw)
  const float off = offset >= 2.0f ? std::fabs(std::hypot(x - end.x, y - end.y) - offset)
                                   : std::hypot(endX - end.x, endY - end.y);
  const float aimEnd = wrap180(std::atan2(x - end.x, y - end.y) * degrees - end.theta);
  runlog::event("pin drive ended seen=%d %.1f in from the stop, %.1f deg off the pin", detected ? 1 : 0, off, aimEnd);
  if (stopped()) return false;
  // With the sensor watching and no pin seen, only grab after arriving within the chassis settling band.
  // Without the sensor (useIR false, or a backward approach) there is nothing to tell whether the pin is
  // there: always close and lift. (This used to need the 3 in too, so a robot that stopped a little short --
  // pushing the pin, out of time -- left the claw open and the lift down, and the routine carried on.)
  // A sensor that is not answering (ESP32 link down or restarting, sensor fault) reads "no target" all the
  // time: that is no proof the pin is missing. Then it closes and lifts as it does without the sensor.
  char health[4];
  distanceSensorHealth(health);
  const bool sensorLive = health[DISTANCE_CLAW] == 'G' || health[DISTANCE_CLAW] == 'O';
  if (sensing && !sensorLive) runlog::event("pin sensor not answering (%c): closing without it", health[DISTANCE_CLAW]);
  if (sensing && sensorLive && !detected && distance > offset && off > 3.0f) {
    runlog::event("pin missed: %.1f in from the end point", off);
    return false;
  }
  // The pin is in front of the claw: creep on onto it, close while still creeping, then stop.
  const bool creep = detected && sensing && !stopped();
  auto creepFor = [&](uint32_t ms) {
    for (const uint32_t until = pros::millis() + ms; !stopped() && int32_t(until - pros::millis()) > 0;) {
      chassis.arcade(GRAB_CREEP_POWER, 0, true);
      pros::delay(10);
    }
  };
  if (creep) {
    chassis.waitUntilDone(); // a LemLib drive the sensor stopped has let go of the motors
    runlog::event("pin in front of the claw: creeping on at %d for %d ms, then closing", GRAB_CREEP_POWER,
                  int(GRAB_CREEP_MS));
    creepFor(GRAB_CREEP_MS);
  }
  setClawPiston(false); // OFF = close on the pin
  runlog::event("pin claws closed");
  if (creep) {
    creepFor(GRAB_CLOSE_MS);
    brakeHere();
  } else {
    pros::delay(GRAB_CLOSE_MS);
  }
  if (stopped()) return false;
  // The lift goes to its level on its own task, so the routine moves straight on to its next position.
  liftGoToLevel(level, true);
  return true;
}

bool moveToPointStrict(float x, float y, int timeoutMs, lemlib::MoveToPointParams params, float contactIn,
                       bool (*cancelled)()) {
  // ── tuning ──
  constexpr float ARRIVE_IN = 1.5f;      // this close counts as there
  constexpr uint32_t STALL_MS = 400;     // no progress for this long = stalled ...
  constexpr float STALL_MOVE_IN = 0.5f;  // ... progress = moved this far
  constexpr float STALL_TURN_DEG = 3.0f; //     or turned this much (a turn moves nothing)
  constexpr int MAX_TRIES = 4;           // stalls / short finishes before it gives up
  constexpr float BACKOFF_IN = 4.0f;     // after a stall, back away this far before going again
  constexpr float DETOUR_IN = 8.0f;      // from the second stall: go round, this far to the side
  constexpr float AIM_DEG = 25.0f;       // turn in place first when pointing further off than this
  constexpr float CONTACT_AIM_DEG = 8.0f; // ... on the drive into the matchload / goal: it must arrive straight on
  constexpr float FIELD_IN = 68.0f;      // detour points stay inside the walls
  constexpr float degrees = 57.2957795f;

  chassis.waitUntilDone();
  const uint32_t began = pros::millis();
  const int budget = std::max(timeoutMs * 3, timeoutMs + 3000); // generous: it is meant to get there
  auto remaining = [&] { return std::max(0, budget - int(pros::millis() - began)); };
  auto stopped = [&] { return cancelled && cancelled(); };
  const bool chained = params.minSpeed > 0 && params.earlyExitRange > 0;
  const float tol = std::max(ARRIVE_IN, chained ? params.earlyExitRange : 0.0f);
  auto distLeft = [&] {
    const auto p = chassis.getPose();
    return std::hypot(x - p.x, y - p.y);
  };

  enum { FINISHED, STALLED, OUT };
  // Waits out the motion just started. Stops it when it makes no progress for STALL_MS.
  auto watch = [&]() -> int {
    auto ref = chassis.getPose();
    uint32_t refAt = pros::millis();
    pros::delay(10);
    while (chassis.isInMotion()) {
      if (stopped() || remaining() == 0) {
        chassis.cancelMotion();
        return OUT;
      }
      const auto p = chassis.getPose();
      const uint32_t now = pros::millis();
      if (std::hypot(p.x - ref.x, p.y - ref.y) > STALL_MOVE_IN || std::fabs(wrap180(p.theta - ref.theta)) > STALL_TURN_DEG) {
        ref = p;
        refAt = now;
      } else if (now - refAt >= STALL_MS) {
        chassis.cancelMotion();
        return STALLED;
      }
      pros::delay(10);
    }
    return FINISHED;
  };
  // One straight leg: face (tx, ty) if far off, then drive there.
  auto leg = [&](float tx, float ty, bool last) -> int {
    const auto p = chassis.getPose();
    float want = std::atan2(tx - p.x, ty - p.y) * degrees + (params.forwards ? 0.0f : 180.0f);
    const float aim = (last && contactIn > 0) ? CONTACT_AIM_DEG : AIM_DEG;
    if (std::fabs(wrap180(want - p.theta)) > aim) {
      chassis.turnToPoint(tx, ty, std::min(remaining(), 1200), {.forwards = params.forwards}, true);
      if (watch() == OUT) return OUT;
    }
    lemlib::MoveToPointParams mp = params;
    if (!last) mp.minSpeed = 0, mp.earlyExitRange = 0; // a detour point is reached, not rolled through
    chassis.moveToPoint(tx, ty, remaining(), mp, true);
    return watch();
  };

  int tries = 0;
  bool detour = false;
  while (true) {
    const float d = distLeft();
    if (d <= tol) return true;
    if (stopped() || remaining() == 0 || tries > MAX_TRIES) {
      if (!stopped()) runlog::event("strict drive gave up %.1f in from (%.1f, %.1f) after %d tries", d, x, y, tries);
      return false;
    }
    if (detour) { // round whatever is in the way: a point half way there, to one side (alternating)
      const auto p = chassis.getPose();
      const float ux = (x - p.x) / d, uy = (y - p.y) / d, side = (tries % 2) ? 1.0f : -1.0f;
      const float mx = std::clamp(p.x + (x - p.x) * 0.5f + uy * DETOUR_IN * side, -FIELD_IN, FIELD_IN);
      const float my = std::clamp(p.y + (y - p.y) * 0.5f - ux * DETOUR_IN * side, -FIELD_IN, FIELD_IN);
      runlog::event("strict drive: detour via (%.1f, %.1f)", mx, my);
      if (leg(mx, my, false) == OUT) return false;
    }
    const int r = leg(x, y, true);
    if (r == OUT) return false;
    if (distLeft() <= tol) return true;
    if (r == STALLED) {
      // a leg that is meant to press on something (the matchload, into a goal) ends where it stops
      if (contactIn > 0 && distLeft() <= contactIn) return true;
      tries++;
      runlog::event("strict drive stalled %.1f in from (%.1f, %.1f): try %d", distLeft(), x, y, tries);
      const auto p = chassis.getPose();
      const float dir = (p.theta + (params.forwards ? 0.0f : 180.0f)) / degrees; // the way it was going
      chassis.moveToPoint(p.x - std::sin(dir) * BACKOFF_IN, p.y - std::cos(dir) * BACKOFF_IN,
                          std::min(remaining(), 800), {.forwards = !params.forwards, .maxSpeed = 70}, true);
      if (watch() == OUT) return false;
      detour = tries >= 2;
    } else {
      tries++; // LemLib settled short (its 3 in exit): just go again from here
    }
  }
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
      const int mm = distanceReadRawMm(DISTANCE_CLAW);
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

static std::atomic<bool> liftSwitchIgnored{false};
// Set when the switch is turned back on. While it was ignored, a press and release went unseen, so a lift
// resting on the switch now still counted as "already zeroed on this press" and kept a drifted zero.
static std::atomic<bool> liftSwitchRezero{false};

void liftLimitSwitchIgnore(bool ignore) {
  if (liftSwitchIgnored.exchange(ignore) && !ignore) liftSwitchRezero = true;
}

bool updateLiftLimitSwitch(bool evenIfIgnored) {
  if (liftSwitchIgnored && !evenIfIgnored) return false;
  static pros::Mutex switchMtx; // the watcher task and the drive loops both get here
  static bool zeroedOnPress = false;
  if (liftSwitchRezero.exchange(false)) zeroedOnPress = false; // the next reading of a press zeroes again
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

// Set by homeLift() / homeLiftArm(): the last try was cut off (cancelled, or the task paused by a
// lost signal) rather than failing on its own.
static bool homingInterrupted = false;

bool homeLift(bool force, bool (*cancelled)()) {
  homingInterrupted = true;
  if (cancelled && cancelled()) return false;
  homingInterrupted = false;
  bool atHome = updateLiftLimitSwitch(true); // homing always uses the switch
  if (atHome) {
    lift.move_velocity(0);
    return liftHomed;
  }
  if (liftHomed && !force) return true;
  const int HOME_RPM = 100;
  const uint32_t TIMEOUT_MS = 4000;
  const uint32_t PAUSED_MS = 250; // a gap this long between checks = the task was paused (signal lost)
  controller.print(1, 0, "Homing lift...  ");
  lift.move_velocity(-HOME_RPM);
  const uint32_t start = pros::millis();
  uint32_t last = start;
  bool interrupted = false;
  while (pros::millis() - start < TIMEOUT_MS) {
    if ((cancelled && cancelled()) || pros::millis() - last > PAUSED_MS) {
      interrupted = true; // the motors were stopped meanwhile: this try doesn't count
      break;
    }
    last = pros::millis();
    atHome = updateLiftLimitSwitch(true);
    if (atHome) break;
    pros::delay(10);
  }
  lift.move_velocity(0);
  // The switch set 0 while the lift was still moving down: bring back whatever it travelled past that.
  homingInterrupted = interrupted;
  const bool homed = atHome && liftHomed && !interrupted;
  if (homed) lift.move_absolute(LIFT_FLOOR_DEG, 60);
  if (!interrupted) controller.rumble(homed ? "." : "--");
  return homed;
}

// True once homeLiftArm() has zeroed the claw arm on its end stop, so its angles mean something.
static std::atomic<bool> clawArmHomed{false};

bool homeLiftArm(bool (*cancelled)(), bool allowAutonomous) {
  constexpr int HOME_MV = 3000;
  constexpr double STALL_RPM = 2.0;
  constexpr uint32_t STARTUP_MS = 200, STALL_MS = 150, TIMEOUT_MS = 2500, SAMPLE_MS = 10;
  auto canHome = [cancelled, allowAutonomous] {
    const bool driver = !pros::competition::is_autonomous() && fieldctl::driverAllowed();
    const bool autonomous = allowAutonomous &&
        (fieldctl::engaged() ? fieldctl::autonomousAllowed() : pros::competition::is_autonomous());
    return !pros::competition::is_disabled() && (driver || autonomous) && !(cancelled && cancelled());
  };
  homingInterrupted = true;
  if (!canHome()) return false;
  homingInterrupted = false;
  if (!std::isfinite(claw_arm.get_actual_velocity())) return false;

  controller.print(1, 0, "Homing lift arm");
  if (claw_arm.move_voltage(HOME_MV) != 1) return false;
  const uint32_t start = pros::millis();
  uint32_t stillSince = start, last = start;
  bool stalled = false;
  while (pros::millis() - start < TIMEOUT_MS) {
    const uint32_t now = pros::millis();
    if (!canHome() || now - last > 250) { // not allowed, or the task was paused (signal lost): try again later
      homingInterrupted = true;
      break;
    }
    last = now;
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
  if (homed) clawArmHomed = true;
  if (!homingInterrupted) controller.rumble(homed ? "." : "--");
  return homed;
}

// ─── Driver-control start ────────────────────────────────────────────────────
static bool driverMayMove() {
  return !pros::competition::is_disabled() && !pros::competition::is_autonomous() && fieldctl::driverAllowed();
}

// Runs `home` once the robot may move, and again if the signal drops part way (up to `tries` times).
static bool homeWhenAllowed(bool (*home)(), const char *what, int tries = 5) {
  for (int i = 0; i < tries; i++) {
    bool told = false;
    while (!driverMayMove()) { // no signal / disabled: wait instead of skipping the homing
      if (!told) controller.print(1, 0, "Wait signal...  ");
      told = true;
      pros::delay(20);
    }
    if (home()) return true;
    if (!homingInterrupted) break; // it ran with the signal up and still failed (blocked): don't keep pushing
  }
  runlog::event("%s did not home at driver start", what);
  return false;
}

bool driverStartHomeLiftArm() {
  return homeWhenAllowed([] { return homeLiftArm([] { return !driverMayMove(); }); }, "lift arm");
}

bool driverStartHomeLift() {
  return homeWhenAllowed([] { return homeLift(true, [] { return !driverMayMove(); }); }, "lift");
}

bool clawArmRunAngle(double degrees, bool async, int timeoutMs, bool (*cancelled)()) {
  constexpr int RPM = 100;               // the same speed as the driver's buttons
  constexpr double ARRIVED_DEG = 4.0;
  auto stopped = [cancelled] { return pros::competition::is_disabled() || (cancelled && cancelled()); };
  if (stopped()) return false;
  if (!clawArmHomed) homeLiftArm(cancelled, true);
  if (!clawArmHomed) {
    runlog::event("claw arm not homed: it was not moved");
    return false;
  }
  const uint32_t limit = static_cast<uint32_t>(std::max(0, timeoutMs));
  uint32_t start = pros::millis();
  while (liftTuningDeviceBusy(LIFT_DEV_CLAW_ARM) && !stopped() && pros::millis() - start < limit) pros::delay(10);
  if (liftTuningDeviceBusy(LIFT_DEV_CLAW_ARM) || stopped()) return false;
  const double target = -std::max(0.0, degrees); // homing goes positive, so away from the stop is negative
  if (claw_arm.move_absolute(target, RPM) != 1) return false;
  if (async) return true;
  start = pros::millis();
  while (!stopped() && pros::millis() - start < limit) {
    if (std::fabs(claw_arm.get_position() - target) <= ARRIVED_DEG) return true;
    pros::delay(10);
  }
  claw_arm.brake(); // held up or cancelled: don't keep pushing
  runlog::event("claw arm stopped at %.0f of %.0f deg", -claw_arm.get_position(), -target);
  return false;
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
  bool wasClawPistonBtn = false, wasOrientBtn = false, wasArmBtn = false;
  uint32_t lastClawPistonMs = 0, lastOrientMs = 0, lastArmMs = 0;
  // DOWN toggles an inverted drivetrain: what was forward becomes backward. Starts normal every time.
  bool driveInverted = false, wasInvertBtn = false;
  uint32_t lastInvertMs = 0;
  // Tapping R1 (the claw) also raises the lift, so it clears whatever the claw just took.
  bool nudgeActive = false;
  double nudgeTarget = 0.0;
  // Auto-grab closes the claw and raises the lift when the sensor detects an object in pickup range.
  // The claw rests closed: piston ON opens it, OFF closes it on the object.
  const bool CLAW_AUTO_GRAB = true;
  ClawAutoGrab autoGrab;
  int autoGrabMm = -1; // the last calibrated sensor reading, shown on the controller
  // Raises the lift by ClawAutoGrab::RAISE_DEG from its current position.
  auto raiseLift = [&](uint32_t) {
    nudgeTarget = std::max(0.0, liftPositionDeg()) + ClawAutoGrab::RAISE_DEG; // from a negative reading it is counted from 0
    nudgeActive = true;
    liftTuningCancelTarget();
    lift.move_absolute(nudgeTarget, 200);
  };

  // Applies the lift tuner's START POSITION (if enabled) before the driver takes over.
  liftTuningBeginDriver();
  distanceStartReader(); // the claw auto-grab reads the distance sensor
  // The bottom switch is used only for this homing; after it the lift stops at 0 by its encoder alone.
  liftLimitSwitchIgnore(false);
  // Always drives down to the switch here (a lift homed once before still comes home), waits for the
  // signal first and tries again if the signal drops part way.
  driverStartHomeLift();
  liftLimitSwitchIgnore(true);

  while (true) {
    if (takeDriverMenuRequest()) {
      liftTuningResetDriverActions();
      driveByHand(0, 0);
      lift.brake();
      intake2.brake();
      claw_arm.brake();
      nudgeActive = false;
      headingLocked = false;
      liftLimitSwitchIgnore(false); // the menu's tools (planner, lift tuner) still use the switch
      driverMenuControl();
      liftLimitSwitchIgnore(true);
      wasClawPistonBtn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
      wasArmBtn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
      wasOrientBtn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
      wasInvertBtn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
    }

    bool intakeIn = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);   // L1 = intake
    bool intakeOut = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);  // L2 = outtake
    uint32_t nowMs = pros::millis();

    bool liftForward = controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y);   // Y = lift up
    bool liftBackward = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);  // B = lift down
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

    // R1 toggles the claw piston, R2 toggles the arm (stall up / stall down), RIGHT toggles the
    // lift-arm orientation (edge-detected + debounced).
    bool clawPistonHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
    if (clawPistonHeld && !wasClawPistonBtn && nowMs - lastClawPistonMs >= BUTTON_DEBOUNCE_MS) {
      lastClawPistonMs = nowMs;
      toggleClawPiston();
      if (liftPositionDeg() <= CLAW_PICKUP_MAX_DEG) raiseLift(nowMs);
    }
    wasClawPistonBtn = clawPistonHeld;
    bool armHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
    if (armHeld && !wasArmBtn && nowMs - lastArmMs >= BUTTON_DEBOUNCE_MS) {
      lastArmMs = nowMs;
      liftArmToggle(); // first tap: arm_stall_up; next: arm_stall_down; and so on
    }
    wasArmBtn = armHeld;
    if (CLAW_AUTO_GRAB) {
      bool busy = nudgeActive || liftTuningManualLiftBlocked();
      autoGrabMm = distanceReadRawMm(DISTANCE_CLAW); // raw: the filtered value lags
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

    // Y raises the lift, B lowers it: full speed while held, no floor, slow-down or timeout in driver
    // control (they stopped the lift partway). Let go and it holds where it is (brake HOLD).
    // Taking over by hand cancels a drive-to-level; with neither held, a level target keeps holding.
    // While an angle combo that moves the lift is running (or Y/B are still held after it), the
    // buttons are ignored; liftTuningStep() below drives the lift for the combo.
    if (liftTuningManualLiftBlocked()) {
      nudgeActive = false;
      // Hands off while the combo is driving the lift: an angle step commands the motor only once,
      // so stopping it here every tick kept the lift from ever reaching its angle.
      if (!liftTuningDeviceBusy(LIFT_DEV_LIFT)) lift.move_velocity(0);
    } else if (liftForward) {
      nudgeActive = false; // taking over by hand cancels the claw-tap lift
      liftTuningCancelTarget();
      lift.move_velocity(200);
    } else if (liftBackward) {
      nudgeActive = false;
      liftTuningCancelTarget();
      lift.move_velocity(-200);
    } else if (nudgeActive) {
      // move_absolute() is already running and holds the lift there once it arrives; no timeout,
      // so a slow (loaded) lift still gets all the way. Y or B takes over at any time.
      if (std::fabs(liftPositionDeg() - nudgeTarget) < 3.0) nudgeActive = false;
    } else if (!liftTuningTargetActive()) {
      lift.move_velocity(0);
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
