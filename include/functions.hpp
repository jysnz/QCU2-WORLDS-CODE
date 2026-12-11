#pragma once

// ─── Catapult
// ─────────────────────────────────────────────────────────────────
#include <sys/_intsup.h>
#include "lemlib/api.hpp"

// moveToPoint that slows down near the end (the planner exports these for a moveToPoint with a
// "decel range"). Full speed until `decelRange` inches from (x, y), then the rest at `decelSpeed`.
// Same async / waitUntilDone behaviour as chassis.moveToPoint. decelRange <= 0, a decelSpeed not
// below maxSpeed, or a move shorter than 1.25 * decelRange makes it a plain moveToPoint.
void moveToPointDecel(float x, float y, int timeoutMs, lemlib::MoveToPointParams params,
                      float decelRange, float decelSpeed, bool async = true);
// Like moveToPointDecel, but the speed falls in `steps` stages (2-8) over the last decelRange inches.
void moveToPointSmooth(float x, float y, int timeoutMs, lemlib::MoveToPointParams params,
                       float decelRange, float decelSpeed, bool async = true, int steps = 4);

// Swing turns (one side held, the other drives) that stop ON the heading. The planner exports these
// in place of chassis.swingToHeading / swingToPoint: LemLib's swing reuses the in-place turn PID, and
// with only one side driving that PID is underdamped (it overshoots) and its small corrections back are
// too weak to move one side (it can sit a few degrees off). These plan the speed so the robot can
// always stop by the target, and push through the last degree. Same parameters as LemLib's; minSpeed
// > 0 chains into the next motion exactly like LemLib (exits at earlyExitRange or on passing the
// target). Blocking. Returns false on a timeout or when `cancelled` says so.
bool swingToHeading(float theta, lemlib::DriveSide lockedSide, int timeoutMs,
                    lemlib::SwingToHeadingParams params = {}, bool (*cancelled)() = nullptr);
bool swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeoutMs,
                  lemlib::SwingToPointParams params = {}, bool (*cancelled)() = nullptr);

// Drives `inches` (negative = backwards) straight along the heading it starts with: distance from the forward
// tracking wheel, heading held on the IMU. Unlike moveToPoint it never arcs. Blocking. False when it did
// not get the distance (out of time, held up, cancelled).
bool driveStraight(float inches, int timeoutMs, float maxSpeed = 80, bool (*cancelled)() = nullptr);

// Turns in place to heading `theta` (the angular controller's gains from main.cpp) and, with `hold`, drives
// both sides a little against any creep forwards / backwards from the spot it started on, so odometry has to
// be right. It cannot stop a sideways slide. The run log records how far it ended from that spot, with or
// without hold, so the two can be compared. Blocking. False on a timeout or when cancelled.
bool turnHold(float theta, int timeoutMs, float maxSpeed = 127, bool hold = true, bool (*cancelled)() = nullptr);

// Holds the pose the robot has when it is called, for the end of an autonomous: standing still it brakes
// (HOLD), and when another robot pushes it more than 1.5 in off the spot it drives straight back (forwards or
// backwards, whichever way it faces it) and then turns to face the way it did. It keeps doing that for
// timeoutMs (0 = until the autonomous period ends, or it is cancelled). maxSpeed caps the drive back. It stops
// (false) if the odometry says it is more than 36 in off, which would be bad odometry, not a push.
bool holdPosition(int timeoutMs = 0, float maxSpeed = 127, bool (*cancelled)() = nullptr);

// A moveToPoint that does not stop until it is at (x, y) (within 1.5 in, or the earlyExitRange of a chained
// one). Go to matchload and Shoot at goal drive with it. Each leg is a chassis.moveToPoint. When it makes no
// progress for 0.4 s it has stalled: it backs off 4 in, faces the point and goes again; from the second stall it goes round, via a
// point 8 in to one side (then the other). It gives up after 4 stalls or 3x timeoutMs (at least
// timeoutMs + 3 s), or when `cancelled` says so, and returns false.
// contactIn > 0: a leg meant to press against something (into the matchload, into a goal) -- stalling
// within that many inches of the point counts as arrived. Blocking.
bool moveToPointStrict(float x, float y, int timeoutMs, lemlib::MoveToPointParams params = {},
                       float contactIn = 0, bool (*cancelled)() = nullptr);

// Drives to (x, y) on odometry (forwards or backwards), steering at it, at maxSpeed, slowing to minSpeed over
// the last stretch, and keeps pushing at minSpeed -- past (x, y) if need be -- until it stalls against
// something: a wall, a field element (the drive motors slow to a stall OR the odometry stops moving). Near
// (x, y) it holds the reset heading theta, square to the wall. Then it pushes on briefly so it squares up, and
// calls that spot (x, y, theta): chassis.setPose(x, y, theta). No stall within timeoutMs, a stall too far from
// (x, y) to be that wall, or cancelled: the odometry is left alone and it returns false. Blocking; a LemLib
// motion while it runs (it waits for one already running, and chassis.cancelMotion() stops it). The run log
// records why it stopped and the pose before and after. Stalled = the drive motors slower than stallRpm, or the
// odometry not moving, for stallMs in a row. More tuning: the WALL_* constants above driveUntilStall in
// functions.cpp.
bool driveUntilStall(float x, float y, float theta, bool forwards = true, float maxSpeed = 60, int timeoutMs = 2000,
                     float minSpeed = 30, int stallMs = 150, float stallRpm = 10, bool (*cancelled)() = nullptr);

// Corrects x / y from the wall sensors (the planner's Odom reset block): the BACK and / or LEFT VL53L0X
// (distance_diag.hpp) each measure the field wall they face, and that axis of the pose is set from it. The
// heading stays the IMU's. Waits for the motion that is running, then reads each sensor while standing still.
// A sensor is skipped when it does not face a wall square (more than ODOM_RESET_MAX_SKEW_DEG off), gets no
// steady reading, or would move the pose more than maxCorrection inches (it is seeing something besides the
// wall). Returns true when at least one axis was corrected. The run log says what each sensor did.
// Each reading (with its offset) is taken as the tracking center's distance to the wall.
bool odomReset(bool useBack, bool useLeft, float maxCorrection = 4.0f);

void drivetrainReset();
bool goToPin(float x, float y, int level, int timeoutMs, int maxSpeed = 127,
             bool forwards = true, float reach = 0, float decelRange = 0, float decelSpeed = 40,
             bool wallPin = false, bool useVision = false, bool useIR = true, bool usePose = false,
             float earlyExitRange = 2, bool (*cancelled)() = nullptr);

// Takes the pin at the matchload, then raises the lift by ClawAutoGrab::RAISE_DEG. The claw opens
// when its piston is ON and grabs when it is OFF. Blocks until done.
//   fromIntake true:   no sensor; the intake runs inward for waitMs.
//   useSensor true:    waits up to waitMs for the claw sensor to see the pin (0..ClawAutoGrab::MAX_MM)
//                      and closes as soon as it does. If it never does: with stopIfNoPin the
//                      pickup fails, otherwise the claw closes anyway and the run carries on.
//   useSensor false:   the robot has no sensor: the claw closes straight away.
// waitRaise false returns as soon as the lift has been told to go up, so the robot can drive off
// while it is still rising.
// Returns false -- with the claw closed -- when stopIfNoPin applies, the lift is not down in the
// pickup range, or the run was cancelled. A routine must not go on after that.
bool pinPickup(bool fromIntake, int waitMs, bool useSensor = true, bool stopIfNoPin = false,
               bool waitRaise = true, bool (*cancelled)() = nullptr);

// Manual driving (-127..127 per side). A side given 0 freewheels: no braking, no holding voltage.
void driveByHand(int left, int right);
// A stick reading this close to centre counts as released (a resting stick often reads 1 to 3).
constexpr int DRIVE_STICK_DEADBAND = 5;

// Lowers the lift to the limit switch. Force repeats homing for a planner reset. True once homed.
bool homeLift(bool force = false, bool (*cancelled)() = nullptr);
// Moves the arm motor in its positive direction and zeroes it at the end stop. True once homed.
bool homeLiftArm(bool (*cancelled)() = nullptr, bool allowAutonomous = false);
// Driver-control start: home the lift arm / the lift. Each waits until the robot may move (signal
// up, enabled) and tries again if the signal drops part way, instead of skipping the homing.
bool driverStartHomeLiftArm();
bool driverStartHomeLift();
bool liftIsHomed();
// Turns the claw arm to `degrees` of motor rotation away from its home end stop (0 = on the stop; below 0
// counts as 0). It homes the arm first if that has not happened since the program started, and waits out a
// combo that is using the arm. async true returns as soon as the motor has been told where to go. False
// when it could not home, did not arrive within timeoutMs (the arm then stops where it is) or was cancelled.
bool clawArmRunAngle(double degrees, bool async, int timeoutMs, bool (*cancelled)() = nullptr);
// Calls the lift's present angle 0 without moving it (the laptop tool's "Set lift to 0").
bool liftZeroHere();
// Polls the bottom switch and returns whether it is held. Sets the encoder zero on each press, and again
// where the lift comes to rest: on the switch, or just above it after bouncing off.
// While the switch is ignored (liftLimitSwitchIgnore) it does nothing and returns false, unless evenIfIgnored:
// homeLift() always uses the switch.
bool updateLiftLimitSwitch(bool evenIfIgnored = false);
// Driver control ignores the bottom switch once its start-of-driver homing is done: the lift then stops at
// 0 by its encoder only. Turned back off for the driver menu, autonomous and disabled.
void liftLimitSwitchIgnore(bool ignore);
// Starts a task (once) that checks the switch every 5 ms, so a tap zeroes the lift in every mode: driver
// control, autonomous, the menu and the tools. Call it from initialize().
void startLiftLimitSwitchWatcher();

void jawheadControl(bool (*takeDriverMenuRequest)());

void testAllMotorDirections();

// Pistons. RIGHT toggles the lift-arm orientation and B toggles the claw piston in
// driver control; the lift tuner's motor functions use the same helpers so the
// toggles always know the true state.
// The lift's angle in degrees (average of its motors). 0 is the bottom and the ONLY limit: nothing may drive
// the lift below LIFT_FLOOR_DEG.
constexpr double LIFT_FLOOR_DEG = 0.0;
double liftPositionDeg();
// The lift is told to stop this many degrees above 0, so that what it travels while stopping does not take
// it below 0.
constexpr double LIFT_STOP_MARGIN_DEG = 3.0;
// True when the lift must not be driven further down: it is within the stop margin of 0 (or below), or the
// bottom switch is pressed.
bool liftAtFloor();
// The way to stop the lift: it stays where it is, unless it is below 0, in which case it goes back up to 0.
// Call it instead of move_velocity(0), never as well as it: two commands each tick cancel each other.
void stopLift();
// The speed to use when driving the lift down: `requested` rpm far from the bottom, slowing as it gets
// close, and 0 at the floor. Everything that drives the lift down by speed must go through this.
int liftDownRpm(int requested);
bool liftInClawPickupRange();
void setClawPiston(bool extended);
void toggleClawPiston();
bool clawPistonExtended();
void setLiftArmOrientation(bool extended);
void toggleLiftArmOrientation();
bool liftArmOrientationExtended();
