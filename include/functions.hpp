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

// A moveToPoint that holds the straight line from where it starts to (x, y), and fights to stay on it.
// LemLib's moveToPoint chases the point (knocked aside, it heads for the point from wherever it is, and in
// its last 7.5 in it stops steering); this keeps steering back onto the line all the way in. When something
// hits it -- holds it up, pushes it off the line, jolts it -- it fights: stiffer steering, an integral that
// pushes back against a steady shove, and power that climbs to full while it is held up (for up to 1.5 s
// without progress). If it reaches the point more than 1 in off the line it backs up along it and drives in
// again. The motors HOLD while it drives, so a stopped robot resists being pushed.
// Same parameters and async / chassis.isInMotion() / chassis.cancelMotion() behaviour as chassis.moveToPoint
// (minSpeed + earlyExitRange chain into the next motion). decelRange > 0: no faster than decelSpeed for the
// last decelRange inches. The run log says when it was hit and how far off the line it ended.
void moveToPointHard(float x, float y, int timeoutMs, lemlib::MoveToPointParams params = {}, bool async = true,
                     float decelRange = 0, float decelSpeed = 127);

// A moveToPoint that does not stop until it is at (x, y) (within 1.5 in, or the earlyExitRange of a chained
// one). Go to matchload and Shoot at goal drive with it. Each leg is a moveToPointHard (holds the line, fights
// what hits it). When it is held up for good (1.5 s without progress) it has
// stalled: it backs off 4 in, faces the point and goes again; from the second stall it goes round, via a
// point 8 in to one side (then the other). It gives up after 4 stalls or 3x timeoutMs (at least
// timeoutMs + 3 s), or when `cancelled` says so, and returns false.
// contactIn > 0: a leg meant to press against something (into the matchload, into a goal) -- stalling
// within that many inches of the point counts as arrived. Blocking.
bool moveToPointStrict(float x, float y, int timeoutMs, lemlib::MoveToPointParams params = {},
                       float contactIn = 0, bool (*cancelled)() = nullptr);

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

// Lowers the lift to the limit switch. Force repeats homing for a planner reset.
void homeLift(bool force = false, bool (*cancelled)() = nullptr);
// Moves the arm motor in its positive direction and zeroes it at the end stop.
void homeLiftArm(bool (*cancelled)() = nullptr, bool allowAutonomous = false);
bool liftIsHomed();
// Calls the lift's present angle 0 without moving it (the laptop tool's "Set lift to 0").
bool liftZeroHere();
// Polls the bottom switch and returns whether it is held. Sets the encoder zero on each press, and again
// where the lift comes to rest: on the switch, or just above it after bouncing off.
bool updateLiftLimitSwitch();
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
