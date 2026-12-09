#pragma once
#include <vector>

// Runs a list of planner steps on the robot, on its own task, and can be stopped. Both planners use it:
// the laptop's map planner (laptop_plan.hpp) and the brain's CODE PLANNER (code_planner.hpp). Only one
// of those screens is ever open, so they share the one runner. It is implemented in src/laptop_plan.cpp.
namespace planRunner {

// The order of the first ones is the laptop's: tools/planner_core.py KINDS sends the index.
enum Kind {
    TURN_HDG = 0, TURN_PT, SWING_HDG, SWING_PT, MOVE_PT, MOVE_POSE, WAIT, SET_POSE, WAIT_DONE,
    LIFT_LEVEL, CLAW, HOME_LIFT, GO_PIN, SHOOT, AUTO_GRAB, SHOOT_AT, ODOM_RESET, LIFT_COMBO, HOME_CLAW_ARM,
    PIN_PICKUP, LIFT_WAIT, STALL_RESET, DRIVE_STRAIGHT,
    GO_MATCHLOAD, // never sent: the planner expands it (its number keeps the ones after it in step)
    LIFT_ANGLE, HOLD_TURN, CLAW_ARM_ANGLE, HOLD_POSITION,
    WAIT_UNTIL, // the brain only: chassis.waitUntil(theta) on the motion that is running
    KIND_COUNT
};

// One step. What each field means for each kind is in runStep() (src/laptop_plan.cpp).
struct Step {
    int kind = 0;
    float x = 0, y = 0, theta = 0;
    int timeoutMs = 0;
    bool forwards = true;
    int dirIdx = 0, sideIdx = 0;
    float maxSpeed = 127, minSpeed = 0, earlyExit = 0, lead = 0.6f, drift = 0;
    // TURN_HDG, TURN_PT, MOVE_PT and MOVE_POSE only: go on to the next step while the motion still runs.
    bool async = false;
};

enum Status { IDLE = 0, RUNNING = 1, DONE = 2, CANCELLED = 3 };

// Call open() when a screen starts using the runner and close() when it leaves; close() stops any run.
// main.cpp also calls close() when the robot is disabled or autonomous starts, which cuts a screen off.
void open();
void close();
// Starts running `plan`: all of it, or just step `only` when that is 0 or more. Ignored while running.
void run(const std::vector<Step> &plan, int only = -1);
// Cancels the run and the chassis motion. status() stays RUNNING until the step being run has returned,
// so call it again each tick until then.
void stop();
Status status();
int currentStep(); // index of the step being run (or run last), -1 before any

} // namespace planRunner
