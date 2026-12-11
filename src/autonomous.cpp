#include "lift_tuning.hpp"
#include "autonomous.hpp"
#include "auton_select.hpp"
#include "functions.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "motors.hpp"
#include "run_log.hpp"

// Names the step in the run report (Path Planner > Robot > Last run report). The numbers are the
// "// N:" comments below. Saving this plan from the planner removes these calls.
static void autoStep(int step) {
    runlog::setStep(step);
    runlog::event("step %d begin lift %.1f claw %d", step, liftPositionDeg(), (int)clawPistonExtended());
}

// BEGIN planner: auto_30sec_auto  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void auto_30sec_auto() {
    chassis.setPose(-58.40, -34.60, 48.80);  // start pose
    liftRunAngle(180, false, 2000);  // 1: liftToAngle 80 deg (async)
    chassis.moveToPoint(-53.40, -29.90, 2850, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 2: moveToPoint (-53.4, -29.9) 2850ms
    pros::delay(500);
    liftHomeAsync();  // 18: homeLift (async)
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    setClawPiston(true);  // 4: claw ON
    odomReset(true, true, 4.0);  // 5: odomReset BL (max 4 in)
    chassis.moveToPoint(-58.70, -34.60, 1400, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 6: moveToPoint (-58.7, -34.6) BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    chassis.turnToHeading(143.20, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 8: turnToHeading hdg 143.2 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 9: waitUntilDone
    goToPin(-48.00, -48.00, 1, 2050, 127, true, 9.50, 10.00, 40);  // 10: goToPin (-48.0, -48.0) lift Level2 2050ms
    odomReset(true, true, 4.0);  // 11: odomReset BL (max 4 in)
    chassis.turnToPoint(-47.20, -27.30, 1400, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 12: turnToPoint (-47.2, -27.3) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    chassis.moveToPoint(-49.90, -30.50, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 14: moveToPoint (-49.9, -30.5) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 15: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 16: liftToLevel Level2 DROP
    odomReset(true, true, 4.0);  // 17: odomReset BL (max 4 in)
    liftHomeAsync();  // 18: homeLift (async)
    chassis.moveToPoint(-49.30, -54.00, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 19: moveToPoint (-49.3, -54.0) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 21: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    odomReset(false, true, 4.0);  // 23: odomReset L (max 4 in)
    chassis.moveToPoint(-59.00, -59.90, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 24: moveToPoint (-59.0, -59.9) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 25: waitUntilDone
    setClawPiston(false);  // 26: claw OFF
    liftRunLevel(2, false, true, 2000);  // 27: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 28: moveToPoint (-48.1, -40.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 29: waitUntilDone
    odomReset(true, true, 4.0);  // 30: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 31: turnToHeading hdg 0.1 2200ms
    while (chassis.isInMotion()) pros::delay(10);  // 32: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1350, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 33: moveToPoint (-47.9, -32.0) 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 34: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 35: liftToLevel Level3 DROP
    odomReset(true, true, 4.0);  // 36: odomReset BL (max 4 in)
    liftHomeAsync();  // 37: homeLift (async)
    chassis.moveToPoint(-48.40, -54.60, 1900, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 38: moveToPoint (-48.4, -54.6) BWD 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 39: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 40: swingToHeading hdg 270.0 RIGHT BWD 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 41: waitUntilDone
    chassis.moveToPoint(-59.00, -60.50, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 42: moveToPoint (-59.0, -60.5) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    setClawPiston(false);  // 44: claw OFF
    liftRunLevel(3, false, true, 10000);  // 45: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2850, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 46: moveToPoint (-48.1, -40.5) BWD 2850ms
    while (chassis.isInMotion()) pros::delay(10);  // 47: waitUntilDone
    odomReset(true, true, 4.0);  // 48: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 49: turnToHeading hdg 0.1 2200ms
    while (chassis.isInMotion()) pros::delay(10);  // 50: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1350, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 51: moveToPoint (-47.9, -32.0) 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 52: waitUntilDone
    odomReset(true, true, 4.0);  // 53: odomReset BL (max 4 in)
    liftRunLevel(3, true, false, 2000);  // 54: liftToLevel Level4 DROP
    liftHomeAsync();  // 55: homeLift (async)
    swingToHeading(233.60, lemlib::DriveSide::RIGHT, 1850, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 56: swingToHeading hdg 233.6 RIGHT BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 57: waitUntilDone
    chassis.moveToPoint(-5.70, -7.50, 2650, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 58: moveToPoint (-5.7, -7.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 59: waitUntilDone
}
// END planner: auto_30sec_auto







// BEGIN planner: skills_working  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void skills_working() {
    chassis.setPose(-58.40, -34.60, 47.30);  // start pose
    chassis.moveToPoint(-53.20, -29.30, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 1: moveToPoint (-53.2, -29.3) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    odomReset(true, true, 4.0);  // 4: odomReset BL (max 4 in)
    chassis.moveToPoint(-58.70, -34.60, 1400, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 5: moveToPoint (-58.7, -34.6) BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    chassis.turnToHeading(141.30, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 7: turnToHeading hdg 141.3 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    goToPin(-48.00, -48.00, 1, 2050, 127, true, 9.50, 10.00, 40);  // 9: goToPin (-48.0, -48.0) lift Level2 2050ms
    chassis.turnToPoint(-47.60, -33.10, 2800, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 10: turnToPoint (-47.6, -33.1) 2800ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    chassis.moveToPoint(-49.30, -30.50, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 12: moveToPoint (-49.3, -30.5) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 14: liftToLevel Level2 DROP
    odomReset(true, true, 4.0);  // 15: odomReset BL (max 4 in)
    liftHomeAsync();  // 16: homeLift (async)
    chassis.moveToPoint(-39.90, -39.00, 1800, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 17: moveToPoint (-39.9, -39.0) BWD 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 18: waitUntilDone
    chassis.turnToHeading(55.90, 2450, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 19: turnToHeading hdg 55.9 2450ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    goToPin(-24.00, -24.00, 2, 2600, 127, true, 10.50, 10.00, 40);  // 21: goToPin (-24.0, -24.0) lift Level3 2600ms
    pros::delay(500);  // 22: wait 500 ms
    chassis.turnToPoint(-40.20, -25.50, 2450, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 23: turnToPoint (-40.2, -25.5) 2450ms
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    chassis.moveToPoint(-40.50, -26.70, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 25: moveToPoint (-40.5, -26.7) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 27: liftToLevel Level3 DROP
    odomReset(true, true, 4.0);  // 28: odomReset BL (max 4 in)
    liftHomeAsync();  // 29: homeLift (async)
    chassis.moveToPoint(-54.90, -60.20, 2700, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 30: moveToPoint (-54.9, -60.2) BWD 2700ms
    while (chassis.isInMotion()) pros::delay(10);  // 31: waitUntilDone
    chassis.turnToHeading(269.90, 2400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 32: turnToHeading hdg 269.9 2400ms
    while (chassis.isInMotion()) pros::delay(10);  // 33: waitUntilDone
    chassis.moveToPoint(-60.10, -61.00, 1250, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 34: moveToPoint (-60.1, -61.0) 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    setClawPiston(false);  // 36: claw OFF
    liftRunLevel(3, false, true, 10000);  // 37: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-47.90, -40.50, 2150, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 38: moveToPoint (-47.9, -40.5) BWD 2150ms
    while (chassis.isInMotion()) pros::delay(10);  // 39: waitUntilDone
    odomReset(true, true, 4.0);  // 40: odomReset BL (max 4 in)
    chassis.turnToHeading(0.00, 2450, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 41: turnToHeading hdg 0.0 2450ms
    while (chassis.isInMotion()) pros::delay(10);  // 42: waitUntilDone
    chassis.moveToPoint(-48.10, -32.20, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 43: moveToPoint (-48.1, -32.2) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 44: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 45: liftToLevel Level4 DROP
    liftHomeAsync();  // 46: homeLift (async)
    odomReset(true, true, 4.0);  // 47: odomReset BL (max 4 in)
    chassis.moveToPoint(-48.40, -53.70, 1950, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 48: moveToPoint (-48.4, -53.7) BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 49: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1550, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 50: swingToHeading hdg 270.0 RIGHT BWD 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    chassis.moveToPoint(-58.80, -60.10, 1700, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 52: moveToPoint (-58.8, -60.1) 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 53: waitUntilDone
    setClawPiston(false);  // 54: claw OFF
    liftRunLevel(4, false, true, 2000);  // 55: liftToLevel Level5 LIFT (async)
    chassis.moveToPoint(-49.60, -41.70, 2100, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 56: moveToPoint (-49.6, -41.7) BWD 2100ms
    while (chassis.isInMotion()) pros::delay(10);  // 57: waitUntilDone
    odomReset(true, true, 4.0);  // 58: odomReset BL (max 4 in)
    chassis.turnToHeading(360.00, 2400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 59: turnToHeading hdg 360.0 2400ms
    while (chassis.isInMotion()) pros::delay(10);  // 60: waitUntilDone
    chassis.moveToPoint(-49.00, -31.10, 1450, {.forwards = true, .maxSpeed = 90, .minSpeed = 60, .earlyExitRange = 0.00});  // 61: moveToPoint (-49.0, -31.1) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 62: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 63: liftToLevel Level5 DROP
    odomReset(true, true, 4.0);  // 64: odomReset BL (max 4 in)
    liftHomeAsync();  // 65: homeLift (async)
    liftRunCombo(1, true);  // 66: liftCombo arm_stall_down (async)
    chassis.moveToPoint(-48.40, -53.70, 1950, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 67: moveToPoint (-48.4, -53.7) BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 68: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1550, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 69: swingToHeading hdg 270.0 RIGHT BWD 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 70: waitUntilDone
    chassis.moveToPoint(-58.50, -60.10, 1700, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 71: moveToPoint (-58.5, -60.1) 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 72: waitUntilDone
    setClawPiston(false);  // 73: claw OFF
    liftRunLevel(5, false, true, 2000);  // 74: liftToLevel Level6 LIFT (async)
    chassis.moveToPoint(-47.90, -36.40, 2100, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 75: moveToPoint (-47.9, -36.4) BWD 2100ms
    while (chassis.isInMotion()) pros::delay(10);  // 76: waitUntilDone
    odomReset(true, true, 4.0);  // 77: odomReset BL (max 4 in)
    chassis.turnToHeading(360.00, 2400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 78: turnToHeading hdg 360.0 2400ms
    while (chassis.isInMotion()) pros::delay(10);  // 79: waitUntilDone
    chassis.moveToPoint(-47.30, -31.40, 1450, {.forwards = true, .maxSpeed = 90, .minSpeed = 60, .earlyExitRange = 0.00});  // 80: moveToPoint (-47.3, -31.4) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 81: waitUntilDone
    liftRunLevel(5, true, false, 2000);  // 82: liftToLevel Level6 DROP
    odomReset(true, true, 4.0);  // 83: odomReset BL (max 4 in)
}
// END planner: skills_working

// Runs the routine picked on the brain screen (AUTONS). The list is in src/auton_select.cpp.
void runAutonomous() {
    autonSelect::run();
}

