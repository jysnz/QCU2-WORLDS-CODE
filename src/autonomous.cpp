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
    liftRunAngle(80.0, true, 2000);  // 1: liftToAngle 80 deg (async)
    chassis.moveToPoint(-53.40, -29.90, 2850, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 2: moveToPoint (-53.4, -29.9) 2850ms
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
    liftRunLevel(1, true, false, 2000);  // 15: liftToLevel Level2 DROP
    odomReset(true, true, 4.0);  // 16: odomReset BL (max 4 in)
    liftHomeAsync();  // 17: homeLift (async)
    chassis.moveToPoint(-49.30, -54.00, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 18: moveToPoint (-49.3, -54.0) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 20: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    odomReset(false, true, 4.0);  // 22: odomReset L (max 4 in)
    chassis.moveToPoint(-59.00, -59.90, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 23: moveToPoint (-59.0, -59.9) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    setClawPiston(false);  // 25: claw OFF
    liftRunLevel(2, false, true, 2000);  // 26: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 27: moveToPoint (-48.1, -40.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    odomReset(true, true, 4.0);  // 29: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 30: turnToHeading hdg 0.1 2200ms
    while (chassis.isInMotion()) pros::delay(10);  // 31: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1350, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 32: moveToPoint (-47.9, -32.0) 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 33: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 34: liftToLevel Level3 DROP
    odomReset(true, true, 4.0);  // 35: odomReset BL (max 4 in)
    liftHomeAsync();  // 36: homeLift (async)
    chassis.moveToPoint(-48.40, -54.60, 1900, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 37: moveToPoint (-48.4, -54.6) BWD 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 38: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 39: swingToHeading hdg 270.0 RIGHT BWD 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    chassis.moveToPoint(-59.00, -60.50, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 41: moveToPoint (-59.0, -60.5) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 42: waitUntilDone
    setClawPiston(false);  // 43: claw OFF
    liftRunLevel(3, false, true, 10000);  // 44: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2850, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 45: moveToPoint (-48.1, -40.5) BWD 2850ms
    while (chassis.isInMotion()) pros::delay(10);  // 46: waitUntilDone
    odomReset(true, true, 4.0);  // 47: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 48: turnToHeading hdg 0.1 2200ms
    while (chassis.isInMotion()) pros::delay(10);  // 49: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1350, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 50: moveToPoint (-47.9, -32.0) 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    odomReset(true, true, 4.0);  // 52: odomReset BL (max 4 in)
    liftRunLevel(3, true, false, 2000);  // 53: liftToLevel Level4 DROP
    liftHomeAsync();  // 54: homeLift (async)
    swingToHeading(233.60, lemlib::DriveSide::RIGHT, 1850, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 55: swingToHeading hdg 233.6 RIGHT BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 56: waitUntilDone
    chassis.moveToPoint(-5.70, -7.50, 2650, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 57: moveToPoint (-5.7, -7.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 58: waitUntilDone
}
// END planner: auto_30sec_auto



// BEGIN planner: skills  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void skills() {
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
    chassis.moveToPoint(-52.90, -58.70, 3450, {.forwards = false, .maxSpeed = 80, .minSpeed = 40, .earlyExitRange = 0.00});  // 30: moveToPoint (-52.9, -58.7) BWD 3450ms
    while (chassis.isInMotion()) pros::delay(10);  // 31: waitUntilDone
    odomReset(true, true, 4.0);  // 32: odomReset BL (max 4 in)
    chassis.turnToHeading(269.90, 2400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 33: turnToHeading hdg 269.9 2400ms
    while (chassis.isInMotion()) pros::delay(10);  // 34: waitUntilDone
    chassis.moveToPoint(-59.90, -60.20, 1250, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 35: moveToPoint (-59.9, -60.2) 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 36: waitUntilDone
    setClawPiston(false);  // 37: claw OFF
    chassis.moveToPoint(-47.90, -40.50, 2150, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 38: moveToPoint (-47.9, -40.5) BWD 2150ms
    liftRunCombo(0, true);  // 39: liftCombo armstall_up (async)
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    odomReset(true, true, 4.0);  // 41: odomReset BL (max 4 in)
    chassis.turnToHeading(0.00, 2450, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 42: turnToHeading hdg 0.0 2450ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    chassis.moveToPoint(-48.10, -32.20, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 44: moveToPoint (-48.1, -32.2) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 45: waitUntilDone
    pros::delay(500);  // 46: wait 500 ms
    setClawPiston(true);  // 47: claw ON
    liftHomeAsync();  // 48: homeLift (async)
    odomReset(true, true, 4.0);  // 49: odomReset BL (max 4 in)
    liftRunCombo(1, true);  // 50: liftCombo arm_stall_down (async)
    chassis.moveToPoint(-48.40, -54.60, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 51: moveToPoint (-48.4, -54.6) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 52: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 53: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 54: waitUntilDone
    chassis.moveToPoint(-59.30, -60.50, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 55: moveToPoint (-59.3, -60.5) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 56: waitUntilDone
    odomReset(false, true, 4.0);  // 57: odomReset L (max 4 in)
    setClawPiston(false);  // 58: claw OFF
    liftRunLevel(4, false, true, 2000);  // 59: liftToLevel Level5 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 60: moveToPoint (-48.1, -40.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 61: waitUntilDone
    odomReset(true, true, 4.0);  // 62: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 63: turnToHeading hdg 0.1 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 64: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1600, {.forwards = true, .maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 0.00});  // 65: moveToPoint (-47.9, -32.0) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 66: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 67: liftToLevel Level5 DROP
    liftHomeAsync();  // 68: homeLift (async)
    odomReset(true, true, 4.0);  // 69: odomReset BL (max 4 in)
    chassis.moveToPoint(-48.40, -54.60, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 70: moveToPoint (-48.4, -54.6) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 71: waitUntilDone
    liftRunCombo(1, true);  // 72: liftCombo arm_stall_down (async)
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 73: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 74: waitUntilDone
    chassis.moveToPoint(-59.60, -60.50, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 75: moveToPoint (-59.6, -60.5) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 76: waitUntilDone
    odomReset(false, true, 4.0);  // 77: odomReset L (max 4 in)
    setClawPiston(false);  // 78: claw OFF
    liftRunLevel(5, false, true, 2000);  // 79: liftToLevel Level6 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 80: moveToPoint (-48.1, -40.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 81: waitUntilDone
    odomReset(true, true, 4.0);  // 82: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 83: turnToHeading hdg 0.1 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 84: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1600, {.forwards = true, .maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 0.00});  // 85: moveToPoint (-47.9, -32.0) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 86: waitUntilDone
    liftRunLevel(5, true, false, 2000);  // 87: liftToLevel Level6 DROP
    liftHomeAsync();  // 88: homeLift (async)
    odomReset(true, true, 4.0);  // 89: odomReset BL (max 4 in)
    chassis.moveToPoint(-48.40, -54.60, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 90: moveToPoint (-48.4, -54.6) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 91: waitUntilDone
    liftRunCombo(1, true);  // 92: liftCombo arm_stall_down (async)
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 93: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 94: waitUntilDone
    chassis.moveToPoint(-56.40, -60.20, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 95: moveToPoint (-56.4, -60.2) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 96: waitUntilDone
    odomReset(false, true, 4.0);  // 97: odomReset L (max 4 in)
    setClawPiston(false);  // 98: claw OFF
    liftRunCombo(1, true);  // 99: liftCombo arm_stall_down (async)
    chassis.moveToPoint(-11.00, -12.80, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 100: moveToPoint (-11.0, -12.8) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 101: waitUntilDone
    chassis.turnToHeading(41.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 102: turnToHeading hdg 41.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 103: waitUntilDone
    chassis.moveToPoint(-3.70, -5.20, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 104: moveToPoint (-3.7, -5.2) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 105: waitUntilDone
    setClawPiston(true);  // 106: claw ON
}
// END planner: skills



// Runs the routine picked on the brain screen (AUTONS). The list is in src/auton_select.cpp.
void runAutonomous() {
    autonSelect::run();
}

