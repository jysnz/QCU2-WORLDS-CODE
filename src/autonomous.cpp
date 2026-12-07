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

// BEGIN planner: new_route  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void new_route() { //Working, short auto
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
    liftRunAngle(50.0, true, 2000);  // 1: liftToAngle 50 deg (async)
    chassis.moveToPoint(-53.40, -29.60, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 2: moveToPoint (-53.4, -29.6) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    setClawPiston(true);  // 4: claw ON
    liftHomeAsync();  // 5: homeLift (async)
    chassis.moveToPoint(-58.50, -34.60, 1500, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 6: moveToPoint (-58.5, -34.6) BWD 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3500, 127, true, 8.62, 10.00, 40);  // 8: goToPin (-48.0, -48.0) lift Level2 3500ms
    chassis.turnToPoint(-49.00, -30.30, 2100, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 9: turnToPoint (-49.0, -30.3) 2100ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    chassis.moveToPoint(-50.20, -31.90, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 11: moveToPoint (-50.2, -31.9) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 13: liftToLevel Level2 DROP
}
// END planner: new_route

// BEGIN planner: new_route_copy_real  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void new_route_copy_real() {
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
    liftRunCombo(1, false);  // 1: liftCombo arm_stall_down
    liftRunAngle(70.0, true, 2000);  // 2: liftToAngle 70 deg (async)
    chassis.moveToPoint(-53.40, -29.60, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 3: moveToPoint (-53.4, -29.6) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    setClawPiston(true);  // 5: claw ON
    liftHomeAsync();  // 6: homeLift (async)
    chassis.moveToPoint(-58.50, -34.60, 1500, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 7: moveToPoint (-58.5, -34.6) BWD 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3050, 127, true, 10.00, 10.00, 40);  // 9: goToPin (-48.0, -48.0) lift Level2 3050ms
    chassis.turnToPoint(-49.00, -30.30, 2000, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 10: turnToPoint (-49.0, -30.3) 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    chassis.moveToPoint(-50.20, -31.90, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 12: moveToPoint (-50.2, -31.9) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 14: liftToLevel Level2 DROP
    liftHomeAsync();  // 15: homeLift (async)
    chassis.turnToHeading(0.24, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 16: turnToHeading hdg 0.2 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 17: waitUntilDone
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 18: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 20: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 22: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 23: claw OFF
    liftRunLevel(2, false, true, 2000);  // 24: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-38.90, -60.40, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 25: moveToPoint (-38.9, -60.4) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    chassis.turnToHeading(0.00, 1900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 27: turnToHeading hdg 0.0 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    driveStraight(36.00, 1500, 60);  // 29: driveStraight 36 in speed 60 1500ms
    liftRunLevel(2, true, false, 2000);  // 30: liftToLevel Level3 DROP
    liftHomeAsync();  // 31: homeLift (async)
    chassis.turnToHeading(0.24, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 32: turnToHeading hdg 0.2 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 33: waitUntilDone
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 34: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 36: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 37: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 38: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 39: claw OFF
    liftRunLevel(3, false, true, 2000);  // 40: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-38.90, -60.40, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 41: moveToPoint (-38.9, -60.4) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 42: waitUntilDone
    chassis.turnToHeading(0.00, 1900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 43: turnToHeading hdg 0.0 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 44: waitUntilDone
    pros::delay(500);  // 45: wait 500 ms
    driveStraight(36.00, 1500, 60);  // 46: driveStraight 36 in speed 60 1500ms
    liftRunLevel(3, true, false, 2000);  // 47: liftToLevel Level4 DROP
    swingToHeading(231.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 48: swingToHeading hdg 231.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 49: waitUntilDone
    chassis.turnToHeading(243.27, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 50: turnToHeading hdg 243.3 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    chassis.moveToPoint(0.60, -12.90, 2200, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 52: moveToPoint (0.6, -12.9) BWD 2200ms
    while (chassis.isInMotion()) pros::delay(10);  // 53: waitUntilDone
}
// END planner: new_route_copy_real

// BEGIN planner: skills  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void skills() {
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
    homeLiftArm(nullptr, true);  // 1: homeClawArm
    liftRunAngle(80.0, true, 2000);  // 2: liftToAngle 80 deg (async)
    chassis.moveToPoint(-53.40, -29.60, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 3: moveToPoint (-53.4, -29.6) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    setClawPiston(true);  // 5: claw ON
    liftHomeAsync();  // 6: homeLift (async)
    chassis.moveToPoint(-58.50, -34.60, 1500, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 7: moveToPoint (-58.5, -34.6) BWD 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3050, 127, true, 10.00, 10.00, 40);  // 9: goToPin (-48.0, -48.0) lift Level2 3050ms
    chassis.turnToPoint(-49.00, -30.30, 2000, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 10: turnToPoint (-49.0, -30.3) 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    chassis.moveToPoint(-50.20, -31.90, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 12: moveToPoint (-50.2, -31.9) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 14: liftToLevel Level2 DROP
    liftHomeAsync();  // 15: homeLift (async)
    chassis.turnToHeading(0.24, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 16: turnToHeading hdg 0.2 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 17: waitUntilDone
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 18: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 20: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 22: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 23: claw OFF
    liftRunLevel(2, false, true, 2000);  // 24: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-38.60, -56.40, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 25: moveToPoint (-38.6, -56.4) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    chassis.turnToHeading(0.00, 1900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 27: turnToHeading hdg 0.0 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    driveStraight(32.00, 1500, 60);  // 29: driveStraight 32 in speed 60 1500ms
    liftRunLevel(2, true, false, 2000);  // 30: liftToLevel Level3 DROP
    liftHomeAsync();  // 31: homeLift (async)
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 32: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 33: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 34: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 36: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 37: claw OFF
    chassis.moveToPoint(-41.10, -56.40, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 38: moveToPoint (-41.1, -56.4) BWD 1450ms
    liftRunLevel(3, false, false, 5000);  // 39: liftToLevel Level4 LIFT
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    chassis.turnToHeading(0.00, 1900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 41: turnToHeading hdg 0.0 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 42: waitUntilDone
    pros::delay(500);  // 43: wait 500 ms
    driveStraight(32.00, 1500, 60);  // 44: driveStraight 32 in speed 60 1500ms
    liftRunLevel(3, true, false, 2000);  // 45: liftToLevel Level4 DROP
    liftHomeAsync();  // 46: homeLift (async)
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 47: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 48: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 49: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 50: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 51: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 52: claw OFF
    chassis.moveToPoint(-53.00, -61.80, 1100, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 53: moveToPoint (-53.0, -61.8) BWD 1100ms
    while (chassis.isInMotion()) pros::delay(10);  // 54: waitUntilDone
    swingToHeading(90.00, lemlib::DriveSide::RIGHT, 2950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 55: swingToHeading hdg 90.0 RIGHT BWD 2950ms
    while (chassis.isInMotion()) pros::delay(10);  // 56: waitUntilDone
    liftRunLevel(3, false, false, 2000);  // 57: liftToLevel Level4 LIFT
    driveStraight(32.00, 1500, 80);  // 58: driveStraight 32 in speed 80 1500ms
    liftRunLevel(3, true, false, 2000);  // 59: liftToLevel Level4 DROP
}
// END planner: skills

// BEGIN planner: with_reset  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void with_reset() {
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
    liftRunCombo(1, false);  // 1: liftCombo arm_stall_down
    liftRunAngle(70.0, true, 2000);  // 2: liftToAngle 70 deg (async)
    chassis.moveToPoint(-53.40, -29.60, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 3: moveToPoint (-53.4, -29.6) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    setClawPiston(true);  // 5: claw ON
    liftHomeAsync();  // 6: homeLift (async)
    chassis.moveToPoint(-58.50, -34.60, 1500, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 7: moveToPoint (-58.5, -34.6) BWD 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3050, 127, true, 10.00, 10.00, 40);  // 9: goToPin (-48.0, -48.0) lift Level2 3050ms
    chassis.turnToPoint(-49.00, -30.30, 2000, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 10: turnToPoint (-49.0, -30.3) 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    chassis.moveToPoint(-50.20, -31.90, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 12: moveToPoint (-50.2, -31.9) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 14: liftToLevel Level2 DROP
    liftHomeAsync();  // 15: homeLift (async)
    chassis.turnToHeading(0.24, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 16: turnToHeading hdg 0.2 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 17: waitUntilDone
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 18: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 20: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 22: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 23: claw OFF
    liftRunLevel(2, false, true, 2000);  // 24: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-49.30, -41.10, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 25: moveToPoint (-49.3, -41.1) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    chassis.turnToHeading(2.90, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 27: turnToHeading hdg 2.9 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    chassis.moveToPose(-48.10, -30.30, 0.00, 1750, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.73, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 29: moveToPose (-48.1, -30.3) hdg 0.0 1750ms
}
// END planner: with_reset

// BEGIN planner: auto_15  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void auto_15() {
    chassis.setPose(-0.30, -64.00, 0.00);  // start pose
    chassis.moveToPoint(0.30, -24.20, 2600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPoint (0.3, -24.2) 2600ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    chassis.turnToHeading(86.41, 1800, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 3: turnToHeading hdg 86.4 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    chassis.moveToPoint(24.20, -22.70, 2050, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 5: moveToPoint (24.2, -22.7) 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    chassis.turnToHeading(136.76, 1650, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 7: turnToHeading hdg 136.8 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    chassis.moveToPoint(47.80, -47.80, 2400, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 9: moveToPoint (47.8, -47.8) 2400ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
}
// END planner: auto_15

// Runs the routine picked on the brain screen (AUTONS). The list is in src/auton_select.cpp.
void runAutonomous() {
    autonSelect::run();
}

