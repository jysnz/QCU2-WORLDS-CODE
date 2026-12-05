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
    liftRunAngle(80.0, true, 2000);  // 1: liftToAngle 80 deg (async)
    chassis.moveToPoint(-53.40, -29.60, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 2: moveToPoint (-53.4, -29.6) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    setClawPiston(true);  // 4: claw ON
    liftHomeAsync();  // 5: homeLift (async)
    chassis.moveToPoint(-58.50, -34.60, 1500, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 6: moveToPoint (-58.5, -34.6) BWD 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3050, 127, true, 10.00, 10.00, 40);  // 8: goToPin (-48.0, -48.0) lift Level2 3050ms
    chassis.turnToPoint(-49.00, -30.30, 2000, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 9: turnToPoint (-49.0, -30.3) 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    chassis.moveToPoint(-50.20, -31.90, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 11: moveToPoint (-50.2, -31.9) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 13: liftToLevel Level2 DROP
    liftHomeAsync();  // 14: homeLift (async)
    chassis.turnToHeading(0.24, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 15: turnToHeading hdg 0.2 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 17: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 18: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 19: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 21: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 22: claw OFF
    liftRunLevel(2, false, true, 2000);  // 23: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-38.90, -60.40, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 24: moveToPoint (-38.9, -60.4) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 25: waitUntilDone
    chassis.turnToHeading(0.00, 1900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 26: turnToHeading hdg 0.0 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 27: waitUntilDone
    driveStraight(36.00, 1500, 60);  // 28: driveStraight 36 in speed 60 1500ms
    liftRunLevel(2, true, false, 2000);  // 29: liftToLevel Level3 DROP
    liftHomeAsync();  // 30: homeLift (async)
    chassis.turnToHeading(0.24, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 31: turnToHeading hdg 0.2 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 32: waitUntilDone
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 33: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 34: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 35: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 36: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 37: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 38: claw OFF
    liftRunLevel(3, false, true, 2000);  // 39: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-38.90, -60.40, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 40: moveToPoint (-38.9, -60.4) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 41: waitUntilDone
    chassis.turnToHeading(0.00, 1900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 42: turnToHeading hdg 0.0 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    pros::delay(500);  // 44: wait 500 ms
    driveStraight(36.00, 1500, 60);  // 45: driveStraight 36 in speed 60 1500ms
    liftRunLevel(3, true, false, 2000);  // 46: liftToLevel Level4 DROP
}
// END planner: new_route_copy_real

// BEGIN planner: skills  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void skills() {
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
    liftRunAngle(80.0, true, 2000);  // 1: liftToAngle 80 deg (async)
    chassis.moveToPoint(-53.40, -29.60, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 2: moveToPoint (-53.4, -29.6) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    setClawPiston(true);  // 4: claw ON
    liftHomeAsync();  // 5: homeLift (async)
    chassis.moveToPoint(-58.50, -34.60, 1500, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 6: moveToPoint (-58.5, -34.6) BWD 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3050, 127, true, 10.00, 10.00, 40);  // 8: goToPin (-48.0, -48.0) lift Level2 3050ms
    chassis.turnToPoint(-49.00, -30.30, 2000, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 9: turnToPoint (-49.0, -30.3) 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    chassis.moveToPoint(-50.20, -31.90, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 11: moveToPoint (-50.2, -31.9) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 13: liftToLevel Level2 DROP
    liftHomeAsync();  // 14: homeLift (async)
    chassis.turnToHeading(0.24, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 15: turnToHeading hdg 0.2 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 17: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 18: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 19: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 21: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 22: claw OFF
    liftRunLevel(2, false, true, 2000);  // 23: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-38.90, -60.40, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 24: moveToPoint (-38.9, -60.4) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 25: waitUntilDone
    chassis.turnToHeading(0.00, 1900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 26: turnToHeading hdg 0.0 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 27: waitUntilDone
    driveStraight(36.00, 1500, 60);  // 28: driveStraight 36 in speed 60 1500ms
    liftRunLevel(2, true, false, 2000);  // 29: liftToLevel Level3 DROP
    liftHomeAsync();  // 30: homeLift (async)
    chassis.turnToHeading(0.24, 1250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 31: turnToHeading hdg 0.2 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 32: waitUntilDone
    chassis.moveToPoint(-49.60, -55.10, 1850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 33: moveToPoint (-49.6, -55.1) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 34: waitUntilDone
    swingToHeading(269.10, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 35: swingToHeading hdg 269.1 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 36: waitUntilDone
    driveUntilStall(-56.10, -61.80, 269.10, true, 60, 2000, 30, 150, 10);  // 37: stallReset to wall -> (-56.1, -61.8) hdg 269.1 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 38: claw OFF
    liftRunLevel(3, false, true, 2000);  // 39: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-38.90, -60.40, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 40: moveToPoint (-38.9, -60.4) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 41: waitUntilDone
    chassis.turnToHeading(0.00, 1900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 42: turnToHeading hdg 0.0 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    pros::delay(500);  // 44: wait 500 ms
    driveStraight(36.00, 1500, 60);  // 45: driveStraight 36 in speed 60 1500ms
    liftRunLevel(3, true, false, 2000);  // 46: liftToLevel Level4 DROP
}
// END planner: skills

// Runs the routine picked on the brain screen (AUTONS). The list is in src/auton_select.cpp.
void runAutonomous() {
    autonSelect::run();
}

