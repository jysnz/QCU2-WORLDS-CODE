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

// BEGIN planner: finalllllllllllllllll  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void finalllllllllllllllll() {
    chassis.setPose(-58.40, -34.60, 40.70);  // start pose
    chassis.moveToPoint(-53.30, -29.70, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPoint (-53.3, -29.7) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    odomReset(true, true, 4.0);  // 4: odomReset BL (max 4 in)
    chassis.moveToPoint(-60.40, -36.80, 1850, {.forwards = false, .maxSpeed = 50, .minSpeed = 10, .earlyExitRange = 0.00});  // 5: moveToPoint (-60.4, -36.8) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    chassis.turnToHeading(129.80, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 2.00});  // 7: turnToHeading hdg 129.8 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    goToPin(-48.00, -48.00, 1, 2300, 127, true, 10.00, 9.50, 40);  // 9: goToPin (-48.0, -48.0) lift Level2 2300ms
    chassis.turnToPoint(-47.20, -27.30, 1550, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 6.00});  // 10: turnToPoint (-47.2, -27.3) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    chassis.moveToPoint(-47.80, -25.10, 1450, {.forwards = true, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 6.00});  // 12: moveToPoint (-47.8, -25.1) 1450ms
    liftRunLevel(1, true, false, 2000);  // 13: liftToLevel Level2 DROP
    liftHomeAsync();  // 14: homeLift (async)
    odomReset(true, true, 4.0);  // 15: odomReset BL (max 4 in)
    chassis.moveToPoint(-48.40, -54.60, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 16: moveToPoint (-48.4, -54.6) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 17: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 18: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    chassis.moveToPoint(-56.40, -60.20, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 20: moveToPoint (-56.4, -60.2) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    odomReset(false, true, 4.0);  // 22: odomReset L (max 4 in)
    setClawPiston(false);  // 23: claw OFF
    liftRunLevel(2, false, true, 2000);  // 24: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 25: moveToPoint (-48.1, -40.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    odomReset(true, true, 4.0);  // 27: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 28: turnToHeading hdg 0.1 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 29: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1600, {.forwards = true, .maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 0.00});  // 30: moveToPoint (-47.9, -32.0) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 31: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 32: liftToLevel Level3 DROP
    odomReset(true, true, 4.0);  // 33: odomReset BL (max 4 in)
    liftHomeAsync();  // 34: homeLift (async)
    chassis.moveToPoint(-48.40, -54.60, 2500, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 35: moveToPoint (-48.4, -54.6) BWD 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 36: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 37: swingToHeading hdg 270.0 RIGHT BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 38: waitUntilDone
    chassis.moveToPoint(-56.10, -60.50, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 39: moveToPoint (-56.1, -60.5) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    odomReset(false, true, 4.0);  // 41: odomReset L (max 4 in)
    setClawPiston(false);  // 42: claw OFF
    liftRunLevel(3, false, true, 5000);  // 43: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2850, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 44: moveToPoint (-48.1, -40.5) BWD 2850ms
    while (chassis.isInMotion()) pros::delay(10);  // 45: waitUntilDone
    odomReset(true, true, 4.0);  // 46: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 47: turnToHeading hdg 0.1 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 48: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 49: moveToPoint (-47.9, -32.0) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 50: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 51: liftToLevel Level4 DROP
    odomReset(true, true, 4.0);  // 52: odomReset BL (max 4 in)
    liftHomeAsync();  // 53: homeLift (async)
    swingToHeading(233.60, lemlib::DriveSide::RIGHT, 1850, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 54: swingToHeading hdg 233.6 RIGHT BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 55: waitUntilDone
    chassis.turnToHeading(229.82, 1200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 56: turnToHeading hdg 229.8 1200ms
    while (chassis.isInMotion()) pros::delay(10);  // 57: waitUntilDone
    chassis.moveToPoint(-5.70, -7.50, 2650, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 58: moveToPoint (-5.7, -7.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 59: waitUntilDone
}
// END planner: finalllllllllllllllll

// BEGIN planner: finallll_skills  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void finallll_skills() {
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
    chassis.moveToPoint(-53.30, -29.70, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPoint (-53.3, -29.7) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    odomReset(true, true, 4.0);  // 4: odomReset FL (max 4 in)
    chassis.moveToPoint(-60.40, -36.80, 1400, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 5: moveToPoint (-60.4, -36.8) BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    chassis.turnToHeading(138.90, 1750, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 7: turnToHeading hdg 138.9 1750ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    goToPin(-48.00, -48.00, 1, 1900, 127, true, 9.50, 10.00, 40);  // 9: goToPin (-48.0, -48.0) lift Level2 1900ms
    chassis.turnToPoint(-47.20, -27.30, 1800, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 10: turnToPoint (-47.2, -27.3) 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    chassis.moveToPoint(-47.80, -25.10, 1300, {.forwards = true, .maxSpeed = 90, .minSpeed = 60, .earlyExitRange = 6.00});  // 12: moveToPoint (-47.8, -25.1) 1300ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 14: liftToLevel Level2 DROP
    odomReset(true, true, 4.0);  // 15: odomReset FL (max 4 in)
    liftHomeAsync();  // 16: homeLift (async)
    chassis.turnToHeading(359.91, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 17: turnToHeading hdg 359.9 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 18: waitUntilDone
    chassis.moveToPoint(-47.80, -55.10, 2050, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 19: moveToPoint (-47.8, -55.1) BWD 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    swingToHeading(268.20, lemlib::DriveSide::RIGHT, 1400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 1.00});  // 21: swingToHeading hdg 268.2 RIGHT BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    chassis.moveToPoint(-58.80, -59.70, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 23: moveToPoint (-58.8, -59.7) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    setClawPiston(false);  // 25: claw OFF
    liftRunLevel(2, false, true, 2000);  // 26: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-48.10, -46.30, 1800, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 7.00});  // 27: moveToPoint (-48.1, -46.3) BWD 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    chassis.turnToHeading(2.77, 2250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 29: turnToHeading hdg 2.8 2250ms
    odomReset(true, true, 4.0);  // 30: odomReset FL (max 4 in)
    while (chassis.isInMotion()) pros::delay(10);  // 31: waitUntilDone
    chassis.moveToPoint(-47.80, -30.00, 1800, {.forwards = true, .maxSpeed = 90, .minSpeed = 60, .earlyExitRange = 0.00});  // 32: moveToPoint (-47.8, -30.0) 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 33: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 34: liftToLevel Level3 DROP
    odomReset(true, true, 4.0);  // 35: odomReset FL (max 4 in)
    liftHomeAsync();  // 36: homeLift (async)
    chassis.turnToHeading(359.91, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 37: turnToHeading hdg 359.9 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 38: waitUntilDone
    chassis.moveToPoint(-47.80, -55.10, 2050, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 39: moveToPoint (-47.8, -55.1) BWD 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    swingToHeading(268.20, lemlib::DriveSide::RIGHT, 1400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 1.00});  // 41: swingToHeading hdg 268.2 RIGHT BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 42: waitUntilDone
    chassis.moveToPoint(-58.80, -59.70, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 43: moveToPoint (-58.8, -59.7) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 44: waitUntilDone
    setClawPiston(false);  // 45: claw OFF
    liftRunLevel(3, false, true, 2000);  // 46: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-48.10, -46.30, 1800, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 7.00});  // 47: moveToPoint (-48.1, -46.3) BWD 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 48: waitUntilDone
    chassis.turnToHeading(2.77, 2250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 49: turnToHeading hdg 2.8 2250ms
    odomReset(true, true, 4.0);  // 50: odomReset FL (max 4 in)
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    chassis.moveToPoint(-47.80, -30.00, 1750, {.forwards = true, .maxSpeed = 100, .minSpeed = 90, .earlyExitRange = 0.00});  // 52: moveToPoint (-47.8, -30.0) 1750ms
    while (chassis.isInMotion()) pros::delay(10);  // 53: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 54: liftToLevel Level4 DROP
    odomReset(true, true, 4.0);  // 55: odomReset FL (max 4 in)
    liftHomeAsync();  // 56: homeLift (async)
    chassis.turnToHeading(359.91, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 57: turnToHeading hdg 359.9 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 58: waitUntilDone
    chassis.moveToPoint(-47.80, -55.10, 2050, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 59: moveToPoint (-47.8, -55.1) BWD 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 60: waitUntilDone
    swingToHeading(268.20, lemlib::DriveSide::RIGHT, 1400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 1.00});  // 61: swingToHeading hdg 268.2 RIGHT BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 62: waitUntilDone
    chassis.moveToPoint(-58.80, -59.70, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 63: moveToPoint (-58.8, -59.7) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 64: waitUntilDone
    setClawPiston(false);  // 65: claw OFF
    liftRunLevel(4, false, true, 2000);  // 66: liftToLevel Level5 LIFT (async)
    chassis.moveToPoint(-48.10, -46.30, 1800, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 7.00});  // 67: moveToPoint (-48.1, -46.3) BWD 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 68: waitUntilDone
    chassis.turnToHeading(2.77, 2250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 69: turnToHeading hdg 2.8 2250ms
    odomReset(true, true, 4.0);  // 70: odomReset FL (max 4 in)
    while (chassis.isInMotion()) pros::delay(10);  // 71: waitUntilDone
    chassis.moveToPoint(-47.80, -30.00, 1750, {.forwards = true, .maxSpeed = 100, .minSpeed = 90, .earlyExitRange = 0.00});  // 72: moveToPoint (-47.8, -30.0) 1750ms
    while (chassis.isInMotion()) pros::delay(10);  // 73: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 74: liftToLevel Level5 DROP
    odomReset(true, true, 4.0);  // 75: odomReset FL (max 4 in)
    liftHomeAsync();  // 76: homeLift (async)
    liftRunCombo(1, true);  // 77: liftCombo arm_stall_down (async)
    chassis.turnToHeading(359.91, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 78: turnToHeading hdg 359.9 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 79: waitUntilDone
    chassis.moveToPoint(-47.80, -55.10, 2050, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 80: moveToPoint (-47.8, -55.1) BWD 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 81: waitUntilDone
    swingToHeading(268.20, lemlib::DriveSide::RIGHT, 1400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 1.00});  // 82: swingToHeading hdg 268.2 RIGHT BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 83: waitUntilDone
    chassis.moveToPoint(-58.80, -59.70, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 84: moveToPoint (-58.8, -59.7) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 85: waitUntilDone
    setClawPiston(false);  // 86: claw OFF
    liftRunLevel(5, false, true, 2000);  // 87: liftToLevel Level6 LIFT (async)
    chassis.moveToPoint(-48.10, -46.30, 1800, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 7.00});  // 88: moveToPoint (-48.1, -46.3) BWD 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 89: waitUntilDone
    chassis.turnToHeading(2.77, 2250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 90: turnToHeading hdg 2.8 2250ms
    odomReset(true, true, 4.0);  // 91: odomReset FL (max 4 in)
    while (chassis.isInMotion()) pros::delay(10);  // 92: waitUntilDone
    chassis.moveToPoint(-47.80, -30.00, 1750, {.forwards = true, .maxSpeed = 100, .minSpeed = 90, .earlyExitRange = 0.00});  // 93: moveToPoint (-47.8, -30.0) 1750ms
    while (chassis.isInMotion()) pros::delay(10);  // 94: waitUntilDone
    liftRunLevel(5, true, false, 2000);  // 95: liftToLevel Level6 DROP
    odomReset(true, true, 4.0);  // 96: odomReset FL (max 4 in)
    liftHomeAsync();  // 97: homeLift (async)
    liftRunCombo(1, true);  // 98: liftCombo arm_stall_down (async)
    chassis.turnToHeading(359.91, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 99: turnToHeading hdg 359.9 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 100: waitUntilDone
    chassis.moveToPoint(-47.80, -55.10, 2050, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 101: moveToPoint (-47.8, -55.1) BWD 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 102: waitUntilDone
    swingToHeading(268.20, lemlib::DriveSide::RIGHT, 1400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 1.00});  // 103: swingToHeading hdg 268.2 RIGHT BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 104: waitUntilDone
    chassis.moveToPoint(-58.80, -59.70, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 105: moveToPoint (-58.8, -59.7) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 106: waitUntilDone
    setClawPiston(false);  // 107: claw OFF
    liftRunLevel(6, false, true, 2000);  // 108: liftToLevel Level7 LIFT (async)
    chassis.moveToPoint(-48.10, -46.30, 1800, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 7.00});  // 109: moveToPoint (-48.1, -46.3) BWD 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 110: waitUntilDone
    chassis.turnToHeading(2.77, 2250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 111: turnToHeading hdg 2.8 2250ms
    odomReset(true, true, 4.0);  // 112: odomReset FL (max 4 in)
    while (chassis.isInMotion()) pros::delay(10);  // 113: waitUntilDone
    chassis.moveToPoint(-47.80, -30.00, 1750, {.forwards = true, .maxSpeed = 100, .minSpeed = 90, .earlyExitRange = 0.00});  // 114: moveToPoint (-47.8, -30.0) 1750ms
    while (chassis.isInMotion()) pros::delay(10);  // 115: waitUntilDone
    liftRunLevel(6, true, false, 2000);  // 116: liftToLevel Level7 DROP
    odomReset(true, true, 4.0);  // 117: odomReset FL (max 4 in)
    liftHomeAsync();  // 118: homeLift (async)
    liftRunCombo(1, true);  // 119: liftCombo arm_stall_down (async)
    chassis.turnToHeading(359.91, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 120: turnToHeading hdg 359.9 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 121: waitUntilDone
    chassis.moveToPoint(-47.80, -55.10, 2050, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 122: moveToPoint (-47.8, -55.1) BWD 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 123: waitUntilDone
    swingToHeading(268.20, lemlib::DriveSide::RIGHT, 1400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 1.00});  // 124: swingToHeading hdg 268.2 RIGHT BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 125: waitUntilDone
    chassis.moveToPoint(-58.80, -59.70, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 126: moveToPoint (-58.8, -59.7) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 127: waitUntilDone
    setClawPiston(false);  // 128: claw OFF
    liftRunLevel(3, false, true, 2000);  // 129: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-18.10, -17.50, 3400, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 130: moveToPoint (-18.1, -17.5) BWD 3400ms
    while (chassis.isInMotion()) pros::delay(10);  // 131: waitUntilDone
    chassis.turnToHeading(46.60, 3100, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 132: turnToHeading hdg 46.6 3100ms
    while (chassis.isInMotion()) pros::delay(10);  // 133: waitUntilDone
    chassis.moveToPoint(-4.00, -4.60, 1800, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 134: moveToPoint (-4.0, -4.6) 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 135: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 136: liftToLevel Level4 DROP
}
// END planner: finallll_skills

// BEGIN planner: new_optimal  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void new_optimal() {
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
}
// END planner: new_optimal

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
    odomReset(true, true, 4.0);  // 32: odomReset BL (max 4 in)
    chassis.turnToHeading(269.90, 2400, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 33: turnToHeading hdg 269.9 2400ms
    while (chassis.isInMotion()) pros::delay(10);  // 34: waitUntilDone
    chassis.moveToPoint(-59.90, -59.60, 1250, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 35: moveToPoint (-59.9, -59.6) 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 36: waitUntilDone
    setClawPiston(false);  // 37: claw OFF
    liftRunLevel(3, false, true, 10000);  // 38: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-47.90, -40.50, 2150, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 39: moveToPoint (-47.9, -40.5) BWD 2150ms
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    odomReset(true, true, 4.0);  // 41: odomReset BL (max 4 in)
    chassis.turnToHeading(0.00, 2450, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 42: turnToHeading hdg 0.0 2450ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    chassis.moveToPoint(-48.10, -32.20, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 44: moveToPoint (-48.1, -32.2) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 45: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 46: liftToLevel Level4 DROP
    liftHomeAsync();  // 47: homeLift (async)
    odomReset(true, true, 4.0);  // 48: odomReset BL (max 4 in)
    chassis.moveToPoint(-48.40, -54.60, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 49: moveToPoint (-48.4, -54.6) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 50: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 51: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 52: waitUntilDone
    chassis.moveToPoint(-56.40, -60.20, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 53: moveToPoint (-56.4, -60.2) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 54: waitUntilDone
    odomReset(false, true, 4.0);  // 55: odomReset L (max 4 in)
    setClawPiston(false);  // 56: claw OFF
    liftRunLevel(4, false, true, 2000);  // 57: liftToLevel Level5 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 58: moveToPoint (-48.1, -40.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 59: waitUntilDone
    odomReset(true, true, 4.0);  // 60: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 61: turnToHeading hdg 0.1 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 62: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1600, {.forwards = true, .maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 0.00});  // 63: moveToPoint (-47.9, -32.0) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 64: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 65: liftToLevel Level5 DROP
    liftHomeAsync();  // 66: homeLift (async)
    liftRunCombo(1, true);  // 67: liftCombo arm_stall_down (async)
    odomReset(true, true, 4.0);  // 68: odomReset BL (max 4 in)
    chassis.moveToPoint(-48.40, -54.60, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 69: moveToPoint (-48.4, -54.6) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 70: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 71: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 72: waitUntilDone
    chassis.moveToPoint(-56.40, -60.20, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 73: moveToPoint (-56.4, -60.2) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 74: waitUntilDone
    odomReset(false, true, 4.0);  // 75: odomReset L (max 4 in)
    setClawPiston(false);  // 76: claw OFF
    liftRunLevel(5, false, true, 2000);  // 77: liftToLevel Level6 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 78: moveToPoint (-48.1, -40.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 79: waitUntilDone
    odomReset(true, true, 4.0);  // 80: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 81: turnToHeading hdg 0.1 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 82: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1600, {.forwards = true, .maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 0.00});  // 83: moveToPoint (-47.9, -32.0) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 84: waitUntilDone
    liftRunLevel(5, true, false, 2000);  // 85: liftToLevel Level6 DROP
}
// END planner: skills_working

// BEGIN planner: new_skills  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void new_skills() {
    chassis.setPose(-32.20, -58.90, 340.10);  // start pose
    liftRunAngle(120.0, false, 2000);  // 1: liftToAngle 120 deg
    chassis.moveToPoint(-45.20, -29.30, 2300, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 2: moveToPoint (-45.2, -29.3) 2300ms
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    homeLift(true);  // 4: homeLift
    setClawPiston(true);  // 5: claw ON
    odomReset(true, true, 4.0);  // 6: odomReset BL (max 4 in)
    chassis.moveToPoint(-31.10, -32.50, 2050, {.forwards = false, .maxSpeed = 90, .minSpeed = 30, .earlyExitRange = 0.00});  // 7: moveToPoint (-31.1, -32.5) BWD 2050ms
    goToPin(-24.00, -24.00, 1, 2850, 127, true, 8.00, 0.00, 40);  // 8: goToPin (-24.0, -24.0) lift Level2 2850ms
    chassis.turnToPoint(-39.60, -24.60, 1900, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 9: turnToPoint (-39.6, -24.6) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    chassis.moveToPoint(-41.70, -25.80, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 11: moveToPoint (-41.7, -25.8) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 13: liftToLevel Level2 DROP
    liftHomeAsync();  // 14: homeLift (async)
    chassis.moveToPoint(-35.50, -37.00, 1650, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 15: moveToPoint (-35.5, -37.0) BWD 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    goToPin(-48.00, -48.00, 2, 3050, 127, true, 11.50, 0.00, 40);  // 17: goToPin (-48.0, -48.0) lift Level3 3050ms
    chassis.turnToPoint(-47.60, -30.50, 2000, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 18: turnToPoint (-47.6, -30.5) 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    chassis.moveToPoint(-45.50, -30.20, 1650, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 20: moveToPoint (-45.5, -30.2) 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 22: liftToLevel Level3 DROP
    odomReset(true, true, 4.0);  // 23: odomReset BL (max 4 in)
    liftHomeAsync();  // 24: homeLift (async)
    chassis.turnToHeading(33.22, 1850, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 25: turnToHeading hdg 33.2 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    chassis.moveToPoint(-54.00, -43.40, 1700, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 27: moveToPoint (-54.0, -43.4) BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    chassis.turnToHeading(217.01, 2300, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 29: turnToHeading hdg 217.0 2300ms
    while (chassis.isInMotion()) pros::delay(10);  // 30: waitUntilDone
    chassis.moveToPoint(-60.80, -51.70, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 31: moveToPoint (-60.8, -51.7) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 32: waitUntilDone
    odomReset(true, true, 4.0);  // 33: odomReset BL (max 4 in)
    setClawPiston(false);  // 34: claw OFF
    liftRunLevel(3, false, true, 5000);  // 35: liftToLevel Level4 LIFT (async)
    chassis.turnToHeading(228.98, 1100, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 36: turnToHeading hdg 229.0 1100ms
    while (chassis.isInMotion()) pros::delay(10);  // 37: waitUntilDone
    chassis.moveToPoint(-47.90, -39.90, 1750, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 38: moveToPoint (-47.9, -39.9) BWD 1750ms
    while (chassis.isInMotion()) pros::delay(10);  // 39: waitUntilDone
    chassis.turnToHeading(357.09, 2150, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 40: turnToHeading hdg 357.1 2150ms
    while (chassis.isInMotion()) pros::delay(10);  // 41: waitUntilDone
    chassis.moveToPoint(-47.60, -32.20, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 42: moveToPoint (-47.6, -32.2) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    liftRunLevel(3, true, true, 2000);  // 44: liftToLevel Level4 DROP (async)
    odomReset(true, true, 4.0);  // 45: odomReset BL (max 4 in)
    liftHomeAsync();  // 46: homeLift (async)
}
// END planner: new_skills

// BEGIN planner: auto_30sec_auto_red  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void auto_30sec_auto_red() {
    chassis.setPose(-58.40, -34.60, 40.70);  // start pose
    chassis.moveToPoint(-53.30, -29.70, 800, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 1: moveToPoint (-53.3, -29.7) 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    pros::delay(500);  // 3: wait 500 ms
    setClawPiston(true);  // 4: claw ON
    odomReset(true, true, 4.0);  // 5: odomReset BL (max 4 in)
    chassis.moveToPoint(64.00, -31.60, 1850, {.forwards = false, .maxSpeed = 50, .minSpeed = 10, .earlyExitRange = 0.00});  // 6: moveToPoint (64.0, -31.6) BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    chassis.turnToHeading(138.90, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 2.00});  // 8: turnToHeading hdg 138.9 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 9: waitUntilDone
    goToPin(-48.00, -48.00, 1, 2400, 80, true, 9.50, 9.50, 40);  // 10: goToPin (-48.0, -48.0) lift Level2 2400ms
    chassis.turnToPoint(-47.20, -27.30, 1550, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 6.00});  // 11: turnToPoint (-47.2, -27.3) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    chassis.moveToPoint(-47.80, -25.10, 1450, {.forwards = true, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 6.00});  // 13: moveToPoint (-47.8, -25.1) 1450ms
    liftRunLevel(1, true, false, 2000);  // 14: liftToLevel Level2 DROP
    liftHomeAsync();  // 15: homeLift (async)
    chassis.moveToPoint(-48.40, -54.60, 3050, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 16: moveToPoint (-48.4, -54.6) BWD 3050ms
    while (chassis.isInMotion()) pros::delay(10);  // 17: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 90, .minSpeed = 50, .earlyExitRange = 0.00});  // 18: swingToHeading hdg 270.0 RIGHT BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    chassis.moveToPoint(-56.40, -60.20, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 20: moveToPoint (-56.4, -60.2) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    setClawPiston(false);  // 22: claw OFF
    liftRunLevel(2, false, true, 2000);  // 23: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2650, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 24: moveToPoint (-48.1, -40.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 25: waitUntilDone
    odomReset(true, true, 4.0);  // 26: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 27: turnToHeading hdg 0.1 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1600, {.forwards = true, .maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 0.00});  // 29: moveToPoint (-47.9, -32.0) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 30: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 31: liftToLevel Level3 DROP
    odomReset(true, true, 4.0);  // 32: odomReset BL (max 4 in)
    liftHomeAsync();  // 33: homeLift (async)
    chassis.moveToPoint(-48.40, -54.60, 2500, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 34: moveToPoint (-48.4, -54.6) BWD 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    swingToHeading(270.00, lemlib::DriveSide::RIGHT, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 0.00});  // 36: swingToHeading hdg 270.0 RIGHT BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 37: waitUntilDone
    chassis.moveToPoint(-56.10, -60.50, 1900, {.forwards = true, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 38: moveToPoint (-56.1, -60.5) 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 39: waitUntilDone
    setClawPiston(false);  // 40: claw OFF
    liftRunLevel(3, false, true, 5000);  // 41: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-48.10, -40.50, 2850, {.forwards = false, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 42: moveToPoint (-48.1, -40.5) BWD 2850ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    odomReset(true, true, 4.0);  // 44: odomReset BL (max 4 in)
    chassis.turnToHeading(0.14, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 70, .minSpeed = 30, .earlyExitRange = 0.00});  // 45: turnToHeading hdg 0.1 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 46: waitUntilDone
    chassis.moveToPoint(-47.90, -32.00, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 47: moveToPoint (-47.9, -32.0) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 48: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 49: liftToLevel Level4 DROP
    odomReset(true, true, 4.0);  // 50: odomReset BL (max 4 in)
    liftHomeAsync();  // 51: homeLift (async)
    swingToHeading(233.60, lemlib::DriveSide::RIGHT, 1850, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 52: swingToHeading hdg 233.6 RIGHT BWD 1850ms
    while (chassis.isInMotion()) pros::delay(10);  // 53: waitUntilDone
    chassis.turnToHeading(229.82, 1200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 54: turnToHeading hdg 229.8 1200ms
    while (chassis.isInMotion()) pros::delay(10);  // 55: waitUntilDone
    chassis.moveToPoint(-5.70, -7.50, 2650, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 56: moveToPoint (-5.7, -7.5) BWD 2650ms
    while (chassis.isInMotion()) pros::delay(10);  // 57: waitUntilDone
}
// END planner: auto_30sec_auto_red

// Runs the routine picked on the brain screen (AUTONS). The list is in src/auton_select.cpp.
void runAutonomous() {
    autonSelect::run();
}

