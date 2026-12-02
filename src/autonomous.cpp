#include "lift_tuning.hpp"
#include "autonomous.hpp"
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
    chassis.setPose(0.50, -57.20, 0.00);  // start pose
    autoStep(1);
    chassis.moveToPoint(0.30, -63.00, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 127, .earlyExitRange = 0.00});  // 1: moveToPoint (0.3, -63.0) BWD 800ms
    autoStep(2);
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    // planner-shoot {"kind": "shootAtGoal", "goalTimeout": 0, "x": -24, "y": -48, "goalSide": "RIGHT", "push": 3.0, "drive": "STRAIGHT", "earlyExitRange": 6.0, "isPin": "YES", "shootLevel": "CURRENT", "liftOnWay": "NO", "smoothMotion": true, "timeout": 2000}
    autoStep(3);
    chassis.moveToPoint(-9.00, -48.00, 1300, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 3: moveToPoint (-9.0, -48.0) 1300ms
    autoStep(4);
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    autoStep(5);
    chassis.moveToPoint(-15.70, -48.00, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 5: moveToPoint (-15.7, -48.0) 1550ms
    autoStep(6);
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    autoStep(7);
    liftRunLevel(0, false, false, 2000);  // 7: liftToLevel Level1 LIFT
    autoStep(8);
    setClawPiston(true);  // 8: claw ON
    // planner-shoot-end
    autoStep(9);
    chassis.moveToPoint(-1.60, -57.80, 950, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 9: moveToPoint (-1.6, -57.8) BWD 950ms
    autoStep(10);
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    // planner-shoot {"kind": "goToMatchload", "matchTimeout": 0, "goalTimeout": 0, "x": -70.2, "y": -60.4, "goalX": -24, "goalY": -48, "goalSide": "LEFT", "cycles": 6, "getPinFromIntake": false, "intakeWaitMs": 1000, "confirmMs": 500, "stopIfNoPin": false, "avoidPins": false, "forwards": true, "lineUpIn": 10.0, "backupIn": 8.0, "backOffIn": 8.0, "smoothMotion": true, "matchSpeed": 127, "goalSpeed": 127, "homeAsync": true, "level": "Level2", "waitLift": "NO", "minSpeed": 0, "maxSpeed": 127, "push": 3.0, "timeout": 2000, "cycleLevels": ["Level5", "Level5", "Level5", "Level5", "Level7"]}
    autoStep(11);
    chassis.moveToPoint(-31.60, -60.40, 1800, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 11: moveToPoint (-31.6, -60.4) 1800ms
    autoStep(12);
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    autoStep(13);
    chassis.moveToPoint(-61.60, -60.40, 2250, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 13: moveToPoint (-61.6, -60.4) 2250ms
    autoStep(14);
    while (chassis.isInMotion()) pros::delay(10);  // 14: waitUntilDone
    autoStep(15);
    if (!pinPickup(false, 500, true, false, false)) return;  // 15: pinPickup sensor 500 ms, leave at once
    autoStep(16);
    liftRunLevel(1, false, true, 2000);  // 16: liftToLevel Level2 LIFT (async)
    autoStep(17);
    chassis.moveToPoint(-53.30, -60.30, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 17: moveToPoint (-53.3, -60.3) BWD 700ms
    autoStep(18);
    while (chassis.isInMotion()) pros::delay(10);  // 18: waitUntilDone
    autoStep(19);
    chassis.moveToPoint(-39.60, -48.00, 2100, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 19: moveToPoint (-39.6, -48.0) 2100ms
    autoStep(20);
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    autoStep(21);
    chassis.moveToPoint(-32.30, -48.00, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 21: moveToPoint (-32.3, -48.0) 1500ms
    autoStep(22);
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    autoStep(23);
    liftWaitDone(5000);  // 23: wait for the lift
    autoStep(24);
    shootToGoal(2000);  // 24: shootToGoal (drop at current level, then open claw)
    autoStep(25);
    chassis.moveToPoint(-39.80, -48.10, 1300, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 25: moveToPoint (-39.8, -48.1) BWD 1300ms
    autoStep(26);
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    autoStep(27);
    liftHomeAsync();  // 27: homeLift (async)
    autoStep(28);
    chassis.moveToPoint(-54.20, -60.40, 1850, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 28: moveToPoint (-54.2, -60.4) 1850ms
    autoStep(29);
    while (chassis.isInMotion()) pros::delay(10);  // 29: waitUntilDone
    autoStep(30);
    liftWaitDone(5000);  // 30: wait for the lift
    autoStep(31);
    chassis.moveToPoint(-61.60, -60.40, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 31: moveToPoint (-61.6, -60.4) 1550ms
    autoStep(32);
    while (chassis.isInMotion()) pros::delay(10);  // 32: waitUntilDone
    autoStep(33);
    if (!pinPickup(false, 500, true, false, false)) return;  // 33: pinPickup sensor 500 ms, leave at once
    autoStep(34);
    liftRunLevel(4, false, true, 2000);  // 34: liftToLevel Level5 LIFT (async)
    autoStep(35);
    chassis.moveToPoint(-56.00, -57.50, 650, {.forwards = false, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 35: moveToPoint (-56.0, -57.5) BWD 650ms
    autoStep(36);
    while (chassis.isInMotion()) pros::delay(10);  // 36: waitUntilDone
    autoStep(37);
    chassis.moveToPoint(-40.00, -48.00, 2150, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 37: moveToPoint (-40.0, -48.0) 2150ms
    autoStep(38);
    while (chassis.isInMotion()) pros::delay(10);  // 38: waitUntilDone
    autoStep(39);
    chassis.moveToPoint(-32.30, -48.00, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 39: moveToPoint (-32.3, -48.0) 1500ms
    autoStep(40);
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    autoStep(41);
    liftWaitDone(5000);  // 41: wait for the lift
    autoStep(42);
    shootToGoal(2000);  // 42: shootToGoal (drop at current level, then open claw)
    autoStep(43);
    chassis.moveToPoint(-39.80, -48.10, 1300, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 43: moveToPoint (-39.8, -48.1) BWD 1300ms
    autoStep(44);
    while (chassis.isInMotion()) pros::delay(10);  // 44: waitUntilDone
    autoStep(45);
    liftHomeAsync();  // 45: homeLift (async)
    autoStep(46);
    chassis.moveToPoint(-54.20, -60.40, 1850, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 46: moveToPoint (-54.2, -60.4) 1850ms
    autoStep(47);
    while (chassis.isInMotion()) pros::delay(10);  // 47: waitUntilDone
    autoStep(48);
    liftWaitDone(5000);  // 48: wait for the lift
    autoStep(49);
    chassis.moveToPoint(-61.60, -60.40, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 49: moveToPoint (-61.6, -60.4) 1550ms
    autoStep(50);
    while (chassis.isInMotion()) pros::delay(10);  // 50: waitUntilDone
    autoStep(51);
    if (!pinPickup(false, 500, true, false, false)) return;  // 51: pinPickup sensor 500 ms, leave at once
    autoStep(52);
    liftRunLevel(4, false, true, 2000);  // 52: liftToLevel Level5 LIFT (async)
    autoStep(53);
    chassis.moveToPoint(-56.00, -57.50, 650, {.forwards = false, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 53: moveToPoint (-56.0, -57.5) BWD 650ms
    autoStep(54);
    while (chassis.isInMotion()) pros::delay(10);  // 54: waitUntilDone
    autoStep(55);
    chassis.moveToPoint(-40.00, -48.00, 2150, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 55: moveToPoint (-40.0, -48.0) 2150ms
    autoStep(56);
    while (chassis.isInMotion()) pros::delay(10);  // 56: waitUntilDone
    autoStep(57);
    chassis.moveToPoint(-32.30, -48.00, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 57: moveToPoint (-32.3, -48.0) 1500ms
    autoStep(58);
    while (chassis.isInMotion()) pros::delay(10);  // 58: waitUntilDone
    autoStep(59);
    liftWaitDone(5000);  // 59: wait for the lift
    autoStep(60);
    shootToGoal(2000);  // 60: shootToGoal (drop at current level, then open claw)
    autoStep(61);
    chassis.moveToPoint(-39.80, -48.10, 1300, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 61: moveToPoint (-39.8, -48.1) BWD 1300ms
    autoStep(62);
    while (chassis.isInMotion()) pros::delay(10);  // 62: waitUntilDone
    autoStep(63);
    liftHomeAsync();  // 63: homeLift (async)
    autoStep(64);
    chassis.moveToPoint(-54.20, -60.40, 1850, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 64: moveToPoint (-54.2, -60.4) 1850ms
    autoStep(65);
    while (chassis.isInMotion()) pros::delay(10);  // 65: waitUntilDone
    autoStep(66);
    liftWaitDone(5000);  // 66: wait for the lift
    autoStep(67);
    chassis.moveToPoint(-61.60, -60.40, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 67: moveToPoint (-61.6, -60.4) 1550ms
    autoStep(68);
    while (chassis.isInMotion()) pros::delay(10);  // 68: waitUntilDone
    autoStep(69);
    if (!pinPickup(false, 500, true, false, false)) return;  // 69: pinPickup sensor 500 ms, leave at once
    autoStep(70);
    liftRunLevel(4, false, true, 2000);  // 70: liftToLevel Level5 LIFT (async)
    autoStep(71);
    chassis.moveToPoint(-56.00, -57.50, 650, {.forwards = false, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 71: moveToPoint (-56.0, -57.5) BWD 650ms
    autoStep(72);
    while (chassis.isInMotion()) pros::delay(10);  // 72: waitUntilDone
    autoStep(73);
    chassis.moveToPoint(-40.00, -48.00, 2150, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 73: moveToPoint (-40.0, -48.0) 2150ms
    autoStep(74);
    while (chassis.isInMotion()) pros::delay(10);  // 74: waitUntilDone
    autoStep(75);
    chassis.moveToPoint(-32.30, -48.00, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 75: moveToPoint (-32.3, -48.0) 1500ms
    autoStep(76);
    while (chassis.isInMotion()) pros::delay(10);  // 76: waitUntilDone
    autoStep(77);
    liftWaitDone(5000);  // 77: wait for the lift
    autoStep(78);
    shootToGoal(2000);  // 78: shootToGoal (drop at current level, then open claw)
    autoStep(79);
    chassis.moveToPoint(-39.80, -48.10, 1300, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 79: moveToPoint (-39.8, -48.1) BWD 1300ms
    autoStep(80);
    while (chassis.isInMotion()) pros::delay(10);  // 80: waitUntilDone
    autoStep(81);
    liftHomeAsync();  // 81: homeLift (async)
    autoStep(82);
    chassis.moveToPoint(-54.20, -60.40, 1850, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 82: moveToPoint (-54.2, -60.4) 1850ms
    autoStep(83);
    while (chassis.isInMotion()) pros::delay(10);  // 83: waitUntilDone
    autoStep(84);
    liftWaitDone(5000);  // 84: wait for the lift
    autoStep(85);
    chassis.moveToPoint(-61.60, -60.40, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 85: moveToPoint (-61.6, -60.4) 1550ms
    autoStep(86);
    while (chassis.isInMotion()) pros::delay(10);  // 86: waitUntilDone
    autoStep(87);
    if (!pinPickup(false, 500, true, false, false)) return;  // 87: pinPickup sensor 500 ms, leave at once
    autoStep(88);
    liftRunLevel(4, false, true, 2000);  // 88: liftToLevel Level5 LIFT (async)
    autoStep(89);
    chassis.moveToPoint(-56.00, -57.50, 650, {.forwards = false, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 89: moveToPoint (-56.0, -57.5) BWD 650ms
    autoStep(90);
    while (chassis.isInMotion()) pros::delay(10);  // 90: waitUntilDone
    autoStep(91);
    chassis.moveToPoint(-40.00, -48.00, 2150, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 91: moveToPoint (-40.0, -48.0) 2150ms
    autoStep(92);
    while (chassis.isInMotion()) pros::delay(10);  // 92: waitUntilDone
    autoStep(93);
    chassis.moveToPoint(-32.30, -48.00, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 93: moveToPoint (-32.3, -48.0) 1500ms
    autoStep(94);
    while (chassis.isInMotion()) pros::delay(10);  // 94: waitUntilDone
    autoStep(95);
    liftWaitDone(5000);  // 95: wait for the lift
    autoStep(96);
    shootToGoal(2000);  // 96: shootToGoal (drop at current level, then open claw)
    autoStep(97);
    chassis.moveToPoint(-39.80, -48.10, 1300, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 97: moveToPoint (-39.8, -48.1) BWD 1300ms
    autoStep(98);
    while (chassis.isInMotion()) pros::delay(10);  // 98: waitUntilDone
    autoStep(99);
    liftHomeAsync();  // 99: homeLift (async)
    autoStep(100);
    chassis.moveToPoint(-54.20, -60.40, 1850, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 100: moveToPoint (-54.2, -60.4) 1850ms
    autoStep(101);
    while (chassis.isInMotion()) pros::delay(10);  // 101: waitUntilDone
    autoStep(102);
    liftWaitDone(5000);  // 102: wait for the lift
    autoStep(103);
    chassis.moveToPoint(-61.60, -60.40, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 103: moveToPoint (-61.6, -60.4) 1550ms
    autoStep(104);
    while (chassis.isInMotion()) pros::delay(10);  // 104: waitUntilDone
    autoStep(105);
    if (!pinPickup(false, 500, true, false, false)) return;  // 105: pinPickup sensor 500 ms, leave at once
    autoStep(106);
    liftRunLevel(6, false, true, 2000);  // 106: liftToLevel Level7 LIFT (async)
    autoStep(107);
    chassis.moveToPoint(-56.00, -57.50, 650, {.forwards = false, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 107: moveToPoint (-56.0, -57.5) BWD 650ms
    autoStep(108);
    while (chassis.isInMotion()) pros::delay(10);  // 108: waitUntilDone
    autoStep(109);
    chassis.moveToPoint(-40.00, -48.00, 2150, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 109: moveToPoint (-40.0, -48.0) 2150ms
    autoStep(110);
    while (chassis.isInMotion()) pros::delay(10);  // 110: waitUntilDone
    autoStep(111);
    chassis.moveToPoint(-32.30, -48.00, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 111: moveToPoint (-32.3, -48.0) 1500ms
    autoStep(112);
    while (chassis.isInMotion()) pros::delay(10);  // 112: waitUntilDone
    autoStep(113);
    liftWaitDone(5000);  // 113: wait for the lift
    autoStep(114);
    shootToGoal(2000);  // 114: shootToGoal (drop at current level, then open claw)
    // planner-shoot-end
}
// END planner: auto_30sec_auto

// BEGIN planner: override_30_side  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void override_30_side() {
    chassis.setPose(-36.30, -63.10, 358.90);  // start pose
    // planner-shoot {"kind": "shootAtGoal", "x": -24, "y": -48, "goalSide": "BOTTOM_LEFT", "push": 3.0, "drive": "SMOOTH", "earlyExitRange": 6.0, "isPin": "YES", "shootLevel": "CURRENT", "liftOnWay": "NO", "smoothMotion": true, "timeout": 2000}
    chassis.moveToPose(-29.90, -53.90, 45.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.70, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPose (-29.9, -53.9) hdg 45.0 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    liftRunLevel(0, false, false, 2000);  // 3: liftToLevel Level1 LIFT
    setClawPiston(true);  // 4: claw ON
    // planner-shoot-end
    chassis.moveToPoint(-35.40, -59.30, 750, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 5: moveToPoint (-35.4, -59.3) BWD 750ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    goToPin(-48.00, -48.00, 0, 1750, 127, true, 8.62, 10.00, 40);  // 7: goToPin (-48.0, -48.0) lift Level1 1750ms
    // planner-shoot {"kind": "shootAtGoal", "x": -24, "y": -48, "goalSide": "LEFT", "push": 3.0, "drive": "SMOOTH", "earlyExitRange": 6.0, "isPin": "NO", "shootLevel": "Level2", "liftOnWay": "YES", "smoothMotion": true, "timeout": 2000}
    liftRunLevel(1, false, true, 2000);  // 8: liftToLevel Level2 LIFT (async)
    chassis.moveToPose(-32.30, -48.00, 90.00, 1200, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.65, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 9: moveToPose (-32.3, -48.0) hdg 90.0 1200ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    liftRunLevel(1, false, false, 2000);  // 11: liftToLevel Level2 LIFT
    shootToGoal(2000);  // 12: shootToGoal (drop at current level, then open claw)
    // planner-shoot-end
    chassis.moveToPoint(-48.40, -57.30, 950, {.forwards = false, .maxSpeed = 127, .minSpeed = 100, .earlyExitRange = 2.00});  // 13: moveToPoint (-48.4, -57.3) BWD 950ms
    while (chassis.isInMotion()) pros::delay(10);  // 14: waitUntilDone
    // planner-shoot {"kind": "goToMatchload", "x": -68.0, "y": -59.6, "goalX": -24, "goalY": -48, "goalSide": "LEFT", "cycles": 5, "getPinFromIntake": false, "intakeWaitMs": 1000, "confirmMs": 500, "stopIfNoPin": false, "avoidPins": false, "forwards": true, "lineUpIn": 10.0, "backupIn": 8.0, "backOffIn": 8.0, "smoothMotion": true, "matchSpeed": 127, "goalSpeed": 127, "homeAsync": true, "level": "Level3", "waitLift": "NO", "minSpeed": 0, "maxSpeed": 127, "push": 3.0, "timeout": 2000, "cycleLevels": ["Level4", "Level5", "Level6", "Level7"]}
    chassis.turnToPoint(-49.40, -59.60, 900, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 15: turnToPoint (-49.4, -59.6) 900ms
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    chassis.moveToPoint(-49.40, -59.60, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 17: moveToPoint (-49.4, -59.6) 500ms
    while (chassis.isInMotion()) pros::delay(10);  // 18: waitUntilDone
    chassis.moveToPose(-59.40, -59.60, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 19: moveToPose (-59.4, -59.6) hdg 270.0 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    if (!pinPickup(false, 500, true, false, false)) return;  // 21: pinPickup sensor 500 ms, leave at once
    liftRunLevel(2, false, true, 2000);  // 22: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-51.40, -59.60, 600, {.forwards = false, .maxSpeed = 127, .minSpeed = 30, .earlyExitRange = 3.00});  // 23: moveToPoint (-51.4, -59.6) BWD 600ms
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    chassis.moveToPose(-32.30, -48.00, 90.00, 1550, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.50, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 25: moveToPose (-32.3, -48.0) hdg 90.0 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    liftWaitDone(5000);  // 27: wait for the lift
    shootToGoal(2000);  // 28: shootToGoal (drop at current level, then open claw)
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 29: moveToPoint (-39.6, -48.1) BWD 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 30: waitUntilDone
    liftHomeAsync();  // 31: homeLift (async)
    chassis.turnToPoint(-49.40, -59.60, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 32: turnToPoint (-49.4, -59.6) 850ms
    while (chassis.isInMotion()) pros::delay(10);  // 33: waitUntilDone
    chassis.moveToPoint(-49.40, -59.60, 650, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 34: moveToPoint (-49.4, -59.6) 650ms
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    liftWaitDone(5000);  // 36: wait for the lift
    chassis.moveToPose(-59.40, -59.60, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 37: moveToPose (-59.4, -59.6) hdg 270.0 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 38: waitUntilDone
    if (!pinPickup(false, 500, true, false, false)) return;  // 39: pinPickup sensor 500 ms, leave at once
    liftRunLevel(3, false, true, 2000);  // 40: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-51.40, -59.60, 600, {.forwards = false, .maxSpeed = 127, .minSpeed = 30, .earlyExitRange = 3.00});  // 41: moveToPoint (-51.4, -59.6) BWD 600ms
    while (chassis.isInMotion()) pros::delay(10);  // 42: waitUntilDone
    chassis.moveToPose(-32.30, -48.00, 90.00, 1550, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.65, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 43: moveToPose (-32.3, -48.0) hdg 90.0 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 44: waitUntilDone
    liftWaitDone(5000);  // 45: wait for the lift
    shootToGoal(2000);  // 46: shootToGoal (drop at current level, then open claw)
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 47: moveToPoint (-39.6, -48.1) BWD 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 48: waitUntilDone
    liftHomeAsync();  // 49: homeLift (async)
    chassis.turnToPoint(-49.40, -59.60, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 50: turnToPoint (-49.4, -59.6) 850ms
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    chassis.moveToPoint(-49.40, -59.60, 650, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 52: moveToPoint (-49.4, -59.6) 650ms
    while (chassis.isInMotion()) pros::delay(10);  // 53: waitUntilDone
    liftWaitDone(5000);  // 54: wait for the lift
    chassis.moveToPose(-59.40, -59.60, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 55: moveToPose (-59.4, -59.6) hdg 270.0 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 56: waitUntilDone
    if (!pinPickup(false, 500, true, false, false)) return;  // 57: pinPickup sensor 500 ms, leave at once
    liftRunLevel(4, false, true, 2000);  // 58: liftToLevel Level5 LIFT (async)
    chassis.moveToPoint(-51.40, -59.60, 600, {.forwards = false, .maxSpeed = 127, .minSpeed = 30, .earlyExitRange = 3.00});  // 59: moveToPoint (-51.4, -59.6) BWD 600ms
    while (chassis.isInMotion()) pros::delay(10);  // 60: waitUntilDone
    chassis.moveToPose(-32.30, -48.00, 90.00, 1550, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.65, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 61: moveToPose (-32.3, -48.0) hdg 90.0 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 62: waitUntilDone
    liftWaitDone(5000);  // 63: wait for the lift
    shootToGoal(2000);  // 64: shootToGoal (drop at current level, then open claw)
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 65: moveToPoint (-39.6, -48.1) BWD 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 66: waitUntilDone
    liftHomeAsync();  // 67: homeLift (async)
    chassis.turnToPoint(-49.40, -59.60, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 68: turnToPoint (-49.4, -59.6) 850ms
    while (chassis.isInMotion()) pros::delay(10);  // 69: waitUntilDone
    chassis.moveToPoint(-49.40, -59.60, 650, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 70: moveToPoint (-49.4, -59.6) 650ms
    while (chassis.isInMotion()) pros::delay(10);  // 71: waitUntilDone
    liftWaitDone(5000);  // 72: wait for the lift
    chassis.moveToPose(-59.40, -59.60, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 73: moveToPose (-59.4, -59.6) hdg 270.0 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 74: waitUntilDone
    if (!pinPickup(false, 500, true, false, false)) return;  // 75: pinPickup sensor 500 ms, leave at once
    liftRunLevel(5, false, true, 2000);  // 76: liftToLevel Level6 LIFT (async)
    chassis.moveToPoint(-51.40, -59.60, 600, {.forwards = false, .maxSpeed = 127, .minSpeed = 30, .earlyExitRange = 3.00});  // 77: moveToPoint (-51.4, -59.6) BWD 600ms
    while (chassis.isInMotion()) pros::delay(10);  // 78: waitUntilDone
    chassis.moveToPose(-32.30, -48.00, 90.00, 1550, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.65, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 79: moveToPose (-32.3, -48.0) hdg 90.0 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 80: waitUntilDone
    liftWaitDone(5000);  // 81: wait for the lift
    shootToGoal(2000);  // 82: shootToGoal (drop at current level, then open claw)
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 83: moveToPoint (-39.6, -48.1) BWD 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 84: waitUntilDone
    liftHomeAsync();  // 85: homeLift (async)
    chassis.turnToPoint(-49.40, -59.60, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 86: turnToPoint (-49.4, -59.6) 850ms
    while (chassis.isInMotion()) pros::delay(10);  // 87: waitUntilDone
    chassis.moveToPoint(-49.40, -59.60, 650, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 88: moveToPoint (-49.4, -59.6) 650ms
    while (chassis.isInMotion()) pros::delay(10);  // 89: waitUntilDone
    liftWaitDone(5000);  // 90: wait for the lift
    chassis.moveToPose(-59.40, -59.60, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 91: moveToPose (-59.4, -59.6) hdg 270.0 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 92: waitUntilDone
    if (!pinPickup(false, 500, true, false, false)) return;  // 93: pinPickup sensor 500 ms, leave at once
    liftRunLevel(6, false, true, 2000);  // 94: liftToLevel Level7 LIFT (async)
    chassis.moveToPoint(-51.40, -59.60, 600, {.forwards = false, .maxSpeed = 127, .minSpeed = 30, .earlyExitRange = 3.00});  // 95: moveToPoint (-51.4, -59.6) BWD 600ms
    while (chassis.isInMotion()) pros::delay(10);  // 96: waitUntilDone
    chassis.moveToPose(-32.30, -48.00, 90.00, 1550, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.50, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 97: moveToPose (-32.3, -48.0) hdg 90.0 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 98: waitUntilDone
    liftWaitDone(5000);  // 99: wait for the lift
    shootToGoal(2000);  // 100: shootToGoal (drop at current level, then open claw)
    // planner-shoot-end
}
// END planner: override_30_side

// BEGIN planner: skills  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void skills() {
    chassis.setPose(-36.00, -63.40, 358.90);  // start pose
    // planner-shoot {"kind": "shootAtGoal", "x": -24, "y": -48, "goalSide": "BOTTOM_LEFT", "push": 3.0, "drive": "SMOOTH", "earlyExitRange": 6.0, "isPin": "YES", "shootLevel": "CURRENT", "liftOnWay": "NO", "smoothMotion": true, "timeout": 2000}
    chassis.moveToPose(-29.90, -53.90, 45.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.70, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPose (-29.9, -53.9) hdg 45.0 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    liftRunLevel(0, false, false, 2000);  // 3: liftToLevel Level1 LIFT
    setClawPiston(true);  // 4: claw ON
    // planner-shoot-end
    chassis.moveToPoint(-34.27, -58.22, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 5: moveToPoint (-34.3, -58.2) BWD 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    goToPin(-48.00, -48.00, 0, 1750, 127, true, 8.62, 10.00, 40);  // 7: goToPin (-48.0, -48.0) lift Level1 1750ms
    // planner-shoot {"kind": "shootAtGoal", "x": -24, "y": -48, "goalSide": "LEFT", "push": 3.0, "drive": "SMOOTH", "earlyExitRange": 6.0, "isPin": "NO", "shootLevel": "Level2", "liftOnWay": "YES", "smoothMotion": true, "timeout": 2000}
    liftRunLevel(1, false, true, 2000);  // 8: liftToLevel Level2 LIFT (async)
    chassis.moveToPose(-32.30, -48.00, 90.00, 1200, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.70, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 9: moveToPose (-32.3, -48.0) hdg 90.0 1200ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    liftRunLevel(1, false, false, 2000);  // 11: liftToLevel Level2 LIFT
    shootToGoal(2000);  // 12: shootToGoal (drop at current level, then open claw)
    // planner-shoot-end
}
// END planner: skills

// BEGIN planner: updated  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void updated() {
    chassis.setPose(-0.40, -57.20, 0.00);  // start pose
    liftRunLevel(1, false, true, 2000);  // 1: liftToLevel Level2 LIFT (async)
    chassis.moveToPoint(-0.40, -62.70, 1300, {.forwards = false, .maxSpeed = 127, .minSpeed = 127, .earlyExitRange = 1.00});  // 2: moveToPoint (-0.4, -62.7) BWD 1300ms
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    chassis.moveToPoint(-0.40, -55.10, 700, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 4: moveToPoint (-0.4, -55.1) 700ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    chassis.turnToHeading(313.67, 1050, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 3.00});  // 6: turnToHeading hdg 313.7 1050ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    chassis.moveToPoint(-16.90, -48.80, 800, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 8: moveToPoint (-16.9, -48.8) 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 9: waitUntilDone
    chassis.turnToHeading(271.70, 1150, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 3.00});  // 10: turnToHeading hdg 271.7 1150ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    chassis.moveToPoint(-16.50, -48.80, 1350, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 0.00});  // 12: moveToPoint (-16.5, -48.8) 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    liftRunLevel(0, false, false, 2000);  // 14: liftToLevel Level1 LIFT
    setClawPiston(true);  // 15: claw ON
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    chassis.moveToPoint(-1.60, -59.90, 1800, {.forwards = false, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 0.00});  // 17: moveToPoint (-1.6, -59.9) BWD 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 18: waitUntilDone
    chassis.turnToHeading(269.43, 1500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 0.00});  // 19: turnToHeading hdg 269.4 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    chassis.moveToPoint(-57.50, -60.70, 2900, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 0.00});  // 21: moveToPoint (-57.5, -60.7) 2900ms
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    setClawPiston(false);  // 23: claw OFF
    liftRunLevel(1, false, true, 2000);  // 24: liftToLevel Level2 LIFT (async)
    chassis.turnToHeading(68.17, 2100, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 0.00});  // 25: turnToHeading hdg 68.2 2100ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    chassis.turnToHeading(93.17, 950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 27: turnToHeading hdg 93.2 950ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    chassis.moveToPoint(-30.90, -50.60, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 50, .earlyExitRange = 0.00});  // 29: moveToPoint (-30.9, -50.6) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 30: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 31: liftToLevel Level2 DROP
}
// END planner: updated

// BEGIN planner: etonasiguro  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void etonasiguro() {
    chassis.setPose(0.40, -57.50, 0.10);  // start pose
    liftRunLevel(1, false, true, 2000);  // 1: liftToLevel Level2 LIFT (async)
    chassis.moveToPoint(0.40, -63.30, 1300, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 2: moveToPoint (0.4, -63.3) BWD 1300ms
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    chassis.moveToPoint(0.40, -47.70, 1550, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 4: moveToPoint (0.4, -47.7) 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    chassis.turnToHeading(270.00, 1700, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 6: turnToHeading hdg 270.0 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    chassis.moveToPoint(-15.20, -47.40, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 8: moveToPoint (-15.2, -47.4) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 9: waitUntilDone
    liftRunLevel(0, false, false, 2000);  // 10: liftToLevel Level1 LIFT
    setClawPiston(true);  // 11: claw ON
}
// END planner: etonasiguro

// BEGIN planner: auto_30sec  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void auto_30sec() {
    chassis.setPose(-35.70, -63.00, 0.00);  // start pose
    liftRunLevel(1, false, true, 2000);  // 1: liftToLevel Level2 LIFT (async)
    chassis.swingToHeading(37.10, lemlib::DriveSide::RIGHT, 1150, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 80, .earlyExitRange = 2.00});  // 2: swingToHeading hdg 37.1 RIGHT 1150ms
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    chassis.moveToPoint(-28.60, -52.10, 1300, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 4: moveToPoint (-28.6, -52.1) 1300ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    liftRunLevel(0, false, false, 2000);  // 6: liftToLevel Level1 LIFT
    setClawPiston(true);  // 7: claw ON
    chassis.moveToPoint(-34.30, -58.30, 1250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 8: moveToPoint (-34.3, -58.3) BWD 1250ms
    while (chassis.isInMotion()) pros::delay(10);  // 9: waitUntilDone
    chassis.turnToHeading(307.40, 1650, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 10: turnToHeading hdg 307.4 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    moveToPointDecel(-38.40, -56.40, 1150, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00}, 2.00, 40);  // 12: moveToPoint (-38.4, -56.4) 1150ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    setClawPiston(false);  // 14: claw OFF
    liftRunLevel(1, false, true, 2000);  // 15: liftToLevel Level2 LIFT (async)
    chassis.swingToHeading(1.80, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 16: swingToHeading hdg 1.8 RIGHT 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 17: waitUntilDone
    chassis.turnToHeading(82.16, 1650, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 18: turnToHeading hdg 82.2 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    chassis.moveToPoint(-31.00, -48.50, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 20: moveToPoint (-31.0, -48.5) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 22: liftToLevel Level2 DROP
}
// END planner: auto_30sec

// BEGIN planner: etonaaaa  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void etonaaaa() {
    chassis.setPose(-35.70, -60.30, 46.00);  // start pose
    // planner-shoot {"kind": "goToMatchload", "matchTimeout": 0, "goalTimeout": 0, "x": -62.2, "y": -59.9, "goalX": -24, "goalY": -48, "goalSide": "LEFT", "cycles": 1, "getPinFromIntake": false, "intakeWaitMs": 1000, "confirmMs": 500, "stopIfNoPin": false, "avoidPins": false, "forwards": true, "lineUpIn": 10.0, "backupIn": 8.0, "backOffIn": 8.0, "smoothMotion": true, "matchSpeed": 127, "goalSpeed": 127, "homeAsync": false, "level": "Level2", "waitLift": "NO", "minSpeed": 0, "maxSpeed": 127, "push": 3.0, "timeout": 2000}
    setClawPiston(true);  // 1: claw ON
    chassis.moveToPoint(-40.20, -59.90, 500, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 2: moveToPoint (-40.2, -59.9) 500ms
    while (chassis.isInMotion()) pros::delay(10);  // 3: waitUntilDone
    chassis.moveToPoint(-53.60, -59.90, 2350, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 4: moveToPoint (-53.6, -59.9) 2350ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    if (!pinPickup(false, 500, true, false)) return;  // 6: pinPickup sensor 500 ms
    liftRunLevel(1, false, true, 2000);  // 7: liftToLevel Level2 LIFT (async)
    chassis.moveToPoint(-47.50, -60.00, 500, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 8: moveToPoint (-47.5, -60.0) BWD 500ms
    while (chassis.isInMotion()) pros::delay(10);  // 9: waitUntilDone
    chassis.moveToPoint(-38.10, -48.00, 1800, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 10: moveToPoint (-38.1, -48.0) 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    chassis.moveToPoint(-32.30, -48.00, 1600, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 12: moveToPoint (-32.3, -48.0) 1600ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    liftWaitDone(5000);  // 14: wait for the lift
    shootToGoal(2000);  // 15: shootToGoal (drop at current level, then open claw)
    // planner-shoot-end
}
// END planner: etonaaaa

// BEGIN planner: hapon  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void hapon() {
    chassis.setPose(-34.80, -58.30, 48.40);  // start pose
    chassis.moveToPoint(-28.00, -51.80, 800, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPoint (-28.0, -51.8) 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    chassis.moveToPoint(-35.10, -58.60, 1000, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 4: moveToPoint (-35.1, -58.6) BWD 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    goToPin(-48.00, -48.00, 1, 2900, 100, true, 11.50, 10.00, 40);  // 6: goToPin (-48.0, -48.0) lift Level2 2900ms
    chassis.turnToPoint(-34.80, -48.20, 2450, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 7: turnToPoint (-34.8, -48.2) 2450ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    chassis.moveToPoint(-29.90, -50.10, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 9: moveToPoint (-29.9, -50.1) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 11: liftToLevel Level2 DROP
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    liftHomeAsync();  // 13: homeLift (async)
    chassis.moveToPoint(-45.20, -57.50, 1750, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 14: moveToPoint (-45.2, -57.5) BWD 1750ms
    while (chassis.isInMotion()) pros::delay(10);  // 15: waitUntilDone
    chassis.turnToHeading(270.30, 2100, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 16: turnToHeading hdg 270.3 2100ms
    while (chassis.isInMotion()) pros::delay(10);  // 17: waitUntilDone
    chassis.moveToPoint(-58.00, -59.30, 1650, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 18: moveToPoint (-58.0, -59.3) 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    chassis.turnToHeading(267.90, 1300, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 20: turnToHeading hdg 267.9 1300ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    setClawPiston(false);  // 22: claw OFF
    liftRunLevel(2, false, true, 2000);  // 23: liftToLevel Level3 LIFT (async)
    swingToHeading(91.10, lemlib::DriveSide::RIGHT, 2200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 24: swingToHeading hdg 91.1 RIGHT BWD 2200ms
    while (chassis.isInMotion()) pros::delay(10);  // 25: waitUntilDone
    chassis.turnToHeading(87.50, 1150, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 26: turnToHeading hdg 87.5 1150ms
    while (chassis.isInMotion()) pros::delay(10);  // 27: waitUntilDone
    chassis.moveToPoint(-31.60, -48.00, 2100, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 28: moveToPoint (-31.6, -48.0) 2100ms
    while (chassis.isInMotion()) pros::delay(10);  // 29: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 30: liftToLevel Level3 DROP
    liftHomeAsync();  // 31: homeLift (async)
    chassis.moveToPoint(-47.70, -58.30, 1900, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 32: moveToPoint (-47.7, -58.3) BWD 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 33: waitUntilDone
    chassis.turnToHeading(264.24, 2200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 34: turnToHeading hdg 264.2 2200ms
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    chassis.moveToPoint(-57.80, -60.10, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 36: moveToPoint (-57.8, -60.1) 1450ms
    setClawPiston(false);  // 37: claw OFF
    while (chassis.isInMotion()) pros::delay(10);  // 38: waitUntilDone
    liftRunLevel(3, false, true, 2000);  // 39: liftToLevel Level4 LIFT (async)
    swingToHeading(89.90, lemlib::DriveSide::RIGHT, 2200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 40: swingToHeading hdg 89.9 RIGHT BWD 2200ms
    while (chassis.isInMotion()) pros::delay(10);  // 41: waitUntilDone
    chassis.moveToPoint(-30.70, -48.00, 2100, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 42: moveToPoint (-30.7, -48.0) 2100ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 44: liftToLevel Level4 DROP
    liftHomeAsync();  // 45: homeLift (async)
    moveToPointHard(-46.40, -59.30, 2150, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 46: moveToPoint (-46.4, -59.3) BWD 2150ms
    while (chassis.isInMotion()) pros::delay(10);  // 47: waitUntilDone
    chassis.turnToHeading(256.85, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 48: turnToHeading hdg 256.9 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 49: waitUntilDone
    moveToPointHard(-57.00, -60.10, 1700, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 50: moveToPoint (-57.0, -60.1) 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    setClawPiston(false);  // 52: claw OFF
    liftRunLevel(4, false, true, 2000);  // 53: liftToLevel Level5 LIFT (async)
    swingToHeading(92.70, lemlib::DriveSide::RIGHT, 2600, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 80, .minSpeed = 60, .earlyExitRange = 6.00});  // 54: swingToHeading hdg 92.7 RIGHT BWD 2600ms
    while (chassis.isInMotion()) pros::delay(10);  // 55: waitUntilDone
    pros::delay(500);  // 56: wait 500 ms
    moveToPointHard(-28.70, -48.50, 2350, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 57: moveToPoint (-28.7, -48.5) 2350ms
    while (chassis.isInMotion()) pros::delay(10);  // 58: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 59: liftToLevel Level5 DROP
}
// END planner: hapon

// No auton selector - only one autonomous routine.
void runAutonomous() {
    etonaaaa();
}

