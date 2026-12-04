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
    chassis.moveToPoint(-46.40, -59.30, 2150, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 46: moveToPoint (-46.4, -59.3) BWD 2150ms
    while (chassis.isInMotion()) pros::delay(10);  // 47: waitUntilDone
    chassis.turnToHeading(256.85, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 48: turnToHeading hdg 256.9 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 49: waitUntilDone
    chassis.moveToPoint(-57.00, -60.80, 1700, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 50: moveToPoint (-57.0, -60.8) 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    setClawPiston(false);  // 52: claw OFF
    liftRunLevel(4, false, true, 2000);  // 53: liftToLevel Level5 LIFT (async)
    swingToHeading(90.00, lemlib::DriveSide::RIGHT, 2600, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 80, .minSpeed = 60, .earlyExitRange = 6.00});  // 54: swingToHeading hdg 90.0 RIGHT BWD 2600ms
    while (chassis.isInMotion()) pros::delay(10);  // 55: waitUntilDone
    pros::delay(500);  // 56: wait 500 ms
    chassis.moveToPoint(-28.70, -48.50, 2350, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 57: moveToPoint (-28.7, -48.5) 2350ms
    while (chassis.isInMotion()) pros::delay(10);  // 58: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 59: liftToLevel Level5 DROP
}
// END planner: hapon

// BEGIN planner: hapon_copy  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void hapon_copy() {
    chassis.setPose(-34.80, -58.30, 48.40);  // start pose
    chassis.moveToPoint(-28.00, -51.80, 800, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPoint (-28.0, -51.8) 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    chassis.moveToPoint(-36.20, -60.00, 1000, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 4: moveToPoint (-36.2, -60.0) BWD 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3300, 100, true, 8.00, 10.00, 40);  // 6: goToPin (-48.0, -48.0) lift Level2 3300ms
    chassis.turnToPoint(-34.80, -48.20, 2450, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 3.00});  // 7: turnToPoint (-34.8, -48.2) 2450ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    chassis.moveToPoint(-29.90, -50.10, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 9: moveToPoint (-29.9, -50.1) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 11: liftToLevel Level2 DROP
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    liftHomeAsync();  // 13: homeLift (async)
    chassis.moveToPoint(-45.20, -59.40, 2000, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 14: moveToPoint (-45.2, -59.4) BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 15: waitUntilDone
    chassis.turnToHeading(264.50, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 16: turnToHeading hdg 264.5 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 17: waitUntilDone
    driveUntilStall(-57.70, -60.40, 271.00, true, 60, 2000);  // 18: stallReset to wall -> (-57.7, -60.4) hdg 271.0 speed 60 2000ms
    chassis.turnToHeading(229.23, 1450, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 19: turnToHeading hdg 229.2 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    chassis.moveToPoint(-44.70, -50.10, 1950, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 21: moveToPoint (-44.7, -50.1) BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    chassis.turnToHeading(70.95, 2050, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 23: turnToHeading hdg 71.0 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    chassis.moveToPoint(-32.10, -48.50, 1800, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 25: moveToPoint (-32.1, -48.5) 1800ms
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 27: liftToLevel Level2 DROP
}
// END planner: hapon_copy

// BEGIN planner: dec3  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void dec3() {
    chassis.setPose(-33.90, -57.80, 44.80);  // start pose
    driveUntilStall(-30.20, -54.20, 44.80, true, 60, 2000, 100);  // 1: stallReset to wall -> (-30.2, -54.2) hdg 44.8 speed 60>100 2000ms
    setClawPiston(true);  // 2: claw ON
    chassis.moveToPoint(-36.50, -59.70, 1700, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 3: moveToPoint (-36.5, -59.7) BWD 1700ms
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    goToPin(-48.00, -48.00, 1, 2700, 127, true, 10.50, 11.50, 40);  // 5: goToPin (-48.0, -48.0) lift Level2 2700ms
    chassis.moveToPoint(-48.00, -48.50, 1050, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 6: moveToPoint (-48.0, -48.5) 1050ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    chassis.turnToHeading(85.36, 2500, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 8: turnToHeading hdg 85.4 2500ms
    while (chassis.isInMotion()) pros::delay(10);  // 9: waitUntilDone
    driveUntilStall(-33.10, -47.20, 89.70, true, 60, 2000, 30);  // 10: stallReset to wall -> (-33.1, -47.2) hdg 89.7 speed 60>30 2000ms
    liftRunLevel(1, true, false, 2000);  // 11: liftToLevel Level2 DROP
    homeLift(true);  // 12: homeLift
    chassis.moveToPoint(-47.10, -59.40, 1900, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 13: moveToPoint (-47.1, -59.4) BWD 1900ms
    while (chassis.isInMotion()) pros::delay(10);  // 14: waitUntilDone
    chassis.turnToHeading(266.00, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 15: turnToHeading hdg 266.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 60, 2000, 30);  // 17: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 60>30 2000ms
    setClawPiston(false);  // 18: claw OFF
}
// END planner: dec3

// BEGIN planner: etonatalagapromise  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void etonatalagapromise() {
    chassis.setPose(-33.90, -57.80, 44.80);  // start pose
    driveUntilStall(-30.20, -54.20, 44.80, true, 100, 2000, 80);  // 1: stallReset to wall -> (-30.2, -54.2) hdg 44.8 speed 100>80 2000ms
    setClawPiston(true);  // 2: claw ON
    swingToHeading(348.20, lemlib::DriveSide::RIGHT, 1200, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 3: swingToHeading hdg 348.2 RIGHT BWD 1200ms
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    goToPin(-48.00, -48.00, 0, 2750, 127, true, 11.00, 10.00, 40);  // 5: goToPin (-48.0, -48.0) lift Level1 2750ms
}
// END planner: etonatalagapromise

// BEGIN planner: nicolas  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void nicolas() {
    chassis.setPose(-33.90, -57.80, 44.80);  // start pose
    chassis.moveToPoint(-29.70, -53.90, 1350, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 1: moveToPoint (-29.7, -53.9) 1350ms
    setClawPiston(true);  // 2: claw ON
    driveStraight(-5.00, 1500, 100);  // 3: driveStraight 5 in BWD speed 100 1500ms
    goToPin(-48.00, -48.00, 1, 2900, 127, true, 11.00, 10.00, 40);  // 4: goToPin (-48.0, -48.0) lift Level2 2900ms
    swingToHeading(0.40, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 5: swingToHeading hdg 0.4 RIGHT 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    chassis.turnToHeading(91.60, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 7: turnToHeading hdg 91.6 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    driveStraight(23.00, 1500, 127);  // 9: driveStraight 23 in speed 127 1500ms
    liftRunLevel(1, true, false, 2000);  // 10: liftToLevel Level2 DROP
    liftHomeAsync();  // 11: homeLift (async)
    chassis.moveToPoint(-49.30, -61.00, 2250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 12: moveToPoint (-49.3, -61.0) BWD 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    chassis.turnToHeading(266.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 14: turnToHeading hdg 266.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 15: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 60, 2000, 30, 150, 10);  // 16: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 17: claw OFF
    liftRunLevel(2, false, true, 2000);  // 18: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-37.70, -49.00, 1950, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 19: moveToPoint (-37.7, -49.0) BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    chassis.turnToHeading(89.30, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 21: turnToHeading hdg 89.3 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    chassis.moveToPoint(-30.90, -47.80, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 23: moveToPoint (-30.9, -47.8) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 25: liftToLevel Level2 DROP
    liftHomeAsync();  // 26: homeLift (async)
    chassis.moveToPoint(-49.30, -61.00, 2250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 27: moveToPoint (-49.3, -61.0) BWD 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    chassis.turnToHeading(266.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 29: turnToHeading hdg 266.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 30: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 60, 2000, 30, 150, 10);  // 31: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 32: claw OFF
    liftRunLevel(2, false, true, 2000);  // 33: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-37.70, -49.00, 1950, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 34: moveToPoint (-37.7, -49.0) BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    chassis.turnToHeading(89.30, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 36: turnToHeading hdg 89.3 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 37: waitUntilDone
    chassis.moveToPoint(-30.90, -47.80, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 38: moveToPoint (-30.9, -47.8) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 39: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 40: liftToLevel Level3 DROP
}
// END planner: nicolas

// BEGIN planner: debi  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void debi() {
    chassis.setPose(-33.90, -57.80, 44.80);  // start pose
    chassis.moveToPoint(-29.70, -53.90, 1350, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 1: moveToPoint (-29.7, -53.9) 1350ms
    setClawPiston(true);  // 2: claw ON
    driveStraight(-5.00, 1500, 100);  // 3: driveStraight 5 in BWD speed 100 1500ms
    goToPin(-48.00, -48.00, 1, 2900, 127, true, 11.00, 10.00, 40);  // 4: goToPin (-48.0, -48.0) lift Level2 2900ms
    swingToHeading(0.40, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 5: swingToHeading hdg 0.4 RIGHT 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    chassis.turnToHeading(91.60, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 7: turnToHeading hdg 91.6 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    driveStraight(23.00, 1500, 127);  // 9: driveStraight 23 in speed 127 1500ms
    liftRunLevel(1, true, false, 2000);  // 10: liftToLevel Level2 DROP
    liftHomeAsync();  // 11: homeLift (async)
    chassis.moveToPoint(-49.30, -61.00, 2250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 12: moveToPoint (-49.3, -61.0) BWD 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    chassis.turnToHeading(266.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 14: turnToHeading hdg 266.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 15: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 60, 2000, 30, 150, 10);  // 16: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 17: claw OFF
    liftRunLevel(2, false, true, 2000);  // 18: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-37.70, -49.00, 1950, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 19: moveToPoint (-37.7, -49.0) BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    chassis.turnToHeading(89.30, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 21: turnToHeading hdg 89.3 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    chassis.moveToPoint(-30.90, -47.80, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 23: moveToPoint (-30.9, -47.8) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 25: liftToLevel Level2 DROP
    liftHomeAsync();  // 26: homeLift (async)
    chassis.moveToPoint(-49.30, -61.00, 2250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 27: moveToPoint (-49.3, -61.0) BWD 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    chassis.turnToHeading(266.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 29: turnToHeading hdg 266.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 30: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 60, 2000, 30, 150, 10);  // 31: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 32: claw OFF
    liftRunLevel(2, false, true, 2000);  // 33: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-37.70, -49.00, 1950, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 34: moveToPoint (-37.7, -49.0) BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    chassis.turnToHeading(89.30, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 36: turnToHeading hdg 89.3 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 37: waitUntilDone
    chassis.moveToPoint(-30.90, -47.80, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 38: moveToPoint (-30.9, -47.8) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 39: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 40: liftToLevel Level3 DROP
    liftHomeAsync();  // 41: homeLift (async)
    chassis.moveToPoint(-49.30, -61.00, 2250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 42: moveToPoint (-49.3, -61.0) BWD 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    chassis.turnToHeading(266.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 44: turnToHeading hdg 266.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 45: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 60, 2000, 30, 150, 10);  // 46: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 47: claw OFF
    liftRunLevel(3, false, true, 2000);  // 48: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-37.70, -49.00, 1950, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 49: moveToPoint (-37.7, -49.0) BWD 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 50: waitUntilDone
    chassis.turnToHeading(89.30, 1950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 51: turnToHeading hdg 89.3 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 52: waitUntilDone
    chassis.moveToPoint(-30.90, -47.80, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 53: moveToPoint (-30.9, -47.8) 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 54: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 55: liftToLevel Level4 DROP
}
// END planner: debi

// BEGIN planner: jayson  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void jayson() {
    chassis.setPose(-33.90, -57.80, 44.80);  // start pose
    chassis.moveToPoint(-29.70, -53.90, 1250, {.forwards = true, .maxSpeed = 127, .minSpeed = 127, .earlyExitRange = 0.00});  // 1: moveToPoint (-29.7, -53.9) 1250ms
    setClawPiston(true);  // 2: claw ON
    driveStraight(-5.00, 1500, 100);  // 3: driveStraight 5 in BWD speed 100 1500ms
    goToPin(-48.00, -48.00, 1, 2900, 127, true, 11.00, 10.00, 40);  // 4: goToPin (-48.0, -48.0) lift Level2 2900ms
    swingToHeading(0.40, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 5: swingToHeading hdg 0.4 RIGHT 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    chassis.turnToHeading(91.60, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 7: turnToHeading hdg 91.6 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    driveStraight(23.00, 1500, 127);  // 9: driveStraight 23 in speed 127 1500ms
    liftRunLevel(1, true, false, 2000);  // 10: liftToLevel Level2 DROP
    liftHomeAsync();  // 11: homeLift (async)
    chassis.moveToPoint(-49.30, -61.00, 2250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 12: moveToPoint (-49.3, -61.0) BWD 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 13: waitUntilDone
    chassis.turnToHeading(266.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 14: turnToHeading hdg 266.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 15: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 127, 2000, 100, 400, 10);  // 16: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 127>100 stall<10rpm/400ms 2000ms
    setClawPiston(false);  // 17: claw OFF
    chassis.moveToPoint(-49.00, -60.70, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 18: moveToPoint (-49.0, -60.7) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 19: waitUntilDone
    liftRunLevel(2, false, true, 2000);  // 20: liftToLevel Level3 LIFT (async)
    swingToHeading(92.20, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 21: swingToHeading hdg 92.2 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    pros::delay(500);  // 23: wait 500 ms
    chassis.turnToHeading(87.65, 950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 24: turnToHeading hdg 87.7 950ms
    while (chassis.isInMotion()) pros::delay(10);  // 25: waitUntilDone
    chassis.moveToPoint(-29.70, -49.00, 1950, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 26: moveToPoint (-29.7, -49.0) 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 27: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 28: liftToLevel Level3 DROP
    liftHomeAsync();  // 29: homeLift (async)
    chassis.moveToPoint(-49.30, -61.00, 2250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 30: moveToPoint (-49.3, -61.0) BWD 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 31: waitUntilDone
    chassis.turnToHeading(266.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 32: turnToHeading hdg 266.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 33: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 127, 2000, 100, 400, 10);  // 34: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 127>100 stall<10rpm/400ms 2000ms
    setClawPiston(false);  // 35: claw OFF
    chassis.moveToPoint(-49.00, -60.70, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 36: moveToPoint (-49.0, -60.7) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 37: waitUntilDone
    liftRunLevel(3, false, true, 2000);  // 38: liftToLevel Level4 LIFT (async)
    swingToHeading(92.20, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 39: swingToHeading hdg 92.2 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    pros::delay(500);  // 41: wait 500 ms
    chassis.turnToHeading(87.65, 950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 42: turnToHeading hdg 87.7 950ms
    while (chassis.isInMotion()) pros::delay(10);  // 43: waitUntilDone
    chassis.moveToPoint(-29.70, -49.00, 1950, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 44: moveToPoint (-29.7, -49.0) 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 45: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 46: liftToLevel Level4 DROP
    liftHomeAsync();  // 47: homeLift (async)
    chassis.moveToPoint(-49.30, -61.00, 2250, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 48: moveToPoint (-49.3, -61.0) BWD 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 49: waitUntilDone
    chassis.turnToHeading(266.80, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 50: turnToHeading hdg 266.8 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    driveUntilStall(-56.30, -60.80, 269.70, true, 127, 2000, 100, 400, 10);  // 52: stallReset to wall -> (-56.3, -60.8) hdg 269.7 speed 127>100 stall<10rpm/400ms 2000ms
    setClawPiston(false);  // 53: claw OFF
    chassis.moveToPoint(-49.00, -60.70, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 0.00});  // 54: moveToPoint (-49.0, -60.7) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 55: waitUntilDone
    liftRunLevel(4, false, true, 2000);  // 56: liftToLevel Level5 LIFT (async)
    swingToHeading(92.20, lemlib::DriveSide::RIGHT, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 57: swingToHeading hdg 92.2 RIGHT BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 58: waitUntilDone
    pros::delay(500);  // 59: wait 500 ms
    chassis.turnToHeading(87.65, 950, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 60: turnToHeading hdg 87.7 950ms
    while (chassis.isInMotion()) pros::delay(10);  // 61: waitUntilDone
    chassis.moveToPoint(-29.70, -49.00, 1950, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 62: moveToPoint (-29.7, -49.0) 1950ms
    while (chassis.isInMotion()) pros::delay(10);  // 63: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 64: liftToLevel Level5 DROP
}
// END planner: jayson

// BEGIN planner: test  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void test() {
    chassis.setPose(-33.90, -57.80, 44.80);  // start pose
}
// END planner: test

// BEGIN planner: auto_22inch  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void auto_22inch() {
    chassis.setPose(-33.90, -57.80, 44.80);  // start pose
}
// END planner: auto_22inch

// BEGIN planner: kagabiginawa  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void kagabiginawa() {
    chassis.setPose(-33.90, -58.50, 40.30);  // start pose
    chassis.moveToPoint(-29.40, -53.30, 800, {.forwards = true, .maxSpeed = 100, .minSpeed = 30, .earlyExitRange = 0.00});  // 1: moveToPoint (-29.4, -53.3) 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    chassis.moveToPoint(-34.00, -58.50, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 30, .earlyExitRange = 0.00});  // 4: moveToPoint (-34.0, -58.5) BWD 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3250, 127, true, 8.62, 10.00, 40);  // 6: goToPin (-48.0, -48.0) lift Level2 3250ms
    swingToHeading(0.60, lemlib::DriveSide::RIGHT, 1450, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 80, .minSpeed = 20, .earlyExitRange = 0.00});  // 7: swingToHeading hdg 0.6 RIGHT 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    chassis.turnToHeading(81.40, 2050, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 55, .earlyExitRange = 2.00});  // 9: turnToHeading hdg 81.4 2050ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    chassis.moveToPoint(-30.60, -47.80, 1650, {.forwards = true, .maxSpeed = 80, .minSpeed = 0, .earlyExitRange = 0.00});  // 11: moveToPoint (-30.6, -47.8) 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 13: liftToLevel Level2 DROP
    liftHomeAsync();  // 14: homeLift (async)
    swingToHeading(300.80, lemlib::DriveSide::RIGHT, 3250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 60, .minSpeed = 0, .earlyExitRange = 2.00});  // 15: swingToHeading hdg 300.8 RIGHT BWD 3250ms
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    driveUntilStall(-57.50, -62.10, 270.60, true, 60, 2000, 30, 150, 10);  // 17: stallReset to wall -> (-57.5, -62.1) hdg 270.6 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 18: claw OFF
    liftRunLevel(1, false, true, 2000);  // 19: liftToLevel Level2 LIFT (async)
    chassis.moveToPoint(-38.90, -61.90, 2000, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 7.00});  // 20: moveToPoint (-38.9, -61.9) BWD 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    swingToHeading(89.70, lemlib::DriveSide::RIGHT, 3600, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 60, .minSpeed = 0, .earlyExitRange = 2.00});  // 22: swingToHeading hdg 89.7 RIGHT BWD 3600ms
    while (chassis.isInMotion()) pros::delay(10);  // 23: waitUntilDone
    chassis.turnToHeading(85.04, 1000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 24: turnToHeading hdg 85.0 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 25: waitUntilDone
    chassis.moveToPoint(-32.80, -49.30, 1450, {.forwards = true, .maxSpeed = 80, .minSpeed = 0, .earlyExitRange = 0.00});  // 26: moveToPoint (-32.8, -49.3) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 27: waitUntilDone
}
// END planner: kagabiginawa

// BEGIN planner: ryan  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void ryan() {
    chassis.setPose(-58.40, -34.60, 41.00);  // start pose
    chassis.moveToPoint(-53.00, -28.80, 800, {.forwards = true, .maxSpeed = 127, .minSpeed = 127, .earlyExitRange = 0.00});  // 1: moveToPoint (-53.0, -28.8) 800ms
    setClawPiston(true);  // 2: claw ON
    chassis.moveToPoint(-58.50, -34.90, 1400, {.forwards = false, .maxSpeed = 100, .minSpeed = 60, .earlyExitRange = 5.00});  // 3: moveToPoint (-58.5, -34.9) BWD 1400ms
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3250, 127, true, 8.67, 10.00, 40);  // 5: goToPin (-48.0, -48.0) lift Level2 3250ms
    swingToHeading(121.70, lemlib::DriveSide::LEFT, 1000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 2.00});  // 6: swingToHeading hdg 121.7 LEFT 1000ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    chassis.turnToHeading(3.37, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 8: turnToHeading hdg 3.4 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 9: waitUntilDone
    chassis.moveToPoint(-48.40, -32.00, 1350, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 10: moveToPoint (-48.4, -32.0) 1350ms
    while (chassis.isInMotion()) pros::delay(10);  // 11: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 12: liftToLevel Level2 DROP
}
// END planner: ryan

// BEGIN planner: iiyaknako  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void iiyaknako() {
    chassis.setPose(-58.40, -34.60, 43.10);  // start pose
    chassis.moveToPoint(-53.00, -29.70, 800, {.forwards = true, .maxSpeed = 127, .minSpeed = 100, .earlyExitRange = 1.00});  // 1: moveToPoint (-53.0, -29.7) 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    chassis.moveToPoint(-57.90, -34.60, 500, {.forwards = false, .maxSpeed = 70, .minSpeed = 40, .earlyExitRange = 10.00});  // 4: moveToPoint (-57.9, -34.6) BWD 500ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    chassis.turnToHeading(147.40, 2250, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 100, .earlyExitRange = 4.00});  // 6: turnToHeading hdg 147.4 2250ms
    while (chassis.isInMotion()) pros::delay(10);  // 7: waitUntilDone
    driveStraight(14.00, 1500, 50);  // 8: driveStraight 14 in speed 50 1500ms
    setClawPiston(false);  // 9: claw OFF
}
// END planner: iiyaknako

// BEGIN planner: wag_galawin  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void wag_galawin() {
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
    chassis.moveToPoint(-53.60, -30.00, 800, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPoint (-53.6, -30.0) 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    chassis.moveToPoint(-58.20, -34.60, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 100, .earlyExitRange = 0.00});  // 4: moveToPoint (-58.2, -34.6) BWD 700ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3500, 127, true, 8.62, 10.00, 40);  // 6: goToPin (-48.0, -48.0) lift Level2 3500ms
    swingToHeading(105.00, lemlib::DriveSide::LEFT, 900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 7: swingToHeading hdg 105.0 LEFT 900ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    chassis.moveToPoint(-46.30, -31.30, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 9: moveToPoint (-46.3, -31.3) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 11: liftToLevel Level2 DROP
    liftHomeAsync();  // 12: homeLift (async)
    chassis.moveToPoint(-46.30, -61.90, 1650, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 13: moveToPoint (-46.3, -61.9) BWD 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 14: waitUntilDone
    chassis.turnToHeading(270.00, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 15: turnToHeading hdg 270.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    driveUntilStall(-57.50, -62.10, 270.60, true, 60, 2000, 30, 150, 10);  // 17: stallReset to wall -> (-57.5, -62.1) hdg 270.6 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 18: claw OFF
    liftRunLevel(2, false, true, 2000);  // 19: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-50.60, -44.40, 1550, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 20: moveToPoint (-50.6, -44.4) BWD 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 21: waitUntilDone
    chassis.turnToHeading(6.62, 2300, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 22: turnToHeading hdg 6.6 2300ms
    while (chassis.isInMotion()) pros::delay(10);  // 23: waitUntilDone
    chassis.moveToPoint(-47.80, -31.90, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 24: moveToPoint (-47.8, -31.9) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 25: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 26: liftToLevel Level3 DROP
    liftHomeAsync();  // 27: homeLift (async)
    chassis.moveToPoint(-46.30, -61.90, 1650, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 28: moveToPoint (-46.3, -61.9) BWD 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 29: waitUntilDone
    chassis.turnToHeading(270.00, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 30: turnToHeading hdg 270.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 31: waitUntilDone
    driveUntilStall(-57.50, -62.10, 270.60, true, 60, 2000, 30, 150, 10);  // 32: stallReset to wall -> (-57.5, -62.1) hdg 270.6 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 33: claw OFF
    liftRunLevel(3, false, true, 2000);  // 34: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-50.60, -44.40, 1550, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 35: moveToPoint (-50.6, -44.4) BWD 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 36: waitUntilDone
    chassis.turnToHeading(6.62, 2300, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 37: turnToHeading hdg 6.6 2300ms
    while (chassis.isInMotion()) pros::delay(10);  // 38: waitUntilDone
    chassis.moveToPoint(-47.80, -31.90, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 39: moveToPoint (-47.8, -31.9) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 41: liftToLevel Level4 DROP
    liftHomeAsync();  // 42: homeLift (async)
    chassis.moveToPoint(-46.30, -61.90, 1650, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 43: moveToPoint (-46.3, -61.9) BWD 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 44: waitUntilDone
    chassis.turnToHeading(270.00, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 45: turnToHeading hdg 270.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 46: waitUntilDone
    driveUntilStall(-57.50, -62.10, 270.60, true, 60, 2000, 30, 150, 10);  // 47: stallReset to wall -> (-57.5, -62.1) hdg 270.6 speed 60>30 stall<10rpm/150ms 2000ms
    setClawPiston(false);  // 48: claw OFF
    liftRunLevel(4, false, true, 2000);  // 49: liftToLevel Level5 LIFT (async)
    chassis.moveToPoint(-50.60, -44.40, 1550, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 50: moveToPoint (-50.6, -44.4) BWD 1550ms
    while (chassis.isInMotion()) pros::delay(10);  // 51: waitUntilDone
    chassis.turnToHeading(6.62, 2300, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 52: turnToHeading hdg 6.6 2300ms
    while (chassis.isInMotion()) pros::delay(10);  // 53: waitUntilDone
    chassis.moveToPoint(-47.80, -31.90, 1500, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 54: moveToPoint (-47.8, -31.9) 1500ms
    while (chassis.isInMotion()) pros::delay(10);  // 55: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 56: liftToLevel Level5 DROP
}
// END planner: wag_galawin

// BEGIN planner: wag_galawin_v2  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void wag_galawin_v2() {
    chassis.setPose(-58.40, -34.60, 44.70);  // start pose
    chassis.moveToPoint(-53.60, -30.00, 800, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 1: moveToPoint (-53.6, -30.0) 800ms
    while (chassis.isInMotion()) pros::delay(10);  // 2: waitUntilDone
    setClawPiston(true);  // 3: claw ON
    chassis.moveToPoint(-58.20, -34.60, 700, {.forwards = false, .maxSpeed = 127, .minSpeed = 100, .earlyExitRange = 0.00});  // 4: moveToPoint (-58.2, -34.6) BWD 700ms
    while (chassis.isInMotion()) pros::delay(10);  // 5: waitUntilDone
    goToPin(-48.00, -48.00, 1, 3500, 127, true, 8.62, 10.00, 40);  // 6: goToPin (-48.0, -48.0) lift Level2 3500ms
    swingToHeading(105.00, lemlib::DriveSide::LEFT, 900, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 6.00});  // 7: swingToHeading hdg 105.0 LEFT 900ms
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    chassis.moveToPoint(-46.30, -31.30, 1450, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 9: moveToPoint (-46.3, -31.3) 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 10: waitUntilDone
    liftRunLevel(1, true, false, 2000);  // 11: liftToLevel Level2 DROP
    liftHomeAsync();  // 12: homeLift (async)
    chassis.moveToPoint(-46.30, -61.90, 1650, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 13: moveToPoint (-46.3, -61.9) BWD 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 14: waitUntilDone
    chassis.turnToHeading(270.00, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 15: turnToHeading hdg 270.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    driveUntilStall(-56.70, -61.20, 270.10, true, 60, 2000, 30, 150, 10);  // 17: stallReset to wall -> (-56.7, -61.2) hdg 270.1 speed 60>30 stall<10rpm/150ms 2000ms
    liftRunLevel(2, false, true, 2000);  // 18: liftToLevel Level3 LIFT (async)
    chassis.moveToPoint(-47.50, -61.00, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 19: moveToPoint (-47.5, -61.0) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    chassis.turnToHeading(3.96, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 21: turnToHeading hdg 4.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    chassis.moveToPoint(-47.80, -31.30, 2150, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 23: moveToPoint (-47.8, -31.3) 2150ms
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    liftRunLevel(2, true, false, 2000);  // 25: liftToLevel Level3 DROP
    liftHomeAsync();  // 26: homeLift (async)
    chassis.moveToPoint(-46.30, -61.90, 1650, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 27: moveToPoint (-46.3, -61.9) BWD 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    chassis.turnToHeading(270.00, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 29: turnToHeading hdg 270.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 30: waitUntilDone
    driveUntilStall(-56.70, -61.20, 270.10, true, 60, 2000, 30, 150, 10);  // 31: stallReset to wall -> (-56.7, -61.2) hdg 270.1 speed 60>30 stall<10rpm/150ms 2000ms
    liftRunLevel(3, false, true, 2000);  // 32: liftToLevel Level4 LIFT (async)
    chassis.moveToPoint(-47.50, -61.00, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 33: moveToPoint (-47.5, -61.0) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 34: waitUntilDone
    chassis.turnToHeading(3.96, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 35: turnToHeading hdg 4.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 36: waitUntilDone
    chassis.moveToPoint(-47.80, -31.30, 2150, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 37: moveToPoint (-47.8, -31.3) 2150ms
    while (chassis.isInMotion()) pros::delay(10);  // 38: waitUntilDone
    liftRunLevel(3, true, false, 2000);  // 39: liftToLevel Level4 DROP
    liftHomeAsync();  // 40: homeLift (async)
    chassis.moveToPoint(-46.30, -61.90, 1650, {.forwards = false, .maxSpeed = 127, .minSpeed = 60, .earlyExitRange = 5.00});  // 41: moveToPoint (-46.3, -61.9) BWD 1650ms
    while (chassis.isInMotion()) pros::delay(10);  // 42: waitUntilDone
    chassis.turnToHeading(270.00, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 43: turnToHeading hdg 270.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 44: waitUntilDone
    driveUntilStall(-56.70, -61.20, 270.10, true, 60, 2000, 30, 150, 10);  // 45: stallReset to wall -> (-56.7, -61.2) hdg 270.1 speed 60>30 stall<10rpm/150ms 2000ms
    liftRunLevel(4, false, true, 2000);  // 46: liftToLevel Level5 LIFT (async)
    chassis.moveToPoint(-47.50, -61.00, 1450, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 47: moveToPoint (-47.5, -61.0) BWD 1450ms
    while (chassis.isInMotion()) pros::delay(10);  // 48: waitUntilDone
    chassis.turnToHeading(3.96, 2000, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 49: turnToHeading hdg 4.0 2000ms
    while (chassis.isInMotion()) pros::delay(10);  // 50: waitUntilDone
    chassis.moveToPoint(-47.80, -31.30, 2150, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 51: moveToPoint (-47.8, -31.3) 2150ms
    while (chassis.isInMotion()) pros::delay(10);  // 52: waitUntilDone
    liftRunLevel(4, true, false, 2000);  // 53: liftToLevel Level5 DROP
}
// END planner: wag_galawin_v2

// BEGIN planner: new_route  (tools/path_planner.py -- saving this plan again replaces everything up to END)
// Coordinates: inches, origin at field centre, heading 0 = +y, clockwise +.
void new_route() {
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
    driveStraight(36.00, 1500, 80);  // 28: driveStraight 36 in speed 80 1500ms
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
    driveStraight(36.00, 1500, 80);  // 44: driveStraight 36 in speed 80 1500ms
    liftRunLevel(3, true, false, 2000);  // 45: liftToLevel Level4 DROP
}
// END planner: new_route_copy_real

// No auton selector - only one autonomous routine.
void runAutonomous() {
    hapon();
}

