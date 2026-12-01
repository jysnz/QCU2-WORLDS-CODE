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
    // planner-shoot {"kind": "shootAtGoal", "x": -24, "y": -48, "goalSide": "RIGHT", "push": 3.0, "drive": "STRAIGHT", "earlyExitRange": 6.0, "isPin": "YES", "shootLevel": "CURRENT", "liftOnWay": "NO", "smoothMotion": true, "timeout": 2000}
    autoStep(3);
    chassis.moveToPoint(-2.10, -55.30, 750, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 3: moveToPoint
    autoStep(4);
    while (chassis.isInMotion()) pros::delay(10);  // 4: waitUntilDone
    autoStep(5);
    chassis.moveToPoint(-15.70, -48.00, 1900, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 5: moveToPoint
    autoStep(6);
    while (chassis.isInMotion()) pros::delay(10);  // 6: waitUntilDone
    autoStep(7);
    chassis.turnToPoint(-24.00, -48.00, 1400, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 7: turnToPoint
    autoStep(8);
    while (chassis.isInMotion()) pros::delay(10);  // 8: waitUntilDone
    autoStep(9);
    liftRunLevel(0, false, false, 2000);  // 9: liftToLevel Level1 LIFT
    autoStep(10);
    setClawPiston(true);  // 10: claw ON
    // planner-shoot-end
    autoStep(11);
    chassis.moveToPoint(-1.60, -57.80, 950, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 11: moveToPoint (-1.6, -57.8) BWD 950ms
    autoStep(12);
    while (chassis.isInMotion()) pros::delay(10);  // 12: waitUntilDone
    // planner-shoot {"kind": "goToMatchload", "x": -70.2, "y": -60.4, "goalX": -24, "goalY": -48, "goalSide": "LEFT", "cycles": 6, "getPinFromIntake": false, "intakeWaitMs": 1000, "confirmMs": 500, "stopIfNoPin": false, "avoidPins": false, "forwards": true, "lineUpIn": 10.0, "backupIn": 8.0, "backOffIn": 8.0, "smoothMotion": true, "matchSpeed": 127, "goalSpeed": 127, "homeAsync": true, "level": "Level2", "waitLift": "NO", "minSpeed": 0, "maxSpeed": 127, "push": 3.0, "timeout": 2000, "cycleLevels": ["Level5", "Level5", "Level5", "Level5", "Level7"]}
    autoStep(13);
    chassis.moveToPoint(-51.60, -60.40, 1400, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 13: moveToPoint (-51.6, -60.4) 1400ms
    autoStep(14);
    while (chassis.isInMotion()) pros::delay(10);  // 14: waitUntilDone
    autoStep(15);
    chassis.moveToPose(-61.60, -60.40, 270.00, 950, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 15: moveToPose (-61.6, -60.4) hdg 270.0 950ms
    autoStep(16);
    while (chassis.isInMotion()) pros::delay(10);  // 16: waitUntilDone
    autoStep(17);
    if (!pinPickup(false, 500, true, false, false)) return;  // 17: pinPickup sensor 500 ms, leave at once
    autoStep(18);
    liftRunLevel(1, false, true, 2000);  // 18: liftToLevel Level2 LIFT (async)
    autoStep(19);
    chassis.moveToPoint(-49.60, -60.40, 850, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 19: moveToPoint (-49.6, -60.4) BWD 850ms
    autoStep(20);
    while (chassis.isInMotion()) pros::delay(10);  // 20: waitUntilDone
    autoStep(21);
    chassis.turnToHeading(30.64, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 21: turnToHeading
    autoStep(22);
    while (chassis.isInMotion()) pros::delay(10);  // 22: waitUntilDone
    autoStep(23);
    chassis.moveToPoint(-42.20, -51.50, 900, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 23: moveToPoint
    autoStep(24);
    while (chassis.isInMotion()) pros::delay(10);  // 24: waitUntilDone
    autoStep(25);
    chassis.moveToPoint(-32.30, -48.00, 1650, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 25: moveToPoint
    autoStep(26);
    while (chassis.isInMotion()) pros::delay(10);  // 26: waitUntilDone
    autoStep(27);
    chassis.turnToPoint(-24.00, -48.00, 1350, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 27: turnToPoint
    autoStep(28);
    while (chassis.isInMotion()) pros::delay(10);  // 28: waitUntilDone
    autoStep(29);
    liftWaitDone(5000);  // 29: wait for the lift
    autoStep(30);
    shootToGoal(2000);  // 30: shootToGoal (drop at current level, then open claw)
    autoStep(31);
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 31: moveToPoint (-39.6, -48.1) BWD 800ms
    autoStep(32);
    while (chassis.isInMotion()) pros::delay(10);  // 32: waitUntilDone
    autoStep(33);
    liftHomeAsync();  // 33: homeLift (async)
    autoStep(34);
    chassis.turnToPoint(-51.60, -60.40, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 34: turnToPoint (-51.6, -60.4) 850ms
    autoStep(35);
    while (chassis.isInMotion()) pros::delay(10);  // 35: waitUntilDone
    autoStep(36);
    chassis.moveToPoint(-51.60, -60.40, 700, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 36: moveToPoint (-51.6, -60.4) 700ms
    autoStep(37);
    while (chassis.isInMotion()) pros::delay(10);  // 37: waitUntilDone
    autoStep(38);
    liftWaitDone(5000);  // 38: wait for the lift
    autoStep(39);
    chassis.moveToPose(-61.60, -60.40, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 39: moveToPose (-61.6, -60.4) hdg 270.0 1000ms
    autoStep(40);
    while (chassis.isInMotion()) pros::delay(10);  // 40: waitUntilDone
    autoStep(41);
    if (!pinPickup(false, 500, true, false, false)) return;  // 41: pinPickup sensor 500 ms, leave at once
    autoStep(42);
    liftRunLevel(4, false, true, 2000);  // 42: liftToLevel Level5 LIFT (async)
    autoStep(43);
    chassis.moveToPoint(-49.60, -60.40, 900, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 43: moveToPoint (-49.6, -60.4) BWD 900ms
    autoStep(44);
    while (chassis.isInMotion()) pros::delay(10);  // 44: waitUntilDone
    autoStep(45);
    chassis.turnToHeading(30.59, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 45: turnToHeading
    autoStep(46);
    while (chassis.isInMotion()) pros::delay(10);  // 46: waitUntilDone
    autoStep(47);
    chassis.moveToPoint(-42.20, -51.50, 850, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 47: moveToPoint
    autoStep(48);
    while (chassis.isInMotion()) pros::delay(10);  // 48: waitUntilDone
    autoStep(49);
    chassis.moveToPoint(-32.30, -48.00, 1650, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 49: moveToPoint
    autoStep(50);
    while (chassis.isInMotion()) pros::delay(10);  // 50: waitUntilDone
    autoStep(51);
    chassis.turnToPoint(-24.00, -48.00, 1350, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 51: turnToPoint
    autoStep(52);
    while (chassis.isInMotion()) pros::delay(10);  // 52: waitUntilDone
    autoStep(53);
    liftWaitDone(5000);  // 53: wait for the lift
    autoStep(54);
    shootToGoal(2000);  // 54: shootToGoal (drop at current level, then open claw)
    autoStep(55);
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 55: moveToPoint (-39.6, -48.1) BWD 800ms
    autoStep(56);
    while (chassis.isInMotion()) pros::delay(10);  // 56: waitUntilDone
    autoStep(57);
    liftHomeAsync();  // 57: homeLift (async)
    autoStep(58);
    chassis.turnToPoint(-51.60, -60.40, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 58: turnToPoint (-51.6, -60.4) 850ms
    autoStep(59);
    while (chassis.isInMotion()) pros::delay(10);  // 59: waitUntilDone
    autoStep(60);
    chassis.moveToPoint(-51.60, -60.40, 700, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 60: moveToPoint (-51.6, -60.4) 700ms
    autoStep(61);
    while (chassis.isInMotion()) pros::delay(10);  // 61: waitUntilDone
    autoStep(62);
    liftWaitDone(5000);  // 62: wait for the lift
    autoStep(63);
    chassis.moveToPose(-61.60, -60.40, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 63: moveToPose (-61.6, -60.4) hdg 270.0 1000ms
    autoStep(64);
    while (chassis.isInMotion()) pros::delay(10);  // 64: waitUntilDone
    autoStep(65);
    if (!pinPickup(false, 500, true, false, false)) return;  // 65: pinPickup sensor 500 ms, leave at once
    autoStep(66);
    liftRunLevel(4, false, true, 2000);  // 66: liftToLevel Level5 LIFT (async)
    autoStep(67);
    chassis.moveToPoint(-49.60, -60.40, 900, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 67: moveToPoint (-49.6, -60.4) BWD 900ms
    autoStep(68);
    while (chassis.isInMotion()) pros::delay(10);  // 68: waitUntilDone
    autoStep(69);
    chassis.turnToHeading(30.59, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 69: turnToHeading
    autoStep(70);
    while (chassis.isInMotion()) pros::delay(10);  // 70: waitUntilDone
    autoStep(71);
    chassis.moveToPoint(-42.20, -51.50, 850, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 71: moveToPoint
    autoStep(72);
    while (chassis.isInMotion()) pros::delay(10);  // 72: waitUntilDone
    autoStep(73);
    chassis.moveToPoint(-32.30, -48.00, 1650, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 73: moveToPoint
    autoStep(74);
    while (chassis.isInMotion()) pros::delay(10);  // 74: waitUntilDone
    autoStep(75);
    chassis.turnToPoint(-24.00, -48.00, 1350, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 75: turnToPoint
    autoStep(76);
    while (chassis.isInMotion()) pros::delay(10);  // 76: waitUntilDone
    autoStep(77);
    liftWaitDone(5000);  // 77: wait for the lift
    autoStep(78);
    shootToGoal(2000);  // 78: shootToGoal (drop at current level, then open claw)
    autoStep(79);
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 79: moveToPoint (-39.6, -48.1) BWD 800ms
    autoStep(80);
    while (chassis.isInMotion()) pros::delay(10);  // 80: waitUntilDone
    autoStep(81);
    liftHomeAsync();  // 81: homeLift (async)
    autoStep(82);
    chassis.turnToPoint(-51.60, -60.40, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 82: turnToPoint (-51.6, -60.4) 850ms
    autoStep(83);
    while (chassis.isInMotion()) pros::delay(10);  // 83: waitUntilDone
    autoStep(84);
    chassis.moveToPoint(-51.60, -60.40, 700, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 84: moveToPoint (-51.6, -60.4) 700ms
    autoStep(85);
    while (chassis.isInMotion()) pros::delay(10);  // 85: waitUntilDone
    autoStep(86);
    liftWaitDone(5000);  // 86: wait for the lift
    autoStep(87);
    chassis.moveToPose(-61.60, -60.40, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 87: moveToPose (-61.6, -60.4) hdg 270.0 1000ms
    autoStep(88);
    while (chassis.isInMotion()) pros::delay(10);  // 88: waitUntilDone
    autoStep(89);
    if (!pinPickup(false, 500, true, false, false)) return;  // 89: pinPickup sensor 500 ms, leave at once
    autoStep(90);
    liftRunLevel(4, false, true, 2000);  // 90: liftToLevel Level5 LIFT (async)
    autoStep(91);
    chassis.moveToPoint(-49.60, -60.40, 900, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 91: moveToPoint (-49.6, -60.4) BWD 900ms
    autoStep(92);
    while (chassis.isInMotion()) pros::delay(10);  // 92: waitUntilDone
    autoStep(93);
    chassis.turnToHeading(30.59, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 93: turnToHeading
    autoStep(94);
    while (chassis.isInMotion()) pros::delay(10);  // 94: waitUntilDone
    autoStep(95);
    chassis.moveToPoint(-42.20, -51.50, 850, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 95: moveToPoint
    autoStep(96);
    while (chassis.isInMotion()) pros::delay(10);  // 96: waitUntilDone
    autoStep(97);
    chassis.moveToPoint(-32.30, -48.00, 1650, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 97: moveToPoint
    autoStep(98);
    while (chassis.isInMotion()) pros::delay(10);  // 98: waitUntilDone
    autoStep(99);
    chassis.turnToPoint(-24.00, -48.00, 1350, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 99: turnToPoint
    autoStep(100);
    while (chassis.isInMotion()) pros::delay(10);  // 100: waitUntilDone
    autoStep(101);
    liftWaitDone(5000);  // 101: wait for the lift
    autoStep(102);
    shootToGoal(2000);  // 102: shootToGoal (drop at current level, then open claw)
    autoStep(103);
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 103: moveToPoint (-39.6, -48.1) BWD 800ms
    autoStep(104);
    while (chassis.isInMotion()) pros::delay(10);  // 104: waitUntilDone
    autoStep(105);
    liftHomeAsync();  // 105: homeLift (async)
    autoStep(106);
    chassis.turnToPoint(-51.60, -60.40, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 106: turnToPoint (-51.6, -60.4) 850ms
    autoStep(107);
    while (chassis.isInMotion()) pros::delay(10);  // 107: waitUntilDone
    autoStep(108);
    chassis.moveToPoint(-51.60, -60.40, 700, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 108: moveToPoint (-51.6, -60.4) 700ms
    autoStep(109);
    while (chassis.isInMotion()) pros::delay(10);  // 109: waitUntilDone
    autoStep(110);
    liftWaitDone(5000);  // 110: wait for the lift
    autoStep(111);
    chassis.moveToPose(-61.60, -60.40, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 111: moveToPose (-61.6, -60.4) hdg 270.0 1000ms
    autoStep(112);
    while (chassis.isInMotion()) pros::delay(10);  // 112: waitUntilDone
    autoStep(113);
    if (!pinPickup(false, 500, true, false, false)) return;  // 113: pinPickup sensor 500 ms, leave at once
    autoStep(114);
    liftRunLevel(4, false, true, 2000);  // 114: liftToLevel Level5 LIFT (async)
    autoStep(115);
    chassis.moveToPoint(-49.60, -60.40, 900, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 115: moveToPoint (-49.6, -60.4) BWD 900ms
    autoStep(116);
    while (chassis.isInMotion()) pros::delay(10);  // 116: waitUntilDone
    autoStep(117);
    chassis.turnToHeading(30.59, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 117: turnToHeading
    autoStep(118);
    while (chassis.isInMotion()) pros::delay(10);  // 118: waitUntilDone
    autoStep(119);
    chassis.moveToPoint(-42.20, -51.50, 850, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 119: moveToPoint
    autoStep(120);
    while (chassis.isInMotion()) pros::delay(10);  // 120: waitUntilDone
    autoStep(121);
    chassis.moveToPoint(-32.30, -48.00, 1650, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 121: moveToPoint
    autoStep(122);
    while (chassis.isInMotion()) pros::delay(10);  // 122: waitUntilDone
    autoStep(123);
    chassis.turnToPoint(-24.00, -48.00, 1350, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 123: turnToPoint
    autoStep(124);
    while (chassis.isInMotion()) pros::delay(10);  // 124: waitUntilDone
    autoStep(125);
    liftWaitDone(5000);  // 125: wait for the lift
    autoStep(126);
    shootToGoal(2000);  // 126: shootToGoal (drop at current level, then open claw)
    autoStep(127);
    chassis.moveToPoint(-39.60, -48.10, 800, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 127: moveToPoint (-39.6, -48.1) BWD 800ms
    autoStep(128);
    while (chassis.isInMotion()) pros::delay(10);  // 128: waitUntilDone
    autoStep(129);
    liftHomeAsync();  // 129: homeLift (async)
    autoStep(130);
    chassis.turnToPoint(-51.60, -60.40, 850, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 130: turnToPoint (-51.6, -60.4) 850ms
    autoStep(131);
    while (chassis.isInMotion()) pros::delay(10);  // 131: waitUntilDone
    autoStep(132);
    chassis.moveToPoint(-51.60, -60.40, 700, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 132: moveToPoint (-51.6, -60.4) 700ms
    autoStep(133);
    while (chassis.isInMotion()) pros::delay(10);  // 133: waitUntilDone
    autoStep(134);
    liftWaitDone(5000);  // 134: wait for the lift
    autoStep(135);
    chassis.moveToPose(-61.60, -60.40, 270.00, 1000, {.forwards = true, .horizontalDrift = 0.00, .lead = 0.30, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 135: moveToPose (-61.6, -60.4) hdg 270.0 1000ms
    autoStep(136);
    while (chassis.isInMotion()) pros::delay(10);  // 136: waitUntilDone
    autoStep(137);
    if (!pinPickup(false, 500, true, false, false)) return;  // 137: pinPickup sensor 500 ms, leave at once
    autoStep(138);
    liftRunLevel(6, false, true, 2000);  // 138: liftToLevel Level7 LIFT (async)
    autoStep(139);
    chassis.moveToPoint(-49.60, -60.40, 900, {.forwards = false, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 139: moveToPoint (-49.6, -60.4) BWD 900ms
    autoStep(140);
    while (chassis.isInMotion()) pros::delay(10);  // 140: waitUntilDone
    autoStep(141);
    chassis.turnToHeading(30.59, 1350, {.direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 20, .earlyExitRange = 5.00});  // 141: turnToHeading
    autoStep(142);
    while (chassis.isInMotion()) pros::delay(10);  // 142: waitUntilDone
    autoStep(143);
    chassis.moveToPoint(-42.20, -51.50, 850, {.forwards = true, .maxSpeed = 127, .minSpeed = 40, .earlyExitRange = 6.00});  // 143: moveToPoint
    autoStep(144);
    while (chassis.isInMotion()) pros::delay(10);  // 144: waitUntilDone
    autoStep(145);
    chassis.moveToPoint(-32.30, -48.00, 1650, {.forwards = true, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 145: moveToPoint
    autoStep(146);
    while (chassis.isInMotion()) pros::delay(10);  // 146: waitUntilDone
    autoStep(147);
    chassis.turnToPoint(-24.00, -48.00, 1350, {.forwards = true, .direction = lemlib::AngularDirection::AUTO, .maxSpeed = 127, .minSpeed = 0, .earlyExitRange = 0.00});  // 147: turnToPoint
    autoStep(148);
    while (chassis.isInMotion()) pros::delay(10);  // 148: waitUntilDone
    autoStep(149);
    liftWaitDone(5000);  // 149: wait for the lift
    autoStep(150);
    shootToGoal(2000);  // 150: shootToGoal (drop at current level, then open claw)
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

// No auton selector - only one autonomous routine.
void runAutonomous() {
    auto_30sec_auto();
}

