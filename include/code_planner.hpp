#pragma once

// ─── CODE PLANNER (on the brain, no map) ─────────────────────────────────────
// Open it from the driver menu. Build a routine as a list of steps by typing their values on the touch
// screen: every LemLib motion with its settings, plus this robot's lift, claw and arm functions. Then run
// all of it or one step, and stop it with the STOP button, controller B, or by holding the top-right corner.
//
//   list      tap a step to select it. ADD puts a new one after it; EDIT (or a second tap) opens it.
//   edit      tap a setting, then type it on the keypad (HERE fills x / y / heading from the odometry).
//             Settings with fixed choices change with PREV / NEXT, or by tapping them again.
//
// Coordinates are field inches and degrees, as everywhere else: start with a SET POSE step so the robot
// knows where it is. The steps are run by the same runner as the laptop planner's test runs (plan_runner.hpp).
// The routine is kept on the SD card (/usd/codeplan.txt); without a card it lasts until the program restarts.
void codePlannerControl();
