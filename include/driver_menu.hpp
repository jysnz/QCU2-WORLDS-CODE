#pragma once
#include <atomic>

// --- Driver Menu -----------------------------------------------------------
// The touchscreen entry point for driver control (same idea and look as the
// `debi` branch's menu, with only the tools this branch has).
//
// Tap DRIVER MENU on the Brain dashboard during driver control. Holding
// DPAD-LEFT at startup or setting START_IN_DRIVER_MENU also opens it.
//
//   [ DRIVE ]       [ PID TUNING ]    [ PATH PLANNER ]
//   [ CODE PLANNER ][ TEST MOTORS ]   [ LIFT TUNER ]
//   [ MOTOR MONITOR][ MOTOR TEMPS ]   [ DISTANCE ]
//   [ ODOM SETUP ]    [ IMU CALIBRATION ]
//
//   DRIVE         closes the menu; driver control carries on normally.
//   PID TUNING    the on-robot LemLib PID tuner (see pid_tuner.hpp).
//   PATH PLANNER  the on-brain movement editor from the debi branch (see path_planner.hpp).
//   CODE PLANNER  build a routine from typed steps on the brain, no map; run and stop it (code_planner.hpp).
//   LIFT TUNER    the on-robot lift tuner; also what tools/lift_tuner.py talks to.
//   MOTOR MONITOR live RPM and state of every motor while driving carries on. BACK (or
//                 holding the top-right corner) returns to this menu.
//   TEST MOTORS   spins each drivetrain motor for 2 s, one at a time, and reports which
//                 ones answered and how fast. Put the robot on blocks first.
//   MOTOR TEMPS   live temperature of every motor.
//   DISTANCE      checks the VL53L0X distance sensor (see distance_diag.hpp): is it working, what does
//                 it read, and a calibration offset.
//   ODOM SETUP    live pose + tracker readout, and wheel / spin calibration (see odom_setup.hpp).
//   IMU CALIBRATION  shows the IMU heading; START spins the robot 10 turns and measures the inertial scale
//                 (see imu_calibration.hpp).
//
// LEAVING A TOOL: PID TUNING, PATH PLANNER and LIFT TUNER own the whole screen
// and the controller. To get back to this menu, press and HOLD the top-right
// corner of the brain's screen for about a second.
void driverMenuControl();

// True while the menu (or one of the tools it launched) owns the brain screen;
// the dashboard task must not draw while this is set.
extern std::atomic<bool> driverMenuActive;

// For the tools launched from the menu: call once per loop tick. Returns true
// (once) when the driver has held the top-right corner of the screen, which
// means "go back to the menu" -- the tool should clean up and return.
bool driverMenuLeaveRequested();

// For a tool whose screen the laptop window (tools/remote_touch.py) can mirror: send that screen's state as one
// "RUI|<SCREEN>|..." line. Call it every time the tool redraws.
void driverMenuPublish(const char *line);

// Starts the USB link to the laptop window (tools/remote_touch.py). Safe to call more than once. Call it from
// initialize(): until then the brain sends nothing, and the window can never connect.
void driverMenuStartLink();

// ─── Hooks the PID tuner (copied from the debi branch) expects ───────────────
// On debi these carry the laptop window's key presses and PID commands. Here only the screen taps from
// tools/remote_touch.py are real; the others always say "nothing arrived", so the tuner works from the
// brain and the controller alone.
enum RemoteKey {
  RK_LEFT, RK_RIGHT, RK_UP, RK_DOWN, RK_A, RK_B, RK_X, RK_L1, RK_L2, RK_Y, RK_R1, RK_R2,
  RK_COUNT
};
bool takeRemoteKey(RemoteKey k);              // always false
bool takeRemoteTouch(int &x, int &y);         // a tap from the laptop window, once
int remoteSendIntervalMs();                   // how often the laptop link sends (ms)

struct RemotePidCommand {
  enum Kind { SET, MODE, SEL, DIGIT, TEST, SWEEP, CAL, AUTO_START, AUTO_MODE } kind;
  int mode = 0;   // 0 = angular, 1 = lateral
  int index = 0;
  float value = 0;
};
bool takeRemotePidCommand(RemotePidCommand &out); // always false
bool takeRemotePidStop();                         // always false

bool motorMonitorLeaveRequested();
void closeMotorMonitor();
