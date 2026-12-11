#pragma once

// --- Lift tuning -------------------------------------------------------------
// Everything about how the lift behaves in driver control that you want to
// change without re-writing code:
//
//   START POSITION   the angle (motor degrees) the lift is assumed to be at
//                    when driver control starts. Off = keep whatever the
//                    encoder says (it is zeroed at boot).
//   LIFT LIMIT       how far X may drive the lift forward.
//   COMBOS           named lists of steps (motors / pistons). Make as many as you
//                    like; every combo is also written into the code as a
//                    function you can call, e.g. combo_Score() in autonomous.
//                    A combo can also be RECORDED: with the on-robot LIFT TUNER
//                    open, press "Record from controller" on the laptop's Combos
//                    tab, work the mechanisms with the controller, press "Done".
//   SCORING LEVELS   named lift heights. Each has a SCORING position and, if you want
//                    one, a DROP position; each position plays its own COMBO once the
//                    lift gets there. For autonomous: level_<Name>() goes to the
//                    scoring position, drop_<Name>() to the drop position, where the
//                    claw turns off by itself before the drop steps run (test them
//                    in the laptop tool; no driver button is bound to them).
//   ANGLE FUNCTIONS  "when the lift passes ANGLE (going up / down / either),
//                    run this COMBO (or one step)". Optionally tied to a
//                    controller button: HOLD = only while it is held, TAP = tap
//                    the button to arm it, then it fires once when the lift gets
//                    there. A combo that moves the lift (e.g. lift BACKWARD)
//                    wins over a held R1; the lift stays under its control until
//                    R1/R2 are released.
//   INTAKE           "when intake button L1 / L2 is pressed (or released), play
//                    this COMBO". The intake keeps spinning as usual.
//
// A STEP is: DEVICE + COMMAND (+ speed and a RUN MODE for motors) + DELAY.
//   RUN MODE motors only: TIME  runs for the duration (ms)
//                         ANGLE moves to a motor angle (degrees) and holds there
//                         UNTIL STALLS runs FORWARD or BACKWARD until the motor stops turning
//                                      (hit an end stop or gripped something), then stops.
//                                      Gives up after 5 s.
//                         CONTINUOUS runs until a STOP step for that motor, STOP in the
//                         laptop tool, or the driver takes that motor over
//   DEVICE   any motor (left/right drive, intake, lift, claw arm)
//            or piston / solenoid (claw piston, lift-arm orientation)
//   COMMAND  motors: FORWARD / BACKWARD / STOP; pistons: EXTEND / RETRACT / TOGGLE
//   ASYNC    off (default): the next step waits until this one has FINISHED (its
//            time is up, it reached its angle, or it stalled)
//            on: the next step does not wait, so the two run together. A
//            CONTINUOUS step never finishes, so it is never waited for. Pistons
//            and STOP finish at once.
//   DELAY    extra ms before the step starts: counted from when the previous step
//            finished, or, if the previous step is async, from when it started
//
// Edit it three ways:
//   * Hold DPAD-LEFT when driver control starts to open the driver menu, then
//     tap LIFT TUNER -> the on-robot LIFT TUNER (brain screen + controller, see
//     liftTunerControl()). Tap BACK in the top-right corner to return to the menu.
//   * python tools/lift_tuner.py with the brain plugged in over USB -> the
//     laptop UI (same numbers, much easier to edit).
//   * Edit the defaults between the LIFT-TUNING markers in src/lift_tuning.cpp
//     (the laptop tool writes them there by itself after every change).
// No SD card is used. The settings are the ones in the code: rebuild and upload to
// put a change on the robot. "Apply to robot" tries it without uploading, until
// the program restarts.

constexpr int LIFT_MAX_LEVELS = 8;
constexpr int LIFT_MAX_COMBOS = 16; // enough for a scoring and a drop combo on every level
constexpr int LIFT_MAX_STEPS = 16;  // per combo (a recorded one needs room)
constexpr int LIFT_MAX_ACTIONS = 8; // angle functions

enum LiftActWhen { LIFT_WHEN_RISING = 0, LIFT_WHEN_FALLING = 1, LIFT_WHEN_EITHER = 2 };
// Order matters: the laptop tool and the settings in the code use these numbers. Motors first, then pistons.
enum LiftDevice {
    LIFT_DEV_LEFT_DRIVE = 0,
    LIFT_DEV_RIGHT_DRIVE = 1,
    LIFT_DEV_INTAKE = 2,
    LIFT_DEV_LIFT = 3,
    LIFT_DEV_CLAW_ARM = 4,
    LIFT_DEV_CLAW_PISTON = 5,
    LIFT_DEV_ORIENT_PISTON = 6,
    LIFT_DEVICE_COUNT = 7
};
constexpr int LIFT_FIRST_PISTON = LIFT_DEV_CLAW_PISTON;
enum LiftCmd { LIFT_CMD_FORWARD = 0, LIFT_CMD_BACKWARD = 1, LIFT_CMD_STOP = 2, LIFT_CMD_EXTEND = 3, LIFT_CMD_RETRACT = 4, LIFT_CMD_TOGGLE = 5 };

// How a motor step runs. Order matters: the laptop tool and the settings in the code use these numbers.
enum LiftRunMode { LIFT_RUN_TIME = 0, LIFT_RUN_ANGLE = 1, LIFT_RUN_CONTINUOUS = 2, LIFT_RUN_STALL = 3 };

struct LiftStep {
    int delayMs;    // after the previous combo step started (angle functions ignore it)
    int device;     // LiftDevice
    int cmd;        // LiftCmd
    int speed;      // rpm, 1..200 (motors only; the sign comes from FORWARD / BACKWARD)
    int durationMs; // how long a motor keeps running (50..10000); LIFT_RUN_TIME only
    int mode = 0;   // LiftRunMode (motors only)
    int angle = 0;  // LIFT_RUN_ANGLE: the motor angle to go to, degrees
    int async = 0;  // 1 = the next step in the combo does not wait for this one to finish
};

struct LiftCombo {
    char name[12];
    int stepCount;
    LiftStep steps[LIFT_MAX_STEPS];
};

struct LiftLevel {
    char name[12];
    double angle;               // scoring position
    int combo;                  // plays at the scoring position: index into LiftTuning::combos, -1 = none
    double dropAngle = -1;      // drop position; below 0 = this level has none
    int dropCombo = -1;         // plays at the drop position, -1 = none
};

// Which controller button an angle function listens to. 0 = none (fires whenever the lift passes).
enum LiftButton {
    LIFT_BTN_NONE = 0, LIFT_BTN_R1, LIFT_BTN_R2, LIFT_BTN_L1, LIFT_BTN_L2, LIFT_BTN_UP, LIFT_BTN_DOWN,
    LIFT_BTN_LEFT, LIFT_BTN_RIGHT, LIFT_BTN_X, LIFT_BTN_B, LIFT_BTN_Y, LIFT_BTN_A, LIFT_BUTTON_COUNT
};
// HOLD: fires only while the button is held. TAP: tapping the button arms it; it fires once, the next
// time the lift passes the angle (tap again to disarm).
enum LiftBtnMode { LIFT_MODE_HOLD = 0, LIFT_MODE_TAP = 1 };

struct LiftAction {
    double angle; // lift angle that triggers it
    int when;     // LiftActWhen
    LiftStep step;
    int combo = -1;                // >= 0: play this combo instead of the single step above
    int button = LIFT_BTN_NONE;    // LiftButton
    int mode = LIFT_MODE_HOLD;     // LiftBtnMode (ignored with no button)
};

// INTAKE FUNCTIONS: play a combo when an intake button is pressed or released. The intake itself
// keeps working as usual (L1 in, L2 out); the combo runs on top of it.
enum LiftTrigger { LIFT_TRIG_PRESSED = 0, LIFT_TRIG_RELEASED = 1 };
struct LiftIntake {
    int button = LIFT_BTN_L1;       // LiftButton (L1 / L2 are the intake buttons)
    int trigger = LIFT_TRIG_PRESSED; // LiftTrigger
    int combo = -1;                 // index into LiftTuning::combos, -1 = does nothing
};
constexpr int LIFT_MAX_INTAKE = 4;

struct LiftTuning {
    bool startEnabled = false;
    double startPosition = 0.0;
    double forwardLimit = 743.2;
    int comboCount = 0;
    LiftCombo combos[LIFT_MAX_COMBOS] = {};
    int levelCount = 0;
    LiftLevel levels[LIFT_MAX_LEVELS] = {};
    int actionCount = 0;
    LiftAction actions[LIFT_MAX_ACTIONS] = {};
    int intakeCount = 0;
    LiftIntake intake[LIFT_MAX_INTAKE] = {};
};

// -- Driver control --
void liftTuningLoad();           // boot: the settings built into the code
void liftTuningBeginDriver();    // driver control start: applies the start position
void liftTuningResetDriverActions(); // clears pending levels and motor steps when opening the driver menu
double liftTuningForwardLimit(); // X stops driving the lift forward past this
// The scoring levels and combos by index, as liftRunLevel() and liftRunCombo() number them.
int liftTuningLevelCount();
const char *liftTuningLevelNameAt(int idx); // "--" outside the list
int liftTuningComboCount();
const char *liftTuningComboNameAt(int idx); // "--" outside the list
// Step to the next (+1) / previous (-1) scoring level: the lift drives there and its combo plays.
// Returns the level's name.
const char *liftTuningStepLevel(int direction);
const char *liftTuningLevelName(); // current level ("--" before any was picked)
bool liftTuningTargetActive();     // the lift is driving to a level or running a step: don't command it to stop
bool liftTuningDeviceBusy(int device); // a step is running this motor: don't give it an idle stop
// Call every tick for each motor with whether the driver is commanding it. A fresh press takes the motor
// back from a CONTINUOUS step.
void liftTuningManualControl(int device, bool commanding);
void liftTuningCancelTarget();     // the driver took over the lift manually
// Call once per driver-loop tick AFTER the manual controls: fires angle functions the lift just
// passed, plays combos, and keeps timed motor steps running.
void liftTuningStep();
// True while an angle combo that moves the lift owns it: ignore R1/R2 until they are released.
// (Without this a still-held R1 would drive the lift straight back up and fire the combo again.)
bool liftTuningManualLiftBlocked();
// True while at least one TAP angle function is armed and waiting for the lift to reach its angle.
bool liftTuningArmed();

// Plays a list of steps. async = false waits until they have all finished (blocking); async = true
// starts them on their own task and returns at once (`steps` must stay valid, e.g. static).
// The generated combo_<Name>(bool async = false) functions below call this -- use them from autonomous().
void liftPlayCombo(const LiftStep *steps, int count, bool async = false);
void liftRunCombo(int idx, bool async = false);
// Drives the lift to level idx and plays its combo. async = false waits for both; true returns at once.
// The generated level_<Name>(bool async = false) functions call this.
void liftGoToLevel(int idx, bool async = false);
void liftRunLevel(int idx, bool toDrop, bool async, int timeoutMs);
// Drives the lift to any angle (degrees, kept within 0 and the forward limit). No combo, no claw release, and
// the claw arm stays as it is. async as above; liftWaitDone() waits for it too.
void liftRunAngle(double angle, bool async, int timeoutMs);
// Waits for every level started with async = true to finish, its arrival combo included, without
// sending the level again (which would play the combo twice). False on timeout or cancel.
bool liftWaitDone(int timeoutMs, bool (*cancelled)() = nullptr);
// homeLift(true) on its own task, so the robot can drive while the lift comes down. liftWaitDone()
// waits for it too, and pinPickup() won't take a pin until it has finished.
void liftHomeAsync(bool (*cancelled)() = nullptr);
// THE ARM ON THE HIGH STAGES: a level whose scoring combo is "armstall_up" (Level5-7) stalls the arm up while
// the lift drives there (not after it arrives); going from there to another level stalls it down ("arm_stall_d"),
// also while the lift moves. A level call waits for both the lift and the arm.
// True when the last arm combo started was the stall up (the arm is up, or on its way).
bool liftArmIsUp();
// Plays "arm_stall_d" and waits for it (8 s at most). False when there is no such combo, or it was cancelled.
bool liftArmStallDown(bool (*cancelled)() = nullptr);
// Driver control (RIGHT): starts "armstall_up" if the arm is down, "arm_stall_d" if it is up, and returns
// right away. Returns true when it is now going up. The first tap after power-on goes up.
bool liftArmToggle();
// Drives to the current level's drop position with the claw closed, and opens it only once the lift
// is there. It stays closed if the lift doesn't arrive in time, or the level has no drop position.
void shootToGoal(int timeoutMs);
// The same for level idx's drop position and its drop combo. Does nothing if the level has none.
// When the lift arrives the claw opens, then the combo plays (no release if it times out).
// The generated drop_<Name>(bool async = false) functions call this.
void liftDropAtLevel(int idx, bool async = false);

// Generated by tools/lift_tuner.py ("Save"): one function per combo. Don't edit between the markers.
// LIFT-COMBO-DECLS-BEGIN
void combo_armstall_up(bool async = false);  // armstall_up
void combo_arm_stall_down(bool async = false);  // arm_stall_down
void level_Level1(bool async = false);  // level Level1
void level_Level2(bool async = false);  // level Level2
void level_Level3(bool async = false);  // level Level3
void level_Level4(bool async = false);  // level Level4
void level_Level5(bool async = false);  // level Level5
void level_Level6(bool async = false);  // level Level6
void level_Level7(bool async = false);  // level Level7
void drop_Level2(bool async = false);  // level Level2, drop position
void drop_Level3(bool async = false);  // level Level3, drop position
void drop_Level4(bool async = false);  // level Level4, drop position
void drop_Level5(bool async = false);  // level Level5, drop position
void drop_Level6(bool async = false);  // level Level6, drop position
void drop_Level7(bool async = false);  // level Level7, drop position
// LIFT-COMBO-DECLS-END
// -- On-robot lift tuner (tap BACK to return to the driver menu) --
void liftTunerControl();
// Feeds one "LT ..." line from the laptop tool to the tuner. Called by the driver menu's link reader.
void liftTuningHandleLine(const char *line);
// The same tuner opened on its INTAKE page: pick which combo plays when L1 / L2 is pressed or
// released. Shares the laptop link with the lift tuner (the laptop tool's Intake tab).
void intakeTunerControl();
// True while the tuner owns the brain screen.
extern bool liftTunerActive;
// Called by the laptop link task: while the laptop window is open, sends it the live lift angle and the
// settings even when no tuner screen is open (driver control, menu).
void liftTuningSendTelemetry();
