// -----------------------------------------------------------------------------
// LIFT TUNING -- see include/lift_tuning.hpp for what it is. This file has:
//   1. the settings (built into the code, plus the text commands that edit them)
//   2. the executor: motor / piston steps, scoring combos, angle functions
//   3. the on-robot LIFT TUNER (brain screen + controller + laptop link)
//
// LAPTOP LINK (tools/lift_tuner.py). Lines on the same USB cable `pros terminal`
// uses, newline terminated:
//   (sent on a tuner screen, and anywhere else while the laptop window is open: it sends LT PING)
//   robot -> laptop  LTL|live,goalActive,sel,curLevel,comboRunning,saved,<angle of each motor>   every 150 ms
//                      motor angles in LiftDevice order: left drive, right drive, intake, lift, claw arm
//                    LTC|startEn,start,limit|<combo>;..|<level>;..|<act>;..  every 1 s / on change
//                      combo = name:<step>/<step>..   step = delay,dev,cmd,speed,dur,mode,angle,async
//                      level = name:angle:comboIndex:dropAngle:dropComboIndex (-1 = none)
//                      act   = angle,when,delay,dev,cmd,speed,dur,combo,button,mode
//                              (combo -1 = use the single step; button 0 = none; mode 0 hold / 1 tap)
//   laptop -> robot  LT PING (every 500 ms)
//                    LT BEGIN | LT START en deg | LT LIMIT deg | LT CLEAR
//                    LT COMBO name | LT STEP delay dev cmd speed dur [mode angle async]  (to the last combo)
//                    LT LEVEL angle name comboIndex [dropAngle dropComboIndex]
//                    LT ACT angle when dev cmd speed dur [combo button mode] | LT APPLY
//                    (the last three are optional so older tools still load)
//                    LT INTK button trigger combo   (trigger 0 pressed / 1 released)
//   LTC has a sixth section after the actions: intake = button,trigger,combo;..
//                    LT GO deg | LT JOG deg | LT STOP
//                    LT ZERO   call the lift's present angle 0; nothing moves (works on any screen)
//                    LT REC 1 / LT REC 0   start / end recording the controller (a tuner screen must be open)
//   while recording  LTR|seq,ms,recording,buttons,liftAngle,clawAngle,clawPiston,orientPiston
//   robot -> laptop  one line at the start, one on every change, and a last one with recording = 0.
//                    buttons is a bit mask: 1 R1, 2 R2, 4 X, 8 A, 16 L1, 32 L2. The laptop makes the combo.
//                    LT TESTACT i | LT TESTCOMBO i | LT TESTSTEP level step | LT RUNLEVEL i | LT RUNDROP i
// No SD card: the settings are the ones in the code (the LIFT-TUNING block below, written by the laptop
// tool). What LT APPLY sends lasts until the program restarts.
// -----------------------------------------------------------------------------

#include "lift_tuning.hpp"
#include "canvas.hpp"
#include "driver_menu.hpp"
#include "functions.hpp"
#include "motors.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include "run_log.hpp"
#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>

bool liftTunerActive = false;

// === 1. Settings ============================================================
static LiftTuning cfg;     // live settings
static LiftTuning pending; // being edited by LT BEGIN .. LT APPLY
static pros::Mutex mtx;

// Built-in defaults. The laptop tool's "Write to code" rewrites the block between the markers.
static void defaultTuning(LiftTuning &t) {
    // LIFT-TUNING-BEGIN
    t.startEnabled = false;
    t.startPosition = 0.0;
    t.forwardLimit = 1714.4;
    t.comboCount = 2;
    t.combos[0] = {"armstall_up", 3, {{0, 4, 1, 100, 700, 3, 0, 0}, {0, 6, 3, 100, 500, 0, 0, 0}, {0, 4, 1, 100, 500, 3, 0, 0}}};
    t.combos[1] = {"arm_stall_d", 3, {{0, 4, 0, 100, 200, 0, 0, 0}, {0, 6, 4, 100, 500, 0, 0, 0}, {0, 4, 0, 100, 500, 3, 0, 0}}};
    t.levelCount = 7;
    t.levels[0] = {"Level1", 0.0, -1, -1.0, -1};
    t.levels[1] = {"Level2", 709.6, -1, 338.8, -1};
    t.levels[2] = {"Level3", 1238.4, -1, 862.0, -1};
    t.levels[3] = {"Level4", 1721.0, -1, 1424.6, -1};
    t.levels[4] = {"Level5", 460.8, 0, 32.4, -1};
    t.levels[5] = {"Level6", 944.2, 0, 740.8, -1};
    t.levels[6] = {"Level7", 1430.6, 0, 1206.8, -1};
    t.actionCount = 0;
    t.intakeCount = 0;
    // LIFT-TUNING-END
}

static bool isPiston(int dev) { return dev >= LIFT_FIRST_PISTON; }

static void sanitizeStep(LiftStep &s) {
    s.device = std::clamp(s.device, 0, (int)LIFT_DEVICE_COUNT - 1);
    s.cmd = std::clamp(s.cmd, 0, 5);
    if (isPiston(s.device) && s.cmd < LIFT_CMD_EXTEND)
        s.cmd = s.cmd == LIFT_CMD_FORWARD ? LIFT_CMD_EXTEND : (s.cmd == LIFT_CMD_BACKWARD ? LIFT_CMD_RETRACT : LIFT_CMD_TOGGLE);
    if (!isPiston(s.device) && s.cmd >= LIFT_CMD_EXTEND)
        s.cmd = s.cmd == LIFT_CMD_EXTEND ? LIFT_CMD_FORWARD : (s.cmd == LIFT_CMD_RETRACT ? LIFT_CMD_BACKWARD : LIFT_CMD_STOP);
    s.speed = std::clamp(s.speed, 1, 200);
    s.durationMs = std::clamp(s.durationMs, 50, 10000);
    s.delayMs = std::clamp(s.delayMs, 0, 20000);
    s.mode = std::clamp(s.mode, 0, (int)LIFT_RUN_STALL);
    if (isPiston(s.device) || s.cmd == LIFT_CMD_STOP) s.mode = LIFT_RUN_TIME;
    s.angle = std::clamp(s.angle, -100000, 100000);
    if (s.device == LIFT_DEV_LIFT) s.angle = std::max(s.angle, (int)LIFT_FLOOR_DEG);
    s.async = s.async != 0;
}

static void sanitizeTuning(LiftTuning &t) {
    t.comboCount = std::clamp(t.comboCount, 0, LIFT_MAX_COMBOS);
    t.levelCount = std::clamp(t.levelCount, 0, LIFT_MAX_LEVELS);
    t.actionCount = std::clamp(t.actionCount, 0, LIFT_MAX_ACTIONS);
    t.intakeCount = std::clamp(t.intakeCount, 0, LIFT_MAX_INTAKE);
    t.forwardLimit = std::max(t.forwardLimit, 1.0);
    for (int i = 0; i < t.comboCount; i++) {
        t.combos[i].name[sizeof(t.combos[i].name) - 1] = 0;
        t.combos[i].stepCount = std::clamp(t.combos[i].stepCount, 0, LIFT_MAX_STEPS);
        for (int j = 0; j < t.combos[i].stepCount; j++) sanitizeStep(t.combos[i].steps[j]);
    }
    for (int i = 0; i < t.levelCount; i++) {
        t.levels[i].name[sizeof(t.levels[i].name) - 1] = 0;
        if (t.levels[i].combo < 0 || t.levels[i].combo >= t.comboCount) t.levels[i].combo = -1;
        if (!(t.levels[i].dropAngle >= 0)) t.levels[i].dropAngle = -1;
        if (t.levels[i].dropCombo < 0 || t.levels[i].dropCombo >= t.comboCount) t.levels[i].dropCombo = -1;
    }
    for (int i = 0; i < t.actionCount; i++) {
        t.actions[i].when = std::clamp(t.actions[i].when, 0, 2);
        sanitizeStep(t.actions[i].step);
        if (t.actions[i].combo < 0 || t.actions[i].combo >= t.comboCount) t.actions[i].combo = -1;
        t.actions[i].button = std::clamp(t.actions[i].button, 0, (int)LIFT_BUTTON_COUNT - 1);
        t.actions[i].mode = std::clamp(t.actions[i].mode, 0, 1);
    }
    for (int i = 0; i < t.intakeCount; i++) {
        t.intake[i].button = std::clamp(t.intake[i].button, 1, (int)LIFT_BUTTON_COUNT - 1);
        t.intake[i].trigger = std::clamp(t.intake[i].trigger, 0, 1);
        if (t.intake[i].combo < 0 || t.intake[i].combo >= t.comboCount) t.intake[i].combo = -1;
    }
}

// Applies one settings command to `t`. Returns true if the line was a settings command
// (LT BEGIN / APPLY are handled by the callers).
static bool parseSettingLine(const char *line, LiftTuning &t) {
    int a, b, c, d, e, f, g, h;
    double x;
    char name[16];
    char cname[16];
    if (sscanf(line, "LT START %d %lf", &a, &x) == 2) {
        t.startEnabled = a != 0;
        t.startPosition = x;
    } else if (sscanf(line, "LT LIMIT %lf", &x) == 1) {
        t.forwardLimit = x;
    } else if (strncmp(line, "LT CLEAR", 8) == 0) {
        t.comboCount = 0;
        t.levelCount = 0;
        t.actionCount = 0;
        t.intakeCount = 0;
    } else if (sscanf(line, "LT COMBO %11s", cname) == 1) {
        if (t.comboCount < LIFT_MAX_COMBOS) {
            LiftCombo &cb = t.combos[t.comboCount++];
            cb = LiftCombo{};
            snprintf(cb.name, sizeof(cb.name), "%s", cname);
        }
    } else if (sscanf(line, "LT LEVEL %lf %11s", &x, name) == 2) {
        // angle name [combo [dropAngle dropCombo]] -- older files stop earlier
        double dropAngle = -1;
        a = -1;
        b = -1;
        const int n = sscanf(line, "LT LEVEL %lf %11s %d %lf %d", &x, name, &a, &dropAngle, &b);
        if (t.levelCount < LIFT_MAX_LEVELS) {
            LiftLevel &l = t.levels[t.levelCount++];
            l = LiftLevel{};
            snprintf(l.name, sizeof(l.name), "%s", name);
            l.angle = x;
            l.combo = a;
            if (n >= 5) {
                l.dropAngle = dropAngle;
                l.dropCombo = b;
            }
        }
    } else if (sscanf(line, "LT STEP %d %d %d %d %d", &a, &b, &c, &d, &e) == 5) {
        // run mode, angle, async: older files and tools stop earlier
        const int extra = sscanf(line, "LT STEP %*d %*d %*d %*d %*d %d %d %d", &f, &g, &h);
        if (extra < 2) f = g = 0;
        if (extra < 3) h = 0;
        if (t.comboCount > 0 && t.combos[t.comboCount - 1].stepCount < LIFT_MAX_STEPS) {
            LiftCombo &cb = t.combos[t.comboCount - 1];
            cb.steps[cb.stepCount++] = LiftStep{a, b, c, d, e, f, g, h};
        }
    } else if (strncmp(line, "LT ACT ", 7) == 0) {
        // angle when dev cmd speed dur  [combo button mode]  -- the last three are optional
        int n = sscanf(line, "LT ACT %lf %d %d %d %d %d %d %d %d", &x, &a, &b, &c, &d, &e, &f, &g, &h);
        if (n >= 6 && t.actionCount < LIFT_MAX_ACTIONS) {
            LiftAction act{x, a, LiftStep{0, b, c, d, e}};
            if (n >= 9) {
                act.combo = f;
                act.button = g;
                act.mode = h;
            }
            t.actions[t.actionCount++] = act;
        }
    } else if (sscanf(line, "LT INTK %d %d %d", &a, &b, &c) == 3) {
        if (t.intakeCount < LIFT_MAX_INTAKE) t.intake[t.intakeCount++] = LiftIntake{a, b, c};
    } else {
        return false;
    }
    return true;
}

void liftTuningLoad() {
    static LiftTuning t; // static: too big for the stack
    defaultTuning(t);
    sanitizeTuning(t);
    cfg = t;
}

double liftTuningForwardLimit() { return cfg.forwardLimit; }
int liftTuningLevelCount() { return cfg.levelCount; }
const char *liftTuningLevelNameAt(int idx) { return idx >= 0 && idx < cfg.levelCount ? cfg.levels[idx].name : "--"; }
int liftTuningComboCount() { return cfg.comboCount; }
const char *liftTuningComboNameAt(int idx) { return idx >= 0 && idx < cfg.comboCount ? cfg.combos[idx].name : "--"; }

// === 2. Executor ============================================================
struct MotorSlot {
    bool active = false;
    uint32_t until = 0;
    int velocity = 0;
    int mode = LIFT_RUN_TIME;
    int target = 0; // LIFT_RUN_ANGLE
    uint32_t started = 0;    // LIFT_RUN_STALL
    uint32_t stillSince = 0; // LIFT_RUN_STALL: when it stopped turning, 0 = it is turning
    uint32_t run = 0;        // which step started this: tells it apart from a later one on the same motor
};
static MotorSlot slots[LIFT_FIRST_PISTON];

static pros::AbstractMotor *motorFor(int dev) {
    switch (dev) {
    case LIFT_DEV_LEFT_DRIVE: return &left_motor_group;
    case LIFT_DEV_RIGHT_DRIVE: return &right_motor_group;
    case LIFT_DEV_INTAKE: return &intake2;
    case LIFT_DEV_LIFT: return &lift;
    case LIFT_DEV_CLAW_ARM: return &claw_arm;
    default: return &claw_arm;
    }
}

static int curLevel = -1;
static bool targetActive = false;
static double targetAngle = 0;
static uint32_t targetSetMs = 0;
static int arrivalCombo = -1; // plays when the lift gets to targetAngle
static bool releaseOnArrival = false; // going to a drop position: the claw opens there
static const double ARRIVED_DEG = 8.0;
// A drop (lowering the pin onto the goal) whose lift stops going down before the drop angle -- the pin is
// sitting on the goal, holding the lift up -- still lets go: stopped = moved less than DROP_STALL_DEG in
// DROP_STALL_MS, after DROP_STALL_GRACE_MS and at least DROP_MIN_TRAVEL_DEG below where the drop began. (A lift
// that never comes down at all, or is still moving when the time runs out, keeps the claw shut.)
static const double DROP_STALL_DEG = 2.0;
static const uint32_t DROP_STALL_MS = 150;
static const uint32_t DROP_STALL_GRACE_MS = 200;
static const double DROP_MIN_TRAVEL_DEG = 10.0;

// Where a list of steps has got to.
struct Playback {
    int next = 0;
    uint32_t at = 0;     // when step `next` may start (once nothing is being waited for)
    int waitDevice = -1; // the motor of a non-async step that has not finished yet, -1 = none
    uint32_t waitRun = 0;
};
struct Combo {
    bool active = false;
    int level = -1; // index into cfg.combos
    Playback play;
};
static Combo combo;
static double lastPos = 0;

static const uint32_t ANGLE_TIMEOUT_MS = 10000; // an angle step that cannot get there gives up
static const double ANGLE_DONE_DEG = 3.0;

// A motor's angle as an ANGLE step sees it, so a captured angle can be used as a target as it is.
static double motorAngleDeg(int dev) { return dev == LIFT_DEV_LIFT ? liftPositionDeg() : motorFor(dev)->get_position(); }

static void sendState(double live, bool goalActive, int sel, int level, bool comboRunning) {
    double a[LIFT_FIRST_PISTON];
    for (int d = 0; d < LIFT_FIRST_PISTON; d++) a[d] = motorAngleDeg(d);
    static_assert(LIFT_FIRST_PISTON == 5, "update the LTL format");
    // the 0 was "saved to SD card"; it stays so that the fields after it keep their places
    printf("LTL|%.2f,%d,%d,%d,%d,0,%.1f,%.1f,%.1f,%.1f,%.1f\n", live, goalActive ? 1 : 0, sel, level, comboRunning ? 1 : 0,
           a[0], a[1], a[2], a[3], a[4]);
}

static const uint32_t STALL_GRACE_MS = 300;   // time to get going: not turning yet is not a stall
static const uint32_t STALL_HOLD_MS = 150;    // not turning for this long = stalled
static const uint32_t STALL_TIMEOUT_MS = 5000; // never stalled: give up
static const double STALL_RPM = 5.0;

// True once a stall step's motor has stopped turning. `commanded` is the speed it is being told to run at.
static bool hasStalled(int dev, MotorSlot &slot, int commanded, uint32_t nowMs) {
    if (nowMs - slot.started < STALL_GRACE_MS) return false;
    double fastest = 0; // every motor of the group must have stopped; unplugged ones read a huge number
    if (dev == LIFT_DEV_CLAW_ARM) {
        const double v = claw_arm.get_actual_velocity();
        if (std::isfinite(v) && std::fabs(v) < 1000.0) fastest = std::fabs(v);
    } else {
        pros::MotorGroup &group = dev == LIFT_DEV_LEFT_DRIVE    ? left_motor_group
                                  : dev == LIFT_DEV_RIGHT_DRIVE ? right_motor_group
                                  : dev == LIFT_DEV_INTAKE      ? intake2
                                                                : lift;
        for (double v : group.get_actual_velocity_all())
            if (std::isfinite(v) && std::fabs(v) < 1000.0) fastest = std::max(fastest, std::fabs(v));
    }
    // A slow step (or the lift creeping near the bottom) turns slowly without being stalled.
    if (fastest >= std::min(STALL_RPM, std::abs(commanded) * 0.25)) {
        slot.stillSince = 0;
        return false;
    }
    if (!slot.stillSince) slot.stillSince = nowMs;
    return nowMs - slot.stillSince >= STALL_HOLD_MS;
}

// Returns the number of the motor run it started (see MotorSlot::run), or 0 if there is nothing to wait for:
// pistons and STOP finish at once.
static uint32_t runStep(LiftStep s, uint32_t nowMs) {
    static uint32_t runCount = 0;
    sanitizeStep(s);
    if (isPiston(s.device)) {
        bool toggle = s.cmd == LIFT_CMD_TOGGLE, out = s.cmd == LIFT_CMD_EXTEND;
        switch (s.device) {
        case LIFT_DEV_CLAW_PISTON: if (toggle) toggleClawPiston(); else setClawPiston(out); break;
        default: if (toggle) toggleLiftArmOrientation(); else setLiftArmOrientation(out); break;
        }
        return 0;
    }
    MotorSlot &slot = slots[s.device];
    if (s.device == LIFT_DEV_LIFT) targetActive = false; // a lift step overrides a drive-to-level
    if (s.cmd == LIFT_CMD_STOP) {
        slot.active = false;
        motorFor(s.device)->move_velocity(0);
        return 0;
    }
    if (s.mode == LIFT_RUN_ANGLE) {
        slot = MotorSlot{true, nowMs + ANGLE_TIMEOUT_MS, 0, LIFT_RUN_ANGLE, s.angle};
        motorFor(s.device)->move_absolute(s.angle, s.speed); // once: the motor holds there afterwards
        slot.run = ++runCount;
        return slot.run;
    }
    int v = s.speed * (s.cmd == LIFT_CMD_BACKWARD ? -1 : 1);
    if (s.device == LIFT_DEV_INTAKE) v = -v; // the intake's "forward" (L1) spins the negative way
    const uint32_t runFor = s.mode == LIFT_RUN_STALL ? STALL_TIMEOUT_MS : (uint32_t)s.durationMs;
    slot = MotorSlot{true, nowMs + runFor, v, s.mode, 0, nowMs, 0};
    slot.run = ++runCount;
    return slot.run;
}

// Starts every step of the list that is due. Returns true once they have all been started and none is being
// waited for. serviceSlots() is what finishes the motor runs. (Caller holds mtx.)
static bool advancePlayback(const LiftStep *steps, int count, Playback &p, uint32_t nowMs) {
    while (true) {
        if (p.waitDevice >= 0) {
            const MotorSlot &slot = slots[p.waitDevice];
            if (slot.active && slot.run == p.waitRun) return false; // still going
            p.waitDevice = -1;
            // the next step's delay counts from now, when the one before it finished
            if (p.next < count) p.at = nowMs + (uint32_t)std::clamp(steps[p.next].delayMs, 0, 20000);
        }
        if (p.next >= count) return true;
        if ((int32_t)(nowMs - p.at) < 0) return false;
        LiftStep s = steps[p.next++];
        sanitizeStep(s);
        const uint32_t run = runStep(s, nowMs);
        if (!s.async && run != 0 && s.mode != LIFT_RUN_CONTINUOUS) {
            p.waitDevice = s.device;
            p.waitRun = run;
        } else if (p.next < count) {
            p.at += (uint32_t)std::clamp(steps[p.next].delayMs, 0, 20000); // from when this one started
        }
    }
}

static Playback newPlayback(const LiftStep *steps, uint32_t nowMs) {
    Playback p;
    p.at = nowMs + (uint32_t)std::clamp(steps[0].delayMs, 0, 20000);
    return p;
}

static void startCombo(int comboIdx, uint32_t nowMs) {
    if (comboIdx < 0 || comboIdx >= cfg.comboCount || cfg.combos[comboIdx].stepCount == 0) return;
    combo = Combo{true, comboIdx, newPlayback(cfg.combos[comboIdx].steps, nowMs)};
}

// === The arm on the high stages ==============================================
// A level whose scoring combo is the arm-stall-UP combo (Level5, Level6, Level7) is an arm-up stage: the arm
// stalls up WHILE the lift drives there (ARM_UP_DELAY_MS after it sets off), instead of after it arrives. Going from there to any other level, the
// arm stalls DOWN, also while the lift moves. (Drop positions leave the arm as it is.) The two combos are found
// by name, so renaming either in the lift tuner switches this off.
static const char *const ARM_UP_COMBO = "armstall_up";
static const char *const ARM_DOWN_COMBO = "arm_stall_d";
static constexpr uint32_t ARM_UP_DELAY_MS = 300; // going to Level5-7: the lift gets this head start on the arm
static std::atomic<uint32_t> armRun{0};  // the arm combo playing now: starting another stops the one before
static std::atomic<int> armPlaying{0};   // arm combos still running on their own task
static std::atomic<bool> armIsUp{false}; // the last arm combo started was the stall up
// Where the arm is as far as is known, for Reset robot and the R2 toggle only. Also set by a plan's liftCombo
// block and by R2, which must NOT change armIsUp: armIsUp makes the next level move stall the arm down (and
// wait for it), which plans that play the arm combos themselves do not expect.
static std::atomic<bool> armPosUp{false};

static void serviceSlots(uint32_t nowMs);

// Index of the combo called `name`, -1 if there is none. (Caller holds mtx.)
static int comboNamed(const char *name) {
    for (int i = 0; i < cfg.comboCount; i++)
        if (std::strcmp(cfg.combos[i].name, name) == 0) return i;
    return -1;
}

// (Caller holds mtx.)
static bool isArmUpLevel(const LiftLevel &l) {
    const int up = comboNamed(ARM_UP_COMBO);
    return up >= 0 && l.combo == up;
}

// Plays combo idx on its own task, alongside whatever the lift is doing, starting delayMs from now.
// (Caller holds mtx.)
static void startArmCombo(int idx, bool up, uint32_t delayMs = 0) {
    if (idx < 0 || idx >= cfg.comboCount || cfg.combos[idx].stepCount == 0) return;
    const uint32_t run = ++armRun;
    armIsUp = up;
    armPosUp = up;
    auto cb = std::make_shared<LiftCombo>(cfg.combos[idx]);
    armPlaying++;
    pros::Task([cb, run, delayMs] {
        Playback play = newPlayback(cb->steps, pros::millis() + delayMs);
        while (armRun == run) { // a newer arm combo takes over: this one stops starting steps
            const uint32_t nowMs = pros::millis();
            mtx.take();
            const bool done = advancePlayback(cb->steps, cb->stepCount, play, nowMs);
            serviceSlots(nowMs);
            mtx.give();
            if (done) break;
            pros::delay(10);
        }
        armPlaying--;
    });
}

// Going to level `l` (its scoring position): starts the arm combo that goes with it. Returns true when the arm
// stalls up for this level, so its combo must not play again on arrival. (Caller holds mtx.)
static bool armForLevel(const LiftLevel &l) {
    if (isArmUpLevel(l)) {
        startArmCombo(l.combo, true, ARM_UP_DELAY_MS);
        return true;
    }
    if (armIsUp) startArmCombo(comboNamed(ARM_DOWN_COMBO), false);
    return false;
}

static bool waitArm(uint32_t timeoutMs, bool (*cancelled)() = nullptr) {
    const uint32_t start = pros::millis();
    while (armPlaying > 0) {
        if ((cancelled && cancelled()) || pros::millis() - start >= timeoutMs) return false;
        pros::delay(10);
    }
    return true;
}

bool liftArmIsUp() { return armPosUp; }

bool liftArmStallDown(bool (*cancelled)()) {
    mtx.take();
    const int down = comboNamed(ARM_DOWN_COMBO);
    if (down >= 0) startArmCombo(down, false);
    mtx.give();
    if (down < 0) return false;
    if (waitArm(8000, cancelled)) return true;
    armRun++; // cancelled or stuck: stop it
    claw_arm.move_velocity(0);
    return false;
}

bool liftArmToggle() {
    mtx.take();
    const bool goUp = !armPosUp;
    const bool levelArmUp = armIsUp; // the level moves keep their own idea of the arm
    startArmCombo(comboNamed(goUp ? ARM_UP_COMBO : ARM_DOWN_COMBO), goUp);
    armIsUp = levelArmUp;
    armPosUp = goUp;
    mtx.give();
    return goUp;
}

static void goToLevel(int idx, uint32_t nowMs, bool toDrop = false) {
    idx = std::clamp(idx, 0, std::max(0, cfg.levelCount - 1));
    if (cfg.levelCount == 0) return;
    const LiftLevel &l = cfg.levels[idx];
    if (toDrop && l.dropAngle < 0) return;
    curLevel = idx;
    combo.active = false;
    targetAngle = std::max(LIFT_FLOOR_DEG, toDrop ? l.dropAngle : l.angle); // never below 0
    targetActive = true;
    targetSetMs = nowMs;
    arrivalCombo = toDrop ? l.dropCombo : l.combo;
    if (!toDrop && armForLevel(l)) arrivalCombo = -1; // the arm is already on its way up
    releaseOnArrival = toDrop;
    lift.move_absolute(targetAngle, 200);
}

static void resetActionState();

const char *liftTuningStepLevel(int direction) {
    mtx.take();
    uint32_t nowMs = pros::millis();
    if (cfg.levelCount > 0) {
        int next = curLevel < 0 ? (direction > 0 ? 0 : cfg.levelCount - 1) : std::clamp(curLevel + direction, 0, cfg.levelCount - 1);
        goToLevel(next, nowMs);
    }
    mtx.give();
    return liftTuningLevelName();
}

const char *liftTuningLevelName() { return curLevel >= 0 && curLevel < cfg.levelCount ? cfg.levels[curLevel].name : "--"; }
bool liftTuningDeviceBusy(int device) { return device >= 0 && device < LIFT_FIRST_PISTON && slots[device].active; }
bool liftTuningTargetActive() { return targetActive || liftTuningDeviceBusy(LIFT_DEV_LIFT); }
void liftTuningManualControl(int device, bool commanding) {
    static bool wasCommanding[LIFT_FIRST_PISTON];
    if (device < 0 || device >= LIFT_FIRST_PISTON) return;
    // Only a fresh press counts: the button that started a combo may well still be held.
    if (commanding && !wasCommanding[device]) {
        mtx.take();
        if (slots[device].active && slots[device].mode == LIFT_RUN_CONTINUOUS) slots[device].active = false;
        mtx.give();
    }
    wasCommanding[device] = commanding;
}
void liftTuningCancelTarget() {
    targetActive = false;
    arrivalCombo = -1;
    releaseOnArrival = false;
}

static void resetDriverActions() {
    curLevel = -1;
    liftTuningCancelTarget();
    combo.active = false;
    for (MotorSlot &s : slots) s.active = false;
    resetActionState();
    lastPos = lift.get_position();
}

void liftTuningBeginDriver() {
    mtx.take();
    if (cfg.startEnabled && !liftIsHomed()) lift.set_zero_position_all(cfg.startPosition);
    resetDriverActions();
    mtx.give();
}

void liftTuningResetDriverActions() {
    mtx.take();
    resetDriverActions();
    mtx.give();
}

// Timed motor steps keep driving until they expire. (Caller holds mtx.)
static void serviceSlots(uint32_t nowMs) {
    for (int d = 0; d < LIFT_FIRST_PISTON; d++) {
        if (!slots[d].active) continue;
        const bool expired = (int32_t)(nowMs - slots[d].until) >= 0;
        if (slots[d].mode == LIFT_RUN_ANGLE) {
            const double pos = motorAngleDeg(d);
            if (std::fabs(pos - slots[d].target) <= ANGLE_DONE_DEG) {
                slots[d].active = false; // there: the motor keeps holding the angle
            } else if (expired || (d == LIFT_DEV_LIFT && slots[d].target < pos && updateLiftLimitSwitch())) {
                slots[d].active = false; // cannot get there, or the lift is already on the bottom switch
                motorFor(d)->move_velocity(0);
            }
            continue;
        }
        // Downward lift steps slow down near the bottom and end at the floor.
        int velocity = slots[d].velocity;
        if (d == LIFT_DEV_LIFT && velocity < 0) {
            velocity = -liftDownRpm(-velocity);
            if (velocity == 0) {
                slots[d].active = false;
                motorFor(d)->move_velocity(0);
                continue;
            }
        }
        // Continuous and stall steps are not ended by their own time, so the lift going up needs a limit.
        const bool atTop = d == LIFT_DEV_LIFT && velocity > 0 &&
                           (slots[d].mode == LIFT_RUN_CONTINUOUS || slots[d].mode == LIFT_RUN_STALL) &&
                           liftPositionDeg() >= cfg.forwardLimit;
        const bool stalled = slots[d].mode == LIFT_RUN_STALL && hasStalled(d, slots[d], velocity, nowMs);
        if (atTop || stalled || (expired && slots[d].mode != LIFT_RUN_CONTINUOUS)) {
            slots[d].active = false;
            motorFor(d)->move_velocity(0);
        } else {
            motorFor(d)->move_velocity(velocity);
        }
    }
}

// -- Angle functions tied to a button --
static const pros::controller_digital_e_t kLiftButtons[LIFT_BUTTON_COUNT] = {
    pros::E_CONTROLLER_DIGITAL_R1, // index 0 = "no button", never read
    pros::E_CONTROLLER_DIGITAL_R1, pros::E_CONTROLLER_DIGITAL_R2, pros::E_CONTROLLER_DIGITAL_L1, pros::E_CONTROLLER_DIGITAL_L2,
    pros::E_CONTROLLER_DIGITAL_UP, pros::E_CONTROLLER_DIGITAL_DOWN, pros::E_CONTROLLER_DIGITAL_LEFT, pros::E_CONTROLLER_DIGITAL_RIGHT,
    pros::E_CONTROLLER_DIGITAL_X,  pros::E_CONTROLLER_DIGITAL_B,    pros::E_CONTROLLER_DIGITAL_Y,    pros::E_CONTROLLER_DIGITAL_A,
};
static bool actPrevHeld[LIFT_MAX_ACTIONS];  // button state last tick (tap detection)
static bool actArmed[LIFT_MAX_ACTIONS];     // TAP: armed, waiting for the lift to reach the angle
static bool actHoldFired[LIFT_MAX_ACTIONS]; // HOLD: already fired during this press
static bool intakeHeld[LIFT_MAX_INTAKE];    // intake button state last tick (press / release edges)
static bool intakePageActive = false;       // the on-robot INTAKE TUNER screen is open (L1 / L2 are free there)
static bool recording = false;              // the laptop is recording the controller: functions stay quiet
static bool liftLock = false;               // an angle combo owns the lift until the lift buttons are released
static int liftLockButton = LIFT_BTN_NONE;

static void resetActionState() {
    for (int i = 0; i < LIFT_MAX_ACTIONS; i++) actPrevHeld[i] = actArmed[i] = actHoldFired[i] = false;
    // A button that is already down when the state resets must not count as a fresh press.
    for (int i = 0; i < LIFT_MAX_INTAKE; i++)
        intakeHeld[i] = i < cfg.intakeCount && cfg.intake[i].button > LIFT_BTN_NONE &&
                        controller.get_digital(kLiftButtons[cfg.intake[i].button]);
    liftLock = false;
    liftLockButton = LIFT_BTN_NONE;
}

static bool comboDrivesLift(int comboIdx) {
    if (comboIdx < 0 || comboIdx >= cfg.comboCount) return false;
    for (int j = 0; j < cfg.combos[comboIdx].stepCount; j++)
        if (cfg.combos[comboIdx].steps[j].device == LIFT_DEV_LIFT) return true;
    return false;
}

// Starts a combo for a button-driven function; a combo that moves the lift locks R1/R2 out until
// they are released (see liftTuningManualLiftBlocked()).
static void fireCombo(int comboIdx, int button, uint32_t nowMs) {
    if (comboIdx < 0 || comboIdx >= cfg.comboCount) return;
    startCombo(comboIdx, nowMs);
    if (comboDrivesLift(comboIdx)) {
        liftLock = true;
        liftLockButton = button;
    }
}

// Plays what an angle function is set to do: its combo, or its single step.
static void fireAction(const LiftAction &a, uint32_t nowMs) {
    bool drivesLift;
    if (a.combo >= 0 && a.combo < cfg.comboCount) {
        startCombo(a.combo, nowMs);
        drivesLift = comboDrivesLift(a.combo);
    } else {
        runStep(a.step, nowMs);
        drivesLift = a.step.device == LIFT_DEV_LIFT;
    }
    if (drivesLift) {
        liftLock = true;
        liftLockButton = a.button;
    }
}

bool liftTuningManualLiftBlocked() { return liftLock; }

bool liftTuningArmed() {
    for (int i = 0; i < cfg.actionCount; i++)
        if (actArmed[i]) return true;
    return false;
}

void liftTuningStep() {
    uint32_t nowMs = pros::millis();
    mtx.take();
    double pos = lift.get_position();

    // Angle functions: fire when the lift crosses their angle -- and, if one is tied to a button,
    // only while that button is held (HOLD) or after it was tapped (TAP). In the on-robot tuner the
    // buttons belong to the tuner, so button-gated functions wait for driver control.
    for (int i = 0; i < cfg.actionCount; i++) {
        const LiftAction &a = cfg.actions[i];
        bool gated = a.button > LIFT_BTN_NONE && !liftTunerActive;
        bool held = false;
        if (gated) {
            held = controller.get_digital(kLiftButtons[a.button]);
            if (a.mode == LIFT_MODE_TAP && held && !actPrevHeld[i]) actArmed[i] = !actArmed[i];
            if (!held) actHoldFired[i] = false;
            actPrevHeld[i] = held;
        }
        bool rising = lastPos < a.angle && pos >= a.angle;
        bool falling = lastPos > a.angle && pos <= a.angle;
        if (recording) continue; // only the driver's own movements belong in a recording
        if (!((rising && a.when != LIFT_WHEN_FALLING) || (falling && a.when != LIFT_WHEN_RISING))) continue;
        if (a.button > LIFT_BTN_NONE) {
            if (!gated) continue;
            if (a.mode == LIFT_MODE_TAP) {
                if (!actArmed[i]) continue;
                actArmed[i] = false; // one shot: tap again to re-arm
            } else {
                if (!held || actHoldFired[i]) continue;
                actHoldFired[i] = true; // once per press
            }
        }
        fireAction(a, nowMs);
    }
    lastPos = pos;

    // Intake functions: a combo when an intake button is pressed (or released). Like the other
    // button-gated functions they wait for driver control, because the lift tuner owns the buttons --
    // except on the INTAKE TUNER screen, where L1 / L2 are free so you can try them.
    for (int i = 0; i < cfg.intakeCount; i++) {
        const LiftIntake &f = cfg.intake[i];
        if ((liftTunerActive && !intakePageActive) || f.button <= LIFT_BTN_NONE) {
            intakeHeld[i] = false;
            continue;
        }
        bool held = controller.get_digital(kLiftButtons[f.button]);
        bool pressedEdge = held && !intakeHeld[i], releasedEdge = !held && intakeHeld[i];
        intakeHeld[i] = held;
        if (recording) continue;
        if ((f.trigger == LIFT_TRIG_PRESSED && pressedEdge) || (f.trigger == LIFT_TRIG_RELEASED && releasedEdge))
            fireCombo(f.combo, f.button, nowMs);
    }

    // The lift lock lifts once the combo is done and the lift buttons (Y / B in driver control, R1 / R2 in
    // the on-robot tuner) and the trigger button are all let go.
    const bool liftStepEnding = slots[LIFT_DEV_LIFT].active && slots[LIFT_DEV_LIFT].mode != LIFT_RUN_CONTINUOUS;
    if (liftLock && !combo.active && !liftStepEnding &&
        !controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) && !controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) &&
        !controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) && !controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) &&
        !(liftLockButton > LIFT_BTN_NONE && controller.get_digital(kLiftButtons[liftLockButton])))
        liftLock = false;

    // Arrived at a level (or gave up waiting) -> play its combo.
    const bool arrived = std::fabs(pos - targetAngle) <= ARRIVED_DEG;
    if (targetActive && (arrived || nowMs - targetSetMs > 4000)) {
        targetActive = false;
        // Only if the lift really got there: after a timeout it would let go in the wrong place.
        if (releaseOnArrival && arrived) setClawPiston(true); // ON = open: let go
        releaseOnArrival = false;
        startCombo(arrivalCombo, nowMs); // does nothing for -1
        arrivalCombo = -1;
    }

    // Combo: each step waits for the one before it, unless that one is async.
    if (combo.active) {
        const LiftCombo &cb = cfg.combos[combo.level];
        if (advancePlayback(cb.steps, cb.stepCount, combo.play, nowMs)) combo.active = false;
    }

    serviceSlots(nowMs);
    mtx.give();
}

static bool liftRunningContinuously() {
    return slots[LIFT_DEV_LIFT].active && slots[LIFT_DEV_LIFT].mode == LIFT_RUN_CONTINUOUS;
}

// In autonomous nothing else services the steps once playback returns, and a lift left running
// continuously still has to stop at the bottom and at the forward limit.
static void guardContinuousLift() {
    static bool guarding = false;
    mtx.take();
    const bool start = !guarding && liftRunningContinuously();
    if (start) guarding = true;
    mtx.give();
    if (!start) return;
    pros::Task([] {
        while (true) {
            mtx.take();
            const bool running = liftRunningContinuously();
            if (running) serviceSlots(pros::millis());
            else guarding = false;
            mtx.give();
            if (!running) return;
            pros::delay(10);
        }
    });
}

void liftPlayCombo(const LiftStep *steps, int count, bool async) {
    if (!steps || count <= 0) return;
    if (async) { // run it on its own task and return straight away; `steps` must outlive it (static)
        pros::Task([steps, count] { liftPlayCombo(steps, count, false); });
        return;
    }
    count = std::min(count, LIFT_MAX_STEPS);
    Playback play = newPlayback(steps, pros::millis());
    while (true) {
        uint32_t nowMs = pros::millis();
        mtx.take();
        bool busy = !advancePlayback(steps, count, play, nowMs);
        serviceSlots(nowMs);
        for (const MotorSlot &s : slots) busy = busy || (s.active && s.mode != LIFT_RUN_CONTINUOUS);
        mtx.give();
        if (!busy) break;
        pros::delay(10);
    }
    guardContinuousLift();
}

// A plan's liftCombo block may stall the arm up or down by name: remember which, so Reset robot (and the
// R2 toggle) know where the arm is. (Caller holds mtx.)
static void noteArmCombo(int idx) {
    if (idx < 0 || idx >= cfg.comboCount) return;
    if (std::strcmp(cfg.combos[idx].name, ARM_UP_COMBO) == 0) armPosUp = true;
    else if (std::strcmp(cfg.combos[idx].name, ARM_DOWN_COMBO) == 0) armPosUp = false;
}

void liftRunCombo(int idx, bool async) {
    if (async) {
        mtx.take();
        noteArmCombo(idx); // right away, so a reset straight after still sees it
        mtx.give();
        pros::Task([idx] { liftRunCombo(idx, false); });
        return;
    }
    mtx.take();
    if (idx < 0 || idx >= cfg.comboCount) {
        mtx.give();
        return;
    }
    noteArmCombo(idx);
    const LiftCombo combo = cfg.combos[idx];
    mtx.give();
    liftPlayCombo(combo.steps, combo.stepCount, false);
}

// This level's LIFT position is not an angle: the lift drives up until it stalls (its DROP position is still an angle).
static const char *const STALL_UP_LEVEL = "Level4";

static void runLevelBlocking(int idx, bool toDrop, int timeoutMs, bool releaseOnArrival = true) {
    mtx.take();
    if (idx < 0 || idx >= cfg.levelCount || (toDrop && cfg.levels[idx].dropAngle < 0)) { mtx.give(); return; }
    double angle = std::max(LIFT_FLOOR_DEG, toDrop ? cfg.levels[idx].dropAngle : cfg.levels[idx].angle);
    int comboIdx = toDrop ? cfg.levels[idx].dropCombo : cfg.levels[idx].combo;
    // the arm goes up (or back down) alongside the lift, not after it
    const bool armStarted = !toDrop && (isArmUpLevel(cfg.levels[idx]) || armIsUp);
    if (!toDrop && armForLevel(cfg.levels[idx])) comboIdx = -1;
    LiftCombo cb = {};
    if (comboIdx >= 0 && comboIdx < cfg.comboCount) cb = cfg.combos[comboIdx];
    curLevel = idx;
    targetActive = false; // this call waits for the lift itself; liftTuningStep() has nothing to do
    if (!toDrop && std::strcmp(cfg.levels[idx].name, STALL_UP_LEVEL) == 0) {
        // Level4 (the top): no angle to aim for -- the lift drives up until it stalls on its end stop, then
        // holds where it stopped. (Aiming for its angle it often never got there.)
        lift.move_velocity(200);
        mtx.give();
        const uint32_t start = pros::millis();
        const double from = liftPositionDeg();
        uint32_t stillSince = 0;
        bool stalled = false;
        for (;;) {
            const uint32_t now = pros::millis();
            if (now - start >= static_cast<uint32_t>(std::max(0, timeoutMs))) break;
            double fastest = 0; // every lift motor has to have stopped; unplugged ones read a huge number
            for (double v : lift.get_actual_velocity_all())
                if (std::isfinite(v) && std::fabs(v) < 1000.0) fastest = std::max(fastest, std::fabs(v));
            if (now - start < STALL_GRACE_MS || fastest >= STALL_RPM) stillSince = 0;
            else if (!stillSince) stillSince = now;
            else if (now - stillSince >= STALL_HOLD_MS) { stalled = true; break; }
            pros::delay(10);
        }
        const double reached = liftPositionDeg();
        mtx.take();
        lift.move_absolute(reached, 200); // hold there instead of pushing into the end stop
        mtx.give();
        runlog::event("level %s: lift %.0f -> %.0f deg up to the stall in %d ms: %s", cfg.levels[idx].name, from,
                      reached, int(pros::millis() - start), stalled ? "stalled" : "NO stall before the timeout");
        if (cb.stepCount > 0) liftPlayCombo(cb.steps, cb.stepCount, false);
        if (armStarted) waitArm(8000);
        return;
    }
    lift.move_absolute(angle, 200);
    mtx.give();
    const uint32_t start = pros::millis();
    const double from = liftPositionDeg();
    const bool goingDown = toDrop && from > angle + ARRIVED_DEG;
    double stillPos = from;     // where the lift last moved from ...
    uint32_t stillSince = start; // ... and when
    bool stalledOnGoal = false;
    for (;;) {
        const double pos = liftPositionDeg();
        const uint32_t now = pros::millis();
        if (std::fabs(pos - angle) <= ARRIVED_DEG) break;
        if (now - start >= static_cast<uint32_t>(std::max(0, timeoutMs))) break;
        if (std::fabs(pos - stillPos) >= DROP_STALL_DEG) stillPos = pos, stillSince = now;
        if (goingDown && now - start >= DROP_STALL_GRACE_MS && now - stillSince >= DROP_STALL_MS &&
            pos <= from - DROP_MIN_TRAVEL_DEG) {
            stalledOnGoal = true; // the pin is down on the goal: the lift cannot go lower
            break;
        }
        pros::delay(10);
    }
    // At the drop position the claw opens, before the drop steps -- also when the pin came to rest on the goal
    // above it. Not after a timeout with the lift still up / moving (wrong place).
    const double reached = liftPositionDeg();
    const bool arrived = std::fabs(reached - angle) <= ARRIVED_DEG;
    if (toDrop && releaseOnArrival && (arrived || stalledOnGoal))
        setClawPiston(true); // ON = open: let go
    if (toDrop)
        runlog::event("drop %s: lift %.0f -> %.0f deg (drop at %.0f) in %d ms: %s", cfg.levels[idx].name, from,
                      reached, angle, int(pros::millis() - start),
                      arrived         ? "there, claw opened"
                      : stalledOnGoal ? "stopped on the goal above it, claw opened"
                                      : "NOT there in time, claw kept shut");
    if (cb.stepCount > 0) liftPlayCombo(cb.steps, cb.stepCount, false);
    if (armStarted) waitArm(8000); // done when the lift AND the arm are there
}

static std::atomic<int> asyncLevelRuns{0}; // levels still running on their own task

void liftRunLevel(int idx, bool toDrop, bool async, int timeoutMs) {
    if (!async) {
        runLevelBlocking(idx, toDrop, timeoutMs);
        return;
    }
    asyncLevelRuns++; // before the task starts, so a wait straight after this call sees it
    pros::Task([=] {
        runLevelBlocking(idx, toDrop, timeoutMs);
        asyncLevelRuns--;
    });
}

static void runAngleBlocking(double requested, int timeoutMs) {
    mtx.take();
    const double angle = std::clamp(requested, double(LIFT_FLOOR_DEG), double(cfg.forwardLimit));
    curLevel = -1; // not at a scoring level: shootToGoal() has nothing to drop from
    targetActive = false;
    arrivalCombo = -1;
    releaseOnArrival = false;
    lift.move_absolute(angle, 200);
    mtx.give();
    const uint32_t start = pros::millis();
    while (std::fabs(liftPositionDeg() - angle) > ARRIVED_DEG &&
           pros::millis() - start < static_cast<uint32_t>(std::max(0, timeoutMs)))
        pros::delay(10);
}

void liftRunAngle(double angle, bool async, int timeoutMs) {
    if (!async) {
        runAngleBlocking(angle, timeoutMs);
        return;
    }
    asyncLevelRuns++; // before the task starts, so a wait straight after this call sees it
    pros::Task([=] {
        runAngleBlocking(angle, timeoutMs);
        asyncLevelRuns--;
    });
}

void liftHomeAsync(bool (*cancelled)()) {
    liftTuningCancelTarget(); // nothing else may be driving the lift while it comes down
    asyncLevelRuns++;
    pros::Task([cancelled] {
        homeLift(true, cancelled);
        asyncLevelRuns--;
    });
}

bool liftWaitDone(int timeoutMs, bool (*cancelled)()) {
    const uint32_t start = pros::millis();
    while (asyncLevelRuns > 0) {
        if ((cancelled && cancelled()) || pros::millis() - start >= static_cast<uint32_t>(std::max(0, timeoutMs)))
            return false;
        pros::delay(10);
    }
    return true;
}

void liftGoToLevel(int idx, bool async) {
    liftRunLevel(idx, false, async, 4000);
}

void shootToGoal(int timeoutMs) {
    setClawPiston(false); // OFF = closed: hold on until the lift is at the drop position
    mtx.take();
    const int level = curLevel;
    const bool hasDrop = level >= 0 && level < cfg.levelCount && cfg.levels[level].dropAngle >= 0;
    mtx.give();
    if (hasDrop) runLevelBlocking(level, true, timeoutMs); // opens the claw on arrival
}

void liftDropAtLevel(int idx, bool async) {
    liftRunLevel(idx, true, async, 4000);
}

// Generated by tools/lift_tuner.py ("Save"): one function per combo and per level, each with an
// `async` parameter (false = wait until done, true = start it and carry on). Don't edit between the markers.
// LIFT-COMBO-FUNCS-BEGIN
void combo_armstall_up(bool async) {
    static const LiftStep steps[] = {
        {0, 4, 1, 100, 700, 3, 0, 0},  // Claw arm: Backward 100 rpm until it stalls
        {0, 6, 3, 100, 500, 0, 0, 0},  // Lift-arm orientation: Extend
        {0, 4, 1, 100, 500, 3, 0, 0},  // Claw arm: Backward 100 rpm until it stalls
    };
    liftPlayCombo(steps, 3, async);
}

void combo_arm_stall_down(bool async) {
    static const LiftStep steps[] = {
        {0, 4, 0, 100, 200, 0, 0, 0},  // Claw arm: Forward 100 rpm for 200 ms
        {0, 6, 4, 100, 500, 0, 0, 0},  // Lift-arm orientation: Retract
        {0, 4, 0, 100, 500, 3, 0, 0},  // Claw arm: Forward 100 rpm until it stalls
    };
    liftPlayCombo(steps, 3, async);
}

void level_Level1(bool async) { liftGoToLevel(0, async); }
void level_Level2(bool async) { liftGoToLevel(1, async); }
void level_Level3(bool async) { liftGoToLevel(2, async); }
void level_Level4(bool async) { liftGoToLevel(3, async); }
void level_Level5(bool async) { liftGoToLevel(4, async); }
void level_Level6(bool async) { liftGoToLevel(5, async); }
void level_Level7(bool async) { liftGoToLevel(6, async); }
void drop_Level2(bool async) { liftDropAtLevel(1, async); }
void drop_Level3(bool async) { liftDropAtLevel(2, async); }
void drop_Level4(bool async) { liftDropAtLevel(3, async); }
void drop_Level5(bool async) { liftDropAtLevel(4, async); }
void drop_Level6(bool async) { liftDropAtLevel(5, async); }
void drop_Level7(bool async) { liftDropAtLevel(6, async); }
// LIFT-COMBO-FUNCS-END

// === 3. On-robot tuner ======================================================
namespace {

// Requests from the laptop listener, consumed by the tuner loop.
struct Requests {
    bool go = false, stop = false;
    double goAngle = 0, jog = 0;
    bool jogPending = false;
    int devDev = -1, devCmd = 0, devSpeed = 100;
    int testAct = -1, testCombo = -1, runLevel = -1, runDrop = -1, testStepLevel = -1, testStepIdx = -1;
    bool configChanged = false;
    int record = -1; // 1 = start recording, 0 = end it, -1 = no request
    bool zeroed = false;
};
Requests req;
char statusMsg[40] = "";
uint32_t statusUntilMs = 0;
uint32_t laptopSeenMs = 0; // when the last "LT ..." line arrived (0 = never)
const uint32_t LAPTOP_TIMEOUT_MS = 2000;

void setStatus(const char *msg) {
    snprintf(statusMsg, sizeof(statusMsg), "%s", msg);
    statusUntilMs = pros::millis() + 2500;
}

// One line from the laptop tool ("LT ..."). The driver menu's link reader is the only thing that reads
// the USB input and hands lines here (two readers would steal lines from each other), so this runs
// whether or not a tuner screen is open. Settings edits always apply; commands that move things only
// act while a tuner screen is open -- a stale "GO" must not move the lift when the tuner opens later.
void handleLine(const char *line) {
    if (strncmp(line, "LT ", 3) != 0) return;
    double x;
    int i, j, k;
    mtx.take();
    laptopSeenMs = pros::millis();
    if (strncmp(line, "LT BEGIN", 8) == 0) {
        pending = cfg;
    } else if (strncmp(line, "LT APPLY", 8) == 0) {
        sanitizeTuning(pending);
        cfg = pending;
        if (curLevel >= cfg.levelCount) curLevel = -1;
        combo.active = false;
        resetActionState(); // action indexes may have shifted: nothing stays armed
        req.configChanged = true;
    } else if (strncmp(line, "LT ZERO", 7) == 0) {
        // Moves nothing, so it needs no tuner screen. Everything aiming at an old angle is dropped first.
        targetActive = false;
        arrivalCombo = -1;
        releaseOnArrival = false;
        combo.active = false;
        slots[LIFT_DEV_LIFT].active = false;
        if (liftZeroHere()) {
            lastPos = 0; // the jump to 0 is not the lift passing any angle
            curLevel = -1;
            req.zeroed = true;
            setStatus("Lift set to 0");
        }
    } else if (parseSettingLine(line, pending)) {
    } else if (!liftTunerActive) {
        // no tuner screen open: ignore everything that would move a motor
    } else if (sscanf(line, "LT GO %lf", &x) == 1) {
        req.go = true;
        req.goAngle = x;
    } else if (sscanf(line, "LT JOG %lf", &x) == 1) {
        req.jogPending = true;
        req.jog = x;
    } else if (strncmp(line, "LT STOP", 7) == 0) {
        req.stop = true;
    } else if (sscanf(line, "LT REC %d", &i) == 1) {
        req.record = i != 0;
    } else if (sscanf(line, "LT DEV %d %d %d", &i, &j, &k) == 3) {
        req.devDev = i; // any motor / piston except the drivetrain, run until LT STOP
        req.devCmd = j;
        req.devSpeed = k;
    } else if (sscanf(line, "LT TESTACT %d", &i) == 1) {
        req.testAct = i;
    } else if (sscanf(line, "LT TESTSTEP %d %d", &i, &j) == 2) {
        req.testStepLevel = i;
        req.testStepIdx = j;
    } else if (sscanf(line, "LT TESTCOMBO %d", &i) == 1) {
        req.testCombo = i;
    } else if (sscanf(line, "LT RUNLEVEL %d", &i) == 1) {
        req.runLevel = i;
    } else if (sscanf(line, "LT RUNDROP %d", &i) == 1) {
        req.runDrop = i;
    }
    mtx.give();
}

// Appends to buf (size n) at offset o.
void put(char *buf, size_t n, size_t &o, const char *fmt, ...) __attribute__((format(printf, 4, 5)));
void put(char *buf, size_t n, size_t &o, const char *fmt, ...) {
    if (o >= n) return;
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(buf + o, n - o, fmt, ap);
    va_end(ap);
    if (w > 0) o += (size_t)w;
}

void sendConfig(const LiftTuning &t) {
    static pros::Mutex bufMtx; // the tuner loop and the laptop link task can both get here
    static char buf[14000]; // room for every combo full of steps
    bufMtx.take();
    size_t o = 0;
    put(buf, sizeof(buf), o, "LTC|%d,%.2f,%.2f|", t.startEnabled ? 1 : 0, t.startPosition, t.forwardLimit);
    for (int i = 0; i < t.comboCount; i++) {
        const LiftCombo &cb = t.combos[i];
        put(buf, sizeof(buf), o, "%s%s:", i ? ";" : "", cb.name);
        for (int j = 0; j < cb.stepCount; j++) {
            const LiftStep &s = cb.steps[j];
            put(buf, sizeof(buf), o, "%s%d,%d,%d,%d,%d,%d,%d,%d", j ? "/" : "", s.delayMs, s.device, s.cmd, s.speed, s.durationMs,
                s.mode, s.angle, s.async);
        }
    }
    put(buf, sizeof(buf), o, "|");
    for (int i = 0; i < t.levelCount; i++)
        put(buf, sizeof(buf), o, "%s%s:%.2f:%d:%.2f:%d", i ? ";" : "", t.levels[i].name, t.levels[i].angle, t.levels[i].combo,
            t.levels[i].dropAngle, t.levels[i].dropCombo);
    put(buf, sizeof(buf), o, "|");
    for (int i = 0; i < t.actionCount; i++) {
        const LiftAction &a = t.actions[i];
        put(buf, sizeof(buf), o, "%s%.2f,%d,%d,%d,%d,%d,%d,%d,%d,%d", i ? ";" : "", a.angle, a.when, a.step.delayMs, a.step.device,
            a.step.cmd, a.step.speed, a.step.durationMs, a.combo, a.button, a.mode);
    }
    put(buf, sizeof(buf), o, "|");
    for (int i = 0; i < t.intakeCount; i++)
        put(buf, sizeof(buf), o, "%s%d,%d,%d", i ? ";" : "", t.intake[i].button, t.intake[i].trigger, t.intake[i].combo);
    printf("%s\n", buf);
    bufMtx.give();
}

// -- Recording the controller (the laptop turns what is sent here into a combo) --
int recSeq = 0;         // numbers the lines, so the laptop can tell if one went missing
int recLastState = -1;  // buttons and pistons in the last line sent
uint32_t recStartMs = 0;

int recButtons() {
    static const pros::controller_digital_e_t order[] = {
        pros::E_CONTROLLER_DIGITAL_R1, pros::E_CONTROLLER_DIGITAL_R2, pros::E_CONTROLLER_DIGITAL_X,
        pros::E_CONTROLLER_DIGITAL_A,  pros::E_CONTROLLER_DIGITAL_L1, pros::E_CONTROLLER_DIGITAL_L2};
    int mask = 0;
    for (int i = 0; i < 6; i++)
        if (controller.get_digital(order[i])) mask |= 1 << i;
    return mask;
}

// Sends a line if a button or piston changed since the last one (or if `force`).
void recSample(uint32_t nowMs, bool force) {
    const int buttons = recButtons();
    const int claw = clawPistonExtended() ? 1 : 0, orient = liftArmOrientationExtended() ? 1 : 0;
    const int state = buttons | claw << 6 | orient << 7;
    if (!force && state == recLastState) return;
    recLastState = state;
    printf("LTR|%d,%lu,%d,%d,%.1f,%.1f,%d,%d\n", recSeq++, (unsigned long)(nowMs - recStartMs), recording ? 1 : 0, buttons,
           liftPositionDeg(), motorAngleDeg(LIFT_DEV_CLAW_ARM), claw, orient);
}

void recStart(uint32_t nowMs) {
    mtx.take();
    recording = true;
    combo.active = false; // a combo still playing would end up in the recording
    mtx.give();
    recSeq = 0;
    recStartMs = nowMs;
    recSample(nowMs, true);
    setStatus("Recording...");
    controller.rumble(".");
}

void recStop(uint32_t nowMs) {
    if (!recording) return;
    recording = false;
    recSample(nowMs, true);
    setStatus("Recording ended");
    controller.rumble("..");
}

// -- Brain screen --
const uint32_t C_HEADER = 0x111620, C_DIVIDER = 0x222A36, C_TILE = 0x161C26, C_EDGE = 0x262F3C, C_TRACK = 0x2A323E;
const uint32_t C_TEXT = 0xE6EDF3, C_DIM = 0x8B949E, C_OK = 0x3FB950, C_WARM = 0xF0A830, C_HOT = 0xF85149, C_INFO = 0x58A6FF;
const uint32_t C_GOLD = 0xF2C230;
constexpr int kBackX0 = 396, kBackY0 = 4, kBackX1 = 470, kBackY1 = 36;

Canvas frame;

void drawScreen(const LiftTuning &t, double live, int sel, bool goalActive, bool comboRunning) {
    for (int y = 0; y < Canvas::H; y++) frame.fillRect(0, y, Canvas::W, y + 1, mixColor(0x0D1119, 0x07090D, y * 255 / (Canvas::H - 1)));
    frame.fillRect(0, 0, Canvas::W, 40, C_HEADER);
    frame.fillRect(0, 40, Canvas::W, 41, C_DIVIDER);
    frame.text(FONT_LARGE, 14, 7, "LIFT TUNER", C_TEXT);
    char buf[40];
    snprintf(buf, sizeof(buf), "%.1f\xC2\xB0", live);
    frame.text(FONT_LARGE, kBackX0 - 12, 7, buf, goalActive ? C_WARM : C_OK, Canvas::RIGHT);
    if (recording) frame.text(FONT_SMALL, 150, 14, "RECORDING", C_HOT);
    else if (comboRunning) frame.text(FONT_SMALL, 150, 14, "COMBO...", C_WARM);
    frame.card(kBackX0, kBackY0, kBackX1, kBackY1, 6, C_TILE, C_EDGE);
    frame.text(FONT_SMALL, (kBackX0 + kBackX1) / 2, 13, "< BACK", C_TEXT, Canvas::CENTER);

    // Gauge: where the lift is, with the start (gold), levels (blue) and limit (red) marked.
    double hi = std::max({t.forwardLimit, live, t.startPosition, 10.0});
    double lo = std::min({0.0, live, t.startPosition});
    for (int i = 0; i < t.levelCount; i++) hi = std::max(hi, t.levels[i].angle), lo = std::min(lo, t.levels[i].angle);
    hi *= 1.05;
    const int gx0 = 18, gx1 = 44, gy0 = 52, gy1 = 206;
    auto yOf = [&](double a) { return gy1 - (int)((a - lo) / (hi - lo) * (gy1 - gy0)); };
    frame.fillRoundRect(gx0, gy0, gx1, gy1, 5, C_TRACK);
    frame.fillRoundRect(gx0, std::min(yOf(live), gy1 - 4), gx1, gy1, 5, goalActive ? C_WARM : C_OK);
    for (int i = 0; i < t.levelCount; i++) frame.fillRect(gx0 - 6, yOf(t.levels[i].angle), gx1 + 6, yOf(t.levels[i].angle) + 2, C_INFO);
    frame.fillRect(gx0 - 6, yOf(t.forwardLimit), gx1 + 6, yOf(t.forwardLimit) + 2, C_HOT);
    if (t.startEnabled) frame.fillRect(gx0 - 8, yOf(t.startPosition) - 1, gx1 + 8, yOf(t.startPosition) + 2, C_GOLD);

    // Rows: START POSITION, then one per scoring level.
    const int rx0 = 74, rx1 = 470, rowH = 18, ry0 = 48;
    for (int r = 0; r <= t.levelCount; r++) {
        int y0 = ry0 + r * (rowH + 1), y1 = y0 + rowH;
        bool s = r == sel;
        frame.card(rx0, y0, rx1, y1, 5, s ? mixColor(C_TILE, C_INFO, 50) : C_TILE, s ? C_INFO : C_EDGE);
        if (r == 0) {
            frame.text(FONT_SMALL, rx0 + 10, y0 + 2, "START POSITION", t.startEnabled ? C_GOLD : C_DIM);
            snprintf(buf, sizeof(buf), t.startEnabled ? "%.1f" : "%.1f (off)", t.startPosition);
            frame.text(FONT_SMALL, rx1 - 10, y0 + 2, buf, t.startEnabled ? C_TEXT : C_DIM, Canvas::RIGHT);
        } else {
            const LiftLevel &l = t.levels[r - 1];
            frame.text(FONT_SMALL, rx0 + 10, y0 + 2, l.name, s ? C_TEXT : C_DIM);
            frame.text(FONT_SMALL, rx0 + 150, y0 + 2, l.combo >= 0 ? t.combos[l.combo].name : "no combo", C_DIM);
            if (l.dropAngle >= 0) snprintf(buf, sizeof(buf), "%.1f  drop %.1f", l.angle, l.dropAngle);
            else snprintf(buf, sizeof(buf), "%.1f", l.angle);
            frame.text(FONT_SMALL, rx1 - 10, y0 + 2, buf, C_TEXT, Canvas::RIGHT);
        }
    }

    bool showMsg = pros::millis() < statusUntilMs;
    frame.text(FONT_SMALL, 10, 222, showMsg ? statusMsg : "Sticks drive  R1/R2 lift  X/A arm  L1/L2 intake  B claw  RIGHT orient", showMsg ? C_OK : C_DIM);
    frame.present();
}

// The INTAKE TUNER page: one row per intake function (button, when, combo).
void drawIntakeScreen(const LiftTuning &t, int sel, bool comboRunning) {
    for (int y = 0; y < Canvas::H; y++) frame.fillRect(0, y, Canvas::W, y + 1, mixColor(0x0D1119, 0x07090D, y * 255 / (Canvas::H - 1)));
    frame.fillRect(0, 0, Canvas::W, 40, C_HEADER);
    frame.fillRect(0, 40, Canvas::W, 41, C_DIVIDER);
    frame.text(FONT_LARGE, 14, 7, "INTAKE TUNER", C_TEXT);
    if (recording) frame.text(FONT_SMALL, 466, 14, "RECORDING", C_HOT, Canvas::RIGHT);
    else if (comboRunning) frame.text(FONT_SMALL, 466, 14, "COMBO...", C_WARM, Canvas::RIGHT);
    frame.text(FONT_SMALL, 14, 50, "When an intake button is pressed or released, play a combo.", C_DIM);

    const int rx0 = 14, rx1 = 466, rowH = 30, ry0 = 74;
    for (int r = 0; r < LIFT_MAX_INTAKE; r++) {
        int y0 = ry0 + r * (rowH + 6), y1 = y0 + rowH;
        if (r >= t.intakeCount) {
            if (r == t.intakeCount) {
                frame.card(rx0, y0, rx1, y1, 5, C_HEADER, C_EDGE);
                frame.text(FONT_SMALL, rx0 + 12, y0 + 8, t.intakeCount == 0 ? "No intake functions yet. Press X to add one." : "Press X to add another", C_DIM);
            }
            continue;
        }
        const LiftIntake &f = t.intake[r];
        bool s = r == sel;
        frame.card(rx0, y0, rx1, y1, 5, s ? mixColor(C_TILE, C_INFO, 50) : C_TILE, s ? C_INFO : C_EDGE);
        frame.text(FONT_SMALL, rx0 + 12, y0 + 8, f.button == LIFT_BTN_L2 ? "L2  outtake" : "L1  intake", s ? C_TEXT : C_DIM);
        frame.text(FONT_SMALL, rx0 + 150, y0 + 8, f.trigger == LIFT_TRIG_RELEASED ? "when released" : "when pressed", s ? C_TEXT : C_DIM);
        bool hasCombo = f.combo >= 0 && f.combo < t.comboCount;
        frame.text(FONT_SMALL, rx1 - 12, y0 + 8, hasCombo ? t.combos[f.combo].name : "no combo", hasCombo ? C_OK : C_DIM, Canvas::RIGHT);
    }
    bool showMsg = pros::millis() < statusUntilMs;
    frame.text(FONT_SMALL, 10, 222, showMsg ? statusMsg : "Sticks drive, L1/L2 intake, R1/R2 lift, X/A arm, B/RIGHT pistons", showMsg ? C_OK : C_DIM);
    frame.present();
}

} // namespace

// page 0 = the lift tuner, page 1 = the intake tuner. Both share the laptop link, the saving and
// the executor; only the controller handling and the brain screen differ.
static void runTuner(int page) {
    liftTunerActive = true;
    intakePageActive = page == 1;
    const int sel = 0;
    bool goalActive = false;
    double goalAngle = 0;
    bool liftDrivenByHand = false, clawDrivenByHand = false, intakeDrivenByHand = false;
    bool driveDrivenByHand = false;
    bool prevPistonB = false, prevPistonRight = false;
    uint32_t lastStateMs = 0, lastConfigMs = 0, lastDrawMs = 0, lastPrintMs = 0;
    int printRow = 0;
    liftTuningBeginDriver(); // fresh executor state
    setStatus("Tuner ready");

    bool wasTouched = true; // ignore the touch that opened the tuner
    while (true) {
        bool backTapped = false;
        if (page == 0) {
            const auto touch = pros::screen::touch_status();
            const bool down = touch.touch_status != pros::E_TOUCH_RELEASED;
            backTapped = down && !wasTouched && touch.x >= kBackX0 && touch.x < kBackX1 &&
                         touch.y >= kBackY0 && touch.y < kBackY1;
            wasTouched = down;
        }
        if (driverMenuLeaveRequested() || backTapped) {
            recStop(pros::millis());
            lift.move_velocity(0);
            mtx.take();
            combo.active = false;
            targetActive = false;
            for (MotorSlot &s : slots) {
                if (s.active) motorFor((int)(&s - slots))->move_velocity(0);
                s.active = false;
            }
            mtx.give();
            driveByHand(0, 0);
            liftTunerActive = false;
            intakePageActive = false;
            controller.rumble("-");
            return;
        }
        uint32_t nowMs = pros::millis();
        updateLiftLimitSwitch();
        double live = liftPositionDeg();

        // -- Laptop requests --
        mtx.take();
        Requests r = req;
        req = Requests{};
        mtx.give();
        if (r.zeroed) {
            goalActive = false;
            live = liftPositionDeg();
        }
        if (r.record == 1) recStart(nowMs);
        else if (r.record == 0) recStop(nowMs);
        if (r.stop) {
            goalActive = false;
            lift.move_velocity(0);
            mtx.take();
            combo.active = false;
            targetActive = false;
            for (MotorSlot &s : slots) {
                if (s.active) motorFor((int)(&s - slots))->move_velocity(0);
                s.active = false;
            }
            mtx.give();
        }
        if (r.jogPending) {
            r.go = true;
            r.goAngle = live + r.jog;
        }
        if (r.go) {
            goalActive = true;
            goalAngle = std::max(LIFT_FLOOR_DEG, r.goAngle); // never below 0
            mtx.take();
            targetActive = false;
            mtx.give();
            lift.move_absolute(goalAngle, 150);
        }
        mtx.take();
        if (r.testAct >= 0 && r.testAct < cfg.actionCount) {
            const LiftAction &ta = cfg.actions[r.testAct];
            if (ta.combo >= 0 && ta.combo < cfg.comboCount) startCombo(ta.combo, nowMs);
            else runStep(ta.step, nowMs);
        }
        if (r.devDev >= LIFT_DEV_INTAKE && r.devDev < (int)LIFT_DEVICE_COUNT) // never the drivetrain
            runStep(LiftStep{0, r.devDev, r.devCmd, r.devSpeed, 10000}, nowMs);
        if (r.testStepLevel >= 0 && r.testStepLevel < cfg.comboCount && r.testStepIdx >= 0 && r.testStepIdx < cfg.combos[r.testStepLevel].stepCount)
            runStep(cfg.combos[r.testStepLevel].steps[r.testStepIdx], nowMs);
        if (r.testCombo >= 0) startCombo(r.testCombo, nowMs);
        if (r.runLevel >= 0 && r.runLevel < cfg.levelCount) {
            goalActive = false;
            goToLevel(r.runLevel, nowMs);
        }
        if (r.runDrop >= 0 && r.runDrop < cfg.levelCount && cfg.levels[r.runDrop].dropAngle >= 0) {
            goalActive = false;
            goToLevel(r.runDrop, nowMs, true);
        }
        mtx.give();
        if (r.configChanged) {
            lastConfigMs = 0;
            setStatus("Applied from laptop");
        }
        if (goalActive && std::fabs(live - goalAngle) < 3.0) goalActive = false;

        // Controller: the robot drives as in driver control; the tuner itself is run from the laptop window
        // (tools/lift_tuner.py). Left stick forward/back, right stick turn, R1/R2 lift up/down (down stops at 0
        // or the switch), X/A claw arm, L1/L2 intake/outtake, B claw piston, RIGHT lift-arm orientation.
        {
            auto held = [](pros::controller_digital_e_t b) { return controller.get_digital(b); };
            bool r1 = held(pros::E_CONTROLLER_DIGITAL_R1), r2 = held(pros::E_CONTROLLER_DIGITAL_R2);
            bool bx = held(pros::E_CONTROLLER_DIGITAL_X), ba = held(pros::E_CONTROLLER_DIGITAL_A);
            bool l1 = held(pros::E_CONTROLLER_DIGITAL_L1), l2 = held(pros::E_CONTROLLER_DIGITAL_L2);
            bool pb = held(pros::E_CONTROLLER_DIGITAL_B), pr = held(pros::E_CONTROLLER_DIGITAL_RIGHT);
            // Arcade drive. Idle sticks are left alone so a combo's drive step is not cancelled.
            int move = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
            if (std::abs(move) <= DRIVE_STICK_DEADBAND) move = 0;
            if (std::abs(turn) <= DRIVE_STICK_DEADBAND) turn = 0;
            liftTuningManualControl(LIFT_DEV_LIFT, r1 || r2);
            liftTuningManualControl(LIFT_DEV_CLAW_ARM, bx || ba);
            liftTuningManualControl(LIFT_DEV_INTAKE, l1 || l2);
            liftTuningManualControl(LIFT_DEV_LEFT_DRIVE, move != 0 || turn != 0);
            liftTuningManualControl(LIFT_DEV_RIGHT_DRIVE, move != 0 || turn != 0);
            if (move != 0 || turn != 0) {
                driveByHand(std::clamp(move + turn, -127, 127), std::clamp(move - turn, -127, 127));
                driveDrivenByHand = true;
            } else if (driveDrivenByHand) {
                driveDrivenByHand = false;
                driveByHand(0, 0);
            }
            if ((r1 || r2) && !liftTuningManualLiftBlocked()) {
                goalActive = false;
                liftTuningCancelTarget();
                const int downRpm = r1 ? 0 : liftDownRpm(100);
                if (r1) lift.move_velocity(200);
                else if (downRpm > 0) lift.move_velocity(-downRpm);
                else stopLift();
                liftDrivenByHand = true;
            } else if (liftDrivenByHand) {
                liftDrivenByHand = false;
                if (!liftTuningTargetActive()) stopLift();
            } else if (liftPositionDeg() < LIFT_FLOOR_DEG - 1.0 && !liftTuningManualLiftBlocked() &&
                       !liftTuningTargetActive()) {
                stopLift(); // sagged below 0 while idle
            }
            if (bx || ba) { claw_arm.move_velocity(bx ? 100 : -100); clawDrivenByHand = true; }
            else if (clawDrivenByHand) {
                clawDrivenByHand = false;
                if (!liftTuningDeviceBusy(LIFT_DEV_CLAW_ARM)) claw_arm.move_velocity(0);
            }
            if (l1 || l2) { intake2.move_velocity(l1 ? -600 : 600); intakeDrivenByHand = true; }
            else if (intakeDrivenByHand) {
                intakeDrivenByHand = false;
                if (!liftTuningDeviceBusy(LIFT_DEV_INTAKE)) intake2.move_velocity(0);
            }
            if (pb && !prevPistonB) toggleClawPiston();
            if (pr && !prevPistonRight) toggleLiftArmOrientation();
            prevPistonB = pb;
            prevPistonRight = pr;
        }

        liftTuningStep(); // angle functions, combos and timed steps work in the tuner too

        if (recording) {
            mtx.take();
            const bool laptopGone = pros::millis() - laptopSeenMs > LAPTOP_TIMEOUT_MS;
            mtx.give();
            if (laptopGone) recStop(nowMs); // nobody left to press Done
            else recSample(nowMs, false);
        }

        // -- Outputs --
        mtx.take();
        static LiftTuning snap; // static: too big for the stack
        snap = cfg;
        bool comboRunning = combo.active;
        int level = curLevel;
        mtx.give();
        if (nowMs - lastStateMs >= 150) {
            lastStateMs = nowMs;
            sendState(live, goalActive || targetActive, sel, level, comboRunning);
        }
        if (nowMs - lastConfigMs >= 1000) {
            lastConfigMs = nowMs;
            sendConfig(snap);
        }
        if (nowMs - lastDrawMs >= 100) {
            lastDrawMs = nowMs;
            if (page == 1) drawIntakeScreen(snap, sel, comboRunning);
            else drawScreen(snap, live, sel, goalActive || targetActive, comboRunning);
        }
        if (nowMs - lastPrintMs >= 120) { // controller screen: alternate two rows (row 0 is fieldctl's)
            lastPrintMs = nowMs;
            if (page == 1) {
                if (printRow == 0) controller.print(1, 0, "Intake tuner    ");
                else if (snap.intakeCount == 0) controller.print(2, 0, "none: X adds one");
                else {
                    const LiftIntake &f = snap.intake[std::min(sel, snap.intakeCount - 1)];
                    controller.print(2, 0, "> %s %c %-8s", f.button == LIFT_BTN_L2 ? "L2" : "L1", f.trigger == LIFT_TRIG_RELEASED ? 'r' : 'p',
                                     f.combo >= 0 && f.combo < snap.comboCount ? snap.combos[f.combo].name : "none");
                }
            } else if (printRow == 0) controller.print(1, 0, "Lift %7.1f      ", live);
            else if (sel == 0) controller.print(2, 0, "> START %7.1f  ", snap.startPosition);
            else controller.print(2, 0, "> %-6s %7.1f ", snap.levels[std::min(sel - 1, snap.levelCount - 1)].name,
                                   snap.levels[std::min(sel - 1, snap.levelCount - 1)].angle);
            printRow ^= 1;
        }
        pros::delay(20);
    }
}

void liftTuningHandleLine(const char *line) { handleLine(line); }

void liftTuningSendTelemetry() {
    if (liftTunerActive) return; // the tuner loop sends its own
    static uint32_t lastConfigMs = 0;
    static LiftTuning snap; // static: too big to put on the link task's stack
    const uint32_t nowMs = pros::millis();
    mtx.take();
    const bool laptopOpen = laptopSeenMs != 0 && nowMs - laptopSeenMs < LAPTOP_TIMEOUT_MS;
    const bool goalActive = targetActive, comboRunning = combo.active;
    const int level = curLevel;
    snap = cfg;
    mtx.give();
    if (!laptopOpen) return;
    sendState(liftPositionDeg(), goalActive, 0, level, comboRunning);
    if (nowMs - lastConfigMs >= 1000) {
        lastConfigMs = nowMs;
        sendConfig(snap);
    }
}
void liftTunerControl() { runTuner(0); }
void intakeTunerControl() { runTuner(1); }
