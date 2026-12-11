// -----------------------------------------------------------------------------
// LIFT TUNING (tournament build) -- the settings built into the code (LIFT-TUNING block below) and the
// executor: motor / piston steps, scoring combos, angle functions. The on-robot tuner screens and the
// laptop link are not part of this build.
// -----------------------------------------------------------------------------

#include "lift_tuning.hpp"
#include "functions.hpp"
#include "motors.hpp"
#include "pros/rtos.hpp"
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
