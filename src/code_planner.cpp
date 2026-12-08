// -----------------------------------------------------------------------------
// CODE PLANNER -- see include/code_planner.hpp for what it does and how it is used.
// -----------------------------------------------------------------------------

#include "code_planner.hpp"
#include "canvas.hpp"
#include "driver_menu.hpp"
#include "fieldctl/fieldctl.hpp"
#include "functions.hpp"
#include "lift_tuning.hpp"
#include "motors.hpp"
#include "plan_runner.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <string>
#include <vector>

namespace {

// -- Palette (same as the menu) --
const std::uint32_t BG = 0x0A0A0F, CARD = 0x161B22, CYAN = 0x00F0FF, ORANGE = 0xFF8C00, GREEN = 0x2ECC71;
const std::uint32_t RED = 0xFF4D4D, GRAY = 0x777777, AXIS = 0x2D2D38, FOOTER_BG = 0x18181F, WHITE = 0xFFFFFF;
const std::uint32_t SEL_BG = 0x1C2838, DIM = 0x444450;

// -- Settings --------------------------------------------------------------------
// One value per setting; a step uses the ones its type lists.
enum Id {
    X, Y, HDG, TIMEOUT, FWD, DIR, SIDE, MAXSPD, MINSPD, EXIT, LEAD, DRIFT, ASYNC, DECEL_IN, DECEL_SPD, DECEL_STEPS,
    INCHES, HOLD, STALL_MS, STALL_RPM, MS, DIST, LEVEL, LIFTPOS, WAITFOR, ANGLE, ARM_ANGLE, COMBO, CLAWSTATE, REACH,
    WALLPIN, USEIR, USEPOSE, FROM_INTAKE, SENSOR, STOP_NO_PIN, WAIT_RAISE, ID_COUNT
};

enum class Kind { NUMBER, CHOICE, LEVEL_NAME, COMBO_NAME };

struct Setting {
    const char *key;   // on the SD card
    const char *label; // on the screen
    Kind kind;
    float def, lo, hi;
    const char *const *choices; // CHOICE
    int count;                  // CHOICE
};

const char *const kNoYes[] = {"NO", "YES"};
const char *const kFwd[] = {"BACKWARDS", "FORWARDS"};
const char *const kDir[] = {"AUTO", "CW", "CCW"};
const char *const kSide[] = {"LEFT", "RIGHT"};
const char *const kLiftPos[] = {"LIFT", "DROP"};
const char *const kClaw[] = {"ON", "OFF"};

#define NUM(key, label, def, lo, hi) {key, label, Kind::NUMBER, def, lo, hi, nullptr, 0}
#define PICK(key, label, def, list) {key, label, Kind::CHOICE, def, 0, 0, list, (int)std::size(list)}
const Setting kSettings[ID_COUNT] = {
    NUM("x", "x (in)", 0, -200, 200),
    NUM("y", "y (in)", 0, -200, 200),
    NUM("theta", "heading (deg)", 0, -3600, 3600),
    NUM("timeout", "timeout (ms)", 2000, 0, 30000),
    PICK("forwards", "direction", 1, kFwd),
    PICK("turn", "turn way", 0, kDir),
    PICK("side", "locked side", 0, kSide),
    NUM("maxSpeed", "maxSpeed", 127, 0, 127),
    NUM("minSpeed", "minSpeed", 0, 0, 127),
    NUM("earlyExit", "earlyExitRange", 0, 0, 180),
    NUM("lead", "lead", 0.6f, 0, 1),
    NUM("drift", "horizontalDrift", 0, 0, 30),
    PICK("async", "async", 0, kNoYes),
    NUM("decelRange", "decel range (in)", 0, 0, 144),
    NUM("decelSpeed", "decel speed", 40, 0, 127),
    NUM("decelSteps", "decel steps", 1, 1, 8),
    NUM("inches", "inches (- back)", 12, -144, 144),
    PICK("hold", "hold position", 1, kNoYes),
    NUM("stallMs", "stalled for (ms)", 150, 0, 5000),
    NUM("stallRpm", "stall below rpm", 10, 0, 200),
    NUM("ms", "wait (ms)", 500, 0, 30000),
    NUM("distance", "in or deg", 10, 0, 3600),
    {"level", "level", Kind::LEVEL_NAME, 0, 0, 0, nullptr, 0},
    PICK("liftPos", "position", 0, kLiftPos),
    PICK("wait", "wait for it", 1, kNoYes),
    NUM("angle", "angle (deg)", 300, 0, 3000),
    NUM("armAngle", "deg from home", 90, 0, 3000),
    {"combo", "combo", Kind::COMBO_NAME, 0, 0, 0, nullptr, 0},
    PICK("claw", "claw", 0, kClaw),
    NUM("reach", "reach (in)", 10, 0, 30),
    PICK("wallPin", "wall pin", 0, kNoYes),
    PICK("useIR", "use IR sensor", 1, kNoYes),
    PICK("usePose", "use moveToPose", 0, kNoYes),
    PICK("fromIntake", "from intake", 0, kNoYes),
    PICK("sensor", "use claw sensor", 1, kNoYes),
    PICK("stopNoPin", "stop if no pin", 0, kNoYes),
    PICK("waitRaise", "wait for raise", 1, kNoYes),
};
#undef NUM
#undef PICK

// -- Step types ------------------------------------------------------------------
struct Override {
    Id id;
    float value;
};

struct Type {
    int kind;         // planRunner::Kind
    const char *key;  // on the SD card
    const char *name; // on the screen
    const char *call; // the start of its line in the list
    bool motion;      // which ADD page
    std::vector<Id> ids;
    std::vector<Override> defaults; // where they differ from the setting's own
};

using namespace planRunner;

const std::vector<Type> &types() {
    static const std::vector<Type> list = {
        {TURN_HDG, "turnToHeading", "TURN HEADING", "turnToHeading", true,
         {HDG, TIMEOUT, DIR, MAXSPD, MINSPD, EXIT, ASYNC}, {}},
        {TURN_PT, "turnToPoint", "TURN POINT", "turnToPoint", true,
         {X, Y, TIMEOUT, FWD, DIR, MAXSPD, MINSPD, EXIT, ASYNC}, {}},
        {SWING_HDG, "swingToHeading", "SWING HEADING", "swingToHeading", true,
         {HDG, SIDE, TIMEOUT, DIR, MAXSPD, MINSPD, EXIT}, {}},
        {SWING_PT, "swingToPoint", "SWING POINT", "swingToPoint", true,
         {X, Y, SIDE, TIMEOUT, FWD, DIR, MAXSPD, MINSPD, EXIT}, {}},
        {MOVE_PT, "moveToPoint", "MOVE POINT", "moveToPoint", true,
         {X, Y, TIMEOUT, FWD, MAXSPD, MINSPD, EXIT, DECEL_IN, DECEL_SPD, DECEL_STEPS, ASYNC}, {}},
        {MOVE_POSE, "moveToPose", "MOVE POSE", "moveToPose", true,
         {X, Y, HDG, TIMEOUT, FWD, LEAD, DRIFT, MAXSPD, MINSPD, EXIT, ASYNC}, {}},
        {DRIVE_STRAIGHT, "driveStraight", "DRIVE STRAIGHT", "driveStraight", true,
         {INCHES, TIMEOUT, MAXSPD}, {{TIMEOUT, 1500}, {MAXSPD, 80}}},
        {HOLD_TURN, "turnHold", "HOLD TURN", "turnHold", true, {HDG, TIMEOUT, MAXSPD, HOLD}, {}},
        {STALL_RESET, "stallReset", "STALL RESET", "driveUntilStall", true,
         {X, Y, HDG, TIMEOUT, FWD, MAXSPD, MINSPD, STALL_MS, STALL_RPM}, {{MAXSPD, 60}, {MINSPD, 30}}},
        {SET_POSE, "setPose", "SET POSE", "setPose", true, {X, Y, HDG}, {}},
        {WAIT, "wait", "WAIT", "delay", true, {MS}, {}},
        {WAIT_DONE, "waitDone", "WAIT DONE", "waitUntilDone", true, {}, {}},
        {WAIT_UNTIL, "waitUntil", "WAIT UNTIL", "waitUntil", true, {DIST}, {}},

        {LIFT_LEVEL, "liftLevel", "LIFT LEVEL", "liftRunLevel", false, {LEVEL, LIFTPOS, WAITFOR, TIMEOUT}, {}},
        {LIFT_ANGLE, "liftAngle", "LIFT ANGLE", "liftRunAngle", false, {ANGLE, WAITFOR, TIMEOUT}, {}},
        {LIFT_COMBO, "liftCombo", "LIFT COMBO", "liftRunCombo", false, {COMBO, WAITFOR}, {}},
        {LIFT_WAIT, "liftWait", "LIFT WAIT", "liftWaitDone", false, {TIMEOUT}, {}},
        {HOME_LIFT, "homeLift", "HOME LIFT", "homeLift", false, {WAITFOR}, {}},
        {CLAW, "claw", "CLAW", "claw", false, {CLAWSTATE}, {}},
        {CLAW_ARM_ANGLE, "clawArm", "CLAW ARM ANGLE", "clawArmRunAngle", false, {ARM_ANGLE, WAITFOR, TIMEOUT}, {}},
        {HOME_CLAW_ARM, "homeArm", "HOME CLAW ARM", "homeLiftArm", false, {}, {}},
        {GO_PIN, "goToPin", "GO TO PIN", "goToPin", false,
         {X, Y, LEVEL, TIMEOUT, FWD, MAXSPD, REACH, DECEL_IN, DECEL_SPD, EXIT, WALLPIN, USEIR, USEPOSE},
         {{TIMEOUT, 3000}, {DECEL_IN, 10}, {EXIT, 2}}},
        {PIN_PICKUP, "pinPickup", "PIN PICKUP", "pinPickup", false,
         {MS, FROM_INTAKE, SENSOR, STOP_NO_PIN, WAIT_RAISE}, {}},
        {SHOOT, "shoot", "SHOOT TO GOAL", "shootToGoal", false, {TIMEOUT}, {}},
    };
    return list;
}

struct Block {
    int type = 0; // index into types()
    float v[ID_COUNT] = {};
};

Block newBlock(int type) {
    Block b;
    b.type = type;
    for (int i = 0; i < ID_COUNT; i++) b.v[i] = kSettings[i].def;
    for (const Override &o : types()[type].defaults) b.v[o.id] = o.value;
    return b;
}

int choiceCount(Id id) {
    const Setting &s = kSettings[id];
    if (s.kind == Kind::LEVEL_NAME) return liftTuningLevelCount();
    if (s.kind == Kind::COMBO_NAME) return liftTuningComboCount();
    return s.count;
}

void clampValue(Block &b, Id id) {
    const Setting &s = kSettings[id];
    if (s.kind == Kind::NUMBER) {
        b.v[id] = std::isfinite(b.v[id]) ? std::clamp(b.v[id], s.lo, s.hi) : s.def;
    } else {
        b.v[id] = (float)std::clamp((int)std::lround(b.v[id]), 0, std::max(0, choiceCount(id) - 1));
    }
}

// A number without needless zeros: 24, -3.5, 0.65
std::string number(float v) {
    char buf[24];
    std::snprintf(buf, sizeof(buf), "%.2f", v);
    std::string s = buf;
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
    return s == "-0" ? "0" : s;
}

std::string valueText(const Block &b, Id id) {
    const Setting &s = kSettings[id];
    const int i = (int)std::lround(b.v[id]);
    if (s.kind == Kind::NUMBER) return number(b.v[id]);
    if (s.kind == Kind::LEVEL_NAME) return liftTuningLevelNameAt(i);
    if (s.kind == Kind::COMBO_NAME) return liftTuningComboNameAt(i);
    return s.choices[std::clamp(i, 0, s.count - 1)];
}

// The step as the list shows it: the call and its main values.
std::string summary(const Block &b) {
    const Type &t = types()[b.type];
    auto n = [&](Id id) { return number(b.v[id]); };
    auto yes = [&](Id id) { return b.v[id] > 0.5f; };
    std::string args;
    switch (t.kind) {
    case TURN_HDG: args = n(HDG); break;
    case SWING_HDG: args = n(HDG) + ", " + valueText(b, SIDE); break;
    case TURN_PT:
    case MOVE_PT: args = n(X) + ", " + n(Y); break;
    case SWING_PT: args = n(X) + ", " + n(Y) + ", " + valueText(b, SIDE); break;
    case MOVE_POSE:
    case SET_POSE:
    case STALL_RESET: args = n(X) + ", " + n(Y) + ", " + n(HDG); break;
    case DRIVE_STRAIGHT: args = n(INCHES); break;
    case HOLD_TURN: args = n(HDG); break;
    case WAIT: args = n(MS); break;
    case WAIT_UNTIL: args = n(DIST); break;
    case LIFT_LEVEL: args = valueText(b, LEVEL) + ", " + valueText(b, LIFTPOS); break;
    case LIFT_ANGLE: args = n(ANGLE); break;
    case LIFT_COMBO: args = valueText(b, COMBO); break;
    case LIFT_WAIT:
    case SHOOT: args = n(TIMEOUT); break;
    case CLAW: args = valueText(b, CLAWSTATE); break;
    case CLAW_ARM_ANGLE: args = n(ARM_ANGLE); break;
    case GO_PIN: args = n(X) + ", " + n(Y) + ", " + valueText(b, LEVEL); break;
    case PIN_PICKUP: args = n(MS) + (yes(FROM_INTAKE) ? ", intake" : ""); break;
    default: break;
    }
    std::string s = std::string(t.call) + "(" + args + ")";
    bool backwards = false, async = false;
    for (Id id : t.ids) {
        if (id == FWD) backwards = !yes(FWD);
        if (id == ASYNC) async = yes(ASYNC);
        if (id == WAITFOR) async = !yes(WAITFOR);
    }
    if (backwards) s += " BWD";
    if (async) s += " async";
    return s;
}

// What the runner is told to do (the meaning of each field: runStep() in laptop_plan.cpp).
Step toStep(const Block &b) {
    auto yes = [&](Id id) { return b.v[id] > 0.5f; };
    auto whole = [&](Id id) { return (int)std::lround(b.v[id]); };
    Step s;
    s.kind = types()[b.type].kind;
    s.x = b.v[X];
    s.y = b.v[Y];
    s.theta = b.v[HDG];
    s.timeoutMs = whole(TIMEOUT);
    s.forwards = yes(FWD);
    s.dirIdx = whole(DIR);
    s.sideIdx = whole(SIDE);
    s.maxSpeed = b.v[MAXSPD];
    s.minSpeed = b.v[MINSPD];
    s.earlyExit = b.v[EXIT];
    s.lead = b.v[LEAD];
    s.drift = b.v[DRIFT];
    switch (s.kind) {
    case TURN_HDG:
    case TURN_PT:
    case MOVE_POSE: s.async = yes(ASYNC); break;
    case MOVE_PT:
        s.async = yes(ASYNC);
        s.dirIdx = 0; // 1 would make it a strict drive
        s.sideIdx = whole(DECEL_STEPS);
        s.lead = b.v[DECEL_SPD];
        s.drift = b.v[DECEL_IN];
        break;
    case DRIVE_STRAIGHT:
        s.theta = std::fabs(b.v[INCHES]);
        s.forwards = b.v[INCHES] >= 0;
        break;
    case HOLD_TURN: s.sideIdx = yes(HOLD) ? 0 : 1; break;
    case STALL_RESET:
        s.earlyExit = b.v[STALL_MS];
        s.drift = b.v[STALL_RPM];
        break;
    case WAIT: s.timeoutMs = whole(MS); break;
    case WAIT_UNTIL: s.theta = b.v[DIST]; break;
    case LIFT_LEVEL:
        s.dirIdx = whole(LEVEL);
        s.sideIdx = yes(WAITFOR) ? 0 : 1;
        s.drift = whole(LIFTPOS) == 1 ? 1.0f : 0.0f;
        break;
    case LIFT_ANGLE:
        s.theta = b.v[ANGLE];
        s.sideIdx = yes(WAITFOR) ? 0 : 1;
        break;
    case LIFT_COMBO:
        s.dirIdx = whole(COMBO);
        s.sideIdx = yes(WAITFOR) ? 0 : 1;
        break;
    case HOME_LIFT: s.sideIdx = yes(WAITFOR) ? 0 : 1; break;
    case CLAW: s.sideIdx = whole(CLAWSTATE); break;
    case CLAW_ARM_ANGLE:
        s.theta = b.v[ARM_ANGLE];
        s.sideIdx = yes(WAITFOR) ? 0 : 1;
        break;
    case GO_PIN:
        s.dirIdx = whole(LEVEL);
        s.sideIdx = (yes(WALLPIN) ? 1 : 0) | 2 | (yes(USEIR) ? 0 : 4) | (yes(USEPOSE) ? 8 : 0); // 2: no camera
        s.earlyExit = b.v[REACH];
        s.minSpeed = b.v[EXIT]; // (a pin drive's minSpeed slot carries earlyExitRange)
        s.lead = b.v[DECEL_SPD];
        s.drift = b.v[DECEL_IN];
        break;
    case PIN_PICKUP:
        s.timeoutMs = whole(MS);
        s.sideIdx = (yes(FROM_INTAKE) ? 1 : 0) | (yes(SENSOR) ? 0 : 2) | (yes(STOP_NO_PIN) ? 4 : 0) |
                    (yes(WAIT_RAISE) ? 0 : 8);
        break;
    default: break;
    }
    return s;
}

// -- The routine -----------------------------------------------------------------
const char *const kSavePath = "/usd/codeplan.txt";
constexpr int kMaxBlocks = 100;
std::vector<Block> plan; // kept between visits
bool loaded = false;
bool saved = false; // the SD card holds what is on the screen

void load() {
    if (loaded || !pros::usd::is_installed()) return;
    loaded = true;
    FILE *file = std::fopen(kSavePath, "r");
    if (!file) return;
    // one step a line:  type key=value key=value ...  (anything unknown is passed over)
    char line[512];
    plan.clear();
    while (std::fgets(line, sizeof(line), file) && (int)plan.size() < kMaxBlocks) {
        char *word = std::strtok(line, " \r\n");
        if (!word) continue;
        int type = -1;
        for (int i = 0; i < (int)types().size(); i++)
            if (std::strcmp(word, types()[i].key) == 0) type = i;
        if (type < 0) continue;
        Block b = newBlock(type);
        while ((word = std::strtok(nullptr, " \r\n"))) {
            char *equals = std::strchr(word, '=');
            if (!equals) continue;
            *equals = '\0';
            for (Id id : types()[type].ids)
                if (std::strcmp(word, kSettings[id].key) == 0) {
                    b.v[id] = std::strtof(equals + 1, nullptr);
                    clampValue(b, id);
                }
        }
        plan.push_back(b);
    }
    std::fclose(file);
    saved = true;
}

void save() {
    saved = false;
    if (!pros::usd::is_installed()) return;
    FILE *file = std::fopen(kSavePath, "w");
    if (!file) return;
    bool good = true;
    for (const Block &b : plan) {
        std::string line = types()[b.type].key;
        for (Id id : types()[b.type].ids) line += std::string(" ") + kSettings[id].key + "=" + number(b.v[id]);
        good = std::fprintf(file, "%s\n", line.c_str()) > 0 && good;
    }
    saved = std::fclose(file) == 0 && good;
}

// -- Screen ----------------------------------------------------------------------
struct Rect {
    int x0, y0, x1, y1;
};
bool inRect(const Rect &r, int x, int y) { return x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1; }

enum class Page { LIST, ADD, EDIT };

Canvas frame;
Page page = Page::LIST;
int selected = 0;      // block in the list
int listTop = 0;       // first block shown
int field = 0;         // setting being edited
int fieldTop = 0;      // first setting shown
std::string typed;     // what has been typed into it so far, "" = nothing yet
bool addMotions = true;
const char *notice = ""; // why RUN did nothing

const Rect kBack = {396, 14, 468, 40};

// list page
constexpr int kRows = 5, kRowY = 56, kRowH = 28;
Rect listRow(int i) { return {10, kRowY + i * kRowH, 390, kRowY + i * kRowH + kRowH - 3}; }
const Rect kPageUp = {396, 56, 470, 89}, kPageDown = {396, 92, 470, 125};
const Rect kMoveUp = {396, 128, 470, 161}, kMoveDown = {396, 164, 470, 193};
enum { B_ADD, B_EDIT, B_COPY, B_DELETE, B_STEP, B_RUN, B_COUNT };
const char *const kButtonNames[B_COUNT] = {"+ ADD", "EDIT", "COPY", "DELETE", "RUN 1", "RUN ALL"};
Rect bottomButton(int i) { return {10 + i * 77, 200, 10 + i * 77 + 73, 236}; }
const Rect kStop = {10, 200, 470, 236};

// add page
const Rect kTabMotion = {10, 56, 238, 82}, kTabOther = {242, 56, 470, 82};
Rect typeCard(int i) {
    const int x = 10 + (i % 4) * 116, y = 90 + (i / 4) * 37;
    return {x, y, x + 112, y + 33};
}
std::vector<int> typesOnPage() {
    std::vector<int> out;
    for (int i = 0; i < (int)types().size(); i++)
        if (types()[i].motion == addMotions) out.push_back(i);
    return out;
}

// edit page
constexpr int kFields = 6;
Rect fieldRow(int i) { return {10, 56 + i * 25, 262, 56 + i * 25 + 22}; }
const Rect kFieldsUp = {10, 210, 134, 236}, kFieldsDown = {138, 210, 262, 236};
const char *const kKeys[16] = {"7", "8", "9", "DEL", "4", "5", "6", "CLR", "1", "2", "3", "+/-", "0", ".", "HERE", "DONE"};
Rect keyRect(int i) {
    const int x = 270 + (i % 4) * 51, y = 88 + (i / 4) * 37;
    return {x, y, x + 47, y + 34};
}
const Rect kPrev = {270, 96, 367, 150}, kNext = {373, 96, 470, 150}, kDone = {270, 199, 470, 236};

void button(const Rect &r, const char *label, std::uint32_t fill = CARD, std::uint32_t color = WHITE) {
    frame.card(r.x0, r.y0, r.x1, r.y1, 6, fill, AXIS);
    frame.text(FONT_SMALL, (r.x0 + r.x1) / 2, (r.y0 + r.y1) / 2 - 8, label, color, Canvas::CENTER);
}

void header(const char *title, const char *crumb, std::uint32_t crumbColor = 0x1A1A1A) {
    frame.fillRect(0, 0, Canvas::W, Canvas::H, BG);
    frame.fillRoundRect(5, 5, 475, 50, 8, CYAN);
    frame.text(FONT_MEDIUM, 20, 9, title, 0x000000);
    frame.text(FONT_SMALL, 20, 31, crumb, crumbColor);
    frame.fillRoundRect(kBack.x0, kBack.y0, kBack.x1, kBack.y1, 6, BG);
    frame.text(FONT_SMALL, kBack.x0 + 12, kBack.y0 + 7, "< BACK", 0xCCCCCC);
}

// Cuts a line to fit `width` pixels.
std::string fitted(const std::string &text, int width) {
    std::string s = text;
    if (frame.textWidth(FONT_SMALL, s.c_str()) <= width) return s;
    while (!s.empty() && frame.textWidth(FONT_SMALL, (s + "..").c_str()) > width) s.pop_back();
    return s + "..";
}

void drawList() {
    const Status st = status();
    const bool running = st == RUNNING;
    const lemlib::Pose pose = chassis.getPose();
    const char *state = running ? "RUNNING" : st == DONE ? "DONE" : st == CANCELLED ? "STOPPED" : "ready";
    char crumb[96];
    if (*notice)
        std::snprintf(crumb, sizeof(crumb), "%s", notice);
    else
        std::snprintf(crumb, sizeof(crumb), "%s   x %.1f  y %.1f  hdg %.0f%s", state, pose.x, pose.y, pose.theta,
                      saved || plan.empty() ? "" : "   NOT SAVED");
    header("CODE PLANNER", crumb);

    const int count = (int)plan.size();
    if (running && currentStep() >= 0) listTop = currentStep() - kRows / 2;
    listTop = std::clamp(listTop, 0, std::max(0, count - kRows));
    if (!count) {
        frame.text(FONT_MEDIUM, 200, 100, "No steps yet", WHITE, Canvas::CENTER);
        frame.text(FONT_SMALL, 200, 126, "Tap + ADD. Start with SET POSE (under motion).", GRAY, Canvas::CENTER);
    }
    for (int row = 0; row < kRows && listTop + row < count; row++) {
        const int i = listTop + row;
        const Rect r = listRow(row);
        const bool now = running && i == currentStep();
        const bool sel = !running && i == selected;
        frame.card(r.x0, r.y0, r.x1, r.y1, 5, now || sel ? SEL_BG : CARD, now ? GREEN : sel ? CYAN : AXIS);
        char index[8];
        std::snprintf(index, sizeof(index), "%d", i + 1);
        frame.text(FONT_SMALL, r.x0 + 28, r.y0 + 4, index, now ? GREEN : CYAN, Canvas::RIGHT);
        frame.text(FONT_SMALL, r.x0 + 36, r.y0 + 4, fitted(summary(plan[i]), r.x1 - r.x0 - 42).c_str(), WHITE);
    }

    const std::uint32_t off = DIM;
    button(kPageUp, "PAGE UP", CARD, !running && listTop > 0 ? WHITE : off);
    button(kPageDown, "PAGE DN", CARD, !running && listTop + kRows < count ? WHITE : off);
    button(kMoveUp, "MOVE UP", CARD, !running && selected > 0 && count ? WHITE : off);
    button(kMoveDown, "MOVE DN", CARD, !running && selected + 1 < count ? WHITE : off);
    if (running) {
        frame.fillRoundRect(kStop.x0, kStop.y0, kStop.x1, kStop.y1, 8, RED);
        frame.text(FONT_MEDIUM, 240, kStop.y0 + 9, "STOP", 0x000000, Canvas::CENTER);
    } else {
        for (int i = 0; i < B_COUNT; i++) {
            const bool usable = i == B_ADD || count > 0;
            button(bottomButton(i), kButtonNames[i], i == B_RUN && usable ? 0x123D27 : CARD,
                   !usable ? off : i == B_DELETE ? RED : i == B_RUN || i == B_STEP ? GREEN : WHITE);
        }
    }
}

void drawAdd() {
    header("ADD A STEP", "it goes in after the selected one");
    button(kTabMotion, "MOTION", addMotions ? SEL_BG : CARD, addMotions ? CYAN : GRAY);
    button(kTabOther, "ROBOT FUNCTIONS", addMotions ? CARD : SEL_BG, addMotions ? GRAY : CYAN);
    const std::vector<int> shown = typesOnPage();
    for (int i = 0; i < (int)shown.size() && i < 16; i++)
        button(typeCard(i), fitted(types()[shown[i]].name, 108).c_str());
}

void drawEdit() {
    const Block &b = plan[selected];
    const Type &t = types()[b.type];
    char crumb[48];
    std::snprintf(crumb, sizeof(crumb), "step %d of %d", selected + 1, (int)plan.size());
    header(t.name, crumb);

    const int count = (int)t.ids.size();
    if (!count) {
        frame.text(FONT_MEDIUM, 136, 110, "Nothing to set", WHITE, Canvas::CENTER);
        button(kDone, "DONE", SEL_BG, CYAN);
        return;
    }
    for (int row = 0; row < kFields && fieldTop + row < count; row++) {
        const int i = fieldTop + row;
        const Rect r = fieldRow(row);
        const bool sel = i == field;
        frame.card(r.x0, r.y0, r.x1, r.y1, 5, sel ? SEL_BG : CARD, sel ? CYAN : AXIS);
        frame.text(FONT_SMALL, r.x0 + 8, r.y0 + 3, kSettings[t.ids[i]].label, sel ? WHITE : GRAY);
        frame.text(FONT_SMALL, r.x1 - 8, r.y0 + 3, fitted(valueText(b, t.ids[i]), 112).c_str(), sel ? CYAN : WHITE,
                   Canvas::RIGHT);
    }
    if (count > kFields) {
        button(kFieldsUp, "PAGE UP", CARD, fieldTop > 0 ? WHITE : DIM);
        button(kFieldsDown, "PAGE DN", CARD, fieldTop + kFields < count ? WHITE : DIM);
    }

    const Id id = t.ids[field];
    const bool isNumber = kSettings[id].kind == Kind::NUMBER;
    frame.card(270, 56, 470, 82, 5, CARD, ORANGE);
    const std::string shown = typed.empty() ? valueText(b, id) : typed;
    frame.text(FONT_MEDIUM, 462, 59, fitted(shown, 180).c_str(), ORANGE, Canvas::RIGHT);
    if (isNumber) {
        const bool pose = id == X || id == Y || id == HDG;
        for (int i = 0; i < 16; i++) {
            const bool here = std::strcmp(kKeys[i], "HERE") == 0, done = i == 15;
            button(keyRect(i), kKeys[i], done ? SEL_BG : CARD, done ? CYAN : here ? (pose ? GREEN : DIM) : WHITE);
        }
    } else {
        button(kPrev, "< PREV");
        button(kNext, "NEXT >");
        button(kDone, "DONE", SEL_BG, CYAN);
    }
}

void draw() {
    if (page == Page::LIST) drawList();
    else if (page == Page::ADD) drawAdd();
    else drawEdit();
    frame.present();
}

// -- Taps ------------------------------------------------------------------------
void openEditor() {
    if (plan.empty()) return;
    page = Page::EDIT;
    field = fieldTop = 0;
    typed.clear();
}

void closeEditor() {
    save();
    page = Page::LIST;
    listTop = selected - kRows / 2;
}

bool runAllowed() { return !pros::competition::is_disabled() && fieldctl::driverAllowed(); }

void startRun(int only) {
    if (plan.empty()) return;
    if (!runAllowed()) {
        notice = "the robot is disabled: not run";
        return;
    }
    std::vector<Step> steps;
    for (const Block &b : plan) steps.push_back(toStep(b));
    planRunner::run(steps, only);
}

// Stops the run and everything a step may have left moving.
void stopRun() {
    planRunner::stop();
    left_motor_group.move(0);
    right_motor_group.move(0);
    intake2.brake();
    claw_arm.brake();
    liftTuningResetDriverActions();
    stopLift();
}

void tapList(int x, int y) {
    const int count = (int)plan.size();
    for (int row = 0; row < kRows && listTop + row < count; row++)
        if (inRect(listRow(row), x, y)) {
            if (selected == listTop + row) openEditor();
            else selected = listTop + row;
            return;
        }
    if (inRect(kPageUp, x, y)) listTop -= kRows;
    else if (inRect(kPageDown, x, y)) listTop += kRows;
    else if (inRect(kMoveUp, x, y) && selected > 0 && selected < count) {
        std::swap(plan[selected], plan[selected - 1]);
        selected--;
        listTop = std::min(listTop, selected);
        save();
    } else if (inRect(kMoveDown, x, y) && selected + 1 < count) {
        std::swap(plan[selected], plan[selected + 1]);
        selected++;
        listTop = std::max(listTop, selected - kRows + 1);
        save();
    } else if (inRect(bottomButton(B_ADD), x, y)) {
        if (count < kMaxBlocks) page = Page::ADD;
        else notice = "the list is full";
    } else if (!count) {
        return;
    } else if (inRect(bottomButton(B_EDIT), x, y)) {
        openEditor();
    } else if (inRect(bottomButton(B_COPY), x, y) && count < kMaxBlocks) {
        const Block copy = plan[selected];
        plan.insert(plan.begin() + selected + 1, copy);
        selected++;
        listTop = std::max(listTop, selected - kRows + 1);
        save();
    } else if (inRect(bottomButton(B_DELETE), x, y)) {
        plan.erase(plan.begin() + selected);
        selected = std::clamp(selected, 0, std::max(0, (int)plan.size() - 1));
        save();
    } else if (inRect(bottomButton(B_STEP), x, y)) {
        startRun(selected);
    } else if (inRect(bottomButton(B_RUN), x, y)) {
        startRun(-1);
    }
}

void tapAdd(int x, int y) {
    if (inRect(kTabMotion, x, y)) addMotions = true;
    else if (inRect(kTabOther, x, y)) addMotions = false;
    const std::vector<int> shown = typesOnPage();
    for (int i = 0; i < (int)shown.size() && i < 16; i++)
        if (inRect(typeCard(i), x, y)) {
            const int at = plan.empty() ? 0 : selected + 1;
            plan.insert(plan.begin() + at, newBlock(shown[i]));
            selected = at;
            save();
            openEditor();
            return;
        }
}

void typeKey(Block &b, Id id, const char *key) {
    if (std::strcmp(key, "HERE") == 0) {
        if (id != X && id != Y && id != HDG) return;
        const lemlib::Pose pose = chassis.getPose();
        for (Id other : types()[b.type].ids) { // all of the pose this step takes
            if (other == X) b.v[X] = std::round(pose.x * 100) / 100;
            if (other == Y) b.v[Y] = std::round(pose.y * 100) / 100;
            if (other == HDG) b.v[HDG] = std::round(pose.theta * 100) / 100;
        }
        typed.clear();
        return;
    }
    if (std::strcmp(key, "CLR") == 0) {
        b.v[id] = 0;
        clampValue(b, id);
        typed.clear();
        return;
    }
    if (std::strcmp(key, "+/-") == 0) {
        if (kSettings[id].lo >= 0) return;
        if (typed.empty()) typed = number(b.v[id]);
        if (!typed.empty() && typed[0] == '-') typed.erase(0, 1);
        else typed.insert(0, "-");
    } else if (std::strcmp(key, "DEL") == 0) {
        if (typed.empty()) typed = number(b.v[id]);
        if (!typed.empty()) typed.pop_back();
    } else if (std::strcmp(key, ".") == 0) {
        if (typed.find('.') != std::string::npos) return;
        typed += typed.empty() || typed == "-" ? "0." : ".";
    } else { // a digit: the first one replaces the old value
        if (typed.size() >= 8) return;
        if (typed == "0") typed.clear();
        typed += key;
    }
    b.v[id] = std::strtof(typed.c_str(), nullptr);
    const float asked = b.v[id];
    clampValue(b, id);
    if (b.v[id] != asked) typed = number(b.v[id]); // past a limit: show what it became
}

void stepChoice(Block &b, Id id, int by) {
    const int n = choiceCount(id);
    if (n > 0) b.v[id] = (float)(((int)std::lround(b.v[id]) + by + n) % n);
}

void tapEdit(int x, int y) {
    Block &b = plan[selected];
    const std::vector<Id> &ids = types()[b.type].ids;
    const int count = (int)ids.size();
    if (!count) {
        if (inRect(kDone, x, y)) closeEditor();
        return;
    }
    for (int row = 0; row < kFields && fieldTop + row < count; row++)
        if (inRect(fieldRow(row), x, y)) {
            const int i = fieldTop + row;
            if (i == field && kSettings[ids[i]].kind != Kind::NUMBER) stepChoice(b, ids[i], 1);
            field = i;
            typed.clear();
            return;
        }
    if (count > kFields && (inRect(kFieldsUp, x, y) || inRect(kFieldsDown, x, y))) {
        fieldTop = std::clamp(fieldTop + (inRect(kFieldsUp, x, y) ? -kFields : kFields), 0, count - kFields);
        field = std::clamp(field, fieldTop, fieldTop + kFields - 1);
        typed.clear();
        return;
    }
    const Id id = ids[field];
    if (kSettings[id].kind == Kind::NUMBER) {
        for (int i = 0; i < 16; i++)
            if (inRect(keyRect(i), x, y)) {
                if (i == 15) closeEditor();
                else typeKey(b, id, kKeys[i]);
                return;
            }
    } else if (inRect(kPrev, x, y)) {
        stepChoice(b, id, -1);
    } else if (inRect(kNext, x, y)) {
        stepChoice(b, id, 1);
    } else if (inRect(kDone, x, y)) {
        closeEditor();
    }
}

} // namespace

void codePlannerControl() {
    load();
    page = Page::LIST;
    selected = std::clamp(selected, 0, std::max(0, (int)plan.size() - 1));
    typed.clear();
    notice = "";
    left_motor_group.move(0);
    right_motor_group.move(0);
    planRunner::open();

    bool wasTouched = true; // a touch already down when this opens is not a tap
    bool wasB = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
    bool stopping = false;
    std::uint32_t lastDraw = 0;
    while (!driverMenuLeaveRequested()) {
        const pros::screen_touch_status_s_t t = pros::screen::touch_status();
        const bool down = t.touch_status != pros::E_TOUCH_RELEASED;
        bool tap = down && !wasTouched;
        wasTouched = down;
        int x = t.x, y = t.y, rx, ry;
        if (takeRemoteTouch(rx, ry)) {
            tap = true;
            x = rx;
            y = ry;
        }
        const bool b = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
        const bool bPressed = b && !wasB;
        wasB = b;

        const bool running = status() == RUNNING;
        if (running) {
            if (bPressed || !runAllowed() || (tap && (inRect(kStop, x, y) || inRect(kBack, x, y)))) stopping = true;
            if (stopping) stopRun(); // again each tick until the step being run has let go
        } else {
            stopping = false;
            if (tap) {
                notice = "";
                if (inRect(kBack, x, y)) {
                    if (page == Page::LIST) break;
                    if (page == Page::EDIT) closeEditor();
                    else page = Page::LIST;
                } else if (page == Page::LIST) {
                    tapList(x, y);
                } else if (page == Page::ADD) {
                    tapAdd(x, y);
                } else {
                    tapEdit(x, y);
                }
            }
        }

        const std::uint32_t now = pros::millis();
        if (tap || now - lastDraw >= 100) {
            lastDraw = now;
            draw();
        }
        pros::delay(20);
    }

    if (status() == RUNNING) stopRun();
    planRunner::close();
    save();
}
