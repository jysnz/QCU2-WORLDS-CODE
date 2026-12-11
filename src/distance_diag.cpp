// -----------------------------------------------------------------------------
// DISTANCE page -- see include/distance_diag.hpp. Reads the ESP32's frames on a smart port, shows
// whether the VL53L0X chain works, and calibrates an offset. Drawn on a Canvas like the other pages.
// -----------------------------------------------------------------------------

#include "distance_diag.hpp"
#include "canvas.hpp"
#include "claw_auto.hpp"
#include "driver_menu.hpp"
#include "functions.hpp"
#include "motors.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include "pros/misc.hpp"
#include "pros/serial.hpp"
#include "run_log.hpp"
#include <atomic>
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

// -- Palette (same as the driver menu) --
const std::uint32_t BG = 0x0A0A0F, CARD = 0x161B22, CYAN = 0x00F0FF, ORANGE = 0xFF8C00, GREEN = 0x2ECC71;
const std::uint32_t RED = 0xFF4D4D, GRAY = 0x777777, AXIS = 0x2D2D38, FOOTER_BG = 0x18181F, WHITE = 0xFFFFFF;

const std::uint32_t STALE_MS = 1000;   // no frame for this long counts as stale
const int MAX_RANGE_MM = 2000;         // VL53L0X range in the ESP32's long-range mode, used to scale the bar
const int VALUE_NO_TARGET = -1;
const int VALUE_SENSOR_ERROR = -2;
const int SLOTS = 3;                   // values per frame, fixed by the wire format
const int N = DISTANCE_SENSOR_COUNT;   // sensors shown
static_assert(DISTANCE_SENSOR_COUNT >= 1 && DISTANCE_SENSOR_COUNT <= 3, "DISTANCE_SENSOR_COUNT is 1 to 3");

// ─── What has arrived over the link ──────────────────────────────────────────
struct Link {
    int filtered[SLOTS] = {VALUE_SENSOR_ERROR, VALUE_SENSOR_ERROR, VALUE_SENSOR_ERROR};
    int raw[SLOTS] = {VALUE_SENSOR_ERROR, VALUE_SENSOR_ERROR, VALUE_SENSOR_ERROR};
    bool haveRaw = false;          // an R: line has been seen
    std::uint32_t lastFrameMs = 0;
    std::uint32_t frames = 0;      // frames parsed since the counters were reset
    std::uint32_t badLines = 0;    // lines that did not parse
    std::uint32_t bytes = 0;       // bytes received
    bool portError = false;
    float fps = 0;
    std::uint32_t windowStartMs = 0, windowFrames = 0;
    // "# ..." notes from the ESP32 (a sensor stalled, a restart failed, why it booted), for the run log
    static constexpr int NOTES = 4;
    char notes[NOTES][80] = {};
    int noteCount = 0;
};

pros::Mutex mtx;
Link link;
int offsetMm[SLOTS] = {DISTANCE_DEFAULT_OFFSETS_MM[0], DISTANCE_DEFAULT_OFFSETS_MM[1], DISTANCE_DEFAULT_OFFSETS_MM[2]};
bool readerStarted = false;

// Parses "<tag>:a,b,c". A single value (an older one-sensor sketch) fills the first slot.
bool parseValues(const char *line, char tag, int out[SLOTS]) {
    if (line[0] != tag || line[1] != ':') return false;
    int v[SLOTS];
    int got = std::sscanf(line + 2, "%d,%d,%d", &v[0], &v[1], &v[2]);
    if (got < 1) return false;
    for (int i = got; i < SLOTS; i++) v[i] = VALUE_SENSOR_ERROR; // fewer sensors than slots: the rest are unused
    for (int i = 0; i < SLOTS; i++)
        if (v[i] < VALUE_SENSOR_ERROR) return false;
    for (int i = 0; i < SLOTS; i++) out[i] = v[i];
    return true;
}

void handleLine(Link &L, const char *line, std::uint32_t nowMs) {
    int v[SLOTS];
    if (parseValues(line, 'D', v)) {
        for (int i = 0; i < SLOTS; i++) L.filtered[i] = v[i];
        L.lastFrameMs = nowMs;
        L.frames++;
        L.windowFrames++;
    } else if (parseValues(line, 'R', v)) {
        for (int i = 0; i < SLOTS; i++) L.raw[i] = v[i];
        L.haveRaw = true;
    } else if (line[0] == '#') {
        if (L.noteCount < Link::NOTES) {
            std::snprintf(L.notes[L.noteCount++], sizeof(L.notes[0]), "%s", line[1] == ' ' ? line + 2 : line + 1);
        }
    } else {
        L.badLines++;
    }
}

// Reads everything waiting on the port and parses each complete line.
void pump(const pros::Serial &serial, Link &L, char *buf, size_t cap, size_t &n, std::uint32_t nowMs) {
    std::int32_t avail = serial.get_read_avail();
    if (avail < 0 || avail == INT32_MAX) { // PROS_ERR: nothing is configured on this port
        L.portError = true;
        return;
    }
    L.portError = false;
    while (avail-- > 0) {
        std::int32_t c = serial.read_byte();
        if (c < 0) break;
        L.bytes++;
        if (c == '\n') {
            buf[n] = '\0';
            if (n > 0) handleLine(L, buf, nowMs);
            n = 0;
        } else if (c != '\r') {
            if (n + 1 < cap) {
                buf[n++] = (char)c;
            } else {
                n = 0; // runaway line, drop it
                L.badLines++;
            }
        }
    }
    if (nowMs - L.windowStartMs >= 1000) {
        L.fps = L.windowFrames * 1000.0f / (nowMs - L.windowStartMs);
        L.windowFrames = 0;
        L.windowStartMs = nowMs;
    }
}

// ─── Calibration offsets, kept on the SD card ────────────────────────────────
const char *kCalPath = "/usd/distance_cal.txt";

// Files written before sensors 1 and 2 got their own default (0) hold the claw's -60 for them too, and no
// "VERSION 2" line: in such a file a -60 for sensor 1 or 2 is that old default, not a calibration, and is skipped.
// Since VERSION 3 the file also holds the DISTANCE_DEFAULT_OFFSETS_MM it was written under. When the code's are
// different now (new offsets saved into the code and uploaded), the code wins: that sensor's offset is skipped.
// Before VERSION 4 the claw was sensor 0 and the other two 1 and 2; now they are LEFT 0, BACK 1, CLAW 2 (the
// ESP32 sends them in that order), so an older file's offsets are moved along: old 1 -> 0, old 2 -> 1, old 0 -> 2.
void loadOffsets() {
    FILE *f = std::fopen(kCalPath, "r");
    if (!f) return;
    char line[64];
    int version = 1;
    int read[SLOTS] = {}, defaults[SLOTS] = {};
    bool have[SLOTS] = {}, haveDefaults = false;
    while (std::fgets(line, sizeof(line), f)) {
        int i, v;
        if (std::sscanf(line, "VERSION %d", &v) == 1) version = v;
        else if (std::sscanf(line, "DEFAULTS %d %d %d", &defaults[0], &defaults[1], &defaults[2]) == SLOTS) haveDefaults = true;
        else if (std::sscanf(line, "OFFSET %d %d", &i, &v) == 2 && i >= 0 && i < SLOTS) {
            read[i] = std::clamp(v, -1000, 1000);
            have[i] = true;
        }
    }
    std::fclose(f);
    for (int i = 1; i < SLOTS; i++) // the claw's old -60 written for the others too: not a calibration
        if (version < 2 && have[i] && read[i] == DISTANCE_DEFAULT_OFFSET_MM) have[i] = false;
    if (version < 4) { // old order (claw first) -> new order (claw last)
        std::rotate(read, read + 1, read + SLOTS);
        std::rotate(have, have + 1, have + SLOTS);
        std::rotate(defaults, defaults + 1, defaults + SLOTS);
    }
    for (int i = 0; i < SLOTS; i++) {
        if (!have[i]) continue;
        if (haveDefaults && defaults[i] != DISTANCE_DEFAULT_OFFSETS_MM[i]) continue;
        offsetMm[i] = read[i];
    }
}

bool saveOffsets() {
    FILE *f = std::fopen(kCalPath, "w");
    if (!f) return false;
    std::fprintf(f, "VERSION 4\nDEFAULTS %d %d %d\n", DISTANCE_DEFAULT_OFFSETS_MM[0], DISTANCE_DEFAULT_OFFSETS_MM[1],
                 DISTANCE_DEFAULT_OFFSETS_MM[2]);
    for (int i = 0; i < SLOTS; i++) std::fprintf(f, "OFFSET %d %d\n", i, offsetMm[i]);
    std::fclose(f);
    return true;
}

// The port is set up for serial once by pros::Serial. If the RS-485 cable is loose when the program starts, or
// the port drops out (a knock, a static spark) and comes back, it comes back as an unconfigured smart port, and
// nothing more ever arrives until the program restarts. So a port that has been silent for RESETUP_MS is set
// up again, every RESETUP_MS until bytes flow. (Doing it on a working port costs nothing: it is never silent.)
const std::uint32_t RESETUP_MS = 1000;

// ─── Lost-reading watchdog: resets the ESP32 ─────────────────────────────────
// While the robot is enabled (autonomous or driver control), a sensor that HAS been reading and then gets lost
// -- the ESP32 reports it dead (-2), or the frames stop coming -- for LOST_MS makes the brain send "RESET" to the
// ESP32 over RS-485, and the ESP32 restarts (VL53L0X_Single.ino, checkBrainCommands). "No target" (-1) is a
// reading, not a loss: the claw sees nothing most of the time.
// Only a sensor seen working since the last reset counts, so a sensor that is unplugged, or does not come back
// after a reset, does not restart the ESP32 over and over (which would also blank the sensors that do work).
// Not while the DISTANCE page is open: that is where you look at a broken sensor.
// Lost this long -> reset. Longer than the ESP32 needs to restart one stalled sensor by itself (~0.5 s): a reboot
// blanks every sensor for about 1 s, so it is only worth it once the ESP32's own restart has failed.
const std::uint32_t LOST_MS = 1500;
const std::uint32_t RESET_COOLDOWN_MS = 4000; // the ESP32 needs about this long to boot and start its sensors
const int RESET_SENDS = 3;                 // a line sent while the ESP32 is transmitting is lost: send it a few times
std::atomic<bool> diagPageOpen{false};
std::atomic<int> watchedMask{0};         // bit i: sensor i is watched (seen working since the last reset)
std::atomic<std::uint32_t> espResets{0}; // RESETs the watchdog sent since the program started

struct Watchdog {
    bool seenWorking[SLOTS] = {};  // gave a reading (or "no target") since the last reset
    bool linkSeen = false;         // frames arrived since the last reset
    std::uint32_t lostSince = 0;   // 0 = nothing lost
    std::uint32_t lastResetMs = 0;
    std::uint32_t lastFrames = 0;
};

// For the run log: each sensor going from working (a reading or no target) to lost and back. 'W' working,
// 'F' the ESP32 says it is not running, 'S' no frames, 0 not known yet.
char logged[SLOTS] = {};
std::uint32_t lostAt[SLOTS] = {};

void logHealth(const Link &L, std::uint32_t nowMs) {
    const bool fresh = L.frames != 0 && nowMs - L.lastFrameMs <= 300;
    for (int i = 0; i < N; i++) {
        const char now = !fresh ? 'S' : L.filtered[i] == VALUE_SENSOR_ERROR ? 'F' : 'W';
        if (!logged[i]) { // only a sensor that has worked can be lost
            if (now == 'W') logged[i] = now;
            continue;
        }
        if (now == logged[i]) continue;
        if (now == 'W')
            runlog::event("distance %s back after %d ms", DISTANCE_SENSOR_NAMES[i], int(nowMs - lostAt[i]));
        else {
            if (logged[i] == 'W') lostAt[i] = nowMs;
            runlog::event("distance %s LOST: %s", DISTANCE_SENSOR_NAMES[i],
                          now == 'S' ? "no frames from the ESP32 (cable / ESP32 power)" : "the ESP32 says it stopped");
        }
        logged[i] = now;
    }
}

void sendEspReset() {
    static const char kCmd[] = "\nRESET\n"; // the leading newline ends any noise the ESP32 picked up first
    for (int i = 0; i < RESET_SENDS; i++) {
        pros::c::serial_write(DISTANCE_PORT, (std::uint8_t *)kCmd, sizeof(kCmd) - 1);
        pros::delay(30);
    }
}

// Called by the reader task after each read. `L` is a copy of the link.
void watchEsp(Watchdog &w, const Link &L, std::uint32_t nowMs) {
    const bool fresh = L.frames != 0 && nowMs - L.lastFrameMs <= LOST_MS;
    if (L.frames != w.lastFrames) { // a new frame: note which sensors work
        w.lastFrames = L.frames;
        w.linkSeen = true;
        int mask = 0;
        for (int i = 0; i < N; i++) {
            if (L.filtered[i] != VALUE_SENSOR_ERROR) w.seenWorking[i] = true;
            if (w.seenWorking[i]) mask |= 1 << i;
        }
        watchedMask = mask;
    }
    if (w.lastResetMs && nowMs - w.lastResetMs < RESET_COOLDOWN_MS) return; // still booting
    const bool enabled = !pros::competition::is_disabled();
    int lostSensor = -1; // -1 = none, SLOTS = the whole link
    if (enabled && !diagPageOpen) {
        if (w.linkSeen && !fresh) lostSensor = SLOTS;
        else
            for (int i = 0; i < N && lostSensor < 0; i++)
                if (w.seenWorking[i] && L.filtered[i] == VALUE_SENSOR_ERROR) lostSensor = i;
    }
    if (lostSensor < 0) {
        w.lostSince = 0;
        return;
    }
    if (!w.lostSince) w.lostSince = nowMs;
    if (nowMs - w.lostSince < LOST_MS) return;
    runlog::event("distance: %s lost for %d ms, resetting the ESP32",
                  lostSensor == SLOTS ? "the ESP32 link" : DISTANCE_SENSOR_NAMES[lostSensor], int(nowMs - w.lostSince));
    sendEspReset();
    espResets++;
    watchedMask = 0;
    w = Watchdog{};
    w.lastResetMs = pros::millis();
    w.lastFrames = L.frames;
}

void readerTask(void *) {
    pros::Serial serial(DISTANCE_PORT, DISTANCE_BAUD);
    char buf[96];
    size_t n = 0;
    std::uint32_t lastBytes = 0, quietSince = pros::millis();
    Watchdog watchdog;
    while (true) {
        const std::uint32_t now = pros::millis();
        mtx.take();
        pump(serial, link, buf, sizeof(buf), n, now);
        const bool flowing = link.bytes != lastBytes && !link.portError;
        lastBytes = link.bytes;
        const Link seen = link;
        link.noteCount = 0;
        mtx.give();
        for (int i = 0; i < seen.noteCount; i++) runlog::event("ESP32: %s", seen.notes[i]);
        logHealth(seen, now);
        watchEsp(watchdog, seen, now);
        if (flowing) {
            quietSince = now;
        } else if (now - quietSince >= RESETUP_MS) {
            pros::c::serial_enable(DISTANCE_PORT);
            pros::c::serial_set_baudrate(DISTANCE_PORT, DISTANCE_BAUD);
            pros::c::serial_flush(DISTANCE_PORT);
            n = 0; // a line cut off by the drop-out is not finished by the next one
            quietSince = now;
        }
        pros::delay(5);
    }
}

Link snapshot() {
    mtx.take();
    Link copy = link;
    mtx.give();
    return copy;
}

// ─── Status ──────────────────────────────────────────────────────────────────
enum class State { NO_DATA, BAD_DATA, STALE, NOT_FOUND, OUT_OF_RANGE, OK };

State sensorState(int value) {
    if (value == VALUE_SENSOR_ERROR) return State::NOT_FOUND;
    if (value == VALUE_NO_TARGET) return State::OUT_OF_RANGE;
    return State::OK;
}

// Link problems first; then OK if any sensor reads, else the best of the rest.
State classify(const Link &L, std::uint32_t nowMs) {
    if (L.bytes == 0) return State::NO_DATA;
    if (L.frames == 0) return State::BAD_DATA;
    if (nowMs - L.lastFrameMs > STALE_MS) return State::STALE;
    bool anyRange = false;
    for (int i = 0; i < N; i++) {
        State st = sensorState(L.filtered[i]);
        if (st == State::OK) return State::OK;
        if (st == State::OUT_OF_RANGE) anyRange = true;
    }
    return anyRange ? State::OUT_OF_RANGE : State::NOT_FOUND;
}

const char *stateName(State s) {
    switch (s) {
    case State::NO_DATA: return "NO DATA";
    case State::BAD_DATA: return "BAD DATA";
    case State::STALE: return "STALE";
    case State::NOT_FOUND: return "SENSOR NOT FOUND";
    case State::OUT_OF_RANGE: return "OUT OF RANGE";
    case State::OK: return "OK";
    }
    return "";
}

const char *stateHint(State s) {
    switch (s) {
    case State::NO_DATA: return "Check RS-485 A/B, common GND, smart port 2 and the ESP32's power.";
    case State::BAD_DATA: return "Bytes arrive but do not parse: check the baud rate, or swap RS-485 A and B.";
    case State::STALE: return "Frames stopped: the ESP32 reset, or a cable came loose.";
    case State::NOT_FOUND: return "The ESP32 is alive but no VL53L0X answers: check SDA (21) and SCL (22).";
    case State::OUT_OF_RANGE: return "ESP32 and sensor are fine: put an object within 2 m.";
    case State::OK: return "Working. Sensor not at the robot's edge? Tap OFFSET and type how far.";
    }
    return "";
}

std::uint32_t stateColor(State s) {
    switch (s) {
    case State::OK: return GREEN;
    case State::OUT_OF_RANGE:
    case State::STALE: return ORANGE;
    default: return RED;
    }
}

// ─── Layout (480 x 240) ──────────────────────────────────────────────────────
struct Rect {
    int x0, y0, x1, y1;
};
bool inRect(const Rect &r, int x, int y) { return x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1; }

Canvas frame;
const Rect kBack = {396, 14, 468, 40};
const Rect kTestReset = {286, 14, 388, 40}; // sends RESET to the ESP32 and checks that it restarts
const Rect kCounters = {196, 57, 339, 81}; // the link numbers; a tap resets them
const Rect kClaw = {345, 57, 466, 81};     // claw state; a tap toggles the claw by hand
const int kCardY0 = 88, kCardY1 = 170;
const Rect kPanel = {5, 176, 475, 214};
const Rect kMinus = {12, 181, 40, 209};
const Rect kPlus = {116, 181, 144, 209};
const Rect kSet = {150, 181, 212, 209};
const Rect kOffset = {220, 181, 380, 209}; // the selected sensor's offset; a tap opens the number pad
const Rect kClear = {388, 181, 466, 209};

// The number pad for typing an offset: over everything between the header and the footer while it is open.
// Keys 0..11: 1 2 3 4 5 +/- on the first row, 6 7 8 9 0 DEL on the second.
const Rect kPad = {5, 55, 475, 214};
const Rect kPadValue = {190, 61, 466, 89};
const Rect kPadCancel = {14, 172, 236, 208};
const Rect kPadOk = {244, 172, 466, 208};
const char *const kPadLabels[12] = {"1", "2", "3", "4", "5", "+/-", "6", "7", "8", "9", "0", "DEL"};
const int kPadDigits = 4; // at most 4 digits; the offset is clamped to +-1000 anyway
const char *kPadHint = "Added to every reading: 40 mm inside the robot = -40, 10 mm sticking out = +10.";

Rect padKey(int k) {
    const int w = 70, gap = 6;
    int x0 = 14 + (k % 6) * (w + gap), y0 = 96 + (k / 6) * 38;
    return {x0, y0, x0 + w, y0 + 32};
}

// One key on the number pad: appends a digit (a lone 0 is replaced), flips the sign, or deletes the last character.
void padPress(char *typed, size_t cap, int k) {
    size_t len = std::strlen(typed);
    const bool neg = typed[0] == '-';
    if (k == 5) { // +/-
        if (neg) std::memmove(typed, typed + 1, len);
        else if (len + 1 < cap) {
            std::memmove(typed + 1, typed, len + 1);
            typed[0] = '-';
        }
    } else if (k == 11) { // DEL
        if (len) typed[len - 1] = '\0';
    } else {
        const char d = k < 5 ? (char)('1' + k) : k == 10 ? '0' : (char)('6' + (k - 6));
        const size_t digits = len - (neg ? 1 : 0);
        if (digits == 1 && typed[len - 1] == '0') typed[len - 1] = d; // "0" then "5" is 5, not 05
        else if (digits < (size_t)kPadDigits && len + 1 < cap) {
            typed[len] = d;
            typed[len + 1] = '\0';
        }
    }
}

Rect cardRect(int i) {
    const int x0 = 15, x1 = 465, gap = 8;
    int w = (x1 - x0 - (N - 1) * gap) / N;
    int cx = x0 + i * (w + gap);
    return {cx, kCardY0, cx + w, kCardY1};
}

void button(const Rect &r, const char *label, std::uint32_t bg, std::uint32_t fg) {
    frame.fillRoundRect(r.x0, r.y0, r.x1, r.y1, 6, bg);
    frame.text(FONT_SMALL, (r.x0 + r.x1) / 2, r.y0 + (r.y1 - r.y0 - 12) / 2, label, fg, Canvas::CENTER);
}

int calibrated(int value, int offset) { return value >= 0 ? std::max(0, value + offset) : value; }

void drawCard(int i, const Link &L, bool live, bool selected) {
    Rect r = cardRect(i);
    State ss = live ? sensorState(L.filtered[i]) : State::NO_DATA;
    bool valid = ss == State::OK;
    int shown = calibrated(L.filtered[i], offsetMm[i]);

    frame.card(r.x0, r.y0, r.x1, r.y1, 8, CARD, selected ? CYAN : AXIS);
    frame.text(FONT_SMALL, r.x0 + 12, r.y0 + 8, DISTANCE_SENSOR_NAMES[i], selected ? CYAN : WHITE);

    const char *tag = valid ? "OK" : ss == State::OUT_OF_RANGE ? "OUT OF RANGE" : ss == State::NOT_FOUND ? "NO SENSOR" : "NO DATA";
    std::uint32_t accent = valid ? GREEN : (ss == State::NOT_FOUND ? RED : ss == State::OUT_OF_RANGE ? ORANGE : GRAY);
    const bool wide = N == 1;  // one wide card, or up to three narrow ones laid out differently
    if (wide) frame.text(FONT_SMALL, r.x1 - 12, r.y0 + 8, tag, accent, Canvas::RIGHT);
    else frame.text(FONT_SMALL, r.x0 + 12, r.y0 + 46, tag, accent);

    char buf[24];
    if (valid) std::snprintf(buf, sizeof(buf), "%d", shown);
    else std::snprintf(buf, sizeof(buf), "--");
    frame.text(FONT_LARGE, r.x0 + 12, r.y0 + 24, buf, valid ? WHITE : GRAY);
    frame.text(FONT_SMALL, r.x0 + 12 + frame.textWidth(FONT_LARGE, buf) + 6, r.y0 + 34, "mm", GRAY);

    // raw reading and offset, to the right of the number (side by side when the card is wide)
    int tx = wide ? r.x0 + 200 : r.x0 + 12;
    int ty = wide ? r.y0 + 26 : r.y0 + 57;
    if (L.haveRaw && live) {
        if (L.raw[i] >= 0) std::snprintf(buf, sizeof(buf), "raw %d", L.raw[i]);
        else std::snprintf(buf, sizeof(buf), "raw --");
    } else {
        std::snprintf(buf, sizeof(buf), "raw n/a");
    }
    frame.text(FONT_SMALL, tx, ty, buf, GRAY);
    if (wide) std::snprintf(buf, sizeof(buf), "offset %+d mm", offsetMm[i]);
    else std::snprintf(buf, sizeof(buf), "%+d mm", offsetMm[i]);
    frame.text(FONT_SMALL, wide ? tx + 110 : r.x1 - 12, ty, buf, offsetMm[i] != DISTANCE_DEFAULT_OFFSETS_MM[i] ? ORANGE : GRAY,
               wide ? Canvas::LEFT : Canvas::RIGHT);

    // range bar
    int bx0 = r.x0 + 12, bx1 = r.x1 - 12, by = wide ? r.y1 - 16 : r.y1 - 7, bh = wide ? 6 : 4;
    frame.fillRect(bx0, by, bx1, by + bh, AXIS);
    if (valid) {
        int w = (int)((bx1 - bx0) * (float)std::min(shown, MAX_RANGE_MM) / MAX_RANGE_MM);
        frame.fillRect(bx0, by, bx0 + std::max(w, 2), by + bh, GREEN);
    }
}

// The footer when no note is showing: what the status means. When the link works but some sensors are off (the
// ESP32 sends -2: it could not start them), it names those instead. Returns true for that warning.
bool footerHint(const Link &L, State st, bool live, char *out, size_t cap) {
    std::snprintf(out, cap, "%s", stateHint(st));
    if (!live || st == State::NOT_FOUND) return false; // all of them off: stateHint already says so
    char names[64] = "";
    size_t used = 0;
    for (int i = 0; i < N; i++) {
        if (sensorState(L.filtered[i]) != State::NOT_FOUND || used >= sizeof(names)) continue;
        used += std::snprintf(names + used, sizeof(names) - used, "%s%s", used ? ", " : "", DISTANCE_SENSOR_NAMES[i]);
    }
    if (!used) return false;
    std::snprintf(out, cap, "%s OFF on the ESP32: its Serial Monitor (115200) says why.", names);
    return true;
}

// The number pad, for typing the selected sensor's offset. Until a key is pressed the field shows the offset the
// sensor has now, in gray (a placeholder): OK with nothing typed keeps it.
void drawPad(int sel, const char *typed) {
    frame.card(kPad.x0, kPad.y0, kPad.x1, kPad.y1, 8, CARD, CYAN);
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%s OFFSET", DISTANCE_SENSOR_NAMES[sel]);
    frame.text(FONT_MEDIUM, 16, 66, buf, CYAN);
    frame.card(kPadValue.x0, kPadValue.y0, kPadValue.x1, kPadValue.y1, 6, BG, typed[0] ? CYAN : AXIS);
    if (typed[0]) std::snprintf(buf, sizeof(buf), "%s mm", typed);
    else std::snprintf(buf, sizeof(buf), "%+d mm", offsetMm[sel]);
    frame.text(FONT_MEDIUM, kPadValue.x1 - 12, kPadValue.y0 + 5, buf, typed[0] ? WHITE : GRAY, Canvas::RIGHT);
    for (int k = 0; k < 12; k++) {
        Rect r = padKey(k);
        frame.fillRoundRect(r.x0, r.y0, r.x1, r.y1, 6, AXIS);
        frame.text(FONT_MEDIUM, (r.x0 + r.x1) / 2, r.y0 + 7, kPadLabels[k], k == 5 || k == 11 ? CYAN : WHITE, Canvas::CENTER);
    }
    button(kPadCancel, "CANCEL", AXIS, WHITE);
    button(kPadOk, typed[0] ? "OK (save)" : "OK (keep)", GREEN, 0x000000);
}

void draw(const Link &L, std::uint32_t nowMs, int sel, int ref, const char *note, const char *typed) {
    State st = classify(L, nowMs);
    bool live = st == State::OK || st == State::OUT_OF_RANGE || st == State::NOT_FOUND;
    char hint[128];
    bool warn = footerHint(L, st, live, hint, sizeof(hint));
    if (typed) {
        std::snprintf(hint, sizeof(hint), "%s", kPadHint);
        warn = false;
    }

    frame.fillRect(0, 0, Canvas::W, Canvas::H, BG);
    frame.fillRoundRect(5, 5, 475, 50, 8, CYAN);
    char crumb[40];
    std::snprintf(crumb, sizeof(crumb), "VL53L0X on smart port %d", DISTANCE_PORT);
    frame.text(FONT_MEDIUM, 20, 9, "DISTANCE", 0x000000);
    frame.text(FONT_SMALL, 20, 31, crumb, 0x1A1A1A);
    frame.fillRoundRect(kBack.x0, kBack.y0, kBack.x1, kBack.y1, 6, BG);
    frame.text(FONT_SMALL, kBack.x0 + 12, kBack.y0 + 7, "< BACK", 0xCCCCCC);
    frame.fillRoundRect(kTestReset.x0, kTestReset.y0, kTestReset.x1, kTestReset.y1, 6, BG);
    frame.text(FONT_SMALL, kTestReset.x0 + 10, kTestReset.y0 + 7, "TEST RESET", ORANGE);

    if (typed) {
        drawPad(sel, typed);
    } else {
        // status pill + link numbers (a tap on them resets them)
        frame.fillRoundRect(15, 57, 190, 81, 8, stateColor(st));
        frame.text(FONT_SMALL, 102, 63, stateName(st), 0x000000, Canvas::CENTER);
        char info[64];
        std::snprintf(info, sizeof(info), "%.0f/s  %lu frames  %lu bad", L.fps, (unsigned long)L.frames, (unsigned long)L.badLines);
        frame.card(kCounters.x0, kCounters.y0, kCounters.x1, kCounters.y1, 8, BG, AXIS);
        frame.text(FONT_SMALL, (kCounters.x0 + kCounters.x1) / 2, 63, info, GRAY, Canvas::CENTER);
        // the claw: it closes by itself when the reading is 0..ClawAutoGrab::MAX_MM (60) mm (see the page loop); tap to toggle it
        bool clawOn = clawPistonExtended();
        frame.fillRoundRect(kClaw.x0, kClaw.y0, kClaw.x1, kClaw.y1, 8, clawOn ? GREEN : AXIS);
        frame.text(FONT_SMALL, (kClaw.x0 + kClaw.x1) / 2, kClaw.y0 + 6, clawOn ? "CLAW ON" : "CLAW OFF", clawOn ? 0x000000 : WHITE,
                   Canvas::CENTER);

        for (int i = 0; i < N; i++) drawCard(i, L, live, i == sel);

        // calibration panel: REF - / +, SET REF, the offset field, DEFAULT
        frame.card(kPanel.x0, kPanel.y0, kPanel.x1, kPanel.y1, 8, CARD, AXIS);
        button(kMinus, "-", AXIS, WHITE);
        char refText[24];
        std::snprintf(refText, sizeof(refText), "REF %d mm", ref);
        frame.text(FONT_SMALL, (kMinus.x1 + kPlus.x0) / 2, kPanel.y0 + 13, refText, WHITE, Canvas::CENTER);
        button(kPlus, "+", AXIS, WHITE);
        bool canSet = st == State::OK && sensorState(L.filtered[sel]) == State::OK;
        button(kSet, "SET REF", canSet ? GREEN : AXIS, canSet ? 0x000000 : GRAY);
        const bool isDefault = offsetMm[sel] == DISTANCE_DEFAULT_OFFSETS_MM[sel];
        frame.card(kOffset.x0, kOffset.y0, kOffset.x1, kOffset.y1, 6, BG, CYAN);
        frame.text(FONT_SMALL, kOffset.x0 + 10, kOffset.y0 + 8, "OFFSET", GRAY);
        char offText[24];
        std::snprintf(offText, sizeof(offText), "%+d mm", offsetMm[sel]);
        frame.text(FONT_SMALL, kOffset.x1 - 10, kOffset.y0 + 8, offText, isDefault ? WHITE : ORANGE, Canvas::RIGHT);
        button(kClear, "DEFAULT", AXIS, isDefault ? GRAY : ORANGE);
    }

    // footer: a note about the last action, or what the current status means
    frame.fillRect(0, 218, Canvas::W, Canvas::H, FOOTER_BG);
    frame.text(FONT_SMALL, 10, 223, note[0] ? note : hint,
               note[0] ? (std::strncmp(note, "FAIL", 4) == 0 ? RED : GREEN) : typed ? 0xCCCCCC : warn ? ORANGE : (st == State::OK ? GRAY : stateColor(st)));
    frame.present();

    // The laptop window draws this page from one line:
    //   RUI|DISTANCE|<link state>|<card state>|<fps>|<frames>|<bad>|<shown mm>|<raw mm>|<offset>|<default?>|<ref>|
    //                <claw on?>|<can set ref?>|<footer: 0 status, 1 note, 2 warning>|<selected sensor>|<cards>|<pad>|
    //                <footer text>
    // (the numbers after <card state> are the selected sensor's; -1 = no value; a card state of 0 = no data).
    // <cards> is one "<name>,<card state>,<shown mm>,<raw mm>,<offset>,<default?>" per sensor, joined by ';'.
    // <pad> is empty while the number pad is closed, else "K" and what has been typed ("K", "K-4", "K-40").
    {
        char cards[200] = "";
        size_t used = 0;
        for (int i = 0; i < N && used < sizeof(cards); i++) {
            State s = live ? sensorState(L.filtered[i]) : State::NO_DATA;
            used += std::snprintf(cards + used, sizeof(cards) - used, "%s%s,%d,%d,%d,%d,%d", i ? ";" : "", DISTANCE_SENSOR_NAMES[i],
                                  (int)s, s == State::OK ? calibrated(L.filtered[i], offsetMm[i]) : -1,
                                  (L.haveRaw && live && L.raw[i] >= 0) ? L.raw[i] : -1, offsetMm[i],
                                  offsetMm[i] == DISTANCE_DEFAULT_OFFSETS_MM[i] ? 1 : 0);
        }
        State cs = live ? sensorState(L.filtered[sel]) : State::NO_DATA;
        int shown = cs == State::OK ? calibrated(L.filtered[sel], offsetMm[sel]) : -1;
        int rawMm = (L.haveRaw && live && L.raw[sel] >= 0) ? L.raw[sel] : -1;
        bool canSet = st == State::OK && cs == State::OK;
        char line[512];
        std::snprintf(line, sizeof(line), "RUI|DISTANCE|%d|%d|%.0f|%lu|%lu|%d|%d|%d|%d|%d|%d|%d|%d|%d|%s|%s%s|%s", (int)st, (int)cs,
                      L.fps, (unsigned long)L.frames, (unsigned long)L.badLines, shown, rawMm, offsetMm[sel],
                      offsetMm[sel] == DISTANCE_DEFAULT_OFFSETS_MM[sel] ? 1 : 0, ref, clawPistonExtended() ? 1 : 0, canSet ? 1 : 0,
                      note[0] ? 1 : warn ? 2 : 0, sel, cards, typed ? "K" : "", typed ? typed : "", note[0] ? note : hint);
        driverMenuPublish(line);
    }
}

} // namespace

// ─── Public API ──────────────────────────────────────────────────────────────
void distanceLogWatchdog() {
    distanceStartReader();
    const int mask = watchedMask.load();
    char names[40] = "";
    size_t n = 0;
    for (int i = 0; i < N && n < sizeof(names); i++)
        if (mask & (1 << i)) n += std::snprintf(names + n, sizeof(names) - n, " %s", DISTANCE_SENSOR_NAMES[i]);
    if (mask)
        runlog::event("distance watchdog on: watching%s (lost %d ms -> RESET the ESP32); %lu resets so far", names,
                      int(LOST_MS), (unsigned long)espResets.load());
    else
        runlog::event("distance watchdog on, but no sensor has read yet: nothing to watch (ESP32 link down?)");
}

void distanceStartReader() {
    if (!DISTANCE_ENABLED || readerStarted) return;
    readerStarted = true;
    loadOffsets();
    static pros::Task reader(readerTask, nullptr, "distance link");
}

char distanceHealth(int sensor) {
    if (sensor < 0 || sensor >= SLOTS) return 'F';
    const auto data = snapshot();
    if (data.portError || !data.bytes) return 'X';
    if (!data.frames) return 'B';
    if (pros::millis() - data.lastFrameMs > 300) return 'S'; // same freshness as distanceReadMm
    if (data.filtered[sensor] == VALUE_SENSOR_ERROR) return 'F';
    return data.filtered[sensor] == VALUE_NO_TARGET ? 'O' : 'G';
}

float distanceAverageMm(int sensor, int samples, int timeoutMs, int maxSpreadMm) {
    if (sensor < 0 || sensor >= SLOTS || samples < 1) return -1;
    distanceStartReader();
    const std::uint32_t began = pros::millis();
    std::uint32_t seenFrames = snapshot().frames; // only frames that arrive after the call count
    int got = 0, lo = 0, hi = 0;
    long sum = 0;
    while (got < samples && (int)(pros::millis() - began) < timeoutMs) {
        const Link L = snapshot();
        if (L.frames != seenFrames) {
            seenFrames = L.frames;
            const int v = L.haveRaw ? L.raw[sensor] : L.filtered[sensor];
            if (v >= 0) { // a no-target reading in between is skipped, not averaged
                const int mm = calibrated(v, offsetMm[sensor]);
                lo = got ? std::min(lo, mm) : mm;
                hi = got ? std::max(hi, mm) : mm;
                sum += mm;
                got++;
            }
        }
        pros::delay(5);
    }
    if (got < samples || hi - lo > maxSpreadMm) return -1;
    return (float)sum / got;
}

void distanceSensorHealth(char (&codes)[4]) {
    const auto data = snapshot();
    char link = 0; // a fault of the whole chain, the same for every sensor
    if (data.portError || !data.bytes) link = 'X';
    else if (!data.frames) link = 'B';
    else if (pros::millis() - data.lastFrameMs > 300) link = 'S';
    for (int i = 0; i < SLOTS; i++)
        codes[i] = link ? link : data.filtered[i] == VALUE_SENSOR_ERROR ? 'F' : data.filtered[i] == VALUE_NO_TARGET ? 'O' : 'G';
    codes[SLOTS] = '\0';
}

int distanceReadMm(int sensor, int maxAgeMs) {
    if (sensor < 0 || sensor >= SLOTS) return VALUE_SENSOR_ERROR;
    Link L = snapshot();
    if (L.frames == 0 || (int)(pros::millis() - L.lastFrameMs) > maxAgeMs) return VALUE_NO_TARGET;
    return calibrated(L.filtered[sensor], offsetMm[sensor]);
}

int distanceReadRawMm(int sensor, int maxAgeMs) {
    if (sensor < 0 || sensor >= SLOTS) return VALUE_SENSOR_ERROR;
    Link L = snapshot();
    if (L.frames == 0 || (int)(pros::millis() - L.lastFrameMs) > maxAgeMs) return VALUE_NO_TARGET;
    if (L.haveRaw && L.raw[sensor] >= 0) return calibrated(L.raw[sensor], offsetMm[sensor]);
    return calibrated(L.filtered[sensor], offsetMm[sensor]);
}

int distanceOffsetMm(int sensor) { return sensor >= 0 && sensor < SLOTS ? offsetMm[sensor] : 0; }

namespace {
// Sets a sensor's offset and saves them all; false when the SD card could not be written (no card in the brain):
// the offset then holds only until the program restarts.
bool storeOffset(int sensor, int offset) {
    if (sensor < 0 || sensor >= SLOTS) return false;
    offsetMm[sensor] = std::clamp(offset, -1000, 1000);
    return saveOffsets();
}

const char *savedText(bool saved) { return saved ? "(saved)" : "(no SD card: until restart)"; }
} // namespace

void setDistanceOffsetMm(int sensor, int offset) { storeOffset(sensor, offset); }

// ─── The page ────────────────────────────────────────────────────────────────
void distanceDiagControl() {
    distanceStartReader();
    struct PageOpen { // the ESP32 is not reset behind your back while you look at the sensors
        PageOpen() { diagPageOpen = true; }
        ~PageOpen() { diagPageOpen = false; }
    } pageOpen;
    pros::delay(100); // let the dashboard task notice the screen is taken

    int sel = 0, ref = 100;
    char note[64] = "";
    bool typing = false; // the number pad is open
    char typed[8] = "";  // what has been typed on it ("-40")
    std::uint32_t noteUntilMs = 0, lastDrawMs = 0;
    bool wasTouched = true; // a touch already down when the page opens is not a tap
    ClawAutoGrab autoClaw;
    // TEST RESET: the brain sends RESET exactly as the watchdog does mid-run, then watches the frames. The ESP32
    // sends ~25 frames a second, so a gap means it restarted, and frames coming back mean it booted again.
    enum class ResetTest { Idle, WaitGap, WaitBack };
    ResetTest resetTest = ResetTest::Idle;
    std::uint32_t resetSentMs = 0, gapFromMs = 0;
    constexpr std::uint32_t TEST_GAP_MS = 300;     // no frames this long = it went down
    constexpr std::uint32_t TEST_NO_GAP_MS = 1500; // still sending this long after RESET = it did not restart
    constexpr std::uint32_t TEST_BACK_MS = 6000;   // not back this long after RESET = it did not boot again

    while (true) {
        if (driverMenuLeaveRequested()) return; // top-right corner held, or LEAVE from the laptop

        pros::screen_touch_status_s_t t = pros::screen::touch_status();
        bool down = t.touch_status != pros::E_TOUCH_RELEASED;
        bool tap = down && !wasTouched;
        wasTouched = down;
        int tx = t.x, ty = t.y;
        int rx, ry;
        if (takeRemoteTouch(rx, ry)) { // a click in the laptop window counts like a tap
            tap = true;
            tx = rx;
            ty = ry;
        }
        std::uint32_t now = pros::millis();

        const bool redraw = tap;
        if (tap) {
            if (inRect(kBack, tx, ty)) {
                controller.rumble(".");
                return;
            }
            if (typing) {
                // the number pad covers the page: only its keys count
                for (int k = 0; k < 12; k++)
                    if (inRect(padKey(k), tx, ty)) padPress(typed, sizeof(typed), k);
                if (inRect(kPadCancel, tx, ty)) typing = false;
                if (inRect(kPadOk, tx, ty)) {
                    typing = false;
                    if (std::strpbrk(typed, "0123456789")) {
                        const bool saved = storeOffset(sel, std::atoi(typed));
                        std::snprintf(note, sizeof(note), "%s offset set to %+d mm %s", DISTANCE_SENSOR_NAMES[sel], offsetMm[sel],
                                      savedText(saved));
                    } else {
                        std::snprintf(note, sizeof(note), "%s offset unchanged (%+d mm)", DISTANCE_SENSOR_NAMES[sel], offsetMm[sel]);
                    }
                    noteUntilMs = now + 3000;
                }
                tap = false; // handled
            }
        }
        if (tap) {
            Link L = snapshot();
            for (int i = 0; i < N; i++)
                if (inRect(cardRect(i), tx, ty)) sel = i;
            if (inRect(kOffset, tx, ty)) {
                typing = true;
                typed[0] = '\0';
            }
            if (inRect(kClaw, tx, ty)) {
                toggleClawPiston();
                std::snprintf(note, sizeof(note), clawPistonExtended() ? "Claw ON (by hand)" : "Claw OFF (by hand)");
                noteUntilMs = now + 2000;
            }
            if (inRect(kMinus, tx, ty)) ref = std::max(20, ref - 10);
            if (inRect(kPlus, tx, ty)) ref = std::min(MAX_RANGE_MM, ref + 10);
            if (inRect(kSet, tx, ty)) {
                if (classify(L, now) == State::OK && sensorState(L.filtered[sel]) == State::OK) {
                    // offset = what it should read - what it reads (without any earlier offset)
                    const bool saved = storeOffset(sel, ref - L.filtered[sel]);
                    std::snprintf(note, sizeof(note), "%s offset set to %+d mm %s", DISTANCE_SENSOR_NAMES[sel], offsetMm[sel],
                                  savedText(saved));
                } else {
                    std::snprintf(note, sizeof(note), "No reading to calibrate with: fix the status first.");
                }
                noteUntilMs = now + 3000;
            }
            if (inRect(kClear, tx, ty)) {
                const bool saved = storeOffset(sel, DISTANCE_DEFAULT_OFFSETS_MM[sel]);
                std::snprintf(note, sizeof(note), "%s offset back to the default %+d mm %s", DISTANCE_SENSOR_NAMES[sel],
                              DISTANCE_DEFAULT_OFFSETS_MM[sel], savedText(saved));
                noteUntilMs = now + 3000;
            }
            if (inRect(kTestReset, tx, ty)) {
                if (resetTest != ResetTest::Idle) {
                    std::snprintf(note, sizeof(note), "Reset test already running...");
                } else if (L.frames == 0 || now - L.lastFrameMs > TEST_GAP_MS) {
                    std::snprintf(note, sizeof(note), "FAIL: no frames from the ESP32 to start with");
                    noteUntilMs = now + 6000;
                } else {
                    sendEspReset();
                    resetSentMs = pros::millis();
                    resetTest = ResetTest::WaitGap;
                    printf("DISTANCE TEST: RESET sent to the ESP32\n");
                    std::snprintf(note, sizeof(note), "RESET sent: waiting for the ESP32 to restart...");
                    noteUntilMs = now + TEST_BACK_MS + 2000;
                }
            }
            if (inRect(kCounters, tx, ty)) {
                mtx.take();
                link.frames = link.badLines = link.bytes = 0;
                link.fps = 0;
                link.windowFrames = 0;
                link.windowStartMs = now;
                mtx.give();
                std::snprintf(note, sizeof(note), "Counters reset");
                noteUntilMs = now + 2000;
            }
        }
        updateLiftLimitSwitch();
        // The diagnostic closes the claw in the pickup range without raising the lift.
        if (autoClaw.update(distanceReadMm(DISTANCE_CLAW), liftInClawPickupRange(), !clawPistonExtended(), false, now)) {
            setClawPiston(false); // OFF = close on the object
            std::snprintf(note, sizeof(note), "In the claw (0-%d mm): claw OFF (grab)", ClawAutoGrab::MAX_MM);
            noteUntilMs = now + 3000;
            controller.rumble(".");
        }
        if (resetTest != ResetTest::Idle) {
            const Link L = snapshot();
            const std::uint32_t t2 = pros::millis();
            const char *result = nullptr;
            char buf[64];
            if (resetTest == ResetTest::WaitGap) {
                if (t2 - L.lastFrameMs >= TEST_GAP_MS) {
                    resetTest = ResetTest::WaitBack; // it went quiet: the ESP32 got RESET and is restarting
                    gapFromMs = L.lastFrameMs;
                    std::snprintf(note, sizeof(note), "ESP32 went quiet (restarting): waiting for it...");
                } else if (t2 - resetSentMs > TEST_NO_GAP_MS) {
                    result = "FAIL: no restart. Flash the latest VL53L0X_Single.ino";
                }
            } else if (L.lastFrameMs > gapFromMs) {
                std::snprintf(buf, sizeof(buf), "PASS: ESP32 restarted, frames back after %d ms",
                              int(L.lastFrameMs - resetSentMs));
                result = buf;
            } else if (t2 - resetSentMs > TEST_BACK_MS) {
                result = "FAIL: ESP32 went down but is not back (power?)";
            }
            if (result) {
                std::snprintf(note, sizeof(note), "%s", result);
                printf("DISTANCE TEST: %s\n", result);
                noteUntilMs = t2 + 8000;
                resetTest = ResetTest::Idle;
                controller.rumble(result[0] == 'P' ? "." : "---");
            }
        }
        if (note[0] && now >= noteUntilMs) note[0] = '\0';

        if (now - lastDrawMs >= 100 || redraw) {
            lastDrawMs = now;
            draw(snapshot(), now, sel, ref, note, typing ? typed : nullptr);
        }
        pros::delay(20);
    }
}
