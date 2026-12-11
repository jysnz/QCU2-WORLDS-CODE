// -----------------------------------------------------------------------------
// DISTANCE sensors -- see include/distance_diag.hpp. Reads the ESP32's frames on a smart port and keeps
// the per-sensor offsets (tournament build: the on-brain diagnostic page is not included).
// -----------------------------------------------------------------------------

#include "distance_diag.hpp"
#include "claw_auto.hpp"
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

const std::uint32_t STALE_MS = 1000;   // no frame for this long counts as stale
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

int calibrated(int value, int offset) { return value >= 0 ? std::max(0, value + offset) : value; }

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
} // namespace

void setDistanceOffsetMm(int sensor, int offset) { storeOffset(sensor, offset); }
