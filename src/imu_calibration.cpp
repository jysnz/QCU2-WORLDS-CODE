#include "imu_calibration.hpp"
#include "canvas.hpp"
#include "driver_menu.hpp"
#include "functions.hpp"
#include "motors.hpp"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

// -- Palette (same as the driver menu) --
const std::uint32_t BG = 0x0A0A0F, CARD = 0x161B22, CYAN = 0x00F0FF, ORANGE = 0xFF8C00, GREEN = 0x2ECC71;
const std::uint32_t RED = 0xFF4D4D, GRAY = 0x777777, AXIS = 0x2D2D38, FOOTER_BG = 0x18181F, WHITE = 0xFFFFFF;

const char *kPath = "/usd/imu_scale.txt";
const double TURNS = 10;             // true turns the calibration spins
const double POWER_MAX = 55;         // of 127: faster slips the wheels more
const double POWER_MIN = 22;         // slowest, easing into the last turn
const double POWER_SLEW = 1.0;       // power it may add per 20 ms loop: no wheel slip at the start
const double NUDGE_POWER = 20;       // < > buttons, and the stick at full tilt is 30
const std::uint32_t SETTLE_MS = 800; // stopped this long before the nudging starts
const std::uint32_t STUCK_MS = 1500; // under 10 degrees of turning in this long: give up
const std::uint32_t LIMIT_MS = 120000;
const double SCALE_MIN = 324, SCALE_MAX = 396; // 360 +/- 10%: anything else is a wrong measurement

struct Rect {
    int x0, y0, x1, y1;
};
bool inRect(const Rect &r, int x, int y) { return x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1; }

const Rect kBack = {396, 14, 468, 40};
const Rect kWide = {15, 168, 465, 206};                           // one wide button
const Rect kHalf[2] = {{15, 168, 235, 206}, {245, 168, 465, 206}}; // two buttons
const Rect kThird[3] = {{15, 168, 155, 206}, {165, 168, 305, 206}, {315, 168, 465, 206}};

enum class Phase { IDLE, SPIN, ALIGN, RESULT };
Phase phase = Phase::IDLE;
Canvas frame;
char status[80] = "Line the robot up with a mark, then tap START.";
std::uint32_t statusColor = GRAY;

double rawStart = 0, rawTotal = 0, newScale = 0;
double power = 0, checkDeg = 0;
std::uint32_t startedAt = 0, checkAt = 0, stoppedAt = 0;
bool settled = false; // ALIGN: the robot has come to rest

void setStatus(const char *text, std::uint32_t color = GRAY) {
    std::snprintf(status, sizeof(status), "%s", text);
    statusColor = color;
}

bool saveScale(double scale) {
    FILE *f = std::fopen(kPath, "w");
    if (!f) return false;
    std::fprintf(f, "SCALE %.4f\n", scale);
    std::fclose(f);
    return true;
}

void button(const Rect &r, const char *label, std::uint32_t accent, bool enabled = true) {
    frame.card(r.x0, r.y0, r.x1, r.y1, 8, CARD, AXIS);
    frame.fillRoundRect(r.x0, r.y0, r.x0 + 5, r.y1, 3, enabled ? accent : GRAY);
    frame.text(FONT_MEDIUM, (r.x0 + r.x1) / 2, r.y0 + 8, label, enabled ? WHITE : GRAY, Canvas::CENTER);
}

double turnsDone() { return std::abs(imu.rawRotation() - rawStart) / imu.getScale(); }

void draw() {
    frame.fillRect(0, 0, Canvas::W, Canvas::H, BG);
    frame.fillRoundRect(5, 5, 475, 50, 8, CYAN);
    frame.text(FONT_MEDIUM, 20, 9, "IMU CALIBRATION", 0x000000);
    frame.text(FONT_SMALL, 20, 31, "inertial scale", 0x1A1A1A);
    frame.fillRoundRect(kBack.x0, kBack.y0, kBack.x1, kBack.y1, 6, BG);
    frame.text(FONT_SMALL, kBack.x0 + 12, kBack.y0 + 7, "< BACK", 0xCCCCCC);

    // Left card: what the IMU reads right now
    frame.card(15, 58, 235, 160, 8, CARD, AXIS);
    frame.text(FONT_SMALL, 27, 64, "HEADING", GRAY);
    char text[48];
    const double heading = imu.get_heading();
    if (imu.is_calibrating() || !std::isfinite(heading)) std::snprintf(text, sizeof(text), "--");
    else std::snprintf(text, sizeof(text), "%.1f°", heading);
    frame.text(FONT_LARGE, 27, 80, text, WHITE);
    std::snprintf(text, sizeof(text), "raw rotation  %.1f°", imu.rawRotation());
    frame.text(FONT_SMALL, 27, 120, text, GRAY);
    std::snprintf(text, sizeof(text), "scale in use  %.3f", imu.getScale());
    frame.text(FONT_SMALL, 27, 138, text, GRAY);

    // Right card: what the calibration is doing
    frame.card(245, 58, 465, 160, 8, CARD, AXIS);
    switch (phase) {
    case Phase::IDLE:
        frame.text(FONT_MEDIUM, 257, 66, "READY", CYAN);
        frame.text(FONT_SMALL, 257, 92, "Robot on a flat floor, front", GRAY);
        frame.text(FONT_SMALL, 257, 108, "lined up with a tape mark.", GRAY);
        frame.text(FONT_SMALL, 257, 124, "It spins 10 turns by itself.", GRAY);
        break;
    case Phase::SPIN: {
        const double turns = std::min(TURNS, turnsDone());
        std::snprintf(text, sizeof(text), "TURN %.1f / %.0f", turns, TURNS);
        frame.text(FONT_MEDIUM, 257, 66, text, ORANGE);
        frame.fillRoundRect(257, 100, 453, 112, 5, AXIS);
        frame.fillRoundRect(257, 100, 257 + std::max(8, (int)(196 * turns / TURNS)), 112, 5, ORANGE);
        frame.text(FONT_SMALL, 257, 124, "Keep clear of the robot.", GRAY);
        break;
    }
    case Phase::ALIGN:
        frame.text(FONT_MEDIUM, 257, 66, settled ? "ALIGN" : "STOPPING", settled ? CYAN : ORANGE);
        frame.text(FONT_SMALL, 257, 92, "Nudge the robot exactly onto", GRAY);
        frame.text(FONT_SMALL, 257, 108, "its start mark: hold < or >,", GRAY);
        frame.text(FONT_SMALL, 257, 124, "or use the left stick.", GRAY);
        break;
    case Phase::RESULT: {
        const double change = (newScale / imu.getScale() - 1) * 100;
        frame.text(FONT_MEDIUM, 257, 66, "NEW SCALE", GREEN);
        std::snprintf(text, sizeof(text), "%.3f", newScale);
        frame.text(FONT_LARGE, 257, 88, text, WHITE);
        std::snprintf(text, sizeof(text), "was %.3f  (%+.2f%%)", imu.getScale(), change);
        frame.text(FONT_SMALL, 257, 132, text, GRAY);
        break;
    }
    }

    switch (phase) {
    case Phase::IDLE: button(kWide, "START CALIBRATION", ORANGE, !imu.is_calibrating()); break;
    case Phase::SPIN: button(kWide, "STOP", RED); break;
    case Phase::ALIGN:
        button(kThird[0], "<", CYAN, settled);
        button(kThird[1], ">", CYAN, settled);
        button(kThird[2], "CALCULATE", GREEN, settled);
        break;
    case Phase::RESULT:
        button(kHalf[0], "APPLY & SAVE", GREEN);
        button(kHalf[1], "DISCARD", RED);
        break;
    }

    frame.fillRect(0, 214, Canvas::W, Canvas::H, FOOTER_BG);
    frame.text(FONT_SMALL, 10, 221, status, statusColor);
    frame.present();
}

void stopAndReturnToIdle(const char *why, std::uint32_t color) {
    driveByHand(0, 0);
    phase = Phase::IDLE;
    setStatus(why, color);
}

void start() {
    rawStart = imu.rawRotation();
    if (imu.is_calibrating() || !std::isfinite(rawStart)) {
        setStatus("The IMU is not ready, try again.", RED);
        return;
    }
    power = checkDeg = 0;
    startedAt = checkAt = pros::millis();
    stoppedAt = 0;
    settled = false;
    phase = Phase::SPIN;
    setStatus("Spinning 10 turns. STOP or B aborts.", ORANGE);
    std::printf("IMU CAL: start, scale in use %.3f\n", imu.getScale());
}

// One 20 ms loop of the spin. The IMU's raw rotation decides when the turns are done; the turns are counted at
// the scale in use, so the robot ends within a few degrees of the mark.
void spinTick() {
    const std::uint32_t now = pros::millis();
    const double raw = std::abs(imu.rawRotation() - rawStart);
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) return stopAndReturnToIdle("Stopped (B).", RED);
    if (!std::isfinite(raw)) return stopAndReturnToIdle("The IMU stopped answering.", RED);
    if (now - startedAt >= LIMIT_MS) return stopAndReturnToIdle("Took too long: stopped.", RED);
    if (now - checkAt >= STUCK_MS) {
        if (raw - checkDeg < 10) return stopAndReturnToIdle("The robot is not turning: stopped.", RED);
        checkDeg = raw;
        checkAt = now;
    }
    const double left = TURNS * imu.getScale() - raw;
    if (left <= 2) {
        driveByHand(0, 0);
        phase = Phase::ALIGN;
        stoppedAt = now;
        settled = false;
        setStatus("Coming to rest...", GRAY);
        return;
    }
    power = std::min(power + POWER_SLEW, std::clamp(0.3 * left, POWER_MIN, POWER_MAX));
    const int p = (int)std::lround(std::max(power, POWER_MIN));
    driveByHand(p, -p); // clockwise
}

// ALIGN: the robot rests, then moves only while a nudge button or the stick is held.
void alignTick(bool down, int tx, int ty) {
    const std::uint32_t now = pros::millis();
    if (!settled) {
        driveByHand(0, 0);
        if (now - stoppedAt >= SETTLE_MS) {
            settled = true;
            setStatus("Line it up with the start mark, then CALCULATE.", CYAN);
        }
        return;
    }
    int turn = 0; // + = clockwise
    if (down && inRect(kThird[0], tx, ty)) turn = -(int)NUDGE_POWER;
    else if (down && inRect(kThird[1], tx, ty)) turn = (int)NUDGE_POWER;
    else {
        const int stick = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);
        if (std::abs(stick) > 8) turn = stick * 30 / 127;
    }
    driveByHand(turn, -turn);
}

void calculate() {
    driveByHand(0, 0);
    rawTotal = std::abs(imu.rawRotation() - rawStart);
    newScale = rawTotal / TURNS;
    std::printf("IMU CAL: %.2f raw degrees over %.0f turns -> scale %.3f (was %.3f)\n", rawTotal, TURNS, newScale,
                imu.getScale());
    if (!std::isfinite(newScale) || newScale < SCALE_MIN || newScale > SCALE_MAX) {
        phase = Phase::IDLE;
        setStatus("The result is far off: was it lined up? Try again.", RED);
        return;
    }
    phase = Phase::RESULT;
    setStatus("Check the result, then APPLY & SAVE or DISCARD.", GRAY);
}

void apply() {
    imu.setScale(newScale);
    const bool saved = saveScale(newScale);
    std::printf("IMU CAL: applied %.3f (%s)\n", newScale, saved ? "saved to SD" : "NOT saved");
    phase = Phase::IDLE;
    if (saved) setStatus("Applied and saved to the SD card.", GREEN);
    else setStatus("Applied, but NOT saved (check the SD card).", ORANGE);
}

} // namespace

void imuLoadSavedScale() {
    FILE *f = std::fopen(kPath, "r");
    if (!f) return;
    double scale;
    if (std::fscanf(f, "SCALE %lf", &scale) == 1 && std::isfinite(scale) && scale >= SCALE_MIN && scale <= SCALE_MAX)
        imu.setScale(scale);
    std::fclose(f);
}

void imuCalibrationControl() {
    phase = Phase::IDLE;
    setStatus("Line the robot up with a mark, then tap START.");
    bool wasDown = true; // the touch that opened this page is not a tap
    std::uint32_t lastDraw = 0;
    while (true) {
        const pros::screen_touch_status_s_t t = pros::screen::touch_status();
        const bool down = t.touch_status != pros::E_TOUCH_RELEASED;
        bool tap = down && !wasDown;
        wasDown = down;
        int tx = t.x, ty = t.y;
        int rx, ry;
        if (takeRemoteTouch(rx, ry)) { // a click in the laptop window counts like a tap
            tap = true;
            tx = rx;
            ty = ry;
        }
        if (driverMenuLeaveRequested()) break;

        if (tap) {
            if (inRect(kBack, tx, ty) && phase != Phase::SPIN) break;
            switch (phase) {
            case Phase::IDLE:
                if (inRect(kWide, tx, ty)) start();
                break;
            case Phase::SPIN:
                if (inRect(kWide, tx, ty)) stopAndReturnToIdle("Stopped.", RED);
                break;
            case Phase::ALIGN:
                if (settled && inRect(kThird[2], tx, ty)) calculate();
                break;
            case Phase::RESULT:
                if (inRect(kHalf[0], tx, ty)) apply();
                else if (inRect(kHalf[1], tx, ty)) {
                    phase = Phase::IDLE;
                    setStatus("Discarded: the old scale stays.");
                }
                break;
            }
        }

        if (phase == Phase::SPIN) spinTick();
        else if (phase == Phase::ALIGN) alignTick(down, tx, ty);

        const std::uint32_t now = pros::millis();
        if (now - lastDraw >= 100 || tap) {
            lastDraw = now;
            draw();
        }
        pros::delay(20);
    }
    driveByHand(0, 0);
}
