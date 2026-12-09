#include "tracking_calibration.hpp"

#include "driver_menu.hpp"
#include "fieldctl/fieldctl.hpp"
#include "motors.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

extern lemlib::TrackingWheel verticalTracking;
extern lemlib::TrackingWheel horizontalTracking;

namespace {
constexpr double PI = 3.141592653589793;
constexpr double TARGET = 24;
constexpr double MAX_TURN = 2;
constexpr unsigned LINK_TIMEOUT = 1500;
constexpr unsigned FORWARD_STALL_TIMEOUT = 1000;
constexpr double MIN_FORWARD_RPM = 8;
constexpr double MAX_FORWARD_RPM = 40;
constexpr double FORWARD_RPM_PER_INCH = 6;
bool validDiameter(double value) { return std::isfinite(value) && value >= 0.25 && value <= 12; }
}

std::int32_t CalibratedRotation::get_position() const {
    mutex.take();
    const auto raw = rawPosition();
    const std::uint32_t now = pros::millis();
    if (raw != PROS_ERR) {
        if (primed) {
            // Most the robot can roll since the last reading (never less than one 20 ms step), in
            // sensor centidegrees. 250 in/s = the run log's "jump" limit (5 in / 20 ms).
            constexpr double MAX_IN_PER_S = 250;
            const double dt = std::max<std::uint32_t>(now - lastAt, 20) / 1000.0;
            const double limit = MAX_IN_PER_S * dt / (PI * nominal) * 36000.0 * ratio;
            if (std::abs(static_cast<double>(raw) - lastRaw) > limit) {
                glitches++;
                rawAnchor += raw - lastRaw; // skip the jump, keep counting real travel after it
            }
        }
        primed = true;
        lastAt = now;
        lastRaw = raw;
        const double position = scaledAnchor + (raw - rawAnchor) * diameter / nominal;
        lastPosition = static_cast<std::int32_t>(std::lround(std::clamp(
            position, -2147483648.0, 2147483646.0)));
    }
    const auto position = lastPosition;
    mutex.give();
    return position;
}

std::int32_t CalibratedRotation::reset_position() const {
    mutex.take();
    const auto result = pros::Rotation::reset_position();
    if (result != PROS_ERR) {
        rawAnchor = scaledAnchor = lastRaw = lastPosition = 0;
        // A sensor that still reports its old position for a moment is then caught as a jump.
        primed = true;
        lastAt = pros::millis();
    }
    mutex.give();
    return result;
}

void CalibratedRotation::installDiameter(double value) {
    mutex.take();
    const auto raw = rawPosition();
    if (raw != PROS_ERR) lastRaw = raw;
    scaledAnchor += (lastRaw - rawAnchor) * diameter / nominal;
    rawAnchor = lastRaw;
    diameter = value;
    mutex.give();
}

double CalibratedRotation::wheelTurns(double sensorDegrees) const {
    return std::abs(sensorDegrees) / (360 * ratio);
}

double CalibratedRotation::inches(double sensorDegrees) const {
    return std::copysign(PI * diameter * wheelTurns(sensorDegrees), sensorDegrees);
}

namespace {
enum Phase { IDLE, DRIVING, PUSHING, SETTLING, MEASURE };
struct Result {
    double actual = 0, odom = 0, degrees = 0, original = 0, effective = 0, factor = 0;
    double error = 0;
};
struct Trials {
    double distance = 0, turns = 0;
    unsigned count = 0;
    Result last;
    double verificationError = 0, verifiedTolerance = 0.1;
    int verification = 0; // 0 no result, 1 pass, 2 fail
    double combined() const { return count ? distance / (PI * turns) : 0; }
};
struct Command {
    char verb[16]{};
    int axis = -1;
    double value = 0;
};
struct Sample {
    double degrees[2], odometry[2], heading;
    bool valid() const {
        return std::isfinite(degrees[0]) && std::isfinite(degrees[1]) &&
               std::isfinite(odometry[0]) && std::isfinite(odometry[1]) && std::isfinite(heading);
    }
};

double previousDiameter[2]{};
unsigned diameterRevision[2]{};
Trials trials[2];
Phase phase = IDLE;
int axis = 0;
bool verifying = false;
double tolerance = 0.1, displacement = 0, measured = 0;
double startDegrees = 0, startOdom = 0, startHeading = 0, peakTurn = 0, lastDriveDistance = 0;
Sample previous{};
unsigned started = 0, stableSince = 0, lastPublish = 0, lastDriveProgress = 0;
const char *status = "Choose a wheel to begin.";
char driveFault[128];
pros::Mutex commandMutex;
unsigned session = 0;
std::atomic<unsigned> activeSession{0}, heartbeat{0};
std::atomic<bool> stopRequested{false}, motorOwned{false};
Command pending;

CalibratedRotation &wheel(int i) { return i == 0 ? verticalRotation : horizontalRotation; }

void applyDiameter(int i, float diameter, bool reset) {
    previousDiameter[i] = reset ? 0 : wheel(i).wheelDiameter();
    wheel(i).installDiameter(diameter);
    ++diameterRevision[i];
}

Sample sample() {
    Sample s{};
    for (int i = 0; i < 2; ++i) {
        const auto raw = wheel(i).rawPosition();
        s.degrees[i] = raw == PROS_ERR ? std::numeric_limits<double>::quiet_NaN() : raw / 100.0;
    }
    s.odometry[0] = std::isfinite(s.degrees[0]) ? verticalTracking.getDistanceTraveled() : s.degrees[0];
    s.odometry[1] = std::isfinite(s.degrees[1]) ? -horizontalTracking.getDistanceTraveled() : s.degrees[1];
    s.heading = imu.get_rotation(); // continuous and scaled; catches a turn even across north
    if (imu.is_calibrating()) s.heading = std::numeric_limits<double>::quiet_NaN();
    return s;
}

void stopMotors() {
    left_motor_group.move(0);
    right_motor_group.move(0);
}

void finish(const char *message) {
    if (motorOwned) stopMotors();
    motorOwned = false;
    phase = IDLE;
    status = message;
}

bool driveStopped() {
    for (const auto *group : {&left_motor_group, &right_motor_group}) {
        const auto rpm = group->get_actual_velocity_all();
        if (rpm.empty()) return false;
        for (double speed : rpm)
            if (!std::isfinite(speed) || std::abs(speed) > 3) return false;
    }
    return true;
}

void begin(int i, bool verify, double limit, const Sample &s, unsigned now) {
    if (!s.valid()) { status = "Check both rotation sensors and the IMU, then retry."; return; }
    if (!driveStopped()) { status = "Wait for the drivetrain to stop, then retry."; return; }
    axis = i;
    verifying = verify;
    tolerance = limit;
    startDegrees = s.degrees[i];
    startOdom = s.odometry[i];
    startHeading = s.heading;
    peakTurn = displacement = measured = 0;
    previous = s;
    started = stableSince = lastDriveProgress = now;
    lastDriveDistance = 0;
    motorOwned = true;
    stopMotors();
    phase = i == 0 ? DRIVING : PUSHING;
    status = i == 0 ? "Driving toward 24 inches." : "Push sideways 24 inches without rotating, then click End Calibration.";
}

void capture(double actual) {
    if (!std::isfinite(actual) || actual < 1 || actual > 120) {
        status = "Enter a tape-measured distance between 1 and 120 inches.";
        return;
    }
    auto &trial = trials[axis];
    const double turns = wheel(axis).wheelTurns(displacement);
    const double original = wheel(axis).wheelDiameter();
    const double effective = actual / (PI * turns);
    if (!verifying && !validDiameter(effective)) {
        status = "Calculated diameter is out of range. Check the tape measurement and sensor.";
        return;
    }
    if (verifying) {
        trial.verificationError = measured - actual;
        trial.verifiedTolerance = tolerance;
        trial.verification = std::abs(trial.verificationError) <= tolerance + 1e-9 ? 1 : 2;
    } else {
        const double factor = actual / measured;
        trial.last = {actual, measured, displacement, original, original * factor, factor,
                      (measured - actual) / actual * 100};
        trial.distance += actual;
        trial.turns += turns;
        ++trial.count;
    }
    finish(verifying ? "Verification complete." : "Trial recorded. Repeat the movement or apply and save.");
}

void updateTrial(const Sample &s, unsigned now, bool linkLive) {
    if (phase == IDLE) return;
    if (!linkLive) { finish("Laptop link timed out. Repeat the trial."); return; }
    if (!s.valid()) { finish("Sensor signal lost. Check the sensors and repeat."); return; }
    if (phase == MEASURE) return;
    peakTurn = std::max(peakTurn, std::abs(s.heading - startHeading));
    if (peakTurn > MAX_TURN) { finish("Chassis turned over 2 degrees. Repeat the trial."); return; }

    displacement = s.degrees[axis] - startDegrees;
    const double travel = wheel(axis).inches(displacement);
    measured = std::abs(s.odometry[axis] - startOdom);
    if (now - started > (axis == 0 ? 9000u : 90000u)) {
        finish(axis == 0 ? "Forward drive timed out. Check the drivetrain and tracker."
                         : "Sideways trial timed out. Repeat the trial.");
        return;
    }
    if (phase == DRIVING) {
        if (travel < -0.25) { finish("Forward tracker reads backward. Check its direction."); return; }
        if (travel >= lastDriveDistance + 0.25) {
            lastDriveDistance = travel;
            lastDriveProgress = now;
        }
        if (travel >= TARGET - 0.05) {
            stopMotors();
            phase = SETTLING;
            stableSince = now;
            status = "Waiting for the drivetrain to stop.";
        } else if (now - lastDriveProgress >= FORWARD_STALL_TIMEOUT) {
            std::snprintf(driveFault, sizeof(driveFault),
                          "Forward travel stalled at %.2f in. Check drivetrain and tracker wheel contact.", travel);
            finish(driveFault);
            return;
        } else {
            // Use the motor velocity controllers so the slow approach can overcome
            // rolling resistance without relying on a small fixed voltage.
            const int rpm = std::lround(std::clamp((TARGET - travel) * FORWARD_RPM_PER_INCH,
                                                   MIN_FORWARD_RPM, MAX_FORWARD_RPM));
            const int steer = std::lround(std::clamp((s.heading - startHeading) * 2.0, -4.0, 4.0));
            const auto left = left_motor_group.move_velocity(rpm - steer);
            const auto right = right_motor_group.move_velocity(rpm + steer);
            if (left == PROS_ERR || right == PROS_ERR) {
                finish("Drivetrain command failed. Check the motors and repeat.");
                return;
            }
        }
    } else if (phase == SETTLING) {
        const bool moving = std::abs(s.degrees[0] - previous.degrees[0]) > 0.1 ||
                            std::abs(s.degrees[1] - previous.degrees[1]) > 0.1 ||
                            std::abs(s.heading - previous.heading) > 0.1 || !driveStopped();
        if (moving) stableSince = now;
        if (now - stableSince >= 300) {
            if (measured < 2 || std::abs(travel) < 2) {
                finish("Wheel moved less than 2 inches. Repeat the trial.");
                return;
            }
            phase = MEASURE;
            status = "Measure the actual travel with a tape measure and record it.";
        }
    }
    previous = s;
}

void publish(const Sample &s, const char *blocker, int progress) {
    char line[850];
    int used = std::snprintf(line, sizeof(line), "RUI|ODOM|%u,%u,%d,%d,%d,%d,%.2f,%.2f,%.4f,%.4f,%.2f|%s|%s",
        activeSession.load(), lastPublish, int(phase), axis, !*blocker, progress, s.degrees[0], s.degrees[1],
        s.odometry[0], s.odometry[1],
        std::fmod(std::fmod(s.heading, 360) + 360, 360), status, blocker);
    for (int i = 0; i < 2; ++i) {
        const auto &t = trials[i];
        const auto &r = t.last;
        used += std::snprintf(line + used, sizeof(line) - used,
            "|%.9f,%.9f,%u,%.9f,%.4f,%.4f,%.2f,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%d,%u",
            wheel(i).wheelDiameter(), previousDiameter[i], t.count, static_cast<float>(t.combined()),
            r.actual, r.odom, r.degrees, r.original, r.effective, r.factor, r.error,
            t.verificationError, t.verifiedTolerance, t.verification, diameterRevision[i]);
    }
    driverMenuPublish(line);
}
} // namespace

void trackingCalibrationInitialize(double previousVertical, double previousHorizontal) {
    previousDiameter[0] = validDiameter(previousVertical) ? previousVertical : 0;
    previousDiameter[1] = validDiameter(previousHorizontal) ? previousHorizontal : 0;
}

void trackingCalibrationOpen() {
    trackingCalibrationClose();
    chassis.cancelAllMotions();
    stopMotors();
    phase = IDLE;
    status = "Choose a wheel to begin.";
    heartbeat = 0;
    lastPublish = pros::millis() - 150;
    stopRequested = false;
    commandMutex.take();
    pending = {};
    session = std::max<unsigned>(pros::millis(), session + 1);
    activeSession = session;
    commandMutex.give();
}

void trackingCalibrationClose() {
    activeSession = 0;
    if (motorOwned) stopMotors();
    motorOwned = false;
}

void trackingCalibrationHandleLine(const char *line) {
    unsigned token;
    Command cmd;
    const int fields = std::sscanf(line, "%u %15s %d %lf", &token, cmd.verb, &cmd.axis, &cmd.value);
    if (fields < 2 || !token) return;
    commandMutex.take();
    if (token == activeSession.load()) {
        if (std::strcmp(cmd.verb, "PING") == 0) heartbeat = pros::millis();
        else if (std::strcmp(cmd.verb, "STOP") == 0) {
            pending = {};
            stopRequested = true;
        } else if (fields == 4 && cmd.axis >= 0 && cmd.axis < 2 && !pending.verb[0]) {
            pending = cmd;
        }
    }
    commandMutex.give();
}

bool trackingCalibrationTick(bool brainDiagnosticActive) {
    const unsigned now = pros::millis();
    // The menu runs inside opcontrol. A native competition status only owns
    // the robot when a field controller or competition switch is connected.
    const bool onField = pros::competition::is_connected();
    const bool fieldDisabled = onField && pros::competition::is_disabled();
    const bool fieldAutonomous = onField && pros::competition::is_autonomous();
    const bool enabled = !fieldctl::vexnet() && !fieldDisabled && !fieldAutonomous;
    if (enabled && !activeSession) trackingCalibrationOpen();
    const unsigned lastHeartbeat = heartbeat.load();
    const bool linkLive = lastHeartbeat && now - lastHeartbeat <= LINK_TIMEOUT;
    const Sample s = sample();
    Command cmd;
    commandMutex.take();
    cmd = pending;
    pending = {};
    commandMutex.give();
    const bool controllerStop = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) == 1;
    const char *blocker = "";
    if (fieldctl::vexnet()) blocker = "Turn off VEXNET on the brain to use laptop calibration.";
    else if (fieldDisabled) blocker = "Competition control has disabled the robot. Enable driver control.";
    else if (fieldAutonomous) blocker = "Calibration is locked during autonomous. Switch to driver control.";
    else if (brainDiagnosticActive) blocker = "Finish or cancel the wheel or spin diagnostic on the brain.";
    else if (controllerStop) blocker = "Release controller B to start a new trial.";
    else if (!std::isfinite(s.heading)) blocker = "The IMU is calibrating or disconnected.";
    else if (!std::isfinite(s.degrees[0])) blocker = "Check the vertical rotation sensor on port 1.";
    else if (!std::isfinite(s.degrees[1])) blocker = "Check the horizontal rotation sensor on port 20.";
    else if (!s.valid()) blocker = "The tracking wheel odometry reading is invalid.";
    else if (!linkLive) blocker = "Waiting for the laptop connection. Reconnect Remote Touch if this persists.";
    if (stopRequested.exchange(false) || (motorOwned && controllerStop)) {
        finish("Emergency stop. Start a new trial when ready.");
        cmd = {};
    }
    if (!enabled && phase != IDLE) finish("Driver practice mode ended. Repeat the trial.");
    if (enabled) updateTrial(s, now, linkLive);

    const int i = cmd.axis;
    if (i >= 0 && linkLive && !*blocker) {
        if (phase == IDLE) {
            if (std::strcmp(cmd.verb, "START") == 0) begin(i, false, 0.1, s, now);
            else if (std::strcmp(cmd.verb, "VERIFY") == 0 && std::isfinite(cmd.value) &&
                     cmd.value >= 0.001 && cmd.value <= 24) begin(i, true, cmd.value, s, now);
            else if (std::strcmp(cmd.verb, "APPLY") == 0 && trials[i].count) {
                const float diameter = static_cast<float>(trials[i].combined());
                if (validDiameter(cmd.value) && std::abs(cmd.value - diameter) <= 1e-9 && driveStopped()) {
                    applyDiameter(i, diameter, false);
                    trials[i].distance = trials[i].turns = 0;
                    trials[i].count = 0;
                    trials[i].verification = 0;
                    status = "Applied to live odometry. Verify the wheel with a new trial.";
                } else status = "Live apply rejected. Check the trial result and keep the drivetrain still.";
            } else if (std::strcmp(cmd.verb, "RESET") == 0 && previousDiameter[i] != 0) {
                if (validDiameter(cmd.value) && std::abs(cmd.value - previousDiameter[i]) <= 1e-9 && driveStopped()) {
                    applyDiameter(i, previousDiameter[i], true);
                    trials[i] = {};
                    status = "Previous diameter restored in live odometry.";
                } else status = "Live restore rejected. Keep the drivetrain still and retry.";
            }
        } else if (i == axis && phase == PUSHING && std::strcmp(cmd.verb, "END") == 0) {
            phase = SETTLING;
            stableSince = now;
            status = "Waiting for the chassis to stop.";
        } else if (i == axis && phase == MEASURE && std::strcmp(cmd.verb, "MEASURE") == 0) {
            capture(cmd.value);
        }
    }
    if (now - lastPublish >= 100) {
        lastPublish = now;
        const int progress = phase == IDLE ? 0 : phase == MEASURE ? 100 :
                             static_cast<int>(std::clamp(measured / TARGET * 100, 0.0, 99.0));
        publish(s, blocker, progress);
    }
    return phase != IDLE;
}
