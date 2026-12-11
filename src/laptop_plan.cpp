// -----------------------------------------------------------------------------
// Brain half of the laptop's map path planner -- see include/laptop_plan.hpp.
// -----------------------------------------------------------------------------

#include "laptop_plan.hpp"
#include "canvas.hpp"
#include "driver_menu.hpp"
#include "fieldctl/fieldctl.hpp"
#include "functions.hpp"
#include "lift_tuning.hpp"
#include "motors.hpp"
#include "path_planner.hpp"
#include "plan_runner.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include "run_log.hpp"
#include "distance_diag.hpp"
#include "robot_health.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <optional>
#include <vector>

namespace {

using namespace planRunner; // Kind, Step, Status

// -- Palette (same as the menu) --
const std::uint32_t BG = 0x0A0A0F, CARD = 0x161B22, CYAN = 0x00F0FF, ORANGE = 0xFF8C00, GREEN = 0x2ECC71;
const std::uint32_t RED = 0xFF4D4D, GRAY = 0x777777, AXIS = 0x2D2D38, FOOTER_BG = 0x18181F, WHITE = 0xFFFFFF;

const size_t kMaxSteps = 320; // (a Go to matchload with cycles is about 18 steps a cycle)
const int kMaxTrail = 30;        // points sent to the laptop (the trail is thinned to this)
// Every screen update is printed several times a second, so the path (the long part of it) only rides
// along while a run is going, and otherwise for kTrailShowMs in every kTrailEveryMs. Sent every time
// after a run, it crowded the link until the laptop took the robot for gone.
const std::uint32_t kTrailEveryMs = 3000, kTrailShowMs = 500;
const size_t kStoredTrail = 1200;

// -- shared with the link reader task --
pros::Mutex mtx;
std::vector<Step> steps;
int runRequest = -2;             // -2 none, -1 all, >= 0 that block
bool stopRequest = false, poseRequest = false, homeRequest = false;
bool homing = false;
std::optional<lemlib::Pose> resetPose;
float reqX = 0, reqY = 0, reqTheta = 0;
int driveL = 0, driveR = 0;
std::uint32_t driveAt = 0;
bool driveActive = false;

// -- run state (written by the worker, read by the screen) --
std::atomic<int> runState{IDLE};
std::atomic<int> curBlock{-1};
std::atomic<int> skipped{0};
std::atomic<bool> workerExit{false};
std::atomic<bool> cancelRun{false};
std::vector<std::pair<float, float>> trail;   // guarded by mtx

lemlib::AngularDirection dirFrom(int idx) {
    switch (idx) {
    case 1: return lemlib::AngularDirection::CW_CLOCKWISE;
    case 2: return lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
    default: return lemlib::AngularDirection::AUTO;
    }
}
lemlib::DriveSide sideFrom(int idx) { return idx == 1 ? lemlib::DriveSide::RIGHT : lemlib::DriveSide::LEFT; }

// Sleeps up to ms, returning early (true) when the run is cancelled.
bool sleepOrCancel(int ms) {
    std::uint32_t end = pros::millis() + (std::uint32_t)std::max(0, ms);
    while ((std::int32_t)(end - pros::millis()) > 0) {
        if (cancelRun) return true;
        pros::delay(10);
    }
    return cancelRun;
}

// Keep the worker on the current block while its motion is active.
void waitForPlannerMotion() {
    while (chassis.isInMotion() && !cancelRun && !workerExit) pros::delay(10);
}

void runStep(const Step &s) {
    switch (s.kind) {
    case TURN_HDG:
        chassis.turnToHeading(s.theta, s.timeoutMs,
                              {.direction = dirFrom(s.dirIdx), .maxSpeed = (int)s.maxSpeed, .minSpeed = (int)s.minSpeed,
                               .earlyExitRange = s.earlyExit},
                              true);
        break;
    case TURN_PT:
        chassis.turnToPoint(s.x, s.y, s.timeoutMs,
                            {.forwards = s.forwards, .direction = dirFrom(s.dirIdx), .maxSpeed = (int)s.maxSpeed,
                             .minSpeed = (int)s.minSpeed, .earlyExitRange = s.earlyExit},
                            true);
        break;
    case SWING_HDG:
        swingToHeading(s.theta, sideFrom(s.sideIdx), s.timeoutMs,
                       {.direction = dirFrom(s.dirIdx), .maxSpeed = s.maxSpeed, .minSpeed = s.minSpeed,
                        .earlyExitRange = s.earlyExit},
                       [] { return cancelRun.load() || workerExit.load(); });
        break;
    case SWING_PT:
        swingToPoint(s.x, s.y, sideFrom(s.sideIdx), s.timeoutMs,
                     {.forwards = s.forwards, .direction = dirFrom(s.dirIdx), .maxSpeed = s.maxSpeed,
                      .minSpeed = s.minSpeed, .earlyExitRange = s.earlyExit},
                     [] { return cancelRun.load() || workerExit.load(); });
        break;
    case MOVE_PT:
        if (s.dirIdx == 1) { // strict (Go to matchload / Shoot at goal): the theta slot carries contactIn
            moveToPointStrict(s.x, s.y, s.timeoutMs,
                              {.forwards = s.forwards, .maxSpeed = s.maxSpeed, .minSpeed = s.minSpeed,
                               .earlyExitRange = s.earlyExit},
                              s.theta, [] { return cancelRun.load() || workerExit.load(); });
            break;
        }
        // drift = decelRange (0: no slow-down), lead = decelSpeed, sideIdx = ramp stages
        moveToPointSmooth(s.x, s.y, s.timeoutMs,
                          {.forwards = s.forwards, .maxSpeed = s.maxSpeed, .minSpeed = s.minSpeed,
                           .earlyExitRange = s.earlyExit},
                          s.drift, s.lead, s.async, std::max(1, int(s.sideIdx)));
        break;
    case MOVE_POSE:
        chassis.moveToPose(s.x, s.y, s.theta, s.timeoutMs,
                           {.forwards = s.forwards, .horizontalDrift = s.drift, .lead = s.lead,
                            .maxSpeed = s.maxSpeed, .minSpeed = s.minSpeed, .earlyExitRange = s.earlyExit}, s.async);
        break;
    case WAIT: sleepOrCancel(s.timeoutMs); break;
    case SET_POSE: chassis.setPose(s.x, s.y, s.theta); break;
    case WAIT_DONE: waitForPlannerMotion(); break;
    case WAIT_UNTIL: // only while a motion runs: with none, LemLib's wait would never return
        if (chassis.isInMotion()) chassis.waitUntil(s.theta);
        break;
    case LIFT_LEVEL: liftRunLevel(s.dirIdx, s.drift > 0.5f, s.sideIdx != 0, s.timeoutMs); break;
    case LIFT_COMBO: liftRunCombo(s.dirIdx, s.sideIdx != 0); break;
    case LIFT_ANGLE: liftRunAngle(s.theta, s.sideIdx != 0, s.timeoutMs); break; // the theta slot: degrees
    case CLAW_ARM_ANGLE: // the theta slot: degrees from home, sideIdx 0 wait / 1 don't
        clawArmRunAngle(s.theta, s.sideIdx != 0, s.timeoutMs, [] { return cancelRun.load() || workerExit.load(); });
        break;
    case CLAW: setClawPiston(s.sideIdx == 0); break; // sideIdx 0 = extend (on), 1 = retract (off)
    case SHOOT: shootToGoal(s.timeoutMs); break;
    case HOME_LIFT: // sideIdx 1 = carry on while it comes down
        if (s.sideIdx == 1) liftHomeAsync([] { return cancelRun.load() || workerExit.load(); });
        else homeLift(true, [] { return cancelRun.load() || workerExit.load(); });
        break;
    case HOME_CLAW_ARM: homeLiftArm([] { return cancelRun.load() || workerExit.load(); }); break;
    case GO_PIN: // a missed pin does not end the run: it carries on with the next block, as the
                 // routines written into autonomous.cpp do (goToPin has logged why it missed)
        if (!goToPin(s.x, s.y, s.dirIdx, s.timeoutMs, int(s.maxSpeed), s.forwards,
                     s.earlyExit, s.drift, s.lead, s.sideIdx & 1, !(s.sideIdx & 2),
                     !(s.sideIdx & 4), s.sideIdx & 8, s.minSpeed,
                     [] { return cancelRun.load() || workerExit.load(); }) &&
            !cancelRun && !workerExit)
            runlog::event("goToPin did not get the pin: carrying on with the run");
        break;
    case PIN_PICKUP: // sideIdx bits: 1 = fed by the intake, 2 = no claw sensor, 4 = stop the run if no pin,
                     // 8 = drive off without waiting for the lift's raise
        if (!pinPickup(s.sideIdx & 1, s.timeoutMs, !(s.sideIdx & 2), s.sideIdx & 4, !(s.sideIdx & 8),
                       [] { return cancelRun.load() || workerExit.load(); }))
            cancelRun = true;
        break;
    case LIFT_WAIT:
        if (!liftWaitDone(s.timeoutMs, [] { return cancelRun.load() || workerExit.load(); }))
            cancelRun = true;
        break;
    case STALL_RESET: // drive to (x, y) at max..min speed until it stalls on a wall, then setPose(x, y, theta)
        waitForPlannerMotion();
        // exit = the stall time (ms), drift = the stall rpm
        driveUntilStall(s.x, s.y, s.theta, s.forwards, s.maxSpeed, s.timeoutMs, s.minSpeed, int(s.earlyExit), s.drift,
                        [] { return cancelRun.load() || workerExit.load(); });
        break;
    case ODOM_RESET: // dirIdx = sensor mask (1 back, 2 left), exit = max correction (in)
        waitForPlannerMotion();
        odomReset(s.dirIdx & 1, s.dirIdx & 2, s.earlyExit);
        break;
    case HOLD_TURN: // sideIdx 0 = hold position, 1 = just turn
        waitForPlannerMotion();
        turnHold(s.theta, s.timeoutMs, s.maxSpeed, s.sideIdx == 0,
                 [] { return cancelRun.load() || workerExit.load(); });
        break;
    case HOLD_POSITION: // hold where it is now for timeoutMs (0 = until stopped / the auton ends)
        waitForPlannerMotion();
        holdPosition(s.timeoutMs, s.maxSpeed, [] { return cancelRun.load() || workerExit.load(); });
        break;
    case DRIVE_STRAIGHT: // the theta slot carries the inches
        waitForPlannerMotion();
        driveStraight(s.forwards ? s.theta : -s.theta, s.timeoutMs, s.maxSpeed,
                      [] { return cancelRun.load() || workerExit.load(); });
        break;
    default: skipped++; break; // hardware this robot does not have
    }
    if (s.kind >= TURN_HDG && s.kind <= MOVE_POSE) {
        // Give the async LemLib motion task a tick to start, as in debi's runner.
        pros::delay(10);
        if (!s.async) waitForPlannerMotion();
    }
}

// The plan runner: waits for a run request, then goes through the blocks. Lives as long as the screen.
void workerTask(void *) {
    while (!workerExit) {
        int req;
        std::vector<Step> plan;
        mtx.take();
        req = homing || homeRequest ? -2 : runRequest;
        if (req != -2) {
            runRequest = -2;
            plan = steps;
            trail.clear();
            cancelRun = false;
            skipped = 0;
            runState = RUNNING;
        }
        mtx.give();
        if (req == -2) {
            pros::delay(10);
            continue;
        }
        int first = req < 0 ? 0 : req, last = req < 0 ? (int)plan.size() - 1 : std::min(req, (int)plan.size() - 1);
        bool cancelled = false;
        runlog::begin(req < 0 ? "plan" : "step"); // recorded; sent to the laptop when the run ends
        distanceLogWatchdog();
        for (int i = first; i <= last && i < (int)plan.size(); i++) {
            if (cancelRun || workerExit) { cancelled = true; break; }
            curBlock = i;
            runlog::setStep(i);
            runlog::event("step %d begin", i);
            runStep(plan[i]);
        }
        waitForPlannerMotion(); // a last step left running (async) is still part of the run
        if (cancelRun || workerExit) cancelled = true;
        if (cancelled) {
            chassis.cancelAllMotions();
            runlog::event("cancelled");
        }
        runlog::end(cancelled ? "CANCELLED" : "DONE");
        runState = cancelled ? CANCELLED : DONE;
    }
}

bool homingCancelled() {
    mtx.take();
    const bool stop = stopRequest;
    mtx.give();
    return stop || pros::competition::is_disabled() || !fieldctl::driverAllowed();
}

// -- drawing --
Canvas frame;
const int kBackX0 = 396, kBackY0 = 14, kBackX1 = 468, kBackY1 = 40;
const int kEdX0 = 15, kEdY0 = 168, kEdX1 = 205, kEdY1 = 206;
bool inBox(int x, int y, int x0, int y0, int x1, int y1) { return x >= x0 && x <= x1 && y >= y0 && y <= y1; }

const char *statusName(int s) {
    switch (s) {
    case RUNNING: return "RUNNING";
    case DONE: return "DONE";
    case CANCELLED: return "CANCELLED";
    default: return "IDLE";
    }
}

void draw(int count, float x, float y, float th, const char *health) {
    frame.fillRect(0, 0, Canvas::W, Canvas::H, BG);
    frame.fillRoundRect(5, 5, 475, 50, 8, ORANGE);
    frame.text(FONT_MEDIUM, 20, 9, "PATH PLANNER", 0x000000);
    frame.text(FONT_SMALL, 20, 31, "map planner on the laptop", 0x1A1A1A);
    frame.fillRoundRect(kBackX0, kBackY0, kBackX1, kBackY1, 6, BG);
    frame.text(FONT_SMALL, kBackX0 + 12, kBackY0 + 7, "< BACK", 0xCCCCCC);

    int st = runState;
    frame.card(15, 58, 465, 160, 8, CARD, AXIS);
    frame.text(FONT_SMALL, 27, 66, "Plan on the robot", GRAY);
    char buf[80];
    std::snprintf(buf, sizeof(buf), "%s", statusName(st));
    frame.text(FONT_LARGE, 27, 82, buf, st == RUNNING ? GREEN : (st == CANCELLED ? RED : WHITE));
    int blk = curBlock;
    std::snprintf(buf, sizeof(buf), "%d block%s", count, count == 1 ? "" : "s");
    frame.text(FONT_SMALL, 300, 70, buf, WHITE);
    if (st == RUNNING && blk >= 0) {
        std::snprintf(buf, sizeof(buf), "now: block %d of %d", blk + 1, count);
        frame.text(FONT_SMALL, 300, 90, buf, GREEN);
    }
    std::snprintf(buf, sizeof(buf), "x %.1f   y %.1f   heading %.0f", x, y, th);
    frame.text(FONT_SMALL, 27, 112, buf, CYAN);
    const char *names[] = {"IMU", "Vertical", "Horizontal"};
    for (int i = 0; i < 3; ++i) {
        const char code = health[i];
        std::snprintf(buf, sizeof(buf), "%s  %s", names[i], code == 'G' ? "Ready" : code == 'C' ? "Calibrating" : "No signal");
        frame.text(FONT_SMALL, 27 + 145 * i, 137, buf, code == 'G' ? GREEN : code == 'C' ? ORANGE : RED);
    }

    frame.fillRoundRect(kEdX0, kEdY0, kEdX1, kEdY1, 6, AXIS);
    frame.text(FONT_SMALL, (kEdX0 + kEdX1) / 2, kEdY0 + 13, "BRAIN EDITOR", WHITE, Canvas::CENTER);
    frame.text(FONT_SMALL, 215, 180, "the older editor on this screen", GRAY);

    frame.fillRect(0, 218, Canvas::W, Canvas::H, FOOTER_BG);
    int sk = skipped;
    if (sk > 0) {
        std::snprintf(buf, sizeof(buf), "%d block(s) skipped: not available on this robot", sk);
        frame.text(FONT_SMALL, 10, 223, buf, ORANGE);
    } else {
        frame.text(FONT_SMALL, 10, 223, "Plan on the laptop window; Run all sends the route and drives it.", GRAY);
    }
    frame.present();
}

pros::Task *worker = nullptr;

} // namespace

namespace planRunner {

void close();

void open() {
    close(); // one left behind by a screen that was cut off (the robot was disabled)
    workerExit = false;
    cancelRun = false;
    mtx.take();
    runRequest = -2;
    runState = IDLE;
    curBlock = -1;
    trail.clear();
    mtx.give();
    if (!worker) worker = new pros::Task(workerTask, nullptr, "plan runner");
}

void close() {
    if (!worker) return;
    cancelRun = true;
    workerExit = true;
    chassis.cancelAllMotions();
    worker->join();
    delete worker;
    worker = nullptr;
    runState = IDLE;
    curBlock = -1;
}

void run(const std::vector<Step> &plan, int only) {
    mtx.take();
    if (runState != RUNNING) {
        steps = plan;
        runRequest = only < 0 ? -1 : only;
        runState = RUNNING;
        curBlock = -1;
    }
    mtx.give();
}

void stop() {
    mtx.take();
    if (runRequest != -2) { // not picked up yet
        runRequest = -2;
        runState = CANCELLED;
    } else if (runState == RUNNING) {
        cancelRun = true;
    }
    mtx.give();
    chassis.cancelAllMotions();
}

Status status() { return Status(runState.load()); }
int currentStep() { return curBlock; }

} // namespace planRunner

// --- Public ---------------------------------------------------------------------------------------------
void laptopPlanHandleLine(const char *line) {
    if (std::strncmp(line, "PLAN ", 5) == 0) {
        const char *rest = line + 5;
        if (std::strncmp(rest, "CLEAR", 5) == 0) {
            mtx.take();
            if (runState != RUNNING) {
                steps.clear();
                runState = IDLE;
                curBlock = -1;
            }
            mtx.give();
        } else if (std::strncmp(rest, "ADD ", 4) == 0) {
            Step s;
            int k, fwd;
            if (std::sscanf(rest + 4, "%d %f %f %f %d %d %d %d %f %f %f %f %f", &k, &s.x, &s.y, &s.theta, &s.timeoutMs, &fwd,
                            &s.dirIdx, &s.sideIdx, &s.maxSpeed, &s.minSpeed, &s.earlyExit, &s.lead, &s.drift) == 13) {
                s.kind = k >= 0 && k < KIND_COUNT ? k : KIND_COUNT;
                s.forwards = fwd != 0;
                mtx.take();
                if (steps.size() < kMaxSteps && runState != RUNNING) steps.push_back(s);
                mtx.give();
            }
        } else if (std::strncmp(rest, "RUN", 3) == 0) {
            int only = -1;
            std::sscanf(rest, "RUN %d", &only);
            mtx.take();
            runRequest = only;
            mtx.give();
        } else if (std::strncmp(rest, "STOP", 4) == 0) {
            mtx.take();
            stopRequest = true;
            runRequest = -2;
            mtx.give();
        }
    } else if (std::strncmp(line, "POSE ", 5) == 0) {
        float x, y, t;
        if (std::sscanf(line + 5, "%f %f %f", &x, &y, &t) == 3) {
            mtx.take();
            poseRequest = true;
            reqX = x;
            reqY = y;
            reqTheta = t;
            mtx.give();
        }
    } else if (std::strncmp(line, "DRIVE ", 6) == 0) {
        int l, r;
        if (std::sscanf(line + 6, "%d %d", &l, &r) == 2) {
            mtx.take();
            driveL = std::clamp(l, -127, 127);
            driveR = std::clamp(r, -127, 127);
            driveAt = pros::millis();
            driveActive = true;
            mtx.give();
        }
    } else if (std::strncmp(line, "ROBOT HOME", 10) == 0) {
        float x, y, theta;
        const bool reset = std::sscanf(line + 10, "%f %f %f", &x, &y, &theta) == 3;
        mtx.take();
        homeRequest = true;
        resetPose = reset ? std::optional<lemlib::Pose>{lemlib::Pose(x, y, theta)} : std::nullopt;
        mtx.give();
    }
    // NOP, LOG NEED ... and anything else: nothing to do.
}

void laptopPlanScreen() {
    mtx.take();
    stopRequest = poseRequest = homeRequest = driveActive = homing = false;
    resetPose.reset();
    mtx.give();
    planRunner::open();

    std::uint32_t lastDraw = 0, lastTrail = 0;
    std::uint32_t healthSample = 0;
    char health[4] = {};
    bool wasTouched = true;
    bool drivingNow = false;
    while (true) {
        std::uint32_t now = pros::millis();
        if (driverMenuLeaveRequested()) break;

        // -- screen taps (brain or laptop) --
        pros::screen_touch_status_s_t t = pros::screen::touch_status();
        bool down = t.touch_status != pros::E_TOUCH_RELEASED;
        bool tap = down && !wasTouched;
        wasTouched = down;
        int tx = t.x, ty = t.y, rx, ry;
        if (takeRemoteTouch(rx, ry)) {
            tap = true;
            tx = rx;
            ty = ry;
        }
        if (tap && inBox(tx, ty, kBackX0, kBackY0, kBackX1, kBackY1)) break;
        if (tap && inBox(tx, ty, kEdX0, kEdY0, kEdX1, kEdY1)) {
            pathPlannerControl(); // the older on-brain editor; returns on its own BACK
            while (pros::screen::touch_status().touch_status != pros::E_TOUCH_RELEASED) pros::delay(20);
            wasTouched = true;
        }

        // -- requests from the laptop --
        bool stop, doPose, doHome;
        float px, py, pt;
        int dl, dr;
        bool drive;
        mtx.take();
        const bool running = runState == RUNNING;
        stop = stopRequest || (homeRequest && running);
        if (stopRequest) {
            homeRequest = false;
            resetPose.reset();
        }
        stopRequest = false;
        doPose = poseRequest;
        poseRequest = false;
        px = reqX;
        py = reqY;
        pt = reqTheta;
        doHome = homeRequest && !running;
        if (doHome) {
            homeRequest = false;
            homing = true;
            driveActive = false;
            if (resetPose) {
                doPose = true;
                px = resetPose->x;
                py = resetPose->y;
                pt = resetPose->theta;
                resetPose.reset();
                steps.clear();
                runRequest = -2;
                curBlock = -1;
                runState = IDLE;
            }
        }
        drive = driveActive && now - driveAt < 400;
        if (driveActive && !drive) driveActive = false;
        dl = driveL;
        dr = driveR;
        mtx.give();

        if (stop && running) {
            cancelRun = true;
            chassis.cancelAllMotions();
        }
        if (doHome) {
            left_motor_group.move(0);
            right_motor_group.move(0);
            setClawPiston(false);
            drivingNow = false;
        }
        if (doPose && !running) {
            chassis.setPose(px, py, pt);
            mtx.take();
            trail.clear();
            mtx.give();
        }
        if (doHome) {
            // from the high stages (arm up): the arm stalls down first, then the lift comes home
            if (liftArmIsUp()) liftArmStallDown(homingCancelled);
            homeLift(true, homingCancelled);
            homeLiftArm(homingCancelled);
            mtx.take();
            driveActive = false;
            homing = false;
            mtx.give();
        } else if (!running) {
            if (drive) {
                left_motor_group.move(dl);
                right_motor_group.move(dr);
                drivingNow = true;
            } else if (drivingNow) {
                left_motor_group.move(0);
                right_motor_group.move(0);
                drivingNow = false;
            }
        }

        // -- pose + path --
        lemlib::Pose pose = chassis.getPose();
        if (runState == RUNNING && now - lastTrail >= 100) {
            lastTrail = now;
            mtx.take();
            if (trail.size() < kStoredTrail) trail.push_back({pose.x, pose.y});
            mtx.give();
        }

        if (now - lastDraw >= 100) {
            lastDraw = now;
            if (!health[0] || now - healthSample >= 1000) {
                readOdomHealth(health);
                healthSample = now;
            }
            int count;
            static char line[3600];
            mtx.take();
            count = (int)steps.size();
            int n = (int)trail.size();
            int stride = std::max(1, (n + kMaxTrail - 1) / kMaxTrail);
            int pos = std::snprintf(line, sizeof(line), "RUI|PLANNER|%d|%d|%d|%.2f|%.2f|%.2f|", (int)runState, (int)curBlock, count,
                                    pose.x, pose.y, pose.theta);
            const bool withTrail = runState == RUNNING || now % kTrailEveryMs < kTrailShowMs;
            for (int i = 0; withTrail && i < n && pos < (int)sizeof(line) - 24; i += stride)
                pos += std::snprintf(line + pos, sizeof(line) - pos, "%s%.1f,%.1f", i ? ";" : "", trail[i].first, trail[i].second);
            mtx.give();
            std::snprintf(line + pos, sizeof(line) - pos, "|%lu,%s", (unsigned long)healthSample, health);
            driverMenuPublish(line);
            draw(count, pose.x, pose.y, pose.theta, health);
        }
        pros::delay(20);
    }

    // leaving: stop everything the screen started
    planRunner::close();
    left_motor_group.move(0);
    right_motor_group.move(0);
}
