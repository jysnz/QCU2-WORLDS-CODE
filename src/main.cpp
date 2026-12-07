#include "main.h"
#include "autonomous.hpp"
#include "auton_select.hpp"
#include "plan_runner.hpp"
#include "driver_menu.hpp"
#include "distance_diag.hpp"
#include "fieldctl/fieldctl.hpp"
#include "functions.hpp"
#include "lift_tuning.hpp"
#include "pid_tuner.hpp"
#include "run_log.hpp"
#include "path_planner.hpp"
#include "lemlib/api.hpp"
#include "motors.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/optical.hpp"
#include "pros/rtos.hpp"
#include "screen_task.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

// ─────────────────────────────────────────────────────────────────────────────
// VEXNET field control
// ─────────────────────────────────────────────────────────────────────────────
// true:  robot waits disabled until the VEXNET gamemaster starts a match
// false: field control off - normal driving and autonomous (practice)
// This is only the state at boot -- the VEXNET switch on the brain screen flips it live.
const bool VEXNET_ENABLED = false;

// true:  when driver control starts, open the driver menu straight away
// false: start on the dashboard unless DPAD-LEFT is held
constexpr bool START_IN_DRIVER_MENU = false;

static std::atomic<bool> driverMenuRequested{false};

static bool driverMenuAvailable() {
    return !pros::competition::is_disabled() && !pros::competition::is_autonomous() && fieldctl::driverAllowed();
}

// ─────────────────────────────────────────────────────────────────────────────
// Motor & sensor definitions
// ─────────────────────────────────────────────────────────────────────────────
pros::MotorGroup left_motor_group({-11, 12, -13, 14, -15}, pros::MotorGears::green);
pros::MotorGroup right_motor_group({16, -17, 18, -19, 20}, pros::MotorGears::green);
pros::MotorGroup intake2({-3, 4}, pros::MotorGears::blue);
pros::MotorGroup lift({-1, 2}, pros::MotorGears::blue);
pros::Motor claw_arm(-5, pros::MotorGears::blue);  // Y = forward, RIGHT = backward (see jawheadControl)

// ADI devices on the Brain.
pros::adi::Pneumatics lift_arm_orientation('A', false);  // RIGHT toggles it
pros::Optical opticalSensor(6);
pros::adi::Pneumatics claw_piston('B', false);
pros::adi::DigitalIn lift_limit_switch('D');

// What the IMU reads after the robot is turned a true 360 degrees (356.05 was measured on the debi
// branch's robot; re-measure for this one). 360.0 = no correction.
constexpr double INERTIAL_SCALE = 360.2550;
ScaledImu imu(8, INERTIAL_SCALE);
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// ─── LemLib Setup ───
// Robot body size, inches (not used by LemLib; for reference / planner use).
constexpr double ROBOT_WIDTH = 13.9;
constexpr double ROBOT_LENGTH = 14.85;
constexpr double TRACK_WIDTH = 10.7;
constexpr double DRIVE_RPM = 450;
// Remote Touch writes the active and previous tracking wheel diameters here, in inches.
constexpr float VERTICAL_WHEEL_DIAMETER = 2.0448;
constexpr float HORIZONTAL_WHEEL_DIAMETER = 2.0475f;
constexpr float PREVIOUS_VERTICAL_WHEEL_DIAMETER = 2.0448f;
constexpr float PREVIOUS_HORIZONTAL_WHEEL_DIAMETER = 2.0475f;
// Tracking wheel distance from the tracking centre, in signed inches.
constexpr float VERTICAL_WHEEL_OFFSET = 0.0300;
constexpr float HORIZONTAL_WHEEL_OFFSET = -1.9350;
// Sensor turns per tracking wheel revolution.
constexpr float VERTICAL_TRACKING_RATIO = 1;
constexpr float HORIZONTAL_TRACKING_RATIO = 1;
CalibratedRotation verticalRotation(9, VERTICAL_WHEEL_DIAMETER, VERTICAL_TRACKING_RATIO);
CalibratedRotation horizontalRotation(10, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_TRACKING_RATIO);
lemlib::TrackingWheel verticalTracking(&verticalRotation, VERTICAL_WHEEL_DIAMETER, VERTICAL_WHEEL_OFFSET,
                                      VERTICAL_TRACKING_RATIO);
lemlib::TrackingWheel horizontalTracking(&horizontalRotation, HORIZONTAL_WHEEL_DIAMETER, HORIZONTAL_WHEEL_OFFSET,
                                        HORIZONTAL_TRACKING_RATIO);

// How LemLib's drive (chassisLeft / chassisRight) maps onto the drive motors. Each switch flips
// one axis only; set them from what the robot does in the PID tuner (or its drive check):
//   AUTON_FLIP_FORWARD  a lateral test drives the wrong way and never stops (LemLib's "forward"
//                       moves the robot backwards as the vertical tracking wheel sees it)
//   AUTON_FLIP_TURN     a turn runs away from its target and shudders at the opposite heading
//                       (LemLib's clockwise turns the robot counter-clockwise)
// Driver control drives left_motor_group / right_motor_group directly and is not affected.
// (The old robot was FORWARD = true, TURN = false.)
constexpr bool AUTON_FLIP_FORWARD = false;
constexpr bool AUTON_FLIP_TURN = true;
// Reversing both sides flips forward AND turn; swapping the sides flips the turn alone.
constexpr bool CHASSIS_REVERSE = AUTON_FLIP_FORWARD;
constexpr bool CHASSIS_SWAP = AUTON_FLIP_FORWARD != AUTON_FLIP_TURN;
static std::vector<std::int8_t> chassisPorts(const pros::MotorGroup& group) {
    auto ports = group.get_port_all();
    if (CHASSIS_REVERSE)
        for (auto& port : ports) port = -port;
    return ports;
}
pros::MotorGroup chassisLeft(chassisPorts(CHASSIS_SWAP ? right_motor_group : left_motor_group), pros::MotorGears::green);
pros::MotorGroup chassisRight(chassisPorts(CHASSIS_SWAP ? left_motor_group : right_motor_group), pros::MotorGears::green);
lemlib::Drivetrain drivetrain(&chassisLeft, &chassisRight, TRACK_WIDTH, lemlib::Omniwheel::NEW_325, DRIVE_RPM, 2);
lemlib::OdomSensors sensors(&verticalTracking, nullptr, &horizontalTracking, nullptr, &imu);
// Starting gains for the new robot (the ones last tuned on its ports); retune with the PID tuner.
lemlib::ControllerSettings lateral_controller(10, 0, 0, 3, 1, 100, 3, 500, 20);
lemlib::ControllerSettings angular_controller(6, 0.001, 35, 0, 1, 100, 3, 500, 127);
lemlib::ExpoDriveCurve throttle_curve(3, 10, 1.019);
lemlib::ExpoDriveCurve steer_curve(3, 10, 1.019);

lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors, &throttle_curve, &steer_curve);

// ─────────────────────────────────────────────────────────────────────────────
// initialize
// ─────────────────────────────────────────────────────────────────────────────
void initialize() {
    fieldctl::setVexnet(VEXNET_ENABLED);
    distanceStartReader();
    driverMenuStartLink(); // the laptop window (tools/remote_touch.py) can connect from now on

    lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

    // (No current limit set on the lift now -- add yours here: lift.set_current_limit_all(<mA>);)
    // The bottom limit switch sets the encoder zero.
    lift.set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
    startLiftLimitSwitchWatcher();

    claw_arm.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
    claw_arm.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);  // holds its position when Y / RIGHT are released
    liftTuningLoad();  // lift levels / start position / motor functions, as built into the code
    dashboard::showSplash("Calibrating IMU...", "Keep the robot still");
    trackingCalibrationInitialize(PREVIOUS_VERTICAL_WHEEL_DIAMETER, PREVIOUS_HORIZONTAL_WHEEL_DIAMETER);
    chassis.calibrate();

    dashboard::ScreenConfig screen;
    screen.readMotors = [](dashboard::State &s) {
        s.leftDrive.motors = dashboard::readMotors(left_motor_group, "L");
        s.rightDrive.motors = dashboard::readMotors(right_motor_group, "R");
        s.centerLeft = {"LIFT", dashboard::readMotors(lift, "Lift")};
        auto mechanisms = dashboard::readMotors(intake2, "Intake");
        mechanisms.push_back(dashboard::readMotor(claw_arm, "CARM", "Claw Arm"));
        s.centerRight = {"MECHANISMS", mechanisms};
    };
    // The menu keeps screen ownership while any of its tools are open.
    screen.screenBusy = [] { return driverMenuActive.load(); };
    screen.driverMenuAvailable = [] {
        const bool available = driverMenuAvailable();
        if (!available) driverMenuRequested = false;
        return available;
    };
    screen.onDriverMenuTap = [] { driverMenuRequested = true; };
    autonSelect::load(); // the routine saved on the SD card
    screen.autons = &autonSelect::choices();
    screen.selectedAuton = autonSelect::selected;
    screen.selectAuton = autonSelect::select;
    dashboard::startScreenTask(screen);
}

void opcontrol() {
    closeMotorMonitor();
    runlog::end("CANCELLED"); // autonomous was cut off while recording (no effect otherwise)
    driverMenuRequested = false;
    trackingCalibrationClose();
    // Hold DPAD-LEFT when driver control starts to open the driver menu (PID TUNING / PATH PLANNER /
    // LIFT TUNER / TEST MOTORS / MOTOR TEMPS -- see driver_menu.cpp). With nothing held the robot
    // just drives. Tapping DRIVE in the menu also falls through to normal driving.
    // A single instantaneous read here misses the press almost every time -- you can only start
    // pressing it once you see/feel driver control begin -- so poll for a short window instead.
    bool enterMenu = START_IN_DRIVER_MENU;
    for (int i = 0; i < 15 && !enterMenu; i++) { // ~300ms at 20ms/tick
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            enterMenu = true;
            break;
        }
        pros::delay(20);
    }

    homeLiftArm();
    if (enterMenu) {
        driverMenuControl();
        driverMenuRequested = false;
    }
    jawheadControl([] { return (driverMenuRequested.exchange(false) || motorMonitorLeaveRequested()) && driverMenuAvailable(); });
}
void autonomous() {
    closeMotorMonitor();
    planRunner::close(); // a planner run must not carry on into this
    driverMenuRequested = false;
    if (pros::competition::is_autonomous()) driverMenuActive = false;
    trackingCalibrationClose();
    homeLift();
    runlog::begin("autonomous"); // recorded; sent to the laptop afterwards (tools/run_reports/)
    runAutonomous();
    runlog::end("DONE");
}

void disabled() {
    closeMotorMonitor();
    planRunner::close(); // a planner run must not carry on into this
    runlog::end("CANCELLED"); // autonomous was cut off while recording (no effect otherwise)
    driverMenuRequested = false;
    driverMenuActive = false;
    trackingCalibrationClose();
}
