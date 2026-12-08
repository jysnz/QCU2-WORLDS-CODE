#include "robot_health.hpp"
#include "distance_diag.hpp"
#include "functions.hpp"
#include "motors.hpp"
#include "pros/misc.hpp"
#include <cmath>
#include <cstdio>

void readOdomHealth(char (&health)[4]) {
    const auto status = pros::c::imu_get_status(imu.get_port());
    if (status == pros::E_IMU_STATUS_ERROR) health[0] = 'F';
    else if (status & pros::E_IMU_STATUS_CALIBRATING) health[0] = 'C';
    else health[0] = std::isfinite(imu.get_rotation()) ? 'G' : 'F';
    health[1] = verticalRotation.rawPosition() != PROS_ERR ? 'G' : 'F';
    health[2] = horizontalRotation.rawPosition() != PROS_ERR ? 'G' : 'F';
    health[3] = '\0';
}

namespace {
MotorSample readMotor(const pros::AbstractMotor &group, int i, uint32_t now, uint32_t (&slowSince)[22]) {
    MotorSample sample{std::abs(group.get_port(i)), 0, 'X', 0};
    if (sample.port < 1 || sample.port > 21) return sample;
    double rpm = group.get_actual_velocity(i);
    int mv = group.get_voltage(i);
    auto gear = group.get_gearing(i);
    auto &since = slowSince[sample.port];
    if (!std::isfinite(rpm) || mv < -12000 || mv > 12000 || gear == pros::MotorGears::invalid) {
        since = 0;
        return sample;
    }
    sample.rpm = std::lround(rpm);
    int rated = gear == pros::MotorGears::blue ? 600 : gear == pros::MotorGears::red ? 100 : 200;
    sample.ratedRpm = rated;
    double expected = rated * std::abs(mv) / 12000.0;
    if (std::abs(mv) < 1800) sample.state = std::abs(rpm) < 5 ? 'I' : 'C';
    else if (std::abs(rpm) >= expected * 0.55) sample.state = 'G';
    else {
        if (!since) since = now;
        sample.state = now - since < 500 ? 'A' : std::abs(rpm) < expected * 0.1 ? 'R' : 'S';
        return sample;
    }
    since = 0;
    return sample;
}

std::string motorGroups(uint32_t now, uint32_t (&slowSince)[22], bool health) {
    // The motor monitor labels drive sides from the driver's seat. The planner uses the autonomous front.
    const pros::AbstractMotor *groups[] = {health ? &chassisLeft : &left_motor_group,
                                           health ? &chassisRight : &right_motor_group, &lift, &intake2, &claw_arm};
    std::string line;
    for (const auto *group : groups) {
        if (!line.empty()) line += '#';
        for (int i = 0; i < group->size(); ++i) {
            auto sample = readMotor(*group, i, now, slowSince);
            char field[24];
            if (health) {
                if (sample.state != 'X' && group->is_over_temp(i) == 1) sample.state = 'H';
                else if (sample.state != 'X' && sample.state != 'R' && group->is_over_current(i) == 1)
                    sample.state = 'L';
                std::snprintf(field, sizeof(field), "%d%c", sample.port, sample.state);
            } else {
                std::snprintf(field, sizeof(field), "%d,%d,%c", sample.port, sample.rpm, sample.state);
            }
            if (i) line += ';';
            line += field;
        }
    }
    return line;
}

// Motor temperatures in whole degrees C, laid out like motorGroups(): groups split by '#', motors by ';'.
// -1 when a motor does not answer.
std::string motorTemperatures() {
    const pros::AbstractMotor *groups[] = {&chassisLeft, &chassisRight, &lift, &intake2, &claw_arm};
    std::string line;
    for (const auto *group : groups) {
        if (!line.empty()) line += '#';
        for (int i = 0; i < group->size(); ++i) {
            const double temp = group->get_temperature(i);
            char field[12];
            std::snprintf(field, sizeof(field), "%d", std::isfinite(temp) && temp >= 0 ? (int)std::lround(temp) : -1);
            if (i) line += ';';
            line += field;
        }
    }
    return line;
}
} // namespace

std::vector<std::vector<MotorSample>> sampleMotors(uint32_t now, uint32_t (&slowSince)[22]) {
    const pros::AbstractMotor *groups[] = {&left_motor_group, &right_motor_group, &lift, &intake2, &claw_arm};
    std::vector<std::vector<MotorSample>> out;
    for (const auto *group : groups) {
        out.emplace_back();
        for (int i = 0; i < group->size(); ++i) out.back().push_back(readMotor(*group, i, now, slowSince));
    }
    return out;
}

std::string motorSnapshot(uint32_t now, uint32_t (&slowSince)[22]) {
    return "RUI|MOTORS|" + motorGroups(now, slowSince, false);
}

std::string robotHealthSnapshot(uint32_t now, bool autonomous, uint32_t (&slowSince)[22]) {
    char odom[4];
    readOdomHealth(odom);
    const auto pose = chassis.getPose();
    bool poseOk = std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
    const double battery = pros::battery::get_capacity();
    const int limit = lift_limit_switch.get_value();
    char header[80];
    std::snprintf(header, sizeof(header), "HEALTH|%lu|%c|%s%c|%c|%d|%c%d%d%d|", (unsigned long)now,
                  autonomous ? 'A' : 'P', odom, poseOk ? 'G' : 'F', distanceHealth(),
                  battery >= 0 && battery <= 100 ? (int)std::lround(battery) : -1,
                  limit == 0 ? '0' : limit == 1 ? '1' : 'X', (int)liftIsHomed(),
                  (int)liftArmOrientationExtended(), (int)clawPistonExtended());
    char distance[4];
    distanceSensorHealth(distance);
    std::string line = header + motorGroups(now, slowSince, true) + '|' + distance + '|' + motorTemperatures();
    uint8_t sum = 0;
    for (char byte : line) sum += byte;
    char checksum[5];
    std::snprintf(checksum, sizeof(checksum), "|*%02X", (unsigned)sum);
    return line + checksum;
}
