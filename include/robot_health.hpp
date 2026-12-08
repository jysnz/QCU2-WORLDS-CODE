#pragma once

#include <cstdint>
#include <string>
#include <vector>

void readOdomHealth(char (&health)[4]);

// One motor as the motor monitor shows it.
struct MotorSample {
    int port, rpm;
    // I idle, C coasting, G running, A starting, S slow, R stalled, X no answer
    char state;
    int ratedRpm; // the cartridge's top speed, 0 when there is no answer
};
// Every motor, grouped from the driver's seat: left drive, right drive, lift, intake, claw arm.
std::vector<std::vector<MotorSample>> sampleMotors(std::uint32_t now, std::uint32_t (&slowSince)[22]);
std::string motorSnapshot(std::uint32_t now, std::uint32_t (&slowSince)[22]);
std::string robotHealthSnapshot(std::uint32_t now, bool autonomous, std::uint32_t (&slowSince)[22]);
