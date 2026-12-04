#pragma once

#include <cstdint>
#include <string>

void readOdomHealth(char (&health)[4]);
std::string motorSnapshot(std::uint32_t now, std::uint32_t (&slowSince)[22]);
std::string robotHealthSnapshot(std::uint32_t now, bool autonomous, std::uint32_t (&slowSince)[22]);
