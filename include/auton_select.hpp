#pragma once
#include "dashboard.hpp"
#include <vector>

// Which autonomous routine runs. Picked on the brain screen (the AUTONS button on the
// thermal dashboard during driver control) and kept on the SD card, so it survives a
// restart. The list of routines is in src/auton_select.cpp.
namespace autonSelect {

// The routines, in the order the picker shows them.
const std::vector<dashboard::AutonChoice> &choices();

// Reads the saved choice from the SD card. With no card, no file, or a routine that
// no longer exists, the first routine in the list stays selected.
void load();

// Index into choices().
int selected();

// Selects a routine and saves it. Returns false if it could not be written to the SD
// card; the routine is still selected until the program restarts.
bool select(int index);

// Runs the selected routine.
void run();

} // namespace autonSelect
