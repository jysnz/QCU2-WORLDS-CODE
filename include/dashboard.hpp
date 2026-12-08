#pragma once
#include <string>
#include <vector>

// Brain-screen thermal dashboard. main.cpp gathers the live data into a
// dashboard::State and handles touch; everything visual lives in dashboard.cpp.
namespace dashboard {

// Thermal bands. V5 motors start cutting their own power at 55C, so that's "hot".
constexpr double WARM_C = 45, HOT_C = 55;

struct MotorReading {
    char label[12]; // shown on the motor's tile
    char name[16];  // used in the summary / stress list
    double temp;    // PROS_ERR_F (infinity) when the motor is unplugged
    bool connected;
    bool overTemp;       // the motor reports it is cutting power because it's hot
    bool atCurrentLimit; // the motor reports it is drawing as much current as it's allowed
};

struct Column {
    const char *title;
    std::vector<MotorReading> motors;
};

// Field mode shown in the header: practice, waiting for a match, driver period,
// held disabled by the field (autonomous / disabled).
enum FieldMode { PRACTICE, WAITING, DRIVER, DISABLED };

// One routine on the AUTONS page.
struct AutonChoice {
    const char *label;
    const char *note; // second line on its card
};

// What happened to the last pick, shown at the bottom of the AUTONS page.
enum AutonSave { AUTON_UNCHANGED, AUTON_SAVED, AUTON_NOT_SAVED };

struct State {
    // Top-down view of the robot. The drive columns sit on the far left / right
    // (up to 5 tiles each); the two middle columns hold up to 3 tiles each, and if
    // one of them is empty the other spans the whole middle.
    Column leftDrive{"LEFT DRIVE", {}}, rightDrive{"RIGHT DRIVE", {}};
    Column centerLeft{"", {}}, centerRight{"", {}};

    int battery = 0; // percent
    FieldMode fieldMode = PRACTICE;
    bool vexnet = false;
    bool showDriverMenu = false;

    // Distance sensor diagnostic, driver control only: one code per VL53L0X, as distanceSensorHealth() gives
    // them (G reading, O no target, F missing, S stale, B bad data, X link down). G and O count as working.
    bool showDistance = false;
    char distance[4] = "";

    bool stressModalOpen = false;
    std::vector<std::string> stressedMotors; // "L P3  OVER TEMP" etc., shown in the modal

    // Optional autonomous selector: in driver control an AUTONS button takes the place
    // of the thermal summary and opens a full-screen page. Hidden when autons is null.
    const std::vector<AutonChoice> *autons = nullptr;
    int selectedAuton = 0;
    bool autonPickerOpen = false;
    AutonSave autonSave = AUTON_UNCHANGED;
};

// Full-screen logo shown while the robot boots and calibrates.
// hint is an optional second line under the status (e.g. "Keep the robot still").
void showSplash(const char *status, const char *hint = nullptr);

// Draws the whole dashboard off-screen and sends it in one copy.
void render(const State &state);

// Touch targets (screen coordinates), with a little slop for fingers. These use
// the layout from the most recent render().
bool hitVexnetSwitch(int x, int y);
bool hitDriverMenu(int x, int y);
bool hitStressDismiss(int x, int y);
bool hitAutonButton(int x, int y);
constexpr int PICKER_BACK = -2;
// AUTONS page: the tapped routine's index, PICKER_BACK for the back button, or -1.
int hitAutonPicker(int x, int y);

} // namespace dashboard
