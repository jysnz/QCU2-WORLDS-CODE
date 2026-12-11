#pragma once

// ─── Distance sensor check + calibration ─────────────────────────────────────
// Open it from the driver menu (hold DPAD-LEFT when driver control starts, then tap DISTANCE).
//
// The VL53L0X sensors are read by an ESP32, which sends their readings to the V5 brain over RS-485 on smart
// port 2. This page listens on that port and tells you whether the chain works and what each sensor measures.
// VL53L0X_Code/VL53L0X_Code.ino filters the readings (median + adaptive Kalman) before sending them; a sketch
// without filtering sends the raw reading on both lines below, and the page works the same.
//
// Wire format, ASCII lines at 115200 baud, one pair per reading:
//   D:<s0>,<s1>,<s2>\n     filtered distance   (the value robot code should use)
//   R:<s0>,<s1>,<s2>\n     raw readings        (optional; the page shows them next to the filtered ones)
//     value >= 0   distance in millimetres
//     value == -1  no target in range
//     value == -2  that VL53L0X did not start, or the slot is not used
//
// Status the page shows:
//   OK                 fresh frames with a distance
//   OUT OF RANGE       fresh frames, nothing in range (the VL53L0X reaches about 1.2 m)
//   SENSOR NOT FOUND   the ESP32 is sending, but no VL53L0X is answering (check SDA / SCL)
//   STALE              no frame for 1 s (ESP32 reset, cable loose)
//   NO DATA            no bytes at all (RS-485 wiring, smart port number or baud rate)
//   BAD DATA           bytes arrive but none parse (baud rate, or RS-485 A / B swapped)
//
// Sensors (the ESP32's S1, S2, S3, in this order on the wire and on the page):
//   0 = DISTANCE_LEFT   LEFT, on the robot's left side     } for odometry resets against the field walls
//   1 = DISTANCE_BACK   BACK, on the robot's back          } (distanceAverageMm below)
//   2 = DISTANCE_CLAW   CLAW, in the claw (the auto-grab and goToPin read it) The page shows one card per sensor; tap a
// card to pick the sensor the calibration panel works on. A card that says NO SENSOR is one the ESP32 could not
// start: the ESP32's Serial Monitor (115200) says why ("S2: OFF: ...").
//
// Offset: every reading of a sensor gets its offset added, so it can read from the robot's edge instead of
// from the sensor's face. A sensor that sits 40 mm inside the robot gets -40 (a raw reading of 40 then counts
// as 0, and anything closer as 0 too); one that sticks out 10 mm past the edge gets +10. The claw's -60: it
// sits 60 mm back from the claw's face. Two ways to set it on the page, for the selected card:
//   OFFSET   tap the field and type the offset on the number pad (the laptop window: click it, or type)
//   SET REF  put a target REF mm from the robot's edge, set REF with - / +, tap SET REF: the offset becomes
//            (reference - the filtered reading), which also takes out the sensor's own error
// Either is saved on the SD card (/usd/distance_cal.txt), so it survives a restart. DEFAULT puts the sensor
// back to its offset in DISTANCE_DEFAULT_OFFSETS_MM below.
//
// Saving into the code: "Save offsets to code" in the laptop window (tools/remote_touch.py) writes the offsets
// the brain has now into DISTANCE_DEFAULT_OFFSETS_MM below. The code wins: once a program with different
// DISTANCE_DEFAULT_OFFSETS_MM is uploaded, they replace whatever the SD card holds for those sensors.
void distanceDiagControl();

// Smart port the RS-485 transceiver is plugged into, the baud rate (must match the ESP32 sketch) and how
// many VL53L0X are connected (1 to 3; set it to the sketch's SENSOR_COUNT).
constexpr int DISTANCE_PORT = 2;
// false: the program never touches the ESP32 port (no serial set-up, no RESETs), and every sensor reads
// "no target" -- so the claw auto-grab never fires. A test for radio drop-outs: if they stop with this
// off, the ESP32 / RS-485 board is disturbing the brain (power it separately, check its wiring and ground).
constexpr bool DISTANCE_ENABLED = true;
constexpr int DISTANCE_BAUD = 115200;
constexpr int DISTANCE_SENSOR_COUNT = 3;

// Which sensor is which (the index into every function below).
constexpr int DISTANCE_LEFT = 0;
constexpr int DISTANCE_BACK = 1;
constexpr int DISTANCE_CLAW = 2;

// Each sensor's offset in mm (LEFT, BACK, CLAW), added to every reading: negative = the sensor sits that
// far inside the robot. Type them here, or let "Save offsets to code" in the laptop window write them.
constexpr int DISTANCE_DEFAULT_OFFSETS_MM[3] = {-74, -204, -60};
// The offset every sensor had before they got their own (old calibration files are read with it).
constexpr int DISTANCE_DEFAULT_OFFSET_MM = -60;
// Each sensor's name on its card (the laptop window shows the same). No ',', ';' or '|' in them.
constexpr const char *DISTANCE_SENSOR_NAMES[3] = {"LEFT", "BACK", "CLAW"};

// Starts the background task that reads the port, so robot code gets readings without the DISTANCE page
// open. The page starts it too. Call once from initialize(); safe to repeat.
void distanceStartReader();

// The lost-reading watchdog (always on while the robot is enabled, see distance_diag.cpp watchEsp): a sensor
// that was reading and then is lost for 1.5 s -- the ESP32 says it stopped, or no frames arrive -- makes the
// brain send RESET to the ESP32, which restarts (about 1 s). The DISTANCE page's TEST RESET checks that path.
// This writes one line into the run log saying it is on and which sensors it watches (only sensors that have
// read since the last reset are watched, so an unplugged one never resets the ESP32 over and over).
void distanceLogWatchdog();

// A sensor's state (default the claw): G reading, O no target, F missing, S stale, B malformed, X link down.
char distanceHealth(int sensor = DISTANCE_CLAW);

// Health of all 3 sensor slots, one code each (same letters as distanceHealth, plus per sensor):
//   G reading, O no target in range, F that VL53L0X is missing / not started, S stale, B malformed, X link down.
// A slot the ESP32 does not send (SENSOR_COUNT below 3) reads F.
void distanceSensorHealth(char (&codes)[4]);

// Filtered distance of `sensor` (0..2) in mm with its calibration offset added. Returns -1 when there is no
// target or no recent frame (older than maxAgeMs), -2 when that sensor is dead or unused.
int distanceReadMm(int sensor = DISTANCE_CLAW, int maxAgeMs = 300);
// Same, but from the sensor's raw readings (offset applied): no median / Kalman lag. Falls back to the filtered value
// when the ESP32 sends no raw line. For things that must react at once (the claw auto-grab).
int distanceReadRawMm(int sensor = DISTANCE_CLAW, int maxAgeMs = 150);

// For odometry resets: waits for `samples` NEW readings of `sensor` (raw, offset applied) and returns their
// average in mm. Call it with the robot standing still, facing the wall square. Returns -1 when it does not get
// them within timeoutMs (no target, sensor dead, link down), or when they spread more than maxSpreadMm apart
// (the robot was moving, or the beam caught something besides the wall). Blocks for up to timeoutMs.
//   e.g. the BACK sensor facing the bottom wall (y = -72 in) with the robot at heading 0, its face 5.5 in behind
//   the tracking center (and its offset 0, so it reads from its own face):
//     float mm = distanceAverageMm(DISTANCE_BACK);
//     if (mm >= 0) chassis.setPose(chassis.getPose().x, -72 + mm / 25.4f + 5.5f, chassis.getPose().theta);
float distanceAverageMm(int sensor, int samples = 5, int timeoutMs = 500, int maxSpreadMm = 20);
inline float distanceAverageInches(int sensor, int samples = 5, int timeoutMs = 500, int maxSpreadMm = 20) {
    const float mm = distanceAverageMm(sensor, samples, timeoutMs, maxSpreadMm);
    return mm < 0 ? -1.0f : mm / 25.4f;
}

// The calibration offset (mm) of a sensor, as set on the page.
int distanceOffsetMm(int sensor);
void setDistanceOffsetMm(int sensor, int offsetMm);
