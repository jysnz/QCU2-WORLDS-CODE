// ESP32 side of the VL53L0X distance sensor for the V5 brain.
//
// Reads the VL53L0X, runs every reading through a median filter and then an adaptive Kalman filter
// (SensorFilters.h), and sends one ASCII line about every 50 ms over RS-485:
//
//   D:<s0>[,<s1>[,<s2>]]\n     FILTERED distance, the value the robot should use
//   R:<s0>[,<s1>[,<s2>]]\n     the raw readings, for comparing and for calibration checks
//     each value >= 0   distance in millimetres
//     each value == -1  no target in range
//     each value == -2  that VL53L0X did not start (I2C / XSHUT wiring)
//
// One value is sent per connected sensor (SENSOR_COUNT): "D:73" with one sensor, "D:73,120,455" with three.
// The brain fills the missing slots in as unused.
//
// The brain reads this on smart port 2: DISTANCE on the driver menu (src/distance_diag.cpp) shows the
// filtered and raw value, tells you whether the sensor is working, and calibrates an offset.
//
// Wiring
//   VL53L0X   VIN -> 3V3   GND -> GND   SDA -> GPIO21   SCL -> GPIO22   (every sensor shares these)
//             XSHUT: sensor 0 (LEFT) -> GPIO32   sensor 1 (BACK) -> GPIO27    sensor 2 (CLAW) -> none (XSHUT_PINS)
//   RS-485    DI  -> GPIO17 (TX)   RO -> GPIO16 (RX)   RE + DE -> GPIO4 (tied together)
//   RS-485 A / B go to the V5 smart port's RS-485 pair; ground is shared.
//   Every VL53L0X powers up at the same I2C address (0x29), so with SENSOR_COUNT 2 or 3 the sketch holds
//   all but one off through XSHUT while it gives each its own address. An XSHUT on another free pin is found
//   (XSHUT_SEARCH_PINS) and printed. At most ONE sensor may be without a working XSHUT wire (the sketch starts
//   it last); if two are, neither works. With one sensor, XSHUT is not needed.
//   On the brain's DISTANCE page, LEFT / BACK / CLAW are sensors 0 / 1 / 2 here (DISTANCE_LEFT / _BACK / _CLAW).
//
// Library: "VL53L0X" by Pololu (Arduino Library Manager).  Board: any ESP32 dev board.
// Not the Adafruit library: it refuses any chip whose revision is not 1.1 ("Error expected cut 1.1 but found
// 1,15", error -5), and many VL53L0X boards (clones) report 1.15. Pololu's only checks the model id (0xEE).
//
// Checking it without the robot: open the Serial Monitor (115200) to see the D: / R: lines, or the Serial
// Plotter to see raw / median / kalman drawn together (PLOT_SENSOR below).

#include <VL53L0X.h>
#include <Wire.h>
#include <esp_system.h>

#include "SensorFilters.h"

// --- Settings you may want to change ----------------------------------------
constexpr int SENSOR_COUNT = 3;  // how many VL53L0X are connected (1 to 3); DISTANCE_SENSOR_COUNT on the brain too

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int RS485_RX = 16;    // RO
constexpr int RS485_TX = 17;    // DI
constexpr int RS485_DE_RE = 4;  // HIGH = transmit, LOW = receive
// XSHUT pin of sensor 0 (LEFT), 1 (BACK), 2 (CLAW). The claw's XSHUT is not wired (GPIO34 is input only, so it
// counts as none): it is the one sensor that is always on. Left and back the wrong way round? Swap 32 and 27.
constexpr int XSHUT_PINS[3] = {32, 27, 34};
// With several sensors: free GPIOs where a sensor's XSHUT is also looked for when it does not wake on its
// XSHUT_PINS entry. Nothing else may be wired to these pins: they are driven low and high. (Left out: 0 / 2 / 5 /
// 12 / 15 boot straps, 1 / 3 USB serial, 4 / 16 / 17 RS-485, 21 / 22 I2C, 34-39 input only.)
constexpr int XSHUT_SEARCH_PINS[] = {26, 32, 27, 25, 33, 14, 13, 18, 19, 23};
constexpr bool DRIVE_XSHUT_HIGH_FOR_ONE_SENSOR = true;  // see setup(): keeps a single sensor out of reset
constexpr uint8_t I2C_ADDRS[3] = {0x30, 0x31, 0x32};   // only used when SENSOR_COUNT > 1
constexpr uint8_t DEFAULT_ADDR = 0x29;  // where every VL53L0X starts
constexpr uint8_t PARK_ADDR = 0x3F;     // where a sensor that ignores its XSHUT waits while the others are checked

constexpr uint32_t BAUD = 115200;      // must match DISTANCE_BAUD in distance_diag.hpp on the brain
constexpr uint32_t FRAME_MS = 20;      // time between frames sent to the brain
constexpr uint32_t RETRY_MS = 1000;    // how often to retry a sensor that did not start
// A running sensor that has not finished a reading for this long has stalled (an I2C glitch, a dip in its
// supply, static): it is reset and started again. It measures every RANGE_PERIOD_MS (20), so this is ~12 missed.
constexpr uint32_t STALL_MS = 250;
constexpr uint16_t I2C_TIMEOUT_MS = 20;  // a hung I2C transfer gives up after this instead of freezing the loop

// Long range: accepts a weaker echo (signal limit 0.1 instead of 0.25 MCPS) with a 33 ms measurement, so it
// reaches about 2 m instead of about 1.2 m (field walls for odometry resets), a little noisier and ~25 readings / s.
// false = fast, 20 ms readings, about 1.2 m.
constexpr bool LONG_RANGE = true;
// Sensor timing: a longer budget means less noise but fewer readings per second.
constexpr uint32_t TIMING_BUDGET_US = LONG_RANGE ? 33000 : 20000;
constexpr uint16_t RANGE_PERIOD_MS = LONG_RANGE ? 40 : 20;   // continuous ranging period (>= the budget)
constexpr int MAX_VALID_MM = LONG_RANGE ? 2200 : 1300;       // beyond this it is nothing

// 0..2 = print raw / median / kalman of that sensor for the Serial Plotter, -1 = print the frames instead.
constexpr int PLOT_SENSOR = -1;

// Filter tuning lives in KalmanConfig (SensorFilters.h). The ones to touch first:
//   accelSigma   higher follows a moving target faster but passes more noise, lower is smoother
//   noiseBase / noisePerMm   how much the sensor is trusted at a given distance
//   gateSigma    how far from the prediction a reading must be to count as an outlier
KalmanConfig kalmanConfig;

// --- State ------------------------------------------------------------------
constexpr int SLOTS = 3;  // values per frame, fixed by the wire format
constexpr int RANGE_STATUS_VALID = 0;
constexpr int VALUE_NO_TARGET = -1;
constexpr int VALUE_SENSOR_ERROR = -2;

VL53L0X lox[SENSOR_COUNT];
bool sensorOk[SENSOR_COUNT];
DistanceFilter filters[SENSOR_COUNT];
int filtered[SENSOR_COUNT];   // last filtered value (mm, or -1)
int rawValue[SENSOR_COUNT];   // last raw value (mm, or -1)
uint32_t lastSampleMs[SENSOR_COUNT];
uint32_t stalls[SENSOR_COUNT];  // how many times each sensor stalled and was restarted (shown on USB)
uint32_t lastFrameMs = 0;
uint32_t lastTryMs = 0;
int xshutPin = -1;  // one sensor: the XSHUT_PINS entry its XSHUT turned out to be on (-1 = not found)
int xshut[SENSOR_COUNT];  // several sensors: the XSHUT pin each one is on (-1 = none, it is always on)

void sendFrame() {
  int d[SLOTS], r[SLOTS];
  for (int i = 0; i < SLOTS; i++) {
    bool used = i < SENSOR_COUNT && sensorOk[i];
    d[i] = used ? filtered[i] : VALUE_SENSOR_ERROR;
    r[i] = used ? rawValue[i] : VALUE_SENSOR_ERROR;
  }
  // Only the connected sensors are sent: "D:73" for one sensor, "D:73,120" for two (the brain fills the rest in).
  char line[80];
  int n = 0;
  n += snprintf(line + n, sizeof(line) - n, "D:");
  for (int i = 0; i < SENSOR_COUNT; i++) n += snprintf(line + n, sizeof(line) - n, "%s%d", i ? "," : "", d[i]);
  n += snprintf(line + n, sizeof(line) - n, "\nR:");
  for (int i = 0; i < SENSOR_COUNT; i++) n += snprintf(line + n, sizeof(line) - n, "%s%d", i ? "," : "", r[i]);
  n += snprintf(line + n, sizeof(line) - n, "\n");
  digitalWrite(RS485_DE_RE, HIGH);
  Serial2.write((const uint8_t *)line, n);
  Serial2.flush();  // wait until the last bit has left before releasing the bus
  digitalWrite(RS485_DE_RE, LOW);

  // The USB console: one line per frame. One sensor: "D:73 R:74 XSHUT:1" (XSHUT: 1 = its XSHUT pin was
  // detected, see findXshutPin). Several: every sensor, "D:73,120 R:74,121".
  if (PLOT_SENSOR < 0) {
    if (SENSOR_COUNT == 1) {
      Serial.printf("D:%d R:%d XSHUT:%d\n", d[0], r[0], xshutPin >= 0 ? 1 : 0);
    } else {
      Serial.print("D:");
      for (int i = 0; i < SENSOR_COUNT; i++) Serial.printf("%s%d", i ? "," : "", d[i]);
      Serial.print(" R:");
      for (int i = 0; i < SENSOR_COUNT; i++) Serial.printf("%s%d", i ? "," : "", r[i]);
      Serial.print("\n");
    }
  }
}

// --- Diagnostics (USB Serial Monitor only; every line starts with "#", so it is not mistaken for a frame) --
const char *resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON: power was lost or dipped (loose / shorted wire, weak USB cable or port)";
    case ESP_RST_BROWNOUT: return "BROWNOUT: the supply voltage dipped (shorted sensor, weak USB power, RS-485 module)";
    case ESP_RST_SW: return "SW: the program restarted itself";
    case ESP_RST_PANIC: return "PANIC: the program crashed";
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT: return "WATCHDOG: the program hung";
    case ESP_RST_EXT: return "EXT: the reset pin was pulled";
    default: return "other";
  }
}

// Lists every device that answers on the I2C bus. A working VL53L0X shows up at 0x29.
int i2cScan(bool print) {
  int found = 0;
  for (int addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      found++;
      if (print) Serial.printf("# I2C device at 0x%02X%s\n", addr, addr == 0x29 ? "  <- the VL53L0X's default address" : "");
    }
  }
  return found;
}

// Does anything answer at this address?
bool i2cAnswers(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// Reads the VL53L0X model-ID register (0xC0): a VL53L0X answers 0xEE. Returns -1 if the read fails.
int readModelId(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)0xC0);
  if (Wire.endTransmission() != 0) return -1;  // a full stop, then the read
  if (Wire.requestFrom((uint16_t)addr, (size_t)1) != 1) return -1;
  return Wire.read();
}

// Says whether the chip at addr really is a VL53L0X.
void printSensorId(uint8_t addr) {
  int id = readModelId(addr);
  if (id < 0)
    Serial.printf("# 0x%02X: answers, but a register read fails. Suspect the wires: long, loose, or no pull-ups on SDA / SCL.\n", addr);
  else if (id == 0xEE)
    Serial.printf("# 0x%02X: model id 0xEE = a real VL53L0X. The chip is fine; start-up failed over the bus (see the lines above).\n", addr);
  else
    Serial.printf("# 0x%02X: model id 0x%02X, but a VL53L0X reads 0xEE. This is a DIFFERENT chip (a VL53L1X?) or the bus is noisy. "
                  "This sketch only drives the VL53L0X.\n", addr, id);
}

// "0x29 0x3C" -- every address that answers.
void i2cList(char *buf, size_t cap) {
  size_t n = 0;
  buf[0] = '\0';
  for (int addr = 1; addr < 127 && n + 6 < cap; addr++)
    if (i2cAnswers((uint8_t)addr)) n += snprintf(buf + n, cap - n, "%s0x%02X", n ? " " : "", addr);
  if (n == 0) snprintf(buf, cap, "none");
}

void printBootDiagnostics() {
  Serial.printf("# boot: last reset = %s\n", resetReasonText(esp_reset_reason()));
  Serial.printf("# I2C pins: SDA = GPIO%d, SCL = GPIO%d\n", SDA_PIN, SCL_PIN);
  int n = i2cScan(true);
  if (n > 0) {
    if (i2cAnswers(0x29) && readModelId(0x29) == 0xEE) Serial.println("# 0x29: a VL53L0X (model id 0xEE)");
    else if (i2cAnswers(0x29)) printSensorId(0x29);
    else if (SENSOR_COUNT == 1)
      Serial.println("# Something answers, but not at 0x29, where a VL53L0X lives. Check what else is on the I2C bus.");
    return;
  }
  Serial.println("# I2C scan: NOTHING answers. Checking the usual causes:");
  // The most common wiring mistake: SDA and SCL the wrong way round. Try it swapped, then put it back.
  Wire.end();
  Wire.begin(SCL_PIN, SDA_PIN);
  int swapped = i2cScan(false);
  Wire.end();
  Wire.begin(SDA_PIN, SCL_PIN);
  if (swapped > 0)
    Serial.printf("# -> %d device(s) answer with SDA and SCL SWAPPED. Swap the two wires (SDA to GPIO%d, SCL to GPIO%d).\n",
                  swapped, SDA_PIN, SCL_PIN);
  else
    Serial.printf("# -> not swapped either. Check: VIN to 3V3 and GND to GND (right pins, not shorted), the sensor's "
                  "XSHUT pin (GPIO%d here: wire it there or leave it unconnected), and that the sensor is not damaged.\n",
                  XSHUT_PINS[0]);
}

// One sensor: finds which of XSHUT_PINS its XSHUT is wired to. All are driven high, then each is pulled low
// in turn: the pin that makes the sensor vanish from the bus (and come back when raised) is the one. Nothing
// else may be wired to those pins.
void findXshutPin(bool print) {
  for (int pin : XSHUT_PINS) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, HIGH);
  }
  delay(10);
  if (!i2cAnswers(0x29)) {
    if (print) Serial.println("# XSHUT search: nothing answers at 0x29 with every XSHUT pin high. Check VIN, GND, SDA, SCL.");
    return;
  }
  for (int pin : XSHUT_PINS) {
    digitalWrite(pin, LOW);
    delay(10);
    bool gone = !i2cAnswers(0x29);
    digitalWrite(pin, HIGH);
    delay(10);
    bool back = i2cAnswers(0x29);
    if (print) Serial.printf("# XSHUT search: GPIO%d low -> sensor %s\n", pin, gone ? "off: XSHUT IS HERE" : "still answers");
    if (gone && back) {
      xshutPin = pin;
      return;
    }
  }
  if (print)
    Serial.println("# XSHUT search: none of those pins switches the sensor off. XSHUT is unwired, on another pin, or "
                   "its wire is broken.");
}

// A sensor stopped mid-transfer can hold SDA low, and then nothing on the bus answers until it is clocked
// free: up to 9 clocks on SCL let it finish the byte, then a STOP releases the bus.
void i2cRecoverBus() {
  Wire.end();
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9 && digitalRead(SDA_PIN) == LOW; i++) {
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(5);
  }
  pinMode(SDA_PIN, OUTPUT_OPEN_DRAIN);  // STOP: SDA rises while SCL is high
  digitalWrite(SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(SDA_PIN, HIGH);
  delayMicroseconds(5);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
}

// Sensor i has stalled: mark it dead (the brain gets -2 for it, not a frozen old value), free the bus, and
// put it through a hardware reset with its XSHUT pin when that is wired. loop() then starts it again.
void restartStalled(int i) {
  stalls[i]++;
  Serial.printf("# sensor %d: no reading for %lu ms, restarting it (stall #%lu)\n", i,
                (unsigned long)(millis() - lastSampleMs[i]), (unsigned long)stalls[i]);
  sensorOk[i] = false;
  filtered[i] = rawValue[i] = VALUE_SENSOR_ERROR;
  i2cRecoverBus();
  if (SENSOR_COUNT > 1) {
    if (xshut[i] >= 0) digitalWrite(xshut[i], LOW);  // startSensors() raises it again, one sensor at a time
    delay(10);
  } else if (DRIVE_XSHUT_HIGH_FOR_ONE_SENSOR) {
    const int pin = xshutPin >= 0 ? xshutPin : XSHUT_PINS[0];
    digitalWrite(pin, LOW);
    delay(10);
    digitalWrite(pin, HIGH);
    delay(10);  // the VL53L0X boots in about 1.2 ms after XSHUT rises
  }
}

// Brings up one sensor and starts continuous ranging. Returns true when it answers.
// With several sensors the one at 0x29 is moved to its own address FIRST, so one that then fails to start no
// longer sits on 0x29 and blocks the others.
bool beginDebug = false;  // when true it prints why start-up failed

bool beginSensor(int i) {
  const uint8_t addr = SENSOR_COUNT == 1 ? DEFAULT_ADDR : I2C_ADDRS[i];
  lox[i] = VL53L0X();  // a fresh driver: it talks to 0x29 until setAddress
  lox[i].setTimeout(100);
  if (addr != DEFAULT_ADDR) {
    lox[i].setAddress(addr);
    delay(2);
    if (!i2cAnswers(addr)) {
      if (beginDebug) Serial.printf("# sensor %d: answers at 0x29 but did not move to 0x%02X\n", i, addr);
      return false;
    }
  }
  if (!lox[i].init()) {
    if (beginDebug) Serial.printf("# sensor %d: start-up failed at 0x%02X\n", i, addr);
    return false;
  }
  if (LONG_RANGE) {
    lox[i].setSignalRateLimit(0.1);
    lox[i].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    lox[i].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
  }
  lox[i].setMeasurementTimingBudget(TIMING_BUDGET_US);
  lox[i].startContinuous(RANGE_PERIOD_MS);
  filters[i] = DistanceFilter(kalmanConfig);
  filtered[i] = rawValue[i] = VALUE_NO_TARGET;
  lastSampleMs[i] = millis();
  return true;
}

// --- Several sensors ---------------------------------------------------------
// Every VL53L0X powers up at 0x29, so they are all held off through their XSHUT pins and woken one at a time,
// each moved to its own address (I2C_ADDRS) before the next one wakes. One round of startSeveralSensors():
//   1. every sensor that is not running is held off: its XSHUT low, and every free pin in XSHUT_SEARCH_PINS;
//   2. anything that still answers ignores XSHUT (its XSHUT wire is not connected), or was left running by an
//      earlier run (an upload or opening the Serial Monitor restarts the ESP32, not the sensors). It is reset
//      and parked out of the way at PARK_ADDR;
//   3. each missing sensor is woken on its XSHUT pin (XSHUT_PINS, or where it was found before);
//   4. a sensor that did not wake there is looked for on the free pins of XSHUT_SEARCH_PINS. One that wakes on
//      such a pin is used, takes the highest missing number, and the pin is printed;
//   5. the parked sensor is started last, as the sensor whose XSHUT_PINS entry is unusable (sensor 2, the
//      claw), else the lowest missing number.
// At most ONE sensor may be without a working XSHUT: two would answer on top of each other and neither works.

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Gives the VL53L0X at `from` the address `to` (register 0x8A). True when it answers there.
bool moveSensor(uint8_t from, uint8_t to) {
  if (!writeReg(from, 0x8A, to & 0x7F)) return false;
  delay(2);
  return i2cAnswers(to);
}

// Software reset (register 0xBF), which stops a sensor left ranging by an earlier run, then moves it to
// PARK_ADDR. The reset may or may not put it back on 0x29, so it is looked for in both places.
bool resetAndPark(uint8_t at) {
  if (readModelId(at) != 0xEE) return false;
  writeReg(at, 0xBF, 0x00);
  delay(2);
  writeReg(at, 0xBF, 0x01);
  uint8_t now = 0;
  for (int t = 0; t < 20 && !now; t++) {  // it boots in about 1.2 ms
    delay(1);
    if (readModelId(at) == 0xEE) now = at;
    else if (at != DEFAULT_ADDR && readModelId(DEFAULT_ADDR) == 0xEE) now = DEFAULT_ADDR;
  }
  if (!now) return false;
  return now == PARK_ADDR || moveSensor(now, PARK_ADDR);
}

bool pinOfRunningSensor(int pin) {
  for (int i = 0; i < SENSOR_COUNT; i++)
    if (sensorOk[i] && xshut[i] == pin) return true;
  return false;
}

bool pinOfAnySensor(int pin) {
  for (int i = 0; i < SENSOR_COUNT; i++)
    if (xshut[i] == pin) return true;
  return false;
}

// Waking a sensor while something else sits at 0x29 would put two chips on one address and break both.
bool busFree() {
  if (!i2cAnswers(DEFAULT_ADDR)) return true;
  if (beginDebug)
    Serial.println("# Something at 0x29 answers with every XSHUT low: a second sensor without a working XSHUT wire? "
                   "Not waking any more sensors (two chips on one address break both). Wire every XSHUT.");
  return false;
}

// Raises `pin`; if a sensor wakes at 0x29, it is started as sensor i, on that pin. Returns whether one woke.
bool wakeOn(int i, int pin, uint32_t settleMs) {
  digitalWrite(pin, HIGH);
  delay(settleMs);  // it boots in about 1.2 ms
  if (!i2cAnswers(DEFAULT_ADDR)) {
    digitalWrite(pin, LOW);
    return false;
  }
  xshut[i] = pin;
  sensorOk[i] = beginSensor(i);
  if (sensorOk[i]) Serial.printf("# sensor %d started at 0x%02X (XSHUT on GPIO%d)\n", i, I2C_ADDRS[i], pin);
  else digitalWrite(pin, LOW);  // keep a dead one off the bus; the next round tries it again
  return true;
}

// Step 2: a sensor that answers while every sensor that is not running is held off. True when one is parked.
bool parkAlwaysOnSensor() {
  uint8_t at = 0;
  if (i2cAnswers(PARK_ADDR)) at = PARK_ADDR;  // parked by an earlier round that did not finish
  else if (i2cAnswers(DEFAULT_ADDR)) at = DEFAULT_ADDR;
  for (int i = 0; i < SENSOR_COUNT && !at; i++)
    if (!sensorOk[i] && i2cAnswers(I2C_ADDRS[i])) at = I2C_ADDRS[i];
  if (!at) return false;  // the usual case: every sensor that is not running is held off by its XSHUT
  if (resetAndPark(at)) return true;
  if (beginDebug) Serial.printf("# 0x%02X answers with every XSHUT low, but it does not act like a VL53L0X.\n", at);
  return false;
}

// The number a parked sensor is started as: the sensor that had no XSHUT before, else the lowest one missing.
int slotForParked(const bool woke[]) {
  for (int i = 0; i < SENSOR_COUNT; i++)
    if (!sensorOk[i] && xshut[i] < 0) return i;
  for (int i = 0; i < SENSOR_COUNT; i++)
    if (!sensorOk[i] && !woke[i]) return i;
  return -1;
}

void startSeveralSensors() {
  // 1. hold off every sensor that is not running; running ones keep their address
  for (int pin : XSHUT_SEARCH_PINS)
    if (!pinOfRunningSensor(pin)) digitalWrite(pin, LOW);
  for (int i = 0; i < SENSOR_COUNT; i++)
    if (!sensorOk[i] && xshut[i] >= 0) digitalWrite(xshut[i], LOW);
  delay(10);

  // 2. one that ignores XSHUT
  const bool parked = parkAlwaysOnSensor();

  // 3. each missing sensor on its own pin
  bool woke[SENSOR_COUNT] = {};  // a sensor answered on this sensor's pin in this round
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (sensorOk[i] || xshut[i] < 0) continue;
    if (!busFree()) return;
    woke[i] = wakeOn(i, xshut[i], 10);
    if (!woke[i] && beginDebug) Serial.printf("# sensor %d: nothing wakes when GPIO%d (its XSHUT) goes high\n", i, xshut[i]);
  }

  // 4. the ones that did not wake: look for them on the free pins (keeping a place for the parked one)
  const int reserved = parked ? slotForParked(woke) : -1;
  for (int pin : XSHUT_SEARCH_PINS) {
    int k = -1;
    for (int i = SENSOR_COUNT - 1; i >= 0 && k < 0; i--)
      if (!sensorOk[i] && !woke[i] && i != reserved) k = i;
    if (k < 0) break;
    if (pinOfAnySensor(pin)) continue;  // another sensor's XSHUT, or the one just tried
    if (!busFree()) return;
    if (wakeOn(k, pin, 3)) {
      woke[k] = true;
      Serial.printf("# sensor %d: its XSHUT was found on GPIO%d (XSHUT_PINS says GPIO%d)\n", k, pin, XSHUT_PINS[k]);
    }
  }

  // 5. the parked one, last, when everything else is off 0x29
  if (!parked) return;
  const int k = slotForParked(woke);
  if (k < 0) {
    if (beginDebug) Serial.printf("# A VL53L0X ignores XSHUT, but every sensor is running: an extra one, left at 0x%02X.\n", PARK_ADDR);
    return;
  }
  if (!busFree() || !moveSensor(PARK_ADDR, DEFAULT_ADDR)) return;
  xshut[k] = -1;
  sensorOk[k] = beginSensor(k);
  if (sensorOk[k])
    Serial.printf("# sensor %d started at 0x%02X. It has NO working XSHUT wire (always on): fine while it is the only "
                  "one like that.\n", k, I2C_ADDRS[k]);
}

// Brings up the sensors that are not running yet. With several sensors they are held in reset first and
// woken one at a time, each moved to its own address.
void startSensors() {
  bool anyMissing = false;
  for (int i = 0; i < SENSOR_COUNT; i++)
    if (!sensorOk[i]) anyMissing = true;
  if (!anyMissing) return;

  if (SENSOR_COUNT == 1) {
    if (DRIVE_XSHUT_HIGH_FOR_ONE_SENSOR) {
      if (xshutPin < 0) findXshutPin(beginDebug);
      if (xshutPin >= 0) {  // a hardware reset first: it frees a sensor left stuck by an earlier run
        digitalWrite(xshutPin, LOW);
        delay(10);
        digitalWrite(xshutPin, HIGH);
        delay(10);
      }
    }
    sensorOk[0] = beginSensor(0);
    if (sensorOk[0] && xshutPin >= 0) Serial.printf("# sensor 0 started (XSHUT on GPIO%d)\n", xshutPin);
    if (sensorOk[0] && xshutPin < 0) Serial.println("# sensor 0 started (XSHUT pin not identified)\n");
    return;
  }
  startSeveralSensors();
}

// Reads whatever the sensor has finished since last time and feeds it through the filters.
void sampleSensor(int i) {
  if (!(lox[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07)) return;  // no reading ready yet (never waits)
  const uint8_t rs = lox[i].readReg(VL53L0X::RESULT_RANGE_STATUS);
  const uint16_t mm = lox[i].readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  lox[i].writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  const int status = ((rs & 0x78) >> 3) == 11 ? RANGE_STATUS_VALID : 1;  // device status 11 = range complete
  uint32_t now = millis();
  float dt = (now - lastSampleMs[i]) / 1000.0f;
  lastSampleMs[i] = now;

  bool valid = status == RANGE_STATUS_VALID && mm <= MAX_VALID_MM;
  rawValue[i] = valid ? (int)mm : VALUE_NO_TARGET;
  filtered[i] = filters[i].update(valid, (float)mm, dt);

  if (PLOT_SENSOR >= 0 && PLOT_SENSOR == i)
    Serial.printf("raw:%d,median:%d,kalman:%d\n", rawValue[i], filters[i].medianMm(), filtered[i]);
}

void setup() {
  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);
  Serial2.begin(BAUD, SERIAL_8N1, RS485_RX, RS485_TX);
  Serial.begin(115200);  // USB, for checking the readings on a laptop
  // One sensor: drive every possible XSHUT pin high. A sensor whose XSHUT is on any of them, on a board with no
  // pull-up there, would otherwise stay in reset and be invisible on the bus. startSensors() then finds which.
  if (SENSOR_COUNT == 1 && DRIVE_XSHUT_HIGH_FOR_ONE_SENSOR) {
    for (int pin : XSHUT_PINS) {
      pinMode(pin, OUTPUT);
      digitalWrite(pin, HIGH);
    }
  }
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  delay(300);  // let the USB serial connection and the sensor's power settle
  printBootDiagnostics();
  if (SENSOR_COUNT > 1) {  // every sensor off; startSensors() wakes them one at a time
    for (int pin : XSHUT_SEARCH_PINS) {
      pinMode(pin, OUTPUT);
      digitalWrite(pin, LOW);
    }
    for (int i = 0; i < SENSOR_COUNT; i++) {
      xshut[i] = XSHUT_PINS[i];
      if (xshut[i] >= 34) {  // GPIO34-39 are input only: they cannot switch a sensor off
        Serial.printf("# sensor %d: XSHUT on GPIO%d will NOT work (GPIO34-39 are input only). Treating it as always on. "
                      "Move that wire to an output pin (26, 25, 33, 14, 13...) and set it in XSHUT_PINS.\n", i, xshut[i]);
        xshut[i] = -1;
        continue;
      }
      pinMode(xshut[i], OUTPUT);
      digitalWrite(xshut[i], LOW);
    }
  }
  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensorOk[i] = false;
    stalls[i] = 0;
    filtered[i] = rawValue[i] = VALUE_SENSOR_ERROR;
  }
  beginDebug = true;
  startSensors();
  lastTryMs = millis();
}

void loop() {
  uint32_t now = millis();

  // keep retrying sensors that did not start, about once a second
  if (now - lastTryMs >= RETRY_MS) {
    lastTryMs = now;
    bool missing = false;
    for (int i = 0; i < SENSOR_COUNT; i++)
      if (!sensorOk[i]) missing = true;
    static int tries = 0;
    tries++;
    beginDebug = (tries % 10 == 1);  // the library's own error text, but not every second
    startSensors();
    for (int i = 0; i < SENSOR_COUNT; i++) {
      if (sensorOk[i] || !missing) continue;
      char list[60];
      i2cList(list, sizeof(list));
      if (SENSOR_COUNT > 1 && xshut[i] >= 0)
        Serial.printf("# sensor %d (XSHUT GPIO%d): not found (I2C answering at: %s)\n", i, xshut[i], list);
      else if (SENSOR_COUNT > 1)
        Serial.printf("# sensor %d (no XSHUT): not found (I2C answering at: %s)\n", i, list);
      else
        Serial.printf("# sensor %d: not found (I2C answering at: %s)\n", i, list);
      if (i2cAnswers(0x29)) printSensorId(0x29);
    }
  }

  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (!sensorOk[i]) continue;
    sampleSensor(i);
    // Started once is not running for good: a sensor that stops finishing readings is restarted, and is
    // retried at once rather than after RETRY_MS.
    if (millis() - lastSampleMs[i] >= STALL_MS) {
      restartStalled(i);
      startSensors();
      lastTryMs = millis();
    }
  }

  if (now - lastFrameMs >= FRAME_MS) {
    lastFrameMs = now;
    sendFrame();/
  }
}
