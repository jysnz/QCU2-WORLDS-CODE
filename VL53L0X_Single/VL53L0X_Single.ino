// Three VL53L0X sensors running at the same time.
//
// Upload, and open the Serial Monitor at 115200. After the start-up messages it prints one line with all readings:
//   S1: 73 mm (raw 75) | S2: no target (SIGNAL(echo-too-weak)) | S3: 512 mm (raw 509)
// "OFF: ..." means that sensor is not running, and says why.
// S1, S2, S3 are SENSOR 1, 2, 3 on the brain's DISTANCE page: "D:a,b,c\nR:a,b,c\n" goes to the V5 brain over RS-485.
// Each reading goes through a median filter, then a Kalman filter. D = filtered, R = raw.
//
// Wiring (same as VL53L0X_Code)
//   VL53L0X   VIN -> 3V3   GND -> GND   SDA -> GPIO21   SCL -> GPIO22    (every sensor shares these)
//             XSHUT -> its entry in XSHUT_PINS (each sensor its own pin)
//   RS-485    DI -> GPIO17 (TX)   RO -> GPIO16 (RX)   RE + DE -> GPIO4
//
// Several sensors: every VL53L0X starts at the same I2C address (0x29), so all are held off through XSHUT and
// woken one at a time, each moved to its own address (0x30, 0x31, 0x32). ONE sensor may have no XSHUT wire
// (-1): it is started first, while the others are held off. Two without XSHUT cannot work together.
//
// Library: "VL53L0X" by Pololu (Arduino Library Manager).  Board: any ESP32 dev board.
// Not the Adafruit library: it refuses any chip whose revision is not 1.1 ("Error expected cut 1.1 but found
// 1,15", error -5), and many VL53L0X boards (clones) report 1.15. Pololu's only checks the model id (0xEE).

#include <VL53L0X.h>
#include <Wire.h>
#include <esp_task_wdt.h>

// --- Settings ----------------------------------------------------------------
constexpr int SENSOR_COUNT = 3;
// XSHUT pin of sensor S1, S2, S3. -1 = not driven (one sensor at most). Must be an output pin: GPIO34-39 are
// input only and cannot drive XSHUT.
constexpr int XSHUT_PINS[3] = {33, 32, 25};  // S1: no XSHUT (started first), S2: GPIO32, S3: GPIO27
constexpr uint8_t ADDRS[3] = {0x30, 0x31, 0x32};  // the address each sensor is moved to

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int RS485_RX = 16;
constexpr int RS485_TX = 17;
constexpr int RS485_DE_RE = 4;
constexpr uint32_t BAUD = 115200;          // must match DISTANCE_BAUD on the brain
// Long range: accepts a weaker echo (signal limit 0.1 instead of 0.25 MCPS) with a 33 ms measurement, so it
// reaches about 2 m instead of about 1.2 m, a little noisier and ~25 readings / s. false = fast, 20 ms readings.
constexpr bool LONG_RANGE = true;
constexpr uint32_t TIMING_BUDGET_US = 66000;  // longer measurement = less noise
constexpr uint16_t RANGE_PERIOD_MS = 70;
constexpr int MAX_VALID_MM = LONG_RANGE ? 2200 : 1300;
constexpr uint32_t STALL_MS = 250;         // no reading for this long: reset that sensor and start it again
constexpr uint32_t RETRY_MS = 1000;        // how often to retry sensors that are not running
constexpr uint32_t FRAME_MS = 40;          // send to the brain every this many ms
constexpr uint32_t PRINT_MS = 200;         // print to the Serial Monitor every this many ms (5 lines / s)
constexpr uint8_t DEFAULT_ADDR = 0x29;
// The loop has not run for this long (stuck on I2C, crashed): the ESP32 reboots itself.
constexpr uint32_t WATCHDOG_S = 3;

// --- Filter settings ---------------------------------------------------------
constexpr int MEDIAN_SIZE = 7;         // readings in the median (odd). Bigger = fewer spikes, more delay
constexpr float KALMAN_Q = 10.0f;      // how much the true distance may change per reading. Higher = faster response
constexpr float KALMAN_R = 200.0f;     // how noisy the sensor is (mm^2). Higher = smoother, slower
constexpr float JUMP_MM = 150.0f;      // a bigger change than this is a new target: jump to it, do not glide
constexpr int MAX_MISSES = 3;          // this many bad readings in a row: report no target and start over
constexpr float DEADBAND_MM = 5.0f;    // the output only moves when the change is at least this

static_assert(SENSOR_COUNT >= 1 && SENSOR_COUNT <= 3, "SENSOR_COUNT is 1 to 3");

// --- Filter: median, then Kalman ----------------------------------------------
struct Filter {
  int buf[MEDIAN_SIZE];
  int count = 0, next = 0, misses = 0;
  float x = 0, p = 0;   // Kalman estimate and its uncertainty
  bool ready = false;
  int out = -1;         // filtered distance in mm, -1 = no target

  void reset() {
    count = next = misses = 0;
    ready = false;
    out = -1;
  }

  int median() const {
    int t[MEDIAN_SIZE];
    for (int i = 0; i < count; i++) {  // insertion sort of a copy
      int v = buf[i], j = i;
      while (j > 0 && t[j - 1] > v) {
        t[j] = t[j - 1];
        j--;
      }
      t[j] = v;
    }
    return (count % 2) ? t[count / 2] : (t[count / 2 - 1] + t[count / 2]) / 2;
  }

  void update(int raw) {
    if (raw < 0) {  // bad reading: hold the last value briefly, then give up
      if (++misses >= MAX_MISSES) reset();
      return;
    }
    misses = 0;
    buf[next] = raw;
    next = (next + 1) % MEDIAN_SIZE;
    if (count < MEDIAN_SIZE) count++;

    const float z = median();
    const float diff = z > x ? z - x : x - z;
    if (!ready || diff > JUMP_MM) {
      x = z;
      p = KALMAN_R;
      ready = true;
    } else {
      p += KALMAN_Q;                  // predict
      const float k = p / (p + KALMAN_R);
      x += k * (z - x);               // correct
      p *= (1.0f - k);
    }
    const float change = x > out ? x - out : out - x;
    if (out < 0 || change >= DEADBAND_MM) out = (int)(x + 0.5f);
  }
};

// --- State -------------------------------------------------------------------
struct Sensor {
  Filter filter;
  VL53L0X dev;
  int pin = -1;            // XSHUT pin, -1 = none
  bool running = false;
  int mm = -2;             // last reading (mm, -1 no target, -2 not running)
  int status = -1;         // range status of the last reading (0 = valid, -1 = none yet)
  int measured = -1;       // what it measured, even when rejected
  uint32_t lastSampleMs = 0;
  const char *off = "not-started-yet";  // why it is not running, shown on every line while it is not
};
Sensor sensors[SENSOR_COUNT];
uint32_t lastTryMs = 0, lastFrameMs = 0, lastPrintMs = 0;

// --- I2C helpers ---------------------------------------------------------------
bool i2cAnswers(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// The VL53L0X model-ID register (0xC0) reads 0xEE. -1 = the read failed.
int readModelId(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)0xC0);
  if (Wire.endTransmission() != 0) return -1;
  if (Wire.requestFrom((uint16_t)addr, (size_t)1) != 1) return -1;
  return Wire.read();
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

void scanBus() {
  int found = 0;
  for (int a = 1; a < 127; a++) {
    if (!i2cAnswers(a)) continue;
    found++;
    Serial.printf("# I2C device at 0x%02X\n", a);
  }
  if (found == 0) {
    Serial.println("# Nothing answers on I2C. Check VIN -> 3V3, GND, SDA -> GPIO21, SCL -> GPIO22, and XSHUT.");
    return;
  }
  if (i2cAnswers(DEFAULT_ADDR)) {
    int id = readModelId(DEFAULT_ADDR);
    if (id == 0xEE) Serial.println("# 0x29: a VL53L0X (model id 0xEE)");
    else if (id < 0) Serial.println("# 0x29 answers, but reading a register fails: check the SDA / SCL wires.");
    else Serial.printf("# 0x29: model id 0x%02X, not a VL53L0X (0xEE). A VL53L1X? This sketch only drives the VL53L0X.\n", id);
  }
}

// --- Starting sensors ------------------------------------------------------------
// A sensor without XSHUT cannot be power-cycled, so it gets a software reset (register 0xBF) instead: that stops
// whatever an earlier run (or a failed start) left it doing. Afterwards it may be at 0x29 or still at its own
// address; it is put back on 0x29.
void resetNoXshut(int i) {
  const uint8_t at = i2cAnswers(ADDRS[i]) ? ADDRS[i] : i2cAnswers(DEFAULT_ADDR) ? DEFAULT_ADDR : 0;
  if (!at) return;
  writeReg(at, 0xBF, 0x00);
  delay(2);
  writeReg(at, 0xBF, 0x01);
  delay(5);  // it boots in about 1.2 ms
  if (at != DEFAULT_ADDR && !i2cAnswers(DEFAULT_ADDR) && i2cAnswers(at)) {
    writeReg(at, 0x8A, DEFAULT_ADDR);
    delay(2);
  }
}

// The sensor at 0x29 becomes sensor i: moved to ADDRS[i] FIRST (so one that then fails to start no longer sits on
// 0x29 and blocks the others), then initialised and started ranging.
bool startDevice(int i, bool debug) {
  Sensor &s = sensors[i];
  s.dev = VL53L0X();  // a fresh driver: it talks to 0x29 until setAddress
  s.dev.setTimeout(100);
  s.dev.setAddress(ADDRS[i]);
  delay(2);
  if (!i2cAnswers(ADDRS[i])) {
    s.off = "address-change-failed";
    if (debug) Serial.printf("# S%d: answers at 0x29 but did not move to 0x%02X. Check SDA / SCL.\n", i + 1, ADDRS[i]);
    return false;
  }
  if (!s.dev.init()) {
    s.off = "answers-but-init-failed";
    if (debug) {
      int id = readModelId(ADDRS[i]);
      if (id == 0xEE) Serial.printf("# S%d: a VL53L0X (id 0xEE) but its start-up timed out. Check SDA / SCL and power.\n", i + 1);
      else Serial.printf("# S%d: model id 0x%02X, not a VL53L0X (0xEE). A VL53L1X? This sketch only drives the VL53L0X.\n", i + 1, id & 0xFF);
    }
    return false;
  }
  if (LONG_RANGE) {
    s.dev.setSignalRateLimit(0.1);
    s.dev.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
    s.dev.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
  }
  s.dev.setMeasurementTimingBudget(TIMING_BUDGET_US);
  s.dev.startContinuous(RANGE_PERIOD_MS);
  return true;
}

// The sensors that are not running are held off; those without XSHUT go first (nothing else is at 0x29 then),
// then each of the others is woken on its XSHUT pin and moved to its own address.
void startMissing(bool debug) {
  for (auto &s : sensors)
    if (!s.running && s.pin >= 0) digitalWrite(s.pin, LOW);
  delay(10);

  for (int pass = 0; pass < 2; pass++) {  // pass 0: sensors without XSHUT, pass 1: the rest
    for (int i = 0; i < SENSOR_COUNT; i++) {
      Sensor &s = sensors[i];
      if (s.running || (pass == 0) != (s.pin < 0)) continue;
      if (s.pin >= 0) {
        if (i2cAnswers(DEFAULT_ADDR)) {  // waking it now would put two chips on one address
          s.off = "0x29-taken-by-a-sensor-whose-XSHUT-is-not-on-its-pin";
          if (debug)
            Serial.printf("# S%d not started: something at 0x29 stays on with its XSHUT low (a second sensor without "
                          "a working XSHUT wire?)\n", i + 1);
          continue;
        }
        digitalWrite(s.pin, HIGH);
        delay(10);  // it boots in about 1.2 ms
      } else {
        resetNoXshut(i);
      }
      if (!i2cAnswers(DEFAULT_ADDR)) {
        s.off = s.pin >= 0 ? "nothing-wakes-on-its-XSHUT-pin" : "nothing-answers-at-0x29";
        if (debug) {
          if (s.pin >= 0) Serial.printf("# S%d: nothing answers when GPIO%d (its XSHUT) goes high. Check its wires.\n", i + 1, s.pin);
          else Serial.printf("# S%d (no XSHUT): nothing answers at 0x29. Check its wires.\n", i + 1);
        }
        if (s.pin >= 0) digitalWrite(s.pin, LOW);
        continue;
      }
      if (!startDevice(i, debug)) {
        if (s.pin >= 0) digitalWrite(s.pin, LOW);
        continue;
      }
      s.running = true;
      s.filter.reset();
      s.mm = -1;
      s.status = -1;
      s.lastSampleMs = millis();
      if (s.pin >= 0) Serial.printf("# S%d started at 0x%02X (XSHUT on GPIO%d)\n", i + 1, ADDRS[i], s.pin);
      else Serial.printf("# S%d started at 0x%02X (no XSHUT)\n", i + 1, ADDRS[i]);
    }
  }
}

// --- XSHUT test (at boot) -----------------------------------------------------------
// Does each XSHUT pin really switch a sensor? Every pin is low. Whatever still answers at 0x29 ignores its
// XSHUT (e.g. the sensor on an input-only pin); it is moved to 0x40 for a moment so 0x29 is free. Then the pin
// goes high: if a sensor appears at 0x29, that pin works. Everything is put back afterwards.
void xshutTest() {
  constexpr uint8_t ASIDE = 0x40;
  Serial.println("# ---- XSHUT test ----");
  bool stillOn = i2cAnswers(DEFAULT_ADDR);
  Serial.printf("# with every XSHUT pin low, something at 0x29: %s\n",
                stillOn ? "YES (a sensor that ignores XSHUT: expected for one on GPIO34-39 or with no XSHUT)" : "no");
  for (int i = 0; i < SENSOR_COUNT; i++) {
    const int pin = sensors[i].pin;
    if (pin < 0) continue;
    bool aside = false;
    if (i2cAnswers(DEFAULT_ADDR)) {
      writeReg(DEFAULT_ADDR, 0x8A, ASIDE);  // move whatever is on (every chip at 0x29) out of the way
      delay(2);
      aside = i2cAnswers(ASIDE);
    }
    bool freeBefore = !i2cAnswers(DEFAULT_ADDR);
    digitalWrite(pin, HIGH);
    delay(10);
    bool appears = freeBefore && i2cAnswers(DEFAULT_ADDR);
    digitalWrite(pin, LOW);  // switch it off again
    delay(10);
    if (aside) {
      writeReg(ASIDE, 0x8A, DEFAULT_ADDR);  // put the always-on one(s) back
      delay(2);
    }
    if (appears)
      Serial.printf("# S%d GPIO%d: WORKS (a sensor switches on and off with it)\n", i + 1, pin);
    else if (!freeBefore)
      Serial.printf("# S%d GPIO%d: cannot test, 0x29 could not be freed\n", i + 1, pin);
    else
      Serial.printf("# S%d GPIO%d: DOES NOTHING. No sensor switches with this pin: its XSHUT wire is not on GPIO%d, "
                    "is broken, or goes to the GPIO1 pad (next to XSHUT on many boards) instead of XSHUT.\n", i + 1, pin, pin);
  }
  Serial.println("# ---- end of XSHUT test ----");
}

// --- Readings -----------------------------------------------------------------------
// The chip's own range status (RESULT_RANGE_STATUS bits 3-6) turned into the usual codes below.
int rangeStatus(uint8_t reg) {
  switch ((reg & 0x78) >> 3) {
    case 11: return 0;                   // range complete
    case 1: case 2: case 3: return 5;    // VCSEL / PLL / watchdog failure
    case 4: return 2;                    // signal too weak
    case 6: case 9: return 4;            // phase out of range
    case 8: case 10: return 3;           // minimum range
    default: return 6;
  }
}

// The VL53L0X's range status codes (the ones it gives in practice).
const char *statusText(int s) {
  switch (s) {
    case -1: return "-";
    case 0: return "ok";
    case 1: return "SIGMA(too-noisy)";
    case 2: return "SIGNAL(echo-too-weak)";
    case 3: return "MIN-RANGE";
    case 4: return "PHASE(out-of-range)";
    case 5: return "HARDWARE";
    default: return "other";
  }
}

void sample(int i) {
  Sensor &s = sensors[i];
  if (!s.running) return;
  if (s.dev.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) {  // a reading is ready (never waits)
    const uint8_t rs = s.dev.readReg(VL53L0X::RESULT_RANGE_STATUS);
    const uint16_t mm = s.dev.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
    s.dev.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
    s.status = rangeStatus(rs);
    s.measured = mm >= 8190 ? -1 : (int)mm;
    s.mm = (s.status == 0 && mm <= MAX_VALID_MM) ? (int)mm : -1;
    s.filter.update(s.mm);
    s.lastSampleMs = millis();
  } else if (millis() - s.lastSampleMs >= STALL_MS) {
    Serial.printf("# S%d: no reading for %lu ms, restarting it\n", i + 1, (unsigned long)STALL_MS);
    s.running = false;
    s.mm = -2;
    s.filter.reset();
    s.status = -1;
    s.off = "stalled-restarting";
    if (s.pin >= 0) digitalWrite(s.pin, LOW);  // hardware reset; startMissing() wakes it again
    lastTryMs = 0;                             // retry at once
  }
}

// filtered distance: mm, -1 no target, -2 not running
int filtered(int i) {
  return sensors[i].running ? sensors[i].filter.out : -2;
}

void sendFrame() {
  // to the brain: "D:a,b,c\nR:a,b,c\n"
  char line[64];
  int n = snprintf(line, sizeof(line), "D:");
  for (int i = 0; i < SENSOR_COUNT; i++) n += snprintf(line + n, sizeof(line) - n, "%s%d", i ? "," : "", filtered(i));
  n += snprintf(line + n, sizeof(line) - n, "\nR:");
  for (int i = 0; i < SENSOR_COUNT; i++) n += snprintf(line + n, sizeof(line) - n, "%s%d", i ? "," : "", sensors[i].mm);
  n += snprintf(line + n, sizeof(line) - n, "\n");
  digitalWrite(RS485_DE_RE, HIGH);
  Serial2.write((const uint8_t *)line, n);
  Serial2.flush();
  digitalWrite(RS485_DE_RE, LOW);
}

// to the Serial Monitor: all sensors on one line, separated by " | "
void printReadings() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    const Sensor &s = sensors[i];
    Serial.printf("%sS%d: ", i ? " | " : "", i + 1);
    if (!s.running) Serial.printf("OFF: %s", s.off);
    else if (s.filter.out >= 0) Serial.printf("%d mm (raw %d)", s.filter.out, s.mm);
    else Serial.printf("no target (%s)", s.status == 0 ? "too far" : statusText(s.status));
  }
  Serial.println();
}

// --- Commands from the brain ---------------------------------------------------------
// The brain sends "RESET" over RS-485 when a sensor that was working stays lost mid-run (distance_diag.cpp,
// watchEsp). Between frames DE/RE is low, so the ESP32 is listening.
void checkBrainCommands() {
  static char line[16];
  static size_t n = 0;
  while (Serial2.available()) {
    const char c = (char)Serial2.read();
    if (c == '\n' || c == '\r') {
      line[n] = '\0';
      n = 0;
      if (strcmp(line, "RESET") == 0) {
        Serial.println("# RESET from the brain: restarting the ESP32");
        Serial.flush();
        for (auto &s : sensors)  // power the sensors off too, so they start clean
          if (s.pin >= 0) digitalWrite(s.pin, LOW);
        delay(10);
        ESP.restart();
      }
    } else if (n < sizeof(line) - 1) {
      line[n++] = c;
    } else {
      n = 0;  // too long to be a command: noise
    }
  }
}

void startWatchdog() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  const esp_task_wdt_config_t cfg = {WATCHDOG_S * 1000, 0, true};
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(WATCHDOG_S, true);
#endif
  esp_task_wdt_add(NULL);  // this (loop) task must check in, or the ESP32 reboots
}

void setup() {
  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);
  Serial2.begin(BAUD, SERIAL_8N1, RS485_RX, RS485_TX);
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(20);
  delay(300);
  Serial.printf("# %d sensor(s), %s mode\n", SENSOR_COUNT, LONG_RANGE ? "long-range" : "fast");
  scanBus();
  for (int i = 0; i < SENSOR_COUNT; i++) {
    int pin = XSHUT_PINS[i];
    if (pin >= 34) {
      Serial.printf("# S%d: GPIO%d is input only and cannot drive XSHUT. Treated as no XSHUT; move the wire to an "
                    "output pin (26, 25, 33, 14, 13...).\n", i + 1, pin);
      pin = -1;
    }
    sensors[i].pin = pin;
    if (pin >= 0) {
      pinMode(pin, OUTPUT);
      digitalWrite(pin, LOW);
    }
  }
  xshutTest();
  startMissing(true);
  lastTryMs = millis();
  startWatchdog();
}

void loop() {
  esp_task_wdt_reset();
  checkBrainCommands();
  uint32_t now = millis();

  bool missing = false;
  for (auto &s : sensors)
    if (!s.running) missing = true;
  if (missing && now - lastTryMs >= RETRY_MS) {
    lastTryMs = now;
    static int tries = 0;
    startMissing(++tries % 10 == 1);  // explains why only every 10th try, not every second
  }

  for (int i = 0; i < SENSOR_COUNT; i++) sample(i);

  if (now - lastFrameMs >= FRAME_MS) {
    lastFrameMs = now;
    sendFrame();
  }

  if (now - lastPrintMs >= PRINT_MS) {
    lastPrintMs = now;
    printReadings();
  }
}