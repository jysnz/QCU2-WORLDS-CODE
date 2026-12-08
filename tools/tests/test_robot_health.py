import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_health import component_rows, parse_sample


def frame(payload):
    return f"{payload}|*{sum(map(ord, payload)) % 256:02X}"


class RobotHealthTests(unittest.TestCase):
    payload = "HEALTH|500|P|GFGG|O|88|0101|3G;4R#8H#14I#17L#19X"

    def test_prioritizes_faults_and_names_autonomous_ports(self):
        rows = component_rows(parse_sample(frame(self.payload)), False, "UUU", True)
        self.assertEqual([name for name, level, _ in rows[:3] if level == "fault"],
                         ["Vertical tracker", "Right drive · port 8", "Claw arm motor · port 19"])
        self.assertIn(("Left drive · port 4", "warning", "Powered, near zero RPM"), rows)
        self.assertIn(("Claw distance · VL53L0X", "ok", "No target in range"), rows)
        self.assertIn(("Claw piston · ADI B", "info", "Extend command"), rows)

    def test_stale_and_older_firmware(self):
        rows = component_rows(parse_sample(frame(self.payload)), True, "SSS", True)
        self.assertTrue(all(level == "info" and value == "Stale" for _, level, value in rows))
        rows = component_rows(None, False, "CGF", True)
        self.assertIn(("Horizontal tracker", "fault", "No signal"), rows)
        self.assertIn(("Claw arm motor", "info", "No data"), rows)

    def test_optional_distance_and_field_autonomous(self):
        payload = self.payload.replace("|O|", "|X|")
        rows = component_rows(parse_sample(frame(payload)), False, "UUU", False)
        self.assertIn(("Claw distance · VL53L0X", "info", "Disabled in planner"), rows)
        rows = component_rows(parse_sample(frame(payload.replace("|P|", "|A|"))), False, "UUU", False)
        self.assertIn(("Claw distance · VL53L0X", "fault", "No ESP32 link"), rows)

    def test_incomplete_or_corrupted_frames(self):
        self.assertIsNone(parse_sample(frame(self.payload).replace("19X", "19G")))
        for bad in ("", self.payload[:-1], self.payload.replace("4R", "3R"), self.payload.replace("GFGG", "GGG")):
            self.assertIsNone(parse_sample(frame(bad)))

    # The newer firmware adds one distance code per VL53L0X and a temperature per motor.
    full = payload + "|GOF|40;47#58#33#31#-1"

    def test_shows_every_motor_temperature_and_all_three_distance_sensors(self):
        rows = component_rows(parse_sample(frame(self.full)), False, "UUU", True)
        self.assertIn(("Left drive · port 3", "ok", "Turning · 40°C"), rows)
        self.assertIn(("Left drive · port 4", "warning", "Powered, near zero RPM · 47°C"), rows)
        self.assertIn(("Right drive · port 8", "fault", "Over temperature · 58°C"), rows)
        self.assertIn(("Claw arm motor · port 19", "fault", "No motor response"), rows)   # no temperature
        self.assertIn(("Distance sensor 1 · VL53L0X", "ok", "Target detected"), rows)
        self.assertIn(("Distance sensor 2 · VL53L0X", "ok", "No target in range"), rows)
        self.assertIn(("Distance sensor 3 · VL53L0X", "fault", "Sensor missing"), rows)

    def test_a_warm_running_motor_warns_but_a_cool_one_does_not(self):
        rows = component_rows(parse_sample(frame(self.full.replace("40;47", "44;45"))), False, "UUU", True)
        self.assertIn(("Left drive · port 3", "ok", "Turning · 44°C"), rows)
        self.assertIn(("Left drive · port 4", "warning", "Powered, near zero RPM · 45°C"), rows)

    def test_temperatures_must_match_the_motors(self):
        self.assertIsNone(parse_sample(frame(self.payload + "|GOF|40;47#58#33#31")))   # one motor short
        self.assertIsNone(parse_sample(frame(self.payload + "|GOZ|40;47#58#33#31#-1")))  # bad sensor code
