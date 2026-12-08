"""Exercise calibration source writes without changing the project's defaults."""

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tracking_calibration import parse_odometry, write_diameters


class TestTrackingCalibration(unittest.TestCase):
    def test_save_and_restore_only_selected_wheel(self):
        original = (
            b"constexpr float VERTICAL_WHEEL_DIAMETER = 2.0365; // active\r\n"
            b"constexpr float HORIZONTAL_WHEEL_DIAMETER = 2;\r\n"
            b"constexpr float PREVIOUS_VERTICAL_WHEEL_DIAMETER = 0;\r\n"
            b"constexpr float PREVIOUS_HORIZONTAL_WHEEL_DIAMETER = 0;\r\n"
        )
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / "main.cpp"
            source.write_bytes(original)
            write_diameters(source, 0, 2.10525, 2.0365)
            expected = original.replace(b"= 2.0365;", b"= 2.105250000f;").replace(
                b"PREVIOUS_VERTICAL_WHEEL_DIAMETER = 0;", b"PREVIOUS_VERTICAL_WHEEL_DIAMETER = 2.036500000f;"
            )
            self.assertEqual(source.read_bytes(), expected)
            write_diameters(source, 0, 2.0365, 0)
            self.assertEqual(source.read_bytes(), original.replace(b"= 2.0365;", b"= 2.036500000f;").replace(
                b"PREVIOUS_VERTICAL_WHEEL_DIAMETER = 0;", b"PREVIOUS_VERTICAL_WHEEL_DIAMETER = 0.000000000f;"
            ))

    def test_missing_previous_constant_leaves_source_intact(self):
        original = b"constexpr float HORIZONTAL_WHEEL_DIAMETER = 2;\n"
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / "main.cpp"
            source.write_bytes(original)
            with self.assertRaisesRegex(ValueError, "PREVIOUS_HORIZONTAL"):
                write_diameters(source, 1, 2.1, 2.0)
            self.assertEqual(source.read_bytes(), original)

    def test_blocker_and_legacy_firmware(self):
        telemetry = "42,10,0,0,0,0,60.73,690.56,1.08,-12.05,2.55"
        values = ",".join(["0"] * 14)
        blocker = "Finish or cancel the wheel or spin diagnostic on the brain."
        parsed = parse_odometry(f"{telemetry}|Choose a wheel.|{blocker}|{values},2|{values},0")
        self.assertEqual(parsed["blocker"], blocker)
        self.assertEqual(parsed["wheels"][0]["revision"], 2)
        legacy = parse_odometry(f"{telemetry}|Choose a wheel.|{values}|{values}")
        self.assertFalse(legacy["compatible"])
        self.assertIn("Upload the updated firmware", legacy["blocker"])
