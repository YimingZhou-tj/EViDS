import csv
import os
import tempfile
import unittest

from recorder import ResultRecorder


class RecorderTests(unittest.TestCase):
    def test_dynamic_schema_records_configured_imports_and_outputs(self):
        recorder = ResultRecorder(["steering", "throttle"], ["speed", "yaw"])
        recorder.append_sample(0.01, {"steering": 1.0, "throttle": 0.2}, {"speed": 3.0, "yaw": 0.1})
        self.assertEqual(
            list(recorder.rows[0]),
            ["time_s", "cmd_steering", "cmd_throttle", "speed", "yaw"],
        )
    def test_writes_expected_schema_atomically(self):
        with tempfile.TemporaryDirectory() as root:
            path = os.path.join(root, "result.csv")
            recorder = ResultRecorder()
            recorder.append(0.0, 0.0, 10.0, 1.0, 2.0, 0.1)
            recorder.append(0.01, 0.2, 10.1, 1.1, 2.0, 0.11)
            recorder.write(path)
            with open(path, newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 2)
            self.assertEqual(
                list(rows[0]),
                [
                    "time_s",
                    "steering_deg",
                    "speed_mps",
                    "x_m",
                    "y_m",
                    "yaw_rate_rad_s",
                ],
            )
            self.assertFalse(os.path.exists(path + ".tmp"))

    def test_rejects_non_increasing_time(self):
        recorder = ResultRecorder()
        recorder.append(1.0, 0.0, 1.0, 0.0, 0.0, 0.0)
        with self.assertRaises(ValueError):
            recorder.append(1.0, 0.0, 1.0, 0.0, 0.0, 0.0)

    def test_rejects_non_finite_values(self):
        recorder = ResultRecorder()
        with self.assertRaises(ValueError):
            recorder.append(0.0, float("nan"), 1.0, 0.0, 0.0, 0.0)


if __name__ == "__main__":
    unittest.main()
