import csv
import math
import os


class ResultRecorder:
    LEGACY_FIELDS = ["time_s", "steering_deg", "speed_mps", "x_m", "y_m", "yaw_rate_rad_s"]

    def __init__(self, import_names=None, output_names=None):
        self.import_names = list(import_names or [])
        self.output_names = list(output_names or [])
        self.fieldnames = (["time_s"] + ["cmd_" + name for name in self.import_names] + self.output_names) if (self.import_names or self.output_names) else list(self.LEGACY_FIELDS)
        self.rows = []

    def append_sample(self, time_s, controls, state):
        row = {"time_s": float(time_s)}
        row.update({"cmd_" + name: float(controls[name]) for name in self.import_names})
        row.update({name: float(state[name]) for name in self.output_names})
        if set(row) != set(self.fieldnames) or not all(math.isfinite(value) for value in row.values()):
            raise ValueError("recorded values must match configured finite fields")
        if self.rows and row["time_s"] <= self.rows[-1]["time_s"]:
            raise ValueError("time must be strictly increasing")
        self.rows.append(row)

    def append(self, time_s, steering_deg, speed_mps, x_m, y_m, yaw_rate_rad_s):
        values = [float(v) for v in (time_s, steering_deg, speed_mps, x_m, y_m, yaw_rate_rad_s)]
        if not all(math.isfinite(value) for value in values): raise ValueError("all recorded values must be finite")
        if self.rows and values[0] <= self.rows[-1]["time_s"]: raise ValueError("time must be strictly increasing")
        self.rows.append(dict(zip(self.LEGACY_FIELDS, values)))

    def write(self, path):
        output_path = os.path.abspath(path); os.makedirs(os.path.dirname(output_path), exist_ok=True)
        temporary_path = output_path + ".tmp"
        with open(temporary_path, "w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=self.fieldnames); writer.writeheader(); writer.writerows(self.rows); stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary_path, output_path)
