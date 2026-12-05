import csv
import ctypes
import math
import os
import sys
import tempfile
import unittest
from dataclasses import replace

from cosim_config import load_config, validate_runtime
from carsim_adapter import VehicleSimAdapter
from prepare_run import prepare_run
from run_cosim import run_simulation
from run_discovery import resolve_runtime_config


@unittest.skipUnless(
    os.environ.get("CARSIM_INTEGRATION") == "1",
    "set CARSIM_INTEGRATION=1 to run the real solver",
)
class RealCarSimIntegrationTests(unittest.TestCase):
    def _project_config_and_simfile(self):
        project = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        config = load_config(os.path.join(project, "config.json"))
        validate_runtime(
            sys.executable,
            ctypes.sizeof(ctypes.c_void_p) * 8,
            config.required_python_env,
        )
        simfile = prepare_run(config, project)
        config, _manifest = resolve_runtime_config(
            config, os.path.join(project, "runtime", "run_manifest.json")
        )
        return project, config, simfile

    def test_real_solver_advances_and_writes_dynamic_state(self):
        project, config, simfile = self._project_config_and_simfile()
        config = replace(config, duration_s=0.20)
        with tempfile.TemporaryDirectory(dir=os.path.join(project, "outputs")) as root:
            output = os.path.join(root, "smoke.csv")
            summary = run_simulation(config, simfile, output)
            with open(output, newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))

        times = [float(row["time_s"]) for row in rows]
        steering = [float(row["cmd_steering"]) for row in rows]
        speed = [float(row["speed_mps"]) for row in rows]
        x_position = [float(row["x_m"]) for row in rows]
        self.assertGreater(len(rows), 1)
        self.assertTrue(all(right > left for left, right in zip(times, times[1:])))
        self.assertGreater(max(steering) - min(steering), 0.01)
        self.assertTrue(max(speed) > min(speed) or max(x_position) > min(x_position))
        self.assertEqual(summary["samples"], len(rows))

    def test_degree_command_matches_real_carsim_steering_pointer(self):
        _project, config, simfile = self._project_config_and_simfile()
        with VehicleSimAdapter(config.solver_dll, config.signals) as adapter:
            start = adapter.read_model(simfile)
            adapter.activate_steering_import()
            adapter.bind_signals()
            applied_steering = adapter.dll.vs_get_var_ptr(b"STEER_SW")
            self.assertTrue(applied_steering)
            adapter.initialize(start)
            for _ in range(10):
                adapter.step(8.0)
            self.assertAlmostEqual(
                math.degrees(adapter.pointers["steering_import"].contents.value),
                8.0,
                places=9,
            )
            self.assertAlmostEqual(
                math.degrees(applied_steering.contents.value), 8.0, places=9
            )


if __name__ == "__main__":
    unittest.main()
