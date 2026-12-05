import csv
import io
import json
import os
import tempfile
import unittest
from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest import mock

from carsim_adapter import AdapterError, CarSimSample
from run_cosim import main, run_simulation


class FakeAdapter:
    instances = []
    fail_on_step = False
    start_time = 0.0
    stop_at = 0.03

    def __init__(self, solver_dll, signals):
        self.solver_dll = solver_dll
        self.signals = signals
        self.time = 0.0
        self.terminated = False
        self.commands = []
        FakeAdapter.instances.append(self)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.terminated = True

    def read_model(self, _simfile):
        return self.start_time

    def activate_steering_import(self):
        pass

    def bind_signals(self):
        pass

    def initialize(self, start_time):
        self.time = start_time

    def should_stop(self):
        return self.time >= self.stop_at

    def step(self, command):
        if self.fail_on_step:
            raise AdapterError("injected step failure")
        self.commands.append(command)
        self.time += 0.01
        return CarSimSample(self.time, 10.0, self.time, 0.0, 0.1)


class RunCosimTests(unittest.TestCase):
    def setUp(self):
        FakeAdapter.instances = []
        FakeAdapter.fail_on_step = False
        FakeAdapter.start_time = 0.0
        FakeAdapter.stop_at = 0.03
        self.config = SimpleNamespace(
            required_python_env="Carla9.15_env1",
            solver_dll="fake.dll",
            signals={"steering_import": "IMP_STEER_SW"},
            duration_s=1.0,
            steering_amplitude_deg=8.0,
            steering_frequency_hz=0.25,
            source_run_all="source.par",
            baseline_uuid="Run_test",
        )

    def test_runs_until_solver_stop_and_writes_csv(self):
        with tempfile.TemporaryDirectory() as root:
            simfile = os.path.join(root, "run.sim")
            output = os.path.join(root, "result.csv")
            open(simfile, "w", encoding="utf-8").close()
            summary = run_simulation(
                self.config, simfile, output, adapter_factory=FakeAdapter
            )
            with open(output, newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))

        self.assertEqual(len(rows), 3)
        self.assertEqual(summary["samples"], 3)
        self.assertTrue(FakeAdapter.instances[0].terminated)
        self.assertGreater(max(FakeAdapter.instances[0].commands), 0.0)

    def test_error_terminates_and_does_not_publish_csv(self):
        FakeAdapter.fail_on_step = True
        with tempfile.TemporaryDirectory() as root:
            simfile = os.path.join(root, "run.sim")
            output = os.path.join(root, "result.csv")
            open(simfile, "w", encoding="utf-8").close()
            with self.assertRaisesRegex(AdapterError, "injected"):
                run_simulation(
                    self.config, simfile, output, adapter_factory=FakeAdapter
                )
            self.assertFalse(os.path.exists(output))
        self.assertTrue(FakeAdapter.instances[0].terminated)

    def test_duration_is_elapsed_time_when_solver_starts_nonzero(self):
        FakeAdapter.start_time = 5.0
        FakeAdapter.stop_at = 10.0
        self.config.duration_s = 0.02
        with tempfile.TemporaryDirectory() as root:
            simfile = os.path.join(root, "run.sim")
            output = os.path.join(root, "result.csv")
            open(simfile, "w", encoding="utf-8").close()
            summary = run_simulation(
                self.config, simfile, output, adapter_factory=FakeAdapter
            )
        self.assertAlmostEqual(summary["end_time_s"], 5.02, places=9)

    def test_main_publishes_successful_result_and_reports_manifest(self):
        with tempfile.TemporaryDirectory() as root:
            config_path = os.path.join(root, "config.json")
            simfile = os.path.join(root, "runtime", "baseline.sim")
            output = os.path.join(root, "outputs", "result.csv")
            animator_result = {
                "run_results_dir": os.path.join(root, "Run_test"),
                "backup_dir": os.path.join(root, "Run_test", "backup"),
            }
            buffer = io.StringIO()
            with mock.patch("run_cosim.load_config", return_value=self.config), mock.patch(
                "run_cosim.validate_runtime"
            ), mock.patch(
                "run_cosim.run_simulation", return_value={"status": "success"}
            ), mock.patch(
                "run_cosim.publish_results", return_value=animator_result
            ) as publisher, redirect_stdout(buffer):
                exit_code = main(
                    [
                        "--config",
                        config_path,
                        "--simfile",
                        simfile,
                        "--output",
                        output,
                        "--publish-results",
                    ]
                )

            payload = json.loads(buffer.getvalue())
            self.assertEqual(exit_code, 0)
            self.assertEqual(payload["published_results"], animator_result)
            publisher.assert_called_once_with(
                simfile=os.path.abspath(simfile),
                source_run_all=self.config.source_run_all,
                baseline_uuid=self.config.baseline_uuid,
            )


if __name__ == "__main__":
    unittest.main()
