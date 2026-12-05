import json
import os
import unittest

from carsim_adapter import VehicleSimAdapter
from cosim_config import load_config
from prepare_run import prepare_run
from run_carla_carsim import run_full_cosim
from run_discovery import resolve_runtime_config


class FakeBridge:
    last_instance = None

    def __init__(self, config, output_root):
        self.config = config
        self.output_root = output_root
        self.lanes = {"center": [], "left": [], "right": []}
        self.sync_count = 0
        self.surface_count = 0
        FakeBridge.last_instance = self

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        return False

    def connect(self, initial_state):
        self.initial_state = dict(initial_state)
        return self

    def sample_surface(self, state):
        self.surface_count += 1
        result = {}
        for wheel in ("l1", "r1", "l2", "r2"):
            result["road_z_" + wheel] = 0.0
            result["mu_x_" + wheel] = 1.0
            result["mu_y_" + wheel] = 1.0
        return result

    def sync(self, time_s, state, surface_values):
        self.sync_count += 1
        return self.sync_count


class FullCosimConfigTests(unittest.TestCase):
    def test_release_template_uses_runtime_periods_and_baseline_surface(self):
        project = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        path = os.path.join(project, "full_cosim_config.example.json")
        with open(path, encoding="utf-8") as stream:
            raw = json.load(stream)
        self.assertEqual(raw["timing"]["road_step_s"], 0.001)
        self.assertEqual(raw["timing"]["carla_step_s"], 0.05)
        self.assertNotIn("step_s", raw["carla"])
        self.assertEqual(raw["carla"]["surface"]["mode"], "baseline_no_props")
        self.assertFalse(raw["carla"]["surface"]["clear_existing_mounds"])
        self.assertFalse(raw["carla"]["surface"]["clear_existing_target_props"])
        self.assertFalse(raw["carla"]["sensors"]["semantic"])
        self.assertFalse(raw["carla"]["sensors"]["depth"])
        self.assertFalse(raw["carla"]["sensors"]["stereo_rgb"])
        self.assertFalse(raw["carla"]["sensors"]["lidar"])


@unittest.skipUnless(
    os.environ.get("CARSIM_INTEGRATION") == "1",
    "set CARSIM_INTEGRATION=1 to run the real solver",
)
class FullCosimIntegrationTests(unittest.TestCase):
    def _config(self):
        project = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        path = os.path.join(project, "full_cosim_config.json")
        config = load_config(path)
        simfile = prepare_run(config, project)
        config, _manifest = resolve_runtime_config(
            config, os.path.join(project, "runtime", "run_manifest.json")
        )
        return project, path, config, simfile

    def test_real_carsim_binds_12_road_inputs_and_51_outputs(self):
        _project, _path, config, simfile = self._config()
        controls = {
            name: (0.0 if name == "steering" or name.startswith("road_z_") else 1.0)
            for name in config.imports
        }
        with VehicleSimAdapter(
            config.solver_dll, imports=config.imports, outputs=config.outputs
        ) as adapter:
            start = adapter.read_model(simfile)
            adapter.activate_imports()
            adapter.bind_interface()
            adapter.initialize(start)
            state, completed = adapter.integrate_steps(controls, 10)
        self.assertEqual(len(config.imports), 12)
        self.assertEqual(len(config.outputs), 51)
        self.assertEqual(completed, 10)
        self.assertGreater(state["x_m"], -1.0e9)
        self.assertIn("tire_x_l1", state)

    def test_full_runner_batches_solver_with_fake_carla(self):
        _project, path, _config, _simfile = self._config()
        summary = run_full_cosim(path, duration_override=0.05, bridge_factory=FakeBridge)
        self.assertEqual(summary["status"], "success")
        self.assertEqual(summary["solver_steps"], 50)
        self.assertLess(summary["carla_ticks"], summary["solver_steps"])
        self.assertEqual(FakeBridge.last_instance.sync_count, 1)
        self.assertEqual(FakeBridge.last_instance.config["step_s"], 0.05)
        self.assertIsNone(summary["published_results"])

if __name__ == "__main__":
    unittest.main()
