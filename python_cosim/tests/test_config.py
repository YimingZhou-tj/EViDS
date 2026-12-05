import json
import os
import tempfile
import unittest

from cosim_config import ConfigError, load_config, validate_runtime


class ConfigTests(unittest.TestCase):
    def _write_valid_config(self, root):
        solver = os.path.join(root, "carsim_64.dll")
        run_all = os.path.join(root, "Run_all.par")
        open(solver, "wb").close()
        open(run_all, "w", encoding="utf-8").close()
        config_path = os.path.join(root, "config.json")
        with open(config_path, "w", encoding="utf-8") as stream:
            json.dump(
                {
                    "required_python_env": "Carla9.15_env1",
                    "solver_dll": solver,
                    "source_run_all": run_all,
                    "baseline_uuid": "Run_fixture",
                    "duration_s": 2.0,
                    "steering_amplitude_deg": 5.0,
                    "steering_frequency_hz": 0.5,
                    "signals": {
                        "steering_import": "IMP_STEER_SW",
                        "speed": "V",
                        "x": "XCG_TM",
                        "y": "YCG_TM",
                        "yaw_rate": "AV_Y",
                    },
                },
                stream,
            )
        return config_path

    def test_loads_paths_controller_and_signals(self):
        with tempfile.TemporaryDirectory() as root:
            config = load_config(self._write_valid_config(root))

            self.assertEqual(config.required_python_env, "Carla9.15_env1")
            self.assertEqual(config.duration_s, 2.0)
            self.assertEqual(config.signals["steering_import"], "IMP_STEER_SW")
            self.assertTrue(os.path.isabs(config.solver_dll))
            with self.assertRaises(TypeError):
                config.signals["speed"] = "BROKEN"

    def test_rejects_missing_config(self):
        with self.assertRaisesRegex(ConfigError, "Configuration file"):
            load_config("missing-config.json")

    def test_rejects_missing_solver(self):
        with tempfile.TemporaryDirectory() as root:
            config_path = self._write_valid_config(root)
            os.remove(os.path.join(root, "carsim_64.dll"))
            with self.assertRaisesRegex(ConfigError, "solver_dll"):
                load_config(config_path)

    def test_runtime_requires_named_64_bit_environment(self):
        with self.assertRaisesRegex(ConfigError, "Carla9.15_env1"):
            validate_runtime("C:/Python/python.exe", 64, "Carla9.15_env1")
        with self.assertRaisesRegex(ConfigError, "64-bit"):
            validate_runtime(
                "C:/Users/user/anaconda3/envs/Carla9.15_env1/python.exe",
                32,
                "Carla9.15_env1",
            )

    def test_standalone_template_uses_carsim_2019_paths_and_forward_speed_keyword(self):
        project_config = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config.example.json"
        )
        with open(project_config, encoding="utf-8") as stream:
            config = json.load(stream)
        self.assertEqual(config["required_python_env"], "carla_env")
        self.assertTrue(config["run_source"]["carsim_simfile"].endswith(".sim"))
        self.assertTrue(config["run_source"]["solver_dll"].endswith("carsim_64.dll"))
        self.assertEqual(config["outputs"]["speed_mps"]["carsim_name"], "VXZ_FWD")


if __name__ == "__main__":
    unittest.main()
