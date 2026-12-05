import hashlib
import json
import os
import tempfile
import unittest

from cosim_config import load_config
from prepare_run import prepare_run
from prepare_run import _copy_run_all


def file_hash(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        digest.update(stream.read())
    return digest.hexdigest()


class PrepareRunTests(unittest.TestCase):
    def test_strips_simulink_external_io_only_from_runtime_copy(self):
        with tempfile.TemporaryDirectory() as root:
            source = os.path.join(root, "source.par")
            destination = os.path.join(root, "runtime.par")
            content = "PARSFILE\nIMPORT IMP_A Replace 0\nEXPORT Xo\nPORTS_IMP 1,1\nPORTS_EXP 1,1\nEND\n"
            with open(source, "w", encoding="utf-8") as stream:
                stream.write(content)
            _copy_run_all(source, destination, strip_external_io=True)
            with open(source, "r", encoding="utf-8") as stream:
                self.assertEqual(stream.read(), content)
            with open(destination, "r", encoding="utf-8") as stream:
                runtime = stream.read()
            self.assertNotIn("IMPORT", runtime)
            self.assertNotIn("EXPORT", runtime)
            self.assertIn("PARSFILE", runtime)

    def test_strip_is_idempotent_when_carsim_source_is_already_clean(self):
        with tempfile.TemporaryDirectory() as root:
            source = os.path.join(root, "source.par")
            first = os.path.join(root, "first.par")
            second = os.path.join(root, "second.par")
            with open(source, "w", encoding="utf-8") as stream:
                stream.write("PARSFILE\nIMPORT IMP_A Replace 0\nEXPORT Xo\nEND\n")
            self.assertEqual(_copy_run_all(source, first, strip_external_io=True), 2)
            self.assertEqual(_copy_run_all(first, second, strip_external_io=True), 0)
            with open(first, "r", encoding="utf-8") as left, open(
                second, "r", encoding="utf-8"
            ) as right:
                self.assertEqual(left.read(), right.read())

    def test_copies_source_and_keeps_all_outputs_inside_project(self):
        with tempfile.TemporaryDirectory() as root:
            source = os.path.join(root, "source.par")
            solver = os.path.join(root, "carsim_64.dll")
            open(solver, "wb").close()
            with open(source, "wb") as stream:
                stream.write(b"PARSFILE\r\nEND\r\n")
            before = file_hash(source)
            config_path = os.path.join(root, "config.json")
            with open(config_path, "w", encoding="utf-8") as stream:
                json.dump(
                    {
                        "required_python_env": "Carla9.15_env1",
                        "solver_dll": solver,
                        "source_run_all": source,
                        "baseline_uuid": "Run_test",
                        "duration_s": 1,
                        "steering_amplitude_deg": 1,
                        "steering_frequency_hz": 1,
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

            simfile = prepare_run(load_config(config_path), root)

            copied = os.path.join(root, "runtime", "Run_all.par")
            self.assertEqual(file_hash(source), before)
            self.assertEqual(file_hash(copied), before)
            with open(simfile, "r", encoding="utf-8") as stream:
                lines = [line.strip() for line in stream if line.strip()]
            self.assertEqual(lines[0], "SIMFILE")
            self.assertEqual(lines[-1], "END")
            for line in lines[1:-1]:
                _, path = line.split(" ", 1)
                self.assertTrue(os.path.isabs(path))
                self.assertEqual(os.path.commonpath([root, path]), root)


if __name__ == "__main__":
    unittest.main()
