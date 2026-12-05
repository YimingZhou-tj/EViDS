import contextlib
import io
import json
import os
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from run_archive import create_run_root
from run_carla_carsim import run_full_cosim
from run_cosim import main as run_diagnostic
from run_discovery import file_hash
from tests.test_full_cosim import FakeBridge


class ArchiveSolver:
    """用离散的毫秒步推进非零起点，模拟 CarSim 生成的一组原生文件。"""

    early_stop = None
    partial_steps = None
    instances = []

    def __init__(self, solver_dll, imports, outputs):
        self.time = SimpleNamespace(value=5.0)
        self.steps = 0
        self.outputs = outputs
        self.number = len(self.instances) + 1
        self.instances.append(self)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        for keyword, path in self.paths.items():
            if keyword == "ERDFILE":
                path.write_text(json.dumps({"VsChannelGroup": {}, "run": self.number}))
                path.with_suffix(".vsb").write_bytes(str(self.number).encode("ascii"))
            elif keyword != "INPUT":
                path.write_text("CarSim 2019.1\n", encoding="utf-8")

    def read_model(self, simfile):
        lines = Path(simfile).read_text(encoding="utf-8").splitlines()
        self.paths = {key: Path(value) for key, value in (line.split(" ", 1) for line in lines[1:-1])}
        return self.time.value

    def activate_imports(self):
        pass

    def bind_interface(self):
        pass

    def initialize(self, start):
        self.time.value = start

    def read_state(self):
        return {name: float(self.steps) for name in self.outputs}

    def integrate_steps(self, controls, count):
        completed = count if self.steps == 0 or self.partial_steps is None else self.partial_steps
        self.steps += completed
        self.time.value = 5.0 + self.steps / 1000
        return self.read_state(), completed

    def should_stop(self):
        return self.early_stop is not None and self.steps >= self.early_stop


class RunArchiveTests(unittest.TestCase):
    def setUp(self):
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        self.root = Path(work.name)
        self.case = self.root / "Run_test"
        self.case.mkdir()
        self.run_all = self.case / "Run_all.par"
        self.run_all.write_bytes(b"PARSFILE\r\ntstep 0.001\r\nEXPORT Xo\r\nEND\r\n")
        self.simfile = self.root / "source.sim"
        self.simfile.write_text("SIMFILE\nINPUT {}\nEND\n".format(self.run_all), encoding="utf-8")
        self.config_path = self.root / "full_cosim_config.json"
        template = Path(__file__).resolve().parents[1] / "full_cosim_config.example.json"
        config = json.loads(template.read_text(encoding="utf-8"))
        solver = self.root / "dummy.dll"
        solver.touch()
        config["run_source"].update(carsim_simfile=str(self.simfile), solver_dll=str(solver))
        config["timing"].update(
            duration_s=0.020, control_step_s=0.004, road_step_s=0.004,
            carla_step_s=0.004, record_step_s=0.004,
        )
        self.config_path.write_text(json.dumps(config), encoding="utf-8")
        ArchiveSolver.early_stop = ArchiveSolver.partial_steps = None
        ArchiveSolver.instances = []
        adapter = mock.patch("run_carla_carsim.VehicleSimAdapter", ArchiveSolver)
        runtime = mock.patch("run_carla_carsim.validate_runtime")
        adapter.start()
        runtime.start()
        self.addCleanup(adapter.stop)
        self.addCleanup(runtime.stop)

    def run_case(self, duration=0.006, publish=False):
        return run_full_cosim(
            str(self.config_path), duration_override=duration,
            bridge_factory=FakeBridge, publish_to_carsim=publish,
        )

    def manifest(self, summary):
        return json.loads((Path(summary["run_directory"]) / "runtime" / "run_manifest.json").read_text(encoding="utf-8"))

    def test_nonzero_start_and_final_solver_time_between_record_samples(self):
        summary = self.run_case()
        self.assertEqual(summary["solver_start_time_s"], 5.0)
        self.assertAlmostEqual(summary["solver_end_time_s"], 5.006)
        self.assertAlmostEqual(summary["actual_duration_s"], 0.006)
        self.assertEqual(summary["stop_reason"], "requested_duration")
        self.assertTrue(summary["completed_requested_duration"])
        self.assertEqual(summary["records"], 1)
        self.assertEqual(summary["solver_steps"], 6)
        self.assertAlmostEqual(summary["real_time_factor"], summary["actual_duration_s"] / summary["wall_elapsed_s"])
        csv_lines = Path(summary["output_csv"]).read_text(encoding="utf-8").splitlines()
        self.assertAlmostEqual(float(csv_lines[-1].split(",")[0]), 5.004)

    def test_solver_stop_is_success_with_shorter_actual_duration(self):
        ArchiveSolver.early_stop = 4
        summary = self.run_case()
        self.assertEqual(summary["status"], "success")
        self.assertEqual(summary["stop_reason"], "solver_stop_condition")
        self.assertFalse(summary["completed_requested_duration"])
        self.assertAlmostEqual(summary["actual_duration_s"], 0.004)

    def test_partial_batch_counts_returned_steps_including_probe(self):
        for partial in (0, 2):
            with self.subTest(partial=partial):
                ArchiveSolver.partial_steps = partial
                summary = self.run_case()
                self.assertEqual(summary["status"], "success")
                self.assertEqual(summary["stop_reason"], "partial_integration")
                self.assertFalse(summary["completed_requested_duration"])
                self.assertEqual(summary["solver_steps"], 1 + partial)
                self.assertAlmostEqual(summary["actual_duration_s"], (1 + partial) / 1000)

    def test_archives_keep_distinct_native_files_and_source_case(self):
        before = {path: path.read_bytes() for path in (self.simfile, self.run_all, self.config_path)}
        first, second = self.run_case(), self.run_case()
        self.assertNotEqual(first["run_id"], second["run_id"])
        for index, summary in enumerate((first, second), 1):
            root = Path(summary["run_directory"])
            self.assertTrue(summary["run_id"].isascii())
            self.assertEqual((root / "outputs" / "baseline.vsb").read_bytes(), str(index).encode())
            for path in ArchiveSolver.instances[index - 1].paths.values():
                self.assertEqual(os.path.commonpath((str(root), str(path))), str(root))
                self.assertTrue(path.is_file())
            self.assertEqual(self.manifest(summary)["run_all_sha256"], file_hash(root / "runtime" / "Run_all.par"))
        self.assertEqual({path: path.read_bytes() for path in before}, before)
        self.assertFalse((self.case / "LastRun.vs").exists())

    def test_manifest_records_override_snapshot_and_actual_metadata(self):
        summary = self.run_case()
        manifest = self.manifest(summary)
        self.assertEqual(manifest["schema_version"], 1)
        self.assertEqual(manifest["effective_config"]["timing"]["duration_s"], 0.006)
        self.assertEqual(manifest["cli_overrides"]["duration_s"], 0.006)
        snapshot = Path(summary["run_directory"]) / manifest["configuration_snapshot"]
        self.assertEqual(snapshot.read_bytes(), self.config_path.read_bytes())
        self.assertEqual(json.loads(snapshot.read_bytes())["timing"]["duration_s"], 0.020)
        self.assertEqual(manifest["run_summary"], summary)
        self.assertEqual(manifest["tools"]["carsim_version"], "2019.1")
        self.assertEqual(manifest["resolved_timing"]["steps_per_event"]["record"], 4)
        self.assertIn("commit", manifest["code"])
        self.assertIn("dirty", manifest["code"])

    def test_explicit_publish_uses_current_run_and_keeps_backup(self):
        old = self.case / "LastRun.vsb"
        old.write_bytes(b"previous")
        first = self.run_case()
        self.assertEqual(old.read_bytes(), b"previous")
        second = self.run_case(publish=True)
        publication = second["published_results"]
        self.assertEqual(old.read_bytes(), b"2")
        self.assertEqual((Path(publication["backup_dir"]) / old.name).read_bytes(), b"previous")
        self.assertEqual((Path(first["run_directory"]) / "outputs" / "baseline.vsb").read_bytes(), b"1")
        self.assertEqual(json.loads((self.case / "LastRun.vs").read_text())["run"], 2)

    def test_parallel_directory_allocation_is_unique(self):
        with ThreadPoolExecutor(max_workers=4) as executor:
            roots = list(executor.map(create_run_root, [self.config_path] * 8))
        self.assertEqual(len(set(roots)), 8)
        self.assertTrue(all(path.is_dir() and path.name.isascii() for path in roots))

    def test_default_carsim_diagnostic_archives_its_csv(self):
        def fake_run(config, simfile, output):
            Path(output).write_text("time_s\n0.001\n", encoding="utf-8")
            return {"status": "success", "output_csv": output}

        stdout = io.StringIO()
        with mock.patch("run_cosim.validate_runtime"), mock.patch(
            "run_cosim.run_simulation", side_effect=fake_run
        ), contextlib.redirect_stdout(stdout):
            self.assertEqual(run_diagnostic(["--config", str(self.config_path)]), 0)
        summary = json.loads(stdout.getvalue())
        root = Path(summary["run_directory"])
        self.assertTrue((root / "outputs" / "carsim_python_cosim.csv").is_file())
        self.assertEqual(self.manifest(summary)["route"], "carsim_diagnostic")


if __name__ == "__main__":
    unittest.main()
