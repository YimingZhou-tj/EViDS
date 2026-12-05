import datetime
import json
import os
import tempfile
import unittest
from unittest import mock

from result_publisher import PublishError, publish_results


def write_bytes(path, value):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as stream:
        stream.write(value)


class ResultPublisherTests(unittest.TestCase):
    def make_layout(self, root, with_existing=True):
        project = os.path.join(root, "project")
        runtime = os.path.join(project, "runtime")
        outputs = os.path.join(project, "outputs")
        run_dir = os.path.join(root, "CarSim_Data", "Results", "Run_test")
        os.makedirs(runtime)
        os.makedirs(outputs)
        os.makedirs(run_dir)

        run_all = os.path.join(runtime, "Run_all.par")
        result_vs = os.path.join(outputs, "baseline.vs")
        result_vsb = os.path.join(outputs, "baseline.vsb")
        source_run_all = os.path.join(run_dir, "Run_all.par")
        simfile = os.path.join(runtime, "baseline.sim")
        write_bytes(run_all, b"new run all")
        write_bytes(result_vs, b'{"VsChannelGroup":{"Input File":"baseline.vs"}}')
        write_bytes(result_vsb, b"new vsb")
        write_bytes(source_run_all, b"source run all")
        with open(simfile, "w", encoding="utf-8") as stream:
            stream.write("SIMFILE\n")
            stream.write("INPUT {}\n".format(run_all))
            stream.write("ERDFILE {}\n".format(result_vs))
            stream.write("END\n")

        if with_existing:
            write_bytes(os.path.join(run_dir, "LastRun_all.par"), b"old run all")
            write_bytes(os.path.join(run_dir, "LastRun.vs"), b"old vs")
            write_bytes(os.path.join(run_dir, "LastRun.vsb"), b"old vsb")
        return simfile, source_run_all, run_dir

    def test_backs_up_and_publishes_only_current_run_files(self):
        with tempfile.TemporaryDirectory() as root:
            simfile, source_run_all, run_dir = self.make_layout(root)
            manifest = publish_results(
                simfile,
                source_run_all,
                "Run_test",
                now=datetime.datetime(2026, 9, 26, 16, 30, 45, 123456),
            )

            expected = {
                "LastRun_all.par": (b"new run all", b"old run all"),
                "LastRun.vs": (b"new vs", b"old vs"),
                "LastRun.vsb": (b"new vsb", b"old vsb"),
            }
            for name, (new_value, old_value) in expected.items():
                with open(os.path.join(run_dir, name), "rb") as stream:
                    published_value = stream.read()
                    if name != "LastRun.vs":
                        self.assertEqual(published_value, new_value)
                with open(os.path.join(manifest["backup_dir"], name), "rb") as stream:
                    self.assertEqual(stream.read(), old_value)
            with open(os.path.join(run_dir, "LastRun.vs"), encoding="utf-8") as stream:
                header = json.load(stream)
            self.assertEqual(
                header["VsChannelGroup"]["Input File"],
                r"Results\Run_test\LastRun.vs",
            )
            self.assertEqual(manifest["run_results_dir"], os.path.abspath(run_dir))

    def test_first_publish_succeeds_with_empty_backup(self):
        with tempfile.TemporaryDirectory() as root:
            simfile, source_run_all, run_dir = self.make_layout(
                root, with_existing=False
            )
            manifest = publish_results(simfile, source_run_all, "Run_test")
            self.assertEqual(os.listdir(manifest["backup_dir"]), [])
            self.assertTrue(os.path.isfile(os.path.join(run_dir, "LastRun.vsb")))

    def test_rejects_run_uuid_mismatch(self):
        with tempfile.TemporaryDirectory() as root:
            simfile, source_run_all, _run_dir = self.make_layout(root)
            with self.assertRaisesRegex(PublishError, "baseline_uuid"):
                publish_results(simfile, source_run_all, "Run_other")

    def test_missing_vsb_does_not_change_existing_results(self):
        with tempfile.TemporaryDirectory() as root:
            simfile, source_run_all, run_dir = self.make_layout(root)
            os.remove(os.path.join(root, "project", "outputs", "baseline.vsb"))
            with self.assertRaisesRegex(PublishError, "baseline.vsb"):
                publish_results(simfile, source_run_all, "Run_test")
            with open(os.path.join(run_dir, "LastRun.vs"), "rb") as stream:
                self.assertEqual(stream.read(), b"old vs")

    def test_replace_failure_restores_all_original_results(self):
        with tempfile.TemporaryDirectory() as root:
            simfile, source_run_all, run_dir = self.make_layout(root)
            real_replace = os.replace
            calls = {"count": 0}

            def fail_second_publish(source, target):
                if ".python_publish_" in source:
                    calls["count"] += 1
                    if calls["count"] == 2:
                        raise OSError("injected replace failure")
                return real_replace(source, target)

            with mock.patch("result_publisher.os.replace", side_effect=fail_second_publish):
                with self.assertRaisesRegex(PublishError, "injected replace failure"):
                    publish_results(simfile, source_run_all, "Run_test")

            for name, old_value in {
                "LastRun_all.par": b"old run all",
                "LastRun.vs": b"old vs",
                "LastRun.vsb": b"old vsb",
            }.items():
                with open(os.path.join(run_dir, name), "rb") as stream:
                    self.assertEqual(stream.read(), old_value)


if __name__ == "__main__":
    unittest.main()
