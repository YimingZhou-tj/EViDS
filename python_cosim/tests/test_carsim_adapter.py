import ctypes
import math
import os
import tempfile
import unittest

from carsim_adapter import AdapterError, VehicleSimAdapter


class FakeFunction:
    def __init__(self, name, implementation, calls):
        self.name = name
        self.implementation = implementation
        self.calls = calls
        self.argtypes = None
        self.restype = None

    def __call__(self, *args):
        self.calls.append((self.name, args))
        return self.implementation(*args)


class FakeDll:
    def __init__(self):
        self.calls = []
        self.values = {
            b"IMP_STEER_SW": ctypes.c_double(0.0),
            b"V": ctypes.c_double(10.0),
            b"XCG_TM": ctypes.c_double(1.0),
            b"YCG_TM": ctypes.c_double(2.0),
            b"AV_Y": ctypes.c_double(0.1),
        }
        self.error = 0
        self.error_on_integrate = False
        self.error_on_terminate = False
        self.stop = 0
        self.vs_setdef_and_read = FakeFunction(
            "vs_setdef_and_read", lambda *_: 0.0, self.calls
        )
        self.vs_statement = FakeFunction("vs_statement", lambda *_: 0, self.calls)
        self.vs_get_var_ptr = FakeFunction(
            "vs_get_var_ptr", self._get_pointer, self.calls
        )
        self.vs_initialize = FakeFunction("vs_initialize", lambda *_: None, self.calls)
        self.vs_integrate = FakeFunction("vs_integrate", self._integrate, self.calls)
        self.vs_stop_run = FakeFunction("vs_stop_run", lambda: self.stop, self.calls)
        self.vs_error_occurred = FakeFunction(
            "vs_error_occurred", lambda: self.error, self.calls
        )
        self.vs_terminate_run = FakeFunction(
            "vs_terminate_run", self._terminate, self.calls
        )
        self.vs_free_all = FakeFunction("vs_free_all", lambda: None, self.calls)

    def _get_pointer(self, keyword):
        value = self.values.get(keyword)
        return ctypes.pointer(value) if value is not None else None

    def _integrate(self, time_pointer, _callback):
        if self.error_on_integrate:
            self.error = 1
        self.values[b"XCG_TM"].value += 0.1
        time_pointer._obj.value += 0.01
        return self.stop

    def _terminate(self, _time):
        if self.error_on_terminate:
            self.error = 9


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.fake = FakeDll()
        self.signals = {
            "steering_import": "IMP_STEER_SW",
            "speed": "V",
            "x": "XCG_TM",
            "y": "YCG_TM",
            "yaw_rate": "AV_Y",
        }

    def _adapter(self):
        return VehicleSimAdapter(
            "fake-carsim.dll", self.signals, dll_loader=lambda _: self.fake
        )

    def test_lifecycle_writes_steering_before_integrating(self):
        with tempfile.TemporaryDirectory() as root:
            simfile = os.path.join(root, "baseline.sim")
            open(simfile, "w", encoding="utf-8").close()
            adapter = self._adapter()
            adapter.load()
            start_time = adapter.read_model(simfile)
            adapter.activate_steering_import()
            adapter.bind_signals()
            adapter.initialize(start_time)
            sample = adapter.step(3.0)
            adapter.terminate()

        call_names = [name for name, _ in self.fake.calls]
        self.assertLess(
            call_names.index("vs_setdef_and_read"), call_names.index("vs_statement")
        )
        statement = next(args for name, args in self.fake.calls if name == "vs_statement")
        self.assertEqual(statement, (b"IMPORT", b"IMP_STEER_SW VS_REPLACE 0", 1))
        self.assertAlmostEqual(
            self.fake.values[b"IMP_STEER_SW"].value, math.radians(3.0)
        )
        self.assertAlmostEqual(sample.time_s, 0.01)
        self.assertAlmostEqual(sample.x_m, 1.1)
        self.assertEqual(call_names.count("vs_terminate_run"), 1)

    def test_read_model_supplies_live_external_callbacks(self):
        adapter = self._adapter()
        adapter.load()
        adapter.read_model(__file__)
        call = next(args for name, args in self.fake.calls if name == "vs_setdef_and_read")
        self.assertIsNotNone(call[1])
        self.assertIsNotNone(call[2])
        call[1]()
        self.assertEqual(call[2](b"UNKNOWN", b""), 0)
        self.assertIs(call[1], adapter._external_setdef_callback)
        self.assertIs(call[2], adapter._external_scan_callback)

    def test_missing_signal_is_fatal(self):
        self.fake.values.pop(b"AV_Y")
        adapter = self._adapter()
        adapter.load()
        adapter.read_model(__file__)
        adapter.activate_steering_import()
        with self.assertRaisesRegex(AdapterError, "AV_Y"):
            adapter.bind_signals()

    def test_context_manager_terminates_after_step_error(self):
        self.fake.error_on_integrate = True
        adapter = self._adapter()
        with self.assertRaisesRegex(AdapterError, "integration"):
            with adapter:
                adapter.read_model(__file__)
                adapter.activate_steering_import()
                adapter.bind_signals()
                adapter.initialize(0.0)
                adapter.step(0.0)
        names = [name for name, _ in self.fake.calls]
        self.assertEqual(names.count("vs_terminate_run"), 1)

    def test_integrate_steps_updates_pointer_once_and_advances_batch(self):
        adapter = self._adapter()
        with adapter:
            adapter.read_model(__file__)
            adapter.activate_steering_import()
            adapter.bind_signals()
            adapter.initialize(0.0)
            state, completed = adapter.integrate_steps({"steering": 5.0}, 5)
        self.assertEqual(completed, 5)
        self.assertAlmostEqual(adapter.time.value, 0.05)
        self.assertAlmostEqual(state["x_m"], 1.5)
        self.assertAlmostEqual(self.fake.values[b"IMP_STEER_SW"].value, math.radians(5.0))

    def test_existing_carsim_import_can_skip_redeclaration(self):
        imports = {"steering": {"carsim_name": "IMP_STEER_SW", "activate": False}}
        outputs = {"x_m": {"carsim_name": "XCG_TM"}}
        adapter = VehicleSimAdapter(
            "fake-carsim.dll", imports=imports, outputs=outputs, dll_loader=lambda _: self.fake
        )
        with adapter:
            adapter.read_model(__file__)
            adapter.activate_imports()
            adapter.bind_interface()
            adapter.initialize(0.0)
        self.assertNotIn("vs_statement", [name for name, _args in self.fake.calls])

    def test_read_error_reports_code_and_frees_without_terminating(self):
        self.fake.error = 7
        adapter = self._adapter()
        with self.assertRaisesRegex(AdapterError, "code 7"):
            with adapter:
                adapter.read_model(__file__)
        names = [name for name, _ in self.fake.calls]
        self.assertEqual(names.count("vs_free_all"), 1)
        self.assertEqual(names.count("vs_terminate_run"), 0)

    def test_termination_error_is_reported_when_no_other_error_is_active(self):
        self.fake.error_on_terminate = True
        adapter = self._adapter()
        with self.assertRaisesRegex(AdapterError, "terminating.*code 9"):
            with adapter:
                adapter.read_model(__file__)
                adapter.activate_steering_import()
                adapter.bind_signals()
                adapter.initialize(0.0)

    def test_termination_error_does_not_mask_primary_exception(self):
        self.fake.error_on_terminate = True
        adapter = self._adapter()
        with self.assertRaisesRegex(RuntimeError, "primary failure"):
            with adapter:
                adapter.read_model(__file__)
                adapter.activate_steering_import()
                adapter.bind_signals()
                adapter.initialize(0.0)
                raise RuntimeError("primary failure")
        self.assertRegex(str(adapter.termination_error), "code 9")


if __name__ == "__main__":
    unittest.main()
