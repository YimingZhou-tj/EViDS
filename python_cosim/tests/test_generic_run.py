import csv
import os
import tempfile
import unittest
from types import MappingProxyType, SimpleNamespace

from run_cosim import run_simulation


class FakeGenericAdapter:
    def __init__(self, solver_dll, imports, outputs):
        self.time = SimpleNamespace(value=0.0)
        self.outputs = outputs
    def __enter__(self): return self
    def __exit__(self, *args): return False
    def read_model(self, simfile): return 0.0
    def activate_imports(self): pass
    def bind_interface(self): pass
    def initialize(self, start): self.time.value = start
    def read_state(self): return {name: 0.0 for name in self.outputs}
    def integrate(self, controls):
        self.time.value += 0.001
        return {name: self.time.value for name in self.outputs}
    def should_stop(self): return False


class GenericRunTests(unittest.TestCase):
    def test_uses_measured_solver_step_for_control_and_record_periods(self):
        with tempfile.TemporaryDirectory() as root:
            run_all = os.path.join(root, "Run_all.par")
            simfile = os.path.join(root, "run.sim")
            output = os.path.join(root, "result.csv")
            with open(run_all, "w", encoding="utf-8") as stream: stream.write("tstep 0.0005\n")
            with open(simfile, "w", encoding="utf-8") as stream: stream.write("SIMFILE\nINPUT {}\nEND\n".format(run_all))
            config = SimpleNamespace(
                solver_dll="fake.dll", duration_s=0.03, control_step_s=0.01, record_step_s=0.01,
                controller_module="controllers.sine_controller", controller_class="SineController",
                controller_parameters=MappingProxyType({"amplitude_deg": 5.0, "frequency_hz": 1.0}),
                imports=MappingProxyType({"steering": MappingProxyType({"carsim_name": "IMP_STEER_SW"})}),
                outputs=MappingProxyType({"speed": MappingProxyType({"carsim_name": "V"})}),
            )
            summary = run_simulation(config, simfile, output, adapter_factory=FakeGenericAdapter)
            with open(output, newline="", encoding="utf-8") as stream: rows = list(csv.DictReader(stream))
            self.assertEqual(summary["solver_step_s"], 0.001)
            self.assertEqual(summary["declared_solver_step_s"], 0.0005)
            self.assertEqual(len(rows), 3)
            self.assertEqual(list(rows[0]), ["time_s", "cmd_steering", "speed"])


if __name__ == "__main__":
    unittest.main()
