import json
import math
import os
import unittest


class FullConfigUnitContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        project = os.path.dirname(os.path.dirname(__file__))
        with open(os.path.join(project, "full_cosim_config.example.json"), encoding="utf-8") as stream:
            cls.outputs = json.load(stream)["outputs"]

    def scale(self, logical_name, native_value):
        spec = self.outputs[logical_name]
        return native_value * float(spec.get("scale_from_carsim", 1.0))

    def test_pose_angles_enter_matlab_equivalent_mapper_in_degrees(self):
        self.assertAlmostEqual(self.scale("yaw_deg", -math.pi / 2.0), -90.0)
        self.assertAlmostEqual(self.scale("pitch_deg", math.pi / 18.0), 10.0)
        self.assertAlmostEqual(self.scale("roll_deg", -math.pi / 36.0), -5.0)

    def test_native_velocity_and_yaw_rate_remain_si(self):
        self.assertAlmostEqual(self.scale("speed_mps", 22.2222222222), 22.2222222222)
        self.assertAlmostEqual(self.scale("lateral_speed_mps", 1.25), 1.25)
        self.assertAlmostEqual(self.scale("yaw_rate_rad_s", 0.2), 0.2)

    def test_remaining_named_output_units_are_explicit(self):
        self.assertAlmostEqual(self.scale("wheel_spin_l1_rpm", 2.0 * math.pi), 60.0)
        self.assertAlmostEqual(self.scale("steer_l1_deg", math.pi / 6.0), 30.0)
        self.assertAlmostEqual(self.scale("roll_rate_deg_s", math.pi), 180.0)
        self.assertAlmostEqual(self.scale("ax_g", 9.80665), 1.0)


if __name__ == "__main__":
    unittest.main()
