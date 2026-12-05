import unittest

from controller import SineSteeringController


class ControllerTests(unittest.TestCase):
    def test_sine_command_uses_degrees(self):
        controller = SineSteeringController(8.0, 0.25)
        self.assertAlmostEqual(controller.command(0.0), 0.0)
        self.assertAlmostEqual(controller.command(1.0), 8.0)
        self.assertAlmostEqual(controller.command(2.0), 0.0, places=12)

    def test_rejects_invalid_parameters(self):
        with self.assertRaises(ValueError):
            SineSteeringController(0.0, 0.25)
        with self.assertRaises(ValueError):
            SineSteeringController(8.0, -1.0)


if __name__ == "__main__":
    unittest.main()
