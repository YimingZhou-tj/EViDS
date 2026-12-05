import unittest

from controllers.simple_feedback_controller import SimpleFeedbackController


class SimpleFeedbackControllerTests(unittest.TestCase):
    def test_uses_lateral_error_and_yaw_rate_to_compute_steering(self):
        controller = SimpleFeedbackController(
            target_y_m=0.0,
            lateral_gain_deg_per_m=3.0,
            yaw_rate_gain_deg_per_rad_s=8.0,
            max_steering_deg=30.0,
        )

        controls = controller.update(
            1.0,
            {"y_m": 2.0, "yaw_rate_rad_s": 0.5},
        )

        self.assertEqual(controls, {"steering": -10.0})

    def test_limits_steering_command(self):
        controller = SimpleFeedbackController(
            target_y_m=0.0,
            lateral_gain_deg_per_m=20.0,
            yaw_rate_gain_deg_per_rad_s=0.0,
            max_steering_deg=30.0,
        )

        self.assertEqual(
            controller.update(0.0, {"y_m": -10.0, "yaw_rate_rad_s": 0.0}),
            {"steering": 30.0},
        )


if __name__ == "__main__":
    unittest.main()
