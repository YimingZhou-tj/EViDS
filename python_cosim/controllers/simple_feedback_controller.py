class SimpleFeedbackController:
    """Example lateral controller using CarSim position and yaw-rate outputs."""

    def __init__(
        self,
        target_y_m,
        lateral_gain_deg_per_m,
        yaw_rate_gain_deg_per_rad_s,
        max_steering_deg,
    ):
        self.target_y_m = float(target_y_m)
        self.lateral_gain = float(lateral_gain_deg_per_m)
        self.yaw_rate_gain = float(yaw_rate_gain_deg_per_rad_s)
        self.max_steering_deg = float(max_steering_deg)
        if self.max_steering_deg <= 0:
            raise ValueError("max_steering_deg must be positive")

    def reset(self, initial_state):
        return None

    def update(self, time_s, state):
        lateral_error = float(state["y_m"]) - self.target_y_m
        yaw_rate = float(state["yaw_rate_rad_s"])
        steering_deg = (
            -self.lateral_gain * lateral_error
            - self.yaw_rate_gain * yaw_rate
        )
        steering_deg = max(
            -self.max_steering_deg,
            min(self.max_steering_deg, steering_deg),
        )
        return {"steering": steering_deg}
