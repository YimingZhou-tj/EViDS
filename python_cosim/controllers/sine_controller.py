import math


class SineController:
    def __init__(self, amplitude_deg, frequency_hz):
        self.amplitude_deg = float(amplitude_deg)
        self.frequency_hz = float(frequency_hz)
        if self.amplitude_deg <= 0 or self.frequency_hz <= 0:
            raise ValueError("amplitude and frequency must be positive")

    def reset(self, initial_state):
        return None

    def update(self, time_s, state):
        return {"steering": self.amplitude_deg * math.sin(2.0 * math.pi * self.frequency_hz * float(time_s))}
