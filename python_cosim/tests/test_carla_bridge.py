import csv
import os
import tempfile
import unittest
from types import SimpleNamespace

from carla_bridge import CarlaBridge


class CarlaBridgeGeometryTests(unittest.TestCase):
    def test_point_in_rotated_obb(self):
        obb = (10.0, 20.0, 90.0, 2.0, 1.0)
        self.assertTrue(CarlaBridge.point_in_obb(10.0, 21.5, obb))
        self.assertFalse(CarlaBridge.point_in_obb(12.0, 20.0, obb))
        self.assertTrue(CarlaBridge.point_in_obb(11.05, 20.0, obb, 0.1))

    def test_telemetry_records_latest_sensor_frames(self):
        class Receiver:
            def __init__(self, frame):
                self.value = SimpleNamespace(frame=frame)

            def get(self):
                return self.value

        with tempfile.TemporaryDirectory() as root:
            bridge = CarlaBridge({"surface": {"road_friction": 1.0}}, root)
            bridge.sensors = {"semantic": Receiver(42), "depth": Receiver(41)}
            bridge._open_telemetry()
            surface = {}
            for wheel in ("l1", "r1", "l2", "r2"):
                surface["road_z_" + wheel] = 0.0
                surface["mu_x_" + wheel] = 1.0
            bridge._record_telemetry(0.05, 43, (1, 2, 3, 4, 5, 6), surface)
            bridge.close()
            with open(os.path.join(root, "carla_frames.csv"), newline="", encoding="utf-8") as stream:
                row = next(csv.DictReader(stream))
        self.assertEqual(row["sensor_frame_depth"], "41")
        self.assertEqual(row["sensor_frame_semantic"], "42")

    def test_mound_height_waits_for_road_baseline_and_then_uses_relative_height(self):
        class Carla:
            @staticmethod
            def Location(**values):
                return SimpleNamespace(**values)

        class World:
            def __init__(self):
                self.hits = []

            def cast_ray(self, _start, _end):
                return self.hits

        config = {
            "surface": {
                "mode": "mound", "road_friction": 1.0,
                "mound_friction": 1.0, "mound_z_scale": 1.0,
                "mound_detection_radius_m": 2.0,
                "mound_positions": [[9.5, 40.0]], "filter_alpha": 1.0,
            }
        }
        bridge = CarlaBridge(config, tempfile.gettempdir(), carla_module=Carla)
        bridge.world = World()
        state = {"x_m": 9.5, "y_m": 40.0, "z_m": 0.0,
                 "pitch_deg": 0.0, "roll_deg": 0.0, "yaw_deg": 0.0}
        for wheel in ("l1", "r1", "l2", "r2"):
            state["tire_x_" + wheel] = 9.5
            state["tire_y_" + wheel] = 40.0

        bridge.world.hits = [SimpleNamespace(label=3, location=SimpleNamespace(x=9.5, y=40.0, z=1.0))]
        first = bridge.sample_surface(state)
        self.assertEqual(first["road_z_l1"], 0.0)
        self.assertIsNone(bridge.initial_ground[0])

        bridge.world.hits = [SimpleNamespace(label=7, location=SimpleNamespace(x=9.5, y=40.0, z=0.0))]
        bridge.sample_surface(state)
        self.assertEqual(bridge.initial_ground[0], 0.0)

        bridge.world.hits = [SimpleNamespace(label=3, location=SimpleNamespace(x=9.5, y=40.0, z=1.0))]
        mound = bridge.sample_surface(state)
        self.assertEqual(mound["road_z_l1"], 1.0)
        self.assertEqual(bridge.last_target_detect[0], 0.0)


if __name__ == "__main__":
    unittest.main()
