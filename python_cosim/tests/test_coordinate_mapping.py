import unittest

from coordinate_mapping import CarSimToCarlaMapper, wrap_to_180


class CoordinateMappingTests(unittest.TestCase):
    def test_matches_v22_lateral_mirror_at_zero_yaw(self):
        mapper = CarSimToCarlaMapper()
        self.assertEqual(mapper.map_pose((10, 20, 1, 2, 3, 0)), (10, 20, 1, -2, 3, 0))
        pose = mapper.map_pose((12, 23, 1.5, -4, 5, 15))
        self.assertAlmostEqual(pose[0], 12)
        self.assertAlmostEqual(pose[1], 17)
        self.assertEqual(pose[3:], (4.0, 5.0, -15.0))

    def test_maps_tires_with_same_reference(self):
        mapper = CarSimToCarlaMapper()
        mapper.map_pose((0, 0, 0, 0, 0, 90))
        x_values, y_values = mapper.map_tires((1, 2, 3, 4), (5, 6, 7, 8))
        for actual, expected in zip(x_values, (-1.0, -2.0, -3.0, -4.0)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(y_values, (5.0, 6.0, 7.0, 8.0)):
            self.assertAlmostEqual(actual, expected)

    def test_matches_matlab_function_at_minus_ninety_degree_reference(self):
        """覆盖实际工况的-90度初始航向，避免零航向用例掩盖rad/deg错误。"""
        mapper = CarSimToCarlaMapper(mirror_sign=-1.0)
        reference = mapper.map_pose((8.7, 54.0, 0.5, 2.0, 3.0, -90.0))
        self.assertAlmostEqual(reference[0], 8.7)
        self.assertAlmostEqual(reference[1], 54.0)
        self.assertEqual(reference[2:], (0.5, -2.0, 3.0, -90.0))

        # MATLAB公式：forward=[0,-1], left=[-1,0]，横向分量取反。
        pose = mapper.map_pose((9.7, 53.0, 0.6, -4.0, 5.0, -80.0))
        self.assertAlmostEqual(pose[0], 7.7)
        self.assertAlmostEqual(pose[1], 53.0)
        self.assertEqual(pose[2:], (0.6, 4.0, 5.0, -100.0))

        tire_x, tire_y = mapper.map_tires(
            (9.7, 7.7, 9.7, 7.7),
            (53.0, 53.0, 55.0, 55.0),
        )
        for actual, expected in zip(tire_x, (7.7, 9.7, 7.7, 9.7)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(tire_y, (53.0, 53.0, 55.0, 55.0)):
            self.assertAlmostEqual(actual, expected)

    def test_wrap(self):
        self.assertEqual(wrap_to_180(190), -170)


if __name__ == "__main__":
    unittest.main()
