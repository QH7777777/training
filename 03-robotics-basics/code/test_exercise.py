"""基础、进阶作业的参考值、方向和边界自评；仅使用标准库。"""
import math
import unittest

from exercise import aim_angles, optical_to_link, small_yaw_to_base


class ExerciseTests(unittest.TestCase):
    def assert_point_close(self, actual, expected):
        for value, reference in zip(actual, expected):
            self.assertAlmostEqual(value, reference, places=12)

    def test_optical_axes(self):
        for point, expected in (
            ((1, 2, 3), (3, -1, -2)),
            ((1, 0, 0), (0, -1, 0)),  # 右 → 负 Y
            ((0, 1, 0), (0, 0, -1)),  # 下 → 负 Z
            ((0, 0, 1), (1, 0, 0)),   # 前 → 正 X
        ):
            with self.subTest(point=point):
                self.assertEqual(optical_to_link(point), expected)

    def test_aim_directions(self):
        for point, degrees in (
            ((0, 1, 1), (90, 45)),
            ((0, -1, -1), (-90, -45)),
            ((1, 0, 0), (0, 0)),
            ((-1, 1, 0), (135, 0)),
            ((-1, -1, 0), (-135, 0)),
            ((3, -1, 1), (-18.43494882292201, 17.5484006137923)),
        ):
            with self.subTest(point=point):
                self.assert_point_close(
                    tuple(math.degrees(v) for v in aim_angles(point)), degrees
                )

    def test_aim_rejects_nonfinite_coordinates(self):
        for invalid in (math.nan, math.inf, -math.inf):
            for axis in range(3):
                point = [1.0, 1.0, 1.0]
                point[axis] = invalid
                with self.subTest(point=point), self.assertRaises(ValueError):
                    aim_angles(point)

    def test_aim_horizontal_threshold(self):
        for point in ((0, 0, 1), (0, 0, -1), (0, 0, 0), (1e-12, 0, 1),
                      (0, -1e-12, 1), (1e-13, 1e-13, 0)):
            with self.subTest(point=point), self.assertRaises(ValueError):
                aim_angles(point)
        self.assert_point_close(aim_angles((1.01e-12, 0, 0)), (0, 0))

    def test_yaw_reference_example(self):
        self.assert_point_close(
            small_yaw_to_base((2, 0, 0.5), math.pi / 2, -math.pi / 2,
                              (0.3, 0.2, 0), (0, 0, 0.2)),
            (1.8, 0.3, 0.7),
        )

    def test_yaw_identity_and_quarter_turn(self):
        point = (2, -3, 0.5)
        self.assertEqual(small_yaw_to_base(point, 0, 0, (0, 0, 0), (0, 0, 0)), point)
        self.assert_point_close(
            small_yaw_to_base((2, 0, 0), math.pi / 2, 0, (0, 0, 0), (0, 0, 0)),
            (0, 2, 0),
        )

    def test_small_offset_rotates_with_large_platform(self):
        # 目标在 S 原点：小 yaw 角不改变安装点；大 yaw 必须旋转这段偏移。
        self.assert_point_close(
            small_yaw_to_base((0, 0, 0), math.pi / 2, 0.73, (1, 2, 3), (4, 5, 6)),
            (2, 6, 9),
        )

    def test_yaw_composition_against_expanded_formula(self):
        point, small_offset, big_offset = (1.2, -0.8, 0.4), (0.3, -0.2, 0.1), (-1, 2, 0.7)
        for big_yaw, small_yaw in ((0.4, -0.7), (-1.1, 0.9), (2.4, 1.3)):
            with self.subTest(big_yaw=big_yaw, small_yaw=small_yaw):
                # R(big+small) p + R(big) small_offset + big_offset
                total = big_yaw + small_yaw
                expected = (
                    math.cos(total) * point[0] - math.sin(total) * point[1]
                    + math.cos(big_yaw) * small_offset[0] - math.sin(big_yaw) * small_offset[1]
                    + big_offset[0],
                    math.sin(total) * point[0] + math.cos(total) * point[1]
                    + math.sin(big_yaw) * small_offset[0] + math.cos(big_yaw) * small_offset[1]
                    + big_offset[1],
                    point[2] + small_offset[2] + big_offset[2],
                )
                self.assert_point_close(
                    small_yaw_to_base(point, big_yaw, small_yaw, small_offset, big_offset),
                    expected,
                )


if __name__ == "__main__":
    unittest.main(verbosity=2)
