"""Tests for M10 step 4. Run:  python -m unittest -v test_sensors"""
import math
import statistics
import unittest

from robot import DiffDriveRobot
from sensors import ToFArray, ToFSensor
from world import Box, MovingObstacle, World


def perfect(angle_deg=0):
    """A sensor with no noise and no dropouts, to check the geometry."""
    return ToFSensor(math.radians(angle_deg), noise_sigma=0.0, dropout_prob=0.0)


class TestGeometry(unittest.TestCase):
    def setUp(self):
        self.w = World(3.0, 3.0)

    def test_front_wall(self):
        r = DiffDriveRobot(2.0, 1.5, 0.0)  # facing +x, wall at x = 3
        self.assertAlmostEqual(perfect().true_distance(r, self.w), 0.9)  # 1.0 - 0.1 body

    def test_heading_rotates_sensor(self):
        r = DiffDriveRobot(1.5, 2.0, math.pi / 2)  # facing +y
        self.assertAlmostEqual(perfect().true_distance(r, self.w), 0.9)

    def test_left_sensor_45_degrees(self):
        r = DiffDriveRobot(2.5, 2.5, 0.0)
        expected = (0.5 - 0.1 * math.cos(math.pi / 4)) / math.cos(math.pi / 4)
        self.assertAlmostEqual(perfect(45).true_distance(r, self.w), expected)

    def test_capped_at_max_range(self):
        r = DiffDriveRobot(0.5, 1.5, 0.0)  # wall is 2.4 m away
        self.assertEqual(perfect().true_distance(r, self.w), 1.2)

    def test_sees_box(self):
        self.w.add_box(Box(1.0, 1.0, 1.2, 2.0))
        r = DiffDriveRobot(0.5, 1.5, 0.0)
        self.assertAlmostEqual(perfect().true_distance(r, self.w), 0.4)

    def test_misses_box_beside_ray(self):
        self.w.add_box(Box(1.0, 2.0, 1.2, 2.5))  # above the ray
        r = DiffDriveRobot(2.0, 1.5, 0.0)
        self.assertAlmostEqual(perfect().true_distance(r, self.w), 0.9)

    def test_box_behind_is_ignored(self):
        self.w.add_box(Box(0.2, 1.4, 0.3, 1.6))  # behind the robot
        r = DiffDriveRobot(2.0, 1.5, 0.0)
        self.assertAlmostEqual(perfect().true_distance(r, self.w), 0.9)

    def test_sees_moving_obstacle(self):
        self.w.add_moving(MovingObstacle(1.0, 1.5, 0.0, 0.0, radius=0.1))
        r = DiffDriveRobot(0.5, 1.5, 0.0)
        self.assertAlmostEqual(perfect().true_distance(r, self.w), 0.3)

    def test_sees_other_robot_not_itself(self):
        me = DiffDriveRobot(0.5, 1.5, 0.0)
        other = DiffDriveRobot(1.2, 1.5, 0.0)
        robots = [me, other]
        self.assertAlmostEqual(perfect().true_distance(me, self.w, robots), 0.5)
        self.assertAlmostEqual(perfect().true_distance(me, self.w, [me]), 1.2)


class TestRealism(unittest.TestCase):
    def setUp(self):
        self.w = World(3.0, 3.0)
        self.r = DiffDriveRobot(2.4, 1.5, 0.0)  # true front distance 0.5 m

    def test_noise_level(self):
        tof = ToFArray(angles_deg=(0,), seed=42, dropout_prob=0.0)
        readings = [tof.read(self.r, self.w)[0] for _ in range(3000)]
        self.assertAlmostEqual(statistics.mean(readings), 0.5, delta=0.002)
        self.assertAlmostEqual(statistics.stdev(readings), 0.015, delta=0.002)

    def test_dropouts(self):
        tof = ToFArray(angles_deg=(0,), seed=7, dropout_prob=0.05)
        readings = [tof.read(self.r, self.w)[0] for _ in range(4000)]
        rate = sum(d == 1.2 for d in readings) / len(readings)
        self.assertAlmostEqual(rate, 0.05, delta=0.015)

    def test_min_range(self):
        r = DiffDriveRobot(2.89, 1.5, 0.0)  # body edge 0.01 m from the wall
        tof = ToFArray(angles_deg=(0,), seed=1, noise_sigma=0.0, dropout_prob=0.0)
        self.assertEqual(tof.read(r, self.w)[0], 0.03)

    def test_readings_stay_in_range(self):
        tof = ToFArray(seed=3)
        for _ in range(500):
            for d in tof.read(self.r, self.w):
                self.assertTrue(0.03 <= d <= 1.2)

    def test_same_seed_same_readings(self):
        tof_a, tof_b = ToFArray(seed=5), ToFArray(seed=5)
        a = [tof_a.read(self.r, self.w) for _ in range(20)]
        b = [tof_b.read(self.r, self.w) for _ in range(20)]
        self.assertEqual(a, b)

    def test_three_sensors_and_rays(self):
        tof = ToFArray(seed=0, noise_sigma=0.0, dropout_prob=0.0)
        d = tof.read(self.r, self.w)
        self.assertEqual(len(d), 3)
        (sx, sy), (ex, ey) = tof.rays(self.r, d)[0]  # front ray
        self.assertAlmostEqual(sx, 2.5)
        self.assertAlmostEqual(ex, 3.0)


if __name__ == "__main__":
    unittest.main()
