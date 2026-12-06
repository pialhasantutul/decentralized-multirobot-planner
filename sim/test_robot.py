"""Tests for M10 step 2. Run:  python -m unittest -v test_robot"""
import math
import unittest

from robot import DiffDriveRobot, RobotConfig, wrap_angle

DT = 0.02  # 50 Hz


def run(robot, v, omega, seconds):
    for _ in range(round(seconds / DT)):
        robot.step(v, omega, DT)


def instant_config():
    """Same robot but with (almost) no acceleration limit: easy to check geometry."""
    return RobotConfig(max_accel=1e9, max_alpha=1e9)


class TestRobot(unittest.TestCase):
    def test_starts_still(self):
        r = DiffDriveRobot(1.0, 2.0, 0.5)
        self.assertEqual(r.pose, (1.0, 2.0, 0.5))
        self.assertEqual((r.v, r.omega), (0.0, 0.0))

    def test_straight_line(self):
        r = DiffDriveRobot(config=instant_config())
        run(r, 0.2, 0.0, 2.0)  # 0.2 m/s for 2 s -> 0.4 m
        self.assertAlmostEqual(r.x, 0.4, places=6)
        self.assertAlmostEqual(r.y, 0.0, places=6)

    def test_heading_matters(self):
        r = DiffDriveRobot(theta=math.pi / 2, config=instant_config())  # facing +y
        run(r, 0.2, 0.0, 1.0)
        self.assertAlmostEqual(r.x, 0.0, places=6)
        self.assertAlmostEqual(r.y, 0.2, places=6)

    def test_turn_in_place(self):
        r = DiffDriveRobot(config=instant_config())
        run(r, 0.0, 1.0, math.pi / 2)  # 1 rad/s for pi/2 s -> 90 degrees
        self.assertAlmostEqual(r.theta, math.pi / 2, delta=0.02)
        self.assertAlmostEqual(r.x, 0.0, places=9)

    def test_full_circle_returns_home(self):
        r = DiffDriveRobot(config=instant_config())
        run(r, 0.2, 1.0, 2 * math.pi)  # circle of radius 0.2 m
        self.assertAlmostEqual(r.x, 0.0, delta=0.01)
        self.assertAlmostEqual(r.y, 0.0, delta=0.01)

    def test_speed_limits(self):
        r = DiffDriveRobot()
        run(r, 5.0, 50.0, 3.0)
        self.assertAlmostEqual(r.v, 0.25)
        self.assertAlmostEqual(r.omega, 2.0)

    def test_acceleration_limit(self):
        r = DiffDriveRobot()
        r.step(0.25, 2.0, DT)
        self.assertAlmostEqual(r.v, 0.5 * DT)      # 0.01 m/s after one step
        self.assertAlmostEqual(r.omega, 3.0 * DT)  # 0.06 rad/s after one step
        run(r, 0.25, 0.0, 0.48)  # 0.5 s total
        self.assertAlmostEqual(r.v, 0.25)

    def test_slows_down_gradually(self):
        r = DiffDriveRobot()
        run(r, 0.25, 0.0, 1.0)
        r.step(0.0, 0.0, DT)
        self.assertAlmostEqual(r.v, 0.24)

    def test_angle_wrap(self):
        self.assertAlmostEqual(wrap_angle(3 * math.pi / 2), -math.pi / 2)
        self.assertAlmostEqual(wrap_angle(5 * math.pi / 2), math.pi / 2)
        r = DiffDriveRobot(config=instant_config())
        run(r, 0.0, 2.0, 4.0)  # spins 8 rad, theta must stay in (-pi, pi]
        self.assertTrue(-math.pi < r.theta <= math.pi)

    def test_wheel_speed_conversion(self):
        r = DiffDriveRobot()
        wl, wr = r.wheel_speeds(0.2, 0.0)
        self.assertAlmostEqual(wl, 0.2 / 0.0325)
        self.assertAlmostEqual(wl, wr)
        wl, wr = r.wheel_speeds(0.0, 1.0)  # turning left: right wheel forward
        self.assertLess(wl, 0)
        self.assertGreater(wr, 0)
        v, w = r.body_speeds(*r.wheel_speeds(0.15, -0.7))
        self.assertAlmostEqual(v, 0.15)
        self.assertAlmostEqual(w, -0.7)

    def test_bad_dt_rejected(self):
        with self.assertRaises(ValueError):
            DiffDriveRobot().step(0.1, 0.0, 0)


if __name__ == "__main__":
    unittest.main()
