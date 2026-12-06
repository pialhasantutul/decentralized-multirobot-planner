"""Tests for M12 step 1. Run:  python -m unittest -v test_local_map"""
import math
import unittest

from planners.local_map import ObstacleMemory
from simulator import Observation


def obs(t, x, y, theta, d):
    return Observation(t, 0, x, y, theta, 0.0, 0.0, list(d))


class TestObstacleMemory(unittest.TestCase):
    def test_hit_point_position(self):
        m = ObstacleMemory()
        m.update(obs(0.0, 1.0, 1.0, 0.0, [0.5, 1.2, 1.2]))   # front sees something
        self.assertEqual(len(m.points()), 1)
        x, y = m.points()[0]
        self.assertAlmostEqual(x, 1.0 + 0.10 + 0.5)            # body edge + 0.5 m
        self.assertAlmostEqual(y, 1.0)

    def test_side_sensor_angle(self):
        m = ObstacleMemory()
        m.update(obs(0.0, 0.0, 0.0, 0.0, [1.2, 0.4, 1.2]))   # left sensor, +45 deg
        x, y = m.points()[0]
        r = 0.10 + 0.4
        self.assertAlmostEqual(x, r * math.cos(math.pi / 4))
        self.assertAlmostEqual(y, r * math.sin(math.pi / 4))

    def test_heading_rotates_points(self):
        m = ObstacleMemory()
        m.update(obs(0.0, 1.0, 1.0, math.pi / 2, [0.5, 1.2, 1.2]))  # facing +y
        x, y = m.points()[0]
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 1.6)

    def test_max_range_means_nothing(self):
        m = ObstacleMemory()
        m.update(obs(0.0, 1.0, 1.0, 0.0, [1.2, 1.2, 1.2]))
        self.assertEqual(m.points(), [])

    def test_old_points_forgotten(self):
        m = ObstacleMemory(max_age=3.0)
        m.update(obs(0.0, 1.0, 1.0, 0.0, [0.5, 1.2, 1.2]))
        m.update(obs(2.0, 1.0, 1.0, math.pi, [1.2, 1.2, 1.2]))  # looking away
        self.assertEqual(len(m.points()), 1)                      # 2 s old: kept
        m.update(obs(3.5, 1.0, 1.0, math.pi, [1.2, 1.2, 1.2]))
        self.assertEqual(len(m.points()), 0)                      # 3.5 s old: gone

    def test_ray_clears_points_it_passes_through(self):
        m = ObstacleMemory()
        m.update(obs(0.0, 1.0, 1.0, 0.0, [0.5, 1.2, 1.2]))   # obstacle at x = 1.6
        m.update(obs(0.1, 1.0, 1.0, 0.0, [1.0, 1.2, 1.2]))   # now the ray goes further
        self.assertEqual(len(m.points()), 1)                  # old point removed, new kept
        self.assertAlmostEqual(m.points()[0][0], 2.1)

    def test_ray_does_not_clear_points_beside_it(self):
        m = ObstacleMemory()
        m.update(obs(0.0, 1.0, 1.0, 0.0, [1.2, 0.3, 1.2]))   # left-side point
        m.update(obs(0.1, 1.0, 1.0, 0.0, [1.2, 0.3, 1.2]))   # front ray sees far,
        self.assertEqual(len(m.points()), 2)                  # left point not cleared

    def test_memory_size_limit(self):
        m = ObstacleMemory(max_points=10)
        for i in range(30):
            m.update(obs(i * 0.01, 1.0, 1.0, i * 0.2, [0.5, 0.5, 0.5]))
        self.assertLessEqual(len(m.points()), 10)

    def test_nearest_distance(self):
        m = ObstacleMemory()
        self.assertEqual(m.nearest_distance(0, 0), math.inf)
        m.update(obs(0.0, 1.0, 1.0, 0.0, [0.5, 1.2, 1.2]))
        self.assertAlmostEqual(m.nearest_distance(1.0, 1.0), 0.6)

    def test_sweep_in_arena_finds_real_obstacles(self):
        from robot import DiffDriveRobot
        from simulator import Simulation
        from world import default_arena
        world = default_arena()
        world.moving.clear()
        sim = Simulation(world, seed=2)
        sim.add_robot(DiffDriveRobot(0.3, 1.0, 0.0))
        m = ObstacleMemory()
        for _ in range(150):
            sim.step({0: lambda o: (0.0, 1.0)})
            if sim.steps % sim.planner_every == 0:
                m.update(sim.observe(sim.robots[0]))
        pts = m.points()
        self.assertGreater(len(pts), 20)
        for p in pts:   # every remembered point is on a box or wall (noise <= ~5 cm)
            on_box = min(b.distance_to(*p) for b in world.boxes) < 0.06
            on_wall = min(p[0], p[1], 3 - p[0], 3 - p[1]) < 0.06
            self.assertTrue(on_box or on_wall, p)


if __name__ == "__main__":
    unittest.main()
