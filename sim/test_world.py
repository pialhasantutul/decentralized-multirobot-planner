"""Tests for M10 step 3. Run:  python -m unittest -v test_world"""
import unittest

from robot import DiffDriveRobot
from world import Box, MovingObstacle, World, default_arena

DT = 0.02


class TestBox(unittest.TestCase):
    def test_from_center(self):
        b = Box.from_center(1.0, 1.0, 0.4, 0.2)
        self.assertEqual((b.xmin, b.ymin, b.xmax, b.ymax), (0.8, 0.9, 1.2, 1.1))

    def test_distance(self):
        b = Box(1.0, 1.0, 2.0, 2.0)
        self.assertEqual(b.distance_to(1.5, 1.5), 0.0)            # inside
        self.assertAlmostEqual(b.distance_to(0.5, 1.5), 0.5)      # left side
        self.assertAlmostEqual(b.distance_to(0.7, 0.6), 0.5)      # corner (3-4-5)

    def test_circle_overlap(self):
        b = Box(1.0, 1.0, 2.0, 2.0)
        self.assertTrue(b.overlaps_circle(0.95, 1.5, 0.1))
        self.assertFalse(b.overlaps_circle(0.85, 1.5, 0.1))


class TestCollisions(unittest.TestCase):
    def setUp(self):
        self.w = World(3.0, 3.0)
        self.w.add_box(Box(1.0, 1.0, 1.3, 1.3))

    def test_free_space(self):
        self.assertFalse(self.w.collides(0.5, 0.5, 0.1))

    def test_walls(self):
        self.assertTrue(self.w.collides(0.05, 1.5, 0.1))   # left wall
        self.assertTrue(self.w.collides(1.5, 2.95, 0.1))   # top wall
        self.assertFalse(self.w.collides(0.15, 0.15, 0.1))  # close but not touching

    def test_box(self):
        self.assertTrue(self.w.collides(0.95, 1.15, 0.1))
        self.assertFalse(self.w.collides(0.85, 1.15, 0.1))

    def test_moving_obstacle(self):
        self.w.add_moving(MovingObstacle(2.0, 2.0, 0.0, 0.0, radius=0.1))
        self.assertTrue(self.w.collides(2.15, 2.0, 0.1))
        self.assertFalse(self.w.collides(2.25, 2.0, 0.1))

    def test_robot_vs_robot(self):
        a = DiffDriveRobot(0.5, 2.0)
        b = DiffDriveRobot(0.65, 2.0)   # centres 0.15 m apart, radii 0.1 each
        c = DiffDriveRobot(2.5, 2.5)
        robots = [a, b, c]
        self.assertTrue(self.w.robot_collides(a, robots))
        self.assertFalse(self.w.robot_collides(c, robots))  # does not hit itself


class TestMovingObstacle(unittest.TestCase):
    def test_speed_limit(self):
        with self.assertRaises(ValueError):
            MovingObstacle(1.0, 1.0, 0.3, 0.0)

    def test_moves_straight(self):
        w = World()
        m = w.add_moving(MovingObstacle(1.0, 1.5, 0.1, 0.0))
        for _ in range(50):
            w.step(DT)
        self.assertAlmostEqual(m.x, 1.1)
        self.assertAlmostEqual(m.y, 1.5)
        self.assertAlmostEqual(w.time, 1.0)

    def test_bounces_off_wall(self):
        w = World()
        m = w.add_moving(MovingObstacle(2.8, 1.5, 0.2, 0.0, radius=0.1))
        for _ in range(100):  # 2 s: hits the right wall, comes back
            w.step(DT)
        self.assertLess(m.vx, 0)
        self.assertLess(m.x, 2.9)
        self.assertFalse(w.hits_static(m.x, m.y, m.radius))

    def test_never_inside_anything(self):
        w = default_arena()
        m = w.moving[0]
        for _ in range(50 * 120):  # 2 simulated minutes
            w.step(DT)
            self.assertFalse(w.hits_static(m.x, m.y, m.radius))


class TestGrid(unittest.TestCase):
    def test_grid_size_and_boxes(self):
        w = World(3.0, 3.0)
        w.add_box(Box(1.0, 1.0, 1.3, 1.3))  # covers exactly 3 x 3 cells
        g = w.to_grid(0.1)
        self.assertEqual((g.rows, g.cols), (30, 30))
        blocked = [(r, c) for r in range(30) for c in range(30) if not g.is_free((r, c))]
        self.assertEqual(len(blocked), 9)
        self.assertIn((10, 10), blocked)  # row = y / 0.1, col = x / 0.1
        self.assertIn((12, 12), blocked)
        self.assertNotIn((13, 13), blocked)

    def test_default_arena(self):
        w = default_arena()
        self.assertEqual(len(w.boxes), 3)
        self.assertEqual(len(w.moving), 1)
        g = w.to_grid()
        self.assertFalse(g.is_free((10, 10)))  # centre of the first box
        self.assertTrue(g.is_free((2, 2)))
        # box 3 is 0.2 m x 0.4 m -> exactly 2 x 4 = 8 cells, no extra cells
        blocked = sum(not g.is_free((r, c)) for r in range(30) for c in range(30))
        self.assertEqual(blocked, 4 * 4 + 4 * 2 + 2 * 4)


if __name__ == "__main__":
    unittest.main()
