"""Tests for M11 step 1. Run:  python -m unittest -v test_astar"""
import math
import unittest

from grid_world import GridWorld
from planners.astar import (astar, cell_to_world, make_planning_grid, path_length,
                            plan_path, world_to_cell)
from world import Box, World, default_arena


class TestCoordinates(unittest.TestCase):
    def test_world_to_cell(self):
        self.assertEqual(world_to_cell(0.05, 0.05), (0, 0))
        self.assertEqual(world_to_cell(1.25, 0.31), (3, 12))   # row from y, col from x

    def test_round_trip(self):
        for cell in [(0, 0), (3, 12), (29, 29)]:
            self.assertEqual(world_to_cell(*cell_to_world(cell)), cell)


class TestAStar(unittest.TestCase):
    def test_straight(self):
        g = GridWorld(5, 10)
        path = astar(g, (2, 0), (2, 9))
        self.assertEqual(len(path), 10)
        self.assertEqual(path[0], (2, 0))
        self.assertEqual(path[-1], (2, 9))

    def test_diagonal(self):
        g = GridWorld(10, 10)
        path = astar(g, (0, 0), (9, 9))
        self.assertEqual(len(path), 10)                 # 9 diagonal moves

    def test_goes_through_gap(self):
        g = GridWorld(7, 7)
        for r in range(7):
            if r != 5:
                g.add_obstacle((r, 3))                  # wall with one gap at row 5
        path = astar(g, (0, 0), (0, 6))
        self.assertIn((5, 3), path)
        for cell in path:
            self.assertTrue(g.is_free(cell))

    def test_no_path(self):
        g = GridWorld(5, 5)
        for r in range(5):
            g.add_obstacle((r, 2))
        self.assertIsNone(astar(g, (0, 0), (0, 4)))

    def test_goal_blocked(self):
        g = GridWorld(5, 5)
        g.add_obstacle((4, 4))
        self.assertIsNone(astar(g, (0, 0), (4, 4)))

    def test_no_corner_cutting(self):
        g = GridWorld(3, 3)
        g.add_obstacle((0, 1))
        path = astar(g, (0, 0), (1, 1))
        self.assertEqual(path, [(0, 0), (1, 0), (1, 1)])  # not the direct diagonal

    def test_start_is_goal(self):
        self.assertEqual(astar(GridWorld(3, 3), (1, 1), (1, 1)), [(1, 1)])


class TestPlanningGrid(unittest.TestCase):
    def test_inflation_around_box_and_walls(self):
        w = World(3.0, 3.0)
        w.add_box(Box(1.4, 1.4, 1.6, 1.6))
        g = make_planning_grid(w, 0.1, 0.15)
        self.assertFalse(g.is_free(world_to_cell(1.5, 1.5)))    # inside the box
        self.assertFalse(g.is_free(world_to_cell(1.25, 1.5)))   # 0.15 m from the box
        self.assertTrue(g.is_free(world_to_cell(1.15, 1.5)))    # 0.25 m away: free
        self.assertFalse(g.is_free(world_to_cell(0.05, 1.5)))   # touching the wall
        self.assertTrue(g.is_free(world_to_cell(0.25, 1.5)))


class TestPlanPath(unittest.TestCase):
    def setUp(self):
        self.world = default_arena()
        self.grid = make_planning_grid(self.world)

    def assert_path_safe(self, path):
        """Walk along every segment in 1 cm steps: the robot body never touches anything."""
        for (x1, y1), (x2, y2) in zip(path, path[1:]):
            n = max(1, int(math.dist((x1, y1), (x2, y2)) / 0.01))
            for i in range(n + 1):
                x = x1 + (x2 - x1) * i / n
                y = y1 + (y2 - y1) * i / n
                self.assertFalse(self.world.hits_static(x, y, 0.10), f"hit at ({x:.2f}, {y:.2f})")

    def test_corner_to_corner(self):
        start, goal = (0.3, 0.3), (2.7, 2.7)
        path = plan_path(self.grid, start, goal, world=self.world)
        self.assertIsNotNone(path)
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)
        self.assert_path_safe(path)
        self.assertLess(path_length(path), 1.15 * math.dist(start, goal))
        self.assertLessEqual(len(path), 6)              # zig-zag removed

    def test_many_pairs_are_safe(self):
        points = [(0.3, 0.3), (2.7, 0.3), (0.3, 2.7), (2.7, 2.7), (1.5, 1.5), (0.5, 1.5),
                  (2.5, 1.0), (1.6, 2.6)]
        for s in points:
            for g in points:
                path = plan_path(self.grid, s, g, world=self.world)
                self.assertIsNotNone(path, f"{s} -> {g}")
                self.assert_path_safe(path)

    def test_start_and_goal_in_same_cell(self):
        path = plan_path(self.grid, (0.31, 0.31), (0.36, 0.38), world=self.world)
        self.assertEqual(path, [(0.31, 0.31), (0.36, 0.38)])   # 2 points, never 1

    def test_goal_inside_box(self):
        self.assertIsNone(plan_path(self.grid, (0.3, 0.3), (1.0, 1.0)))

    def test_start_too_close_to_wall(self):
        path = plan_path(self.grid, (0.12, 1.5), (2.5, 1.5))   # start cell is inflated
        self.assertIsNotNone(path)
        self.assertEqual(path[0], (0.12, 1.5))


if __name__ == "__main__":
    unittest.main()
