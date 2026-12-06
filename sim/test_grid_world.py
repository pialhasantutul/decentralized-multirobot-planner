"""M10 ধাপ ১-এর test। চালাও:  python -m unittest -v test_grid_world"""
import unittest

from grid_world import GridWorld


class TestGridWorld(unittest.TestCase):
    def setUp(self):
        self.world = GridWorld(5, 8)

    def test_size(self):
        self.assertEqual(self.world.rows, 5)
        self.assertEqual(self.world.cols, 8)

    def test_starts_empty(self):
        for r in range(5):
            for c in range(8):
                self.assertTrue(self.world.is_free((r, c)))

    def test_bad_size_rejected(self):
        with self.assertRaises(ValueError):
            GridWorld(0, 5)

    def test_in_bounds(self):
        self.assertTrue(self.world.in_bounds((0, 0)))
        self.assertTrue(self.world.in_bounds((4, 7)))
        self.assertFalse(self.world.in_bounds((5, 0)))
        self.assertFalse(self.world.in_bounds((0, -1)))

    def test_obstacle_blocks_cell(self):
        self.world.add_obstacle((2, 3))
        self.assertFalse(self.world.is_free((2, 3)))
        self.assertTrue(self.world.is_free((2, 4)))

    def test_obstacle_outside_rejected(self):
        with self.assertRaises(ValueError):
            self.world.add_obstacle((9, 9))

    def test_neighbors_middle(self):
        self.assertCountEqual(
            self.world.neighbors((2, 2)), [(1, 2), (3, 2), (2, 1), (2, 3)]
        )

    def test_neighbors_corner(self):
        self.assertCountEqual(self.world.neighbors((0, 0)), [(1, 0), (0, 1)])

    def test_neighbors_skip_obstacle(self):
        self.world.add_obstacle((2, 3))
        self.assertNotIn((2, 3), self.world.neighbors((2, 2)))

    def test_print(self):
        self.world.add_obstacle((0, 1))
        self.assertEqual(str(self.world).splitlines()[0], ".#......")


if __name__ == "__main__":
    unittest.main()
