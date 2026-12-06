"""Tests for M11 step 2. Run:  python -m unittest -v test_pure_pursuit"""
import math
import unittest

from planners.astar import make_planning_grid, plan_path
from planners.pure_pursuit import PurePursuit, distance_to_path
from robot import DiffDriveRobot
from simulator import Observation, Simulation
from world import World, default_arena


def follow(world, path, start_pose, limit=60.0, seed=0):
    sim = Simulation(world, seed=seed)
    robot = sim.add_robot(DiffDriveRobot(*start_pose))
    pp = PurePursuit(path)
    while not pp.done and not sim.collided[0] and sim.t < limit:
        sim.step({0: pp})
    sim.run({0: pp}, 1.0)                 # let it come to a full stop
    return sim, robot, pp


def obs(x, y, theta):
    return Observation(0.0, 0, x, y, theta, 0.0, 0.0, [1.2, 1.2, 1.2])


class TestLookahead(unittest.TestCase):
    def test_point_ahead_on_straight_path(self):
        pp = PurePursuit([(0.0, 0.0), (2.0, 0.0)], lookahead=0.25)
        lx, ly = pp.lookahead_point(0.5, 0.1)   # robot 10 cm beside the path
        self.assertAlmostEqual(lx, 0.75)
        self.assertAlmostEqual(ly, 0.0)

    def test_point_goes_round_corner(self):
        pp = PurePursuit([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], lookahead=0.25)
        lx, ly = pp.lookahead_point(0.9, 0.0)   # 0.1 m before the corner
        self.assertAlmostEqual(lx, 1.0)
        self.assertAlmostEqual(ly, 0.15)

    def test_point_capped_at_goal(self):
        pp = PurePursuit([(0.0, 0.0), (1.0, 0.0)], lookahead=0.25)
        self.assertEqual(pp.lookahead_point(0.95, 0.0), (1.0, 0.0))

    def test_bad_path(self):
        with self.assertRaises(ValueError):
            PurePursuit([(0.0, 0.0)])


class TestCommands(unittest.TestCase):
    def test_straight_ahead(self):
        v, w = PurePursuit([(0.0, 0.0), (2.0, 0.0)])(obs(0.0, 0.0, 0.0))
        self.assertAlmostEqual(v, 0.2)
        self.assertAlmostEqual(w, 0.0)

    def test_steers_back_to_path(self):
        pp = PurePursuit([(0.0, 0.0), (2.0, 0.0)])
        _, w = pp(obs(0.5, 0.1, 0.0))           # left of the path -> turn right
        self.assertLess(w, 0)

    def test_turn_in_place_when_facing_away(self):
        v, w = PurePursuit([(1.0, 1.0), (0.0, 1.0)])(obs(1.0, 1.0, 0.0))  # goal behind
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)

    def test_stops_at_goal(self):
        pp = PurePursuit([(0.0, 0.0), (1.0, 0.0)])
        self.assertEqual(pp(obs(0.98, 0.0, 0.0)), (0.0, 0.0))
        self.assertTrue(pp.done)


class TestFollowing(unittest.TestCase):
    def test_straight_line(self):
        path = [(0.5, 1.5), (2.5, 1.5)]
        sim, r, pp = follow(World(), path, (0.5, 1.5, 0.0))
        self.assertTrue(pp.done)
        self.assertLess(math.dist((r.x, r.y), path[-1]), 0.10)
        self.assertAlmostEqual(r.v, 0.0, places=3)        # stopped

    def test_l_shape_stays_close(self):
        path = [(0.5, 0.5), (2.0, 0.5), (2.0, 2.0)]
        sim, r, pp = follow(World(), path, (0.5, 0.5, 0.0))
        self.assertTrue(pp.done)
        worst = max(distance_to_path(path, row["x"], row["y"]) for row in sim.log)
        self.assertLess(worst, 0.10)                       # never more than 10 cm off

    def test_start_facing_wrong_way(self):
        path = [(1.5, 1.5), (0.5, 1.5)]
        sim, r, pp = follow(World(), path, (1.5, 1.5, 0.0))  # facing away from goal
        self.assertTrue(pp.done)
        self.assertLess(math.dist((r.x, r.y), path[-1]), 0.10)
        self.assertGreater(min(row["x"] for row in sim.log), 0.4)  # no big detour

    def test_astar_path_in_arena(self):
        world = default_arena()
        world.moving.clear()
        start, goal = (0.3, 0.3), (2.7, 2.7)
        path = plan_path(make_planning_grid(world), start, goal)
        sim, r, pp = follow(world, path, (*start, 0.0), seed=1)
        self.assertTrue(pp.done)
        self.assertFalse(sim.collided[0])
        self.assertLess(math.dist((r.x, r.y), goal), 0.20)   # FR5: within 20 cm
        self.assertLess(sim.t, 30.0)


if __name__ == "__main__":
    unittest.main()
