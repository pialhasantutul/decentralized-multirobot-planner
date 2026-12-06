"""Tests for M12 step 2. Run:  python -m unittest -v test_dwa"""
import math
import unittest

import numpy as np

from planners.dwa import DWA
from robot import DiffDriveRobot
from simulator import Observation, Simulation
from world import Box, World


def obs(t, x, y, theta, v=0.0, w=0.0, d=(1.2, 1.2, 1.2)):
    return Observation(t, 0, x, y, theta, v, w, list(d))


def drive(world, start, goal, heading=0.0, limit=60.0, seed=1):
    dwa = DWA([start, goal])
    sim = Simulation(world, seed=seed)
    robot = sim.add_robot(DiffDriveRobot(*start, heading))
    while not dwa.done and not sim.collided[0] and sim.t < limit:
        sim.step({0: dwa})
    return dwa, sim, robot


class TestWindowAndArcs(unittest.TestCase):
    def test_window_respects_limits(self):
        d = DWA([(0, 0), (1, 0)])
        V, W = d.window(0.1, 0.5)
        self.assertAlmostEqual(V.min(), 0.0)                   # 0.1 - 0.5*0.3 -> clipped to 0
        self.assertAlmostEqual(V.max(), 0.2)                   # v_max
        self.assertAlmostEqual(W.min(), 0.5 - 0.9)             # 3 rad/s^2 * 0.3 s
        self.assertAlmostEqual(W.max(), 0.5 + 0.9)
        V, W = d.window(0.0, 1.9)
        self.assertLessEqual(W.max(), 2.0)                     # omega_max

    def test_straight_rollout(self):
        d = DWA([(0, 0), (1, 0)])
        xs, ys, th = d.rollout(0.0, 0.0, 0.0, np.array([0.2]), np.array([0.0]))
        self.assertAlmostEqual(xs[0, -1], 0.4)                 # 0.2 m/s for 2 s
        self.assertAlmostEqual(ys[0, -1], 0.0)

    def test_arc_rollout_stays_on_circle(self):
        d = DWA([(0, 0), (1, 0)])
        xs, ys, th = d.rollout(0.0, 0.0, 0.0, np.array([0.2]), np.array([1.0]))
        # circle of radius v/omega = 0.2 m, centred at (0, 0.2)
        r = np.hypot(xs[0], ys[0] - 0.2)
        self.assertTrue(np.allclose(r, 0.2))
        self.assertAlmostEqual(th[0, -1], 2.0)


class TestDecisions(unittest.TestCase):
    def test_stops_at_goal(self):
        d = DWA([(0.0, 0.0), (1.0, 0.0)])
        self.assertEqual(d(obs(0.0, 0.97, 0.0, 0.0)), (0.0, 0.0))
        self.assertTrue(d.done)

    def test_never_drives_into_obstacle_ahead(self):
        d = DWA([(0.5, 1.5), (2.5, 1.5)])
        # front sensor keeps seeing something 0.25 m ahead (at x = 0.85)
        for i in range(5):
            v, w = d(obs(i * 0.1, 0.5, 1.5, 0.0, v=0.15, d=(0.25, 1.2, 1.2)))
        self.assertLess(v, 0.15)                               # it slows down
        xs, ys = d.last_best
        gap = np.hypot(xs - 0.85, ys - 1.5).min()
        self.assertGreater(gap, d.safe_dist)                   # chosen arc stays clear

    def test_no_safe_arc_turns_on_spot(self):
        d = DWA([(1.0, 1.0), (2.0, 1.0)])
        o = obs(0.0, 1.0, 1.0, 0.0, d=(0.03, 0.03, 0.03))       # boxed in
        v, w = d(o)
        self.assertEqual(v, 0.0)
        self.assertNotEqual(w, 0.0)

    def test_detour_when_stuck(self):
        d = DWA([(0.5, 1.5), (2.5, 1.5)], stuck_time=3.0)
        for i in range(40):                                    # 4 s without progress
            d(obs(i * 0.1, 0.5, 1.5, 0.0, d=(0.2, 1.2, 0.6)))
        self.assertEqual(d.detours, 1)
        detour = d.path_follower.path[1]
        self.assertGreater(detour[1], 1.5)                     # left sees more space -> go left
        self.assertEqual(d.path_follower.path[-1], (2.5, 1.5))  # final goal unchanged


class TestDriving(unittest.TestCase):
    def test_empty_arena(self):
        dwa, sim, r = drive(World(), (0.5, 1.5), (2.5, 1.5))
        self.assertTrue(dwa.done)
        self.assertFalse(sim.collided[0])
        self.assertLess(math.dist((r.x, r.y), (2.5, 1.5)), 0.20)
        self.assertLess(sim.t, 15.0)

    def test_goes_around_unknown_box(self):
        world = World()
        box = world.add_box(Box.from_center(1.5, 1.5, 0.3, 0.4))
        dwa, sim, r = drive(world, (0.4, 1.5), (2.6, 1.5))     # path goes straight through the box
        self.assertTrue(dwa.done)
        self.assertFalse(sim.collided[0])
        self.assertLess(math.dist((r.x, r.y), (2.6, 1.5)), 0.20)
        gap = min(box.distance_to(row["x"], row["y"]) for row in sim.log) - 0.10
        self.assertGreater(gap, 0.03)                          # kept at least 3 cm away


if __name__ == "__main__":
    unittest.main()
