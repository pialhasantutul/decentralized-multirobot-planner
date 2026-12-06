"""Tests for M13 steps 2-3. Run:  python -m unittest -v test_tracker"""
import math
import unittest

import numpy as np

from planners.dwa_moving import DWAMoving
from planners.tracker import MovingTracker, Track
from robot import DiffDriveRobot
from simulator import Observation, Simulation
from world import Box, MovingObstacle, World


def obs(t, x, y, theta, d):
    return Observation(t, 0, x, y, theta, 0.0, 0.0, list(d))


class TestDetection(unittest.TestCase):
    def test_hit_where_a_ray_passed_is_moving(self):
        tr = MovingTracker()
        tr.update(obs(0.0, 1.0, 1.5, 0.0, [1.0, 1.2, 1.2]))   # front ray passes to x = 2.1
        flags = tr.update(obs(0.1, 1.0, 1.5, 0.0, [0.4, 1.2, 1.2]))  # now something at x = 1.5
        self.assertEqual(flags, [True, False, False])
        self.assertEqual(len(tr.tracks), 1)

    def test_same_wall_twice_is_not_moving(self):
        tr = MovingTracker()
        tr.update(obs(0.0, 1.0, 1.5, 0.0, [1.0, 1.2, 1.2]))
        flags = tr.update(obs(0.1, 1.0, 1.5, 0.0, [1.01, 1.2, 1.2]))  # same spot (+1 cm noise)
        self.assertEqual(flags, [False, False, False])

    def test_max_range_proves_nothing(self):
        tr = MovingTracker()
        tr.update(obs(0.0, 1.0, 1.5, 0.0, [1.2, 1.2, 1.2]))   # maybe a dropout
        flags = tr.update(obs(0.1, 1.0, 1.5, 0.0, [0.4, 1.2, 1.2]))
        self.assertEqual(flags, [False, False, False])

    def test_near_arena_wall_never_moving(self):
        tr = MovingTracker()
        tr.update(obs(0.0, 2.5, 1.5, 0.0, [1.0, 1.2, 1.2]))   # ray would pass the wall: ignore
        flags = tr.update(obs(0.1, 2.0, 1.5, 0.0, [0.86, 1.2, 1.2]))  # hit at x = 2.96
        self.assertEqual(flags, [False, False, False])

    def test_old_evidence_expires(self):
        tr = MovingTracker(free_window=2.0)
        tr.update(obs(0.0, 1.0, 1.5, 0.0, [1.0, 1.2, 1.2]))
        flags = tr.update(obs(2.5, 1.0, 1.5, 0.0, [0.4, 1.2, 1.2]))
        self.assertEqual(flags, [False, False, False])


class TestTracks(unittest.TestCase):
    def test_velocity_fit(self):
        tr = MovingTracker()
        hist = [(0.1 * i, 1.0 + 0.015 * i, 2.0) for i in range(10)]   # 0.15 m/s along +x
        vx, vy = tr._fit_velocity(hist)
        self.assertAlmostEqual(vx, 0.15, places=6)
        self.assertAlmostEqual(vy, 0.0, places=6)

    def test_velocity_capped(self):
        tr = MovingTracker(max_speed=0.3)
        vx, vy = tr._fit_velocity([(0.1 * i, 1.0 + 0.1 * i, 2.0) for i in range(5)])  # 1 m/s
        self.assertAlmostEqual(math.hypot(vx, vy), 0.3)

    def test_predict(self):
        t = Track(1.0, 1.0, vx=0.1, vy=-0.2, t_last=5.0)
        self.assertEqual(t.predict(6.0), (1.1, 0.8))

    def test_tracks_are_dropped(self):
        tr = MovingTracker(lost_after=0.7)
        tr.update(obs(0.0, 1.0, 1.5, 0.0, [1.0, 1.2, 1.2]))
        tr.update(obs(0.1, 1.0, 1.5, 0.0, [0.4, 1.2, 1.2]))
        self.assertEqual(len(tr.tracks), 1)
        tr.update(obs(1.0, 1.0, 1.5, math.pi, [1.2, 1.2, 1.2]))
        self.assertEqual(len(tr.tracks), 0)


class TestDWAMoving(unittest.TestCase):
    def test_avoids_where_obstacle_will_be(self):
        d = DWAMoving([(0.5, 1.5), (2.5, 1.5)])
        # a tracked obstacle 0.6 m ahead, coming straight at the robot
        d.tracker.tracks = [Track(1.2, 1.5, vx=-0.2, vy=0.0, t_last=0.0, hits=5)]
        V, W = d.window(0.2, 0.0)
        xs, ys, th = d.rollout(0.5, 1.5, 0.0, V, W)
        dyn = d._dynamic_clearance(obs(0.0, 0.5, 1.5, 0.0, [1.2] * 3), xs, ys)
        straight = int(np.argmin(np.abs(W) + np.abs(V - 0.2)))
        self.assertLess(dyn[straight], 0.0)      # going straight on would meet it
        self.assertGreater(dyn.max(), dyn[straight])

    def test_moving_hits_not_stored_as_walls(self):
        d = DWAMoving([(0.5, 1.5), (2.5, 1.5)])
        d._perceive(obs(0.0, 1.0, 1.5, 0.0, [1.0, 1.2, 1.2]))   # wall point at x = 2.1
        d._perceive(obs(0.1, 1.0, 1.5, 0.0, [0.4, 1.2, 1.2]))   # moving hit at x = 1.5
        pts = [(round(x, 2), round(y, 2)) for x, y in d.memory.points()]
        self.assertEqual(pts, [(2.1, 1.5)])                     # only the fixed point

    def test_static_arena_still_works(self):
        world = World()
        world.add_box(Box.from_center(1.5, 1.5, 0.3, 0.4))
        d = DWAMoving([(0.4, 1.5), (2.6, 1.5)])
        sim = Simulation(world, seed=1)
        r = sim.add_robot(DiffDriveRobot(0.4, 1.5, 0.0))
        while not d.done and not sim.collided[0] and sim.t < 60:
            sim.step({0: d})
        self.assertTrue(d.done)
        self.assertFalse(sim.collided[0])

    def test_dodges_crossing_obstacle(self):
        """An obstacle crosses the robot's path head-on; the robot must not be hit."""
        world = World()
        world.add_moving(MovingObstacle(2.6, 1.5, -0.15, 0.0, radius=0.1))
        d = DWAMoving([(0.4, 1.5), (2.6, 1.0)])
        sim = Simulation(world, seed=2)
        sim.add_robot(DiffDriveRobot(0.4, 1.5, 0.0))
        while not d.done and not sim.collided[0] and sim.t < 60:
            sim.step({0: d})
        self.assertFalse(sim.collided[0])


if __name__ == "__main__":
    unittest.main()
