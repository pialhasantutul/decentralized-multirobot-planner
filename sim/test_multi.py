"""Tests for M17 (multi-robot planning). Run:  python -m unittest -v test_multi"""
import math
import random
import unittest

import numpy as np

from comm import InProcessBus, NeighbourTable, StateMessage
from multi_trials import (Agent, multi_summary, random_multi_arena, run_multi_batch,
                          run_multi_trial)
from planners.dwa_multi import DWAMulti, VisibleCarrot
from planners.orca import orca_halfplane, violation, violations
from planners.safety import SafetyLayer
from simulator import Observation
from world import Box, World


def obs(t, x, y, theta, v=0.0, w=0.0, d=(1.2, 1.2, 1.2), rid=0):
    return Observation(t, rid, x, y, theta, v, w, list(d))


def neighbour(i, x, y, theta=0.0, v=0.0, t=0.0, goal=(9.0, 9.0)):
    return StateMessage(i, t, x, y, theta, v, 0.0, goal[0], goal[1])


class TestORCA(unittest.TestCase):
    def test_head_on_current_velocity_not_allowed(self):
        # A and B drive straight at each other: 0.8 m apart after 2 s -> collision
        plane = orca_halfplane((0, 0), (0.2, 0), (1, 0), (-0.2, 0), 0.25, 2.0)
        self.assertGreater(violation((0.2, 0), [plane]), 0.0)
        self.assertEqual(violation((0.0, 0.0), [plane]), 0.0)     # stopping is allowed
        self.assertEqual(violation((0.15, 0.1), [plane]), 0.0)    # so is moving aside

    def test_reciprocal_planes_are_mirror_images(self):
        pa = orca_halfplane((0, 0), (0.2, 0), (1, 0), (-0.2, 0), 0.25, 2.0)
        pb = orca_halfplane((1, 0), (-0.2, 0), (0, 0), (0.2, 0), 0.25, 2.0)
        self.assertAlmostEqual(pa[1][0], -pb[1][0])               # opposite normals
        self.assertAlmostEqual(pa[0][0], -pb[0][0])               # each takes half

    def test_no_constraint_when_paths_do_not_meet(self):
        plane = orca_halfplane((0, 0), (0.2, 0), (1, 0.8), (-0.2, 0), 0.25, 2.0)
        self.assertEqual(violation((0.2, 0), [plane]), 0.0)

    def test_parked_neighbour_full_share(self):
        half = orca_halfplane((0, 0), (0.2, 0), (0.6, 0), (0, 0), 0.25, 2.0, share=0.5)
        full = orca_halfplane((0, 0), (0.2, 0), (0.6, 0), (0, 0), 0.25, 2.0, share=1.0)
        self.assertGreater(violation((0.2, 0), [full]), violation((0.2, 0), [half]))

    def test_overlapping_pushes_apart(self):
        plane = orca_halfplane((0, 0), (0, 0), (0.1, 0), (0, 0), 0.25, 2.0, dt=0.1)
        self.assertGreater(violation((0.1, 0), [plane]), 0.0)      # towards B: not allowed
        self.assertLess(violation((-0.2, 0), [plane]), violation((0.1, 0), [plane]))

    def test_vectorised_matches_scalar(self):
        planes = [orca_halfplane((0, 0), (0.2, 0), (1, 0), (-0.2, 0), 0.25, 2.0),
                  orca_halfplane((0, 0), (0.2, 0), (0.5, 0.5), (0, -0.2), 0.25, 2.0)]
        vx, vy = np.array([0.2, 0.0, 0.1]), np.array([0.0, 0.2, -0.1])
        vec = violations(vx, vy, planes)
        for k in range(3):
            self.assertAlmostEqual(vec[k], violation((vx[k], vy[k]), planes))


class TestSafetyLayer(unittest.TestCase):
    class Fixed:
        done, v_max = False, 0.2

        def __call__(self, o):
            return (0.2, 0.5)

    def test_fr7_stop_keeps_turning(self):
        s = SafetyLayer(self.Fixed(), None)
        self.assertEqual(s(obs(0, 1, 1, 0, d=(0.08, 1.2, 1.2))), (0.0, 0.5))
        self.assertEqual(s(obs(0, 1, 1, 0, d=(0.30, 1.2, 1.2))), (0.2, 0.5))
        self.assertEqual(s.stops, 1)

    def test_fr8_slow_without_messages(self):
        table = NeighbourTable(0, timeout=1.0)
        s = SafetyLayer(self.Fixed(), table)
        table.update([neighbour(1, 2, 2, t=0.0)], 0.0)
        self.assertEqual(s(obs(0.5, 1, 1, 0))[0], 0.2)          # heard 0.5 s ago: normal
        self.assertEqual(s(obs(1.6, 1, 1, 0))[0], 0.1)          # 1.6 s of silence: half speed
        self.assertEqual(s.slow_ticks, 1)

    def test_fr7b_neighbour_at_side_front(self):
        table = NeighbourTable(0)
        s = SafetyLayer(self.Fixed(), table)
        # neighbour body 2 cm away, 40 deg to our left: ToF cannot see it, messages can
        table.update([neighbour(1, 1 + 0.22 * math.cos(0.7), 1 + 0.22 * math.sin(0.7))], 0.0)
        self.assertEqual(s(obs(0.1, 1, 1, 0))[0], 0.0)

    def test_fr7b_ignores_neighbour_behind(self):
        table = NeighbourTable(0)
        s = SafetyLayer(self.Fixed(), table)
        table.update([neighbour(1, 0.78, 1.0)], 0.0)              # right behind us
        self.assertEqual(s(obs(0.1, 1, 1, 0))[0], 0.2)          # driving away is fine


class TestDWAMulti(unittest.TestCase):
    def test_ignores_far_neighbours(self):
        p = DWAMulti([(0.5, 1.5), (2.5, 1.5)])
        p.neighbours = [neighbour(1, 2.9, 0.1)]
        v, w = p(obs(0.0, 0.5, 1.5, 0.0, v=0.2))
        self.assertGreater(v, 0.1)

    def test_never_drives_into_predicted_robot(self):
        # a robot crosses right in front of us, from our right to our left
        p = DWAMulti([(0.5, 1.5), (2.5, 1.5)])
        p.neighbours = [neighbour(1, 0.95, 1.2, theta=math.pi / 2, v=0.2)]
        p(obs(0.0, 0.5, 1.5, 0.0, v=0.15))
        xs, ys = p.last_best
        tau = np.arange(1, len(xs) + 1) * p.sim_dt
        nx, ny = 0.95, 1.2 + 0.2 * tau
        self.assertGreater(np.min(np.hypot(xs - nx, ys - ny)), 0.2)

    def test_robot_hits_not_stored_as_walls(self):
        p = DWAMulti([(0.5, 1.5), (2.5, 1.5)])
        p.neighbours = [neighbour(1, 1.0, 1.5)]                   # 0.5 m ahead
        p(obs(0.0, 0.5, 1.5, 0.0, d=(0.30, 1.2, 1.2)))            # front ray hits it
        self.assertEqual(p.memory.points(), [])

    def test_replans_around_parked_robot(self):
        world = World(3.0, 3.0)
        p = DWAMulti([(0.5, 1.5), (2.5, 1.5)], world_map=world)
        # a robot parked at its own goal sits right on our straight path
        p.neighbours = [neighbour(1, 1.5, 1.5, goal=(1.5, 1.5))]
        p(obs(0.0, 0.5, 1.5, 0.0))
        self.assertEqual(p.replans, 1)
        path = p.path_follower.path
        self.assertTrue(all(math.dist(q, (1.5, 1.5)) > 0.2 for q in path))

    def test_parked_robot_makes_way(self):
        world = World(3.0, 3.0)
        p = DWAMulti([(0.5, 1.5), (1.5, 1.5)], world_map=world)
        p(obs(0.0, 1.5, 1.5, 0.0))                                # arrived
        self.assertTrue(p.done)
        # robot 1 is stuck right next to us; its goal is on the other side of us
        stuck = neighbour(1, 1.1, 1.5, goal=(2.5, 1.5))
        t = 0.0
        while p.mode in ("drive", "parked") and t < 5.0:
            t += 0.1
            p.neighbours = [stuck]
            p(obs(t, 1.5, 1.5, 0.0))
        self.assertEqual(p.mode, "yield")
        self.assertGreaterEqual(t, p.yield_wait)                  # waited yield_wait first
        self.assertFalse(p.at_home)                               # stepping aside: not finished
        self.assertGreater(math.dist(p.goal, (1.5, 1.5)), 0.3)    # moved its target aside
        self.assertGreater(abs(p.goal[1] - 1.5), 0.2)             # ...off robot 1's line
        # robot 1 has passed: go back home
        p.neighbours = [neighbour(1, 2.4, 1.5, goal=(2.5, 1.5), v=0.2)]
        p(obs(t + 0.1, 1.5, 1.8, 0.0))
        self.assertEqual(p.mode, "return")
        self.assertEqual(p.goal, (1.5, 1.5))

    def test_settles_when_close_but_blocked(self):
        # 12 cm from the goal (inside the 20 cm FR5 radius) for > 2 s: counts as arrived
        p = DWAMulti([(0.5, 1.5), (1.5, 1.5)], world_map=World(3.0, 3.0))
        t = 0.0
        while not p.done and t < 5.0:
            p(obs(t, 1.38, 1.5, math.pi / 2))                    # we never get closer
            t += 0.1
        self.assertTrue(p.done)
        self.assertGreater(t, p.settle_time)
        self.assertTrue(p.at_home)

    def test_parked_robot_ignores_passing_robot(self):
        p = DWAMulti([(0.5, 1.5), (1.5, 1.5)], world_map=World(3.0, 3.0))
        p(obs(0.0, 1.5, 1.5, 0.0))
        for k in range(50):                                       # drives by at 0.2 m/s
            p.neighbours = [neighbour(1, 1.2, 1.5, v=0.2, theta=math.pi / 2, goal=(1.2, 2.8))]
            p(obs(0.1 * k, 1.5, 1.5, 0.0))
        self.assertEqual(p.mode, "parked")

    def test_visible_carrot_not_behind_corner(self):
        world = World(3.0, 3.0)
        world.add_box(Box(1.0, 1.0, 1.5, 1.5))
        path = [(0.8, 1.7), (1.7, 1.7), (1.7, 0.5)]                # bends around the corner
        vc = VisibleCarrot(path, lookahead=0.6, world=world)
        c = vc.lookahead_point(1.6, 1.7)
        self.assertTrue(vc._line_free((1.6, 1.7), c))
        self.assertLess(math.dist((1.6, 1.7), c), 0.6)

    def test_arrives_next_to_box(self):
        # goal only 0.2 m from a box: the robot must still dare to drive there
        world = World(3.0, 3.0)
        world.add_box(Box(1.8, 1.3, 2.2, 1.7))
        bus = InProcessBus()
        bus.join(0)
        r = run_multi_trial(world, [((0.5, 1.5), 0.0, (1.6, 1.5), [(0.5, 1.5), (1.6, 1.5)])],
                            seed=1, time_limit=30.0)
        self.assertTrue(r[0]["success"])


class TestMultiTrials(unittest.TestCase):
    def test_arena_is_valid_and_repeatable(self):
        a = random_multi_arena(random.Random(3), 5)
        b = random_multi_arena(random.Random(3), 5)
        self.assertEqual([t[:3] for t in a[2]], [t[:3] for t in b[2]])
        world, _, tasks = a
        self.assertEqual(len(tasks), 5)
        for i, (s, h, g, path) in enumerate(tasks):
            self.assertGreaterEqual(math.dist(s, g), 1.0)
            self.assertFalse(world.hits_static(*s, 0.2))
            self.assertFalse(world.hits_static(*g, 0.2))
            for j, (s2, _, g2, _) in enumerate(tasks):
                if i != j:
                    self.assertGreaterEqual(math.dist(s, s2), 0.5)
                    self.assertGreaterEqual(math.dist(g, g2), 0.5)

    def test_two_robots_swap_head_on(self):
        # the classic test: two robots swap places on the same line
        world = World(3.0, 3.0)
        a, b = (0.5, 1.5), (2.5, 1.5)
        tasks = [(a, 0.0, b, [a, b]), (b, math.pi, a, [b, a])]
        rows = run_multi_trial(world, tasks, seed=0, time_limit=40.0)
        self.assertTrue(all(r["success"] for r in rows), rows)

    def test_four_robots_cross_in_the_middle(self):
        world = World(3.0, 3.0)
        pts = [(0.4, 1.5), (2.6, 1.5), (1.5, 0.4), (1.5, 2.6)]
        goals = [pts[1], pts[0], pts[3], pts[2]]
        tasks = [(s, math.atan2(g[1] - s[1], g[0] - s[0]), g, [s, g]) for s, g in zip(pts, goals)]
        rows = run_multi_trial(world, tasks, seed=0, time_limit=60.0)
        self.assertTrue(all(r["success"] for r in rows), rows)
        self.assertFalse(any(r["collided"] for r in rows))

    def test_agent_broadcasts(self):
        bus = InProcessBus(latency=0.0)
        for i in range(2):
            bus.join(i)
        a0 = Agent(0, [(0.5, 0.5), (2.5, 0.5)], bus)
        a1 = Agent(1, [(0.5, 2.5), (2.5, 2.5)], bus)
        a0(obs(0.0, 0.5, 0.5, 0.0))
        a1(obs(0.0, 0.5, 2.5, 0.0, rid=1))
        self.assertEqual([m.id for m in a1.planner.neighbours], [0])
        a0(obs(0.1, 0.5, 0.5, 0.0))
        self.assertEqual([m.id for m in a0.planner.neighbours], [1])

    def test_batch_and_summary(self):
        rows = run_multi_batch(n=2, n_robots=3, seed=4)
        self.assertEqual(len(rows), 6)
        text = multi_summary(rows)
        self.assertIn("robot success", text)
        self.assertIn("EVERY robot", text)


if __name__ == "__main__":
    unittest.main()
