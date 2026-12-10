"""Tests for M19-M20 (dataset, MLP, int8, rule baseline). Run:  python -m unittest -v test_mlp"""
import math
import random
import tempfile
import unittest
from pathlib import Path

import numpy as np

from comm import StateMessage
from make_dataset import collect
from multi_trials import random_multi_arena, run_multi_batch, run_multi_trial
from planners.dwa_multi import DWAMulti
from planners.features import BASE14, EXT30, make_features
from planners.mlp import MLP, Int8MLP, MLPPlanner, _qparams, train
from planners.rule_based import RuleBased
from simulator import Observation
from train_mlp import fit_and_export
from world import Box, World


def obs(t, x, y, theta, v=0.0, w=0.0, d=(1.2, 1.2, 1.2), rid=0):
    return Observation(t, rid, x, y, theta, v, w, list(d))


def nb(i, x, y, theta=0.0, v=0.0, t=0.0, goal=(9.0, 9.0)):
    return StateMessage(i, t, x, y, theta, v, 0.0, goal[0], goal[1])


class TestFeatures(unittest.TestCase):
    def test_sizes_and_base_is_prefix(self):
        o = obs(1.0, 1.0, 1.0, 0.3, 0.1, 0.5, (0.6, 1.2, 0.3))
        n = [nb(1, 1.5, 1.2, v=0.1), nb(2, 0.5, 0.5)]
        w = World(3, 3)
        a = make_features(o, (0.7, 1.2, 0.4), (1.5, 1.5), (2.5, 2.5), n, "base14")
        b = make_features(o, (0.7, 1.2, 0.4), (1.5, 1.5), (2.5, 2.5), n, "ext30", w)
        self.assertEqual(len(a), len(BASE14))
        self.assertEqual(len(b), len(EXT30))
        np.testing.assert_allclose(a, b[:14])
        self.assertEqual(a.dtype, np.float32)

    def test_scaling(self):
        o = obs(0.0, 1.0, 1.0, 0.0, 0.1, 1.0, (0.6, 1.2, 0.3))
        f = make_features(o, None, (1.0, 1.3), (2, 2), [])
        np.testing.assert_allclose(f[:6], [0.5, 1.0, 0.25, 0.5, 1.0, 0.25], atol=1e-6)
        self.assertAlmostEqual(f[6], 0.5, places=5)          # carrot 0.3 m away / 0.6
        self.assertAlmostEqual(f[7], 0.5, places=5)          # 90 deg to the LEFT -> +0.5
        self.assertAlmostEqual(f[8], 0.5, places=5)          # v 0.1 / 0.2
        self.assertAlmostEqual(f[9], 0.5, places=5)          # omega 1 / 2
        np.testing.assert_allclose(f[10:14], 0.0)            # no neighbour

    def test_neighbour_in_robot_frame(self):
        o = obs(0.0, 1.0, 1.0, math.pi / 2)                  # facing +y
        # neighbour 0.4 m in front (world +y), driving towards us at 0.2 m/s
        f = make_features(o, None, (1, 2), (1, 2), [nb(1, 1.0, 1.4, -math.pi / 2, 0.2)])
        self.assertAlmostEqual(f[10], 0.2, places=5)         # 0.4 / 2 ahead
        self.assertAlmostEqual(f[11], 0.0, places=5)
        self.assertAlmostEqual(f[12], -0.5, places=5)        # closing at 0.2 / 0.4
        # a neighbour on our LEFT (world -x when facing +y)
        f = make_features(o, None, (1, 2), (1, 2), [nb(1, 0.6, 1.0)])
        self.assertGreater(f[11], 0.1)

    def test_nearest_neighbour_first_and_far_ignored(self):
        o = obs(0.0, 1.0, 1.0, 0.0)
        f = make_features(o, None, (2, 1), (2, 1), [nb(1, 2.0, 1.0), nb(2, 1.5, 1.0)])
        self.assertAlmostEqual(f[10], 0.25, places=5)        # the one 0.5 m away
        f = make_features(o, None, (2, 1), (2, 1), [nb(1, 3.5, 1.0)])
        np.testing.assert_allclose(f[10:14], 0.0)            # 2.5 m away: ignored

    def test_message_age_moves_neighbour(self):
        o = obs(1.0, 1.0, 1.0, 0.0)
        f = make_features(o, None, (2, 1), (2, 1), [nb(1, 1.5, 1.0, 0.0, 0.2, t=0.5)])
        self.assertAlmostEqual(f[10], 0.6 / 2, places=5)     # 1.5 + 0.2 * 0.5 = 1.6

    def test_map_rays(self):
        w = World(3, 3)
        w.add_box(Box(1.5, 0.0, 1.7, 3.0))                   # a wall-like box at x = 1.5
        o = obs(0.0, 1.0, 1.0, 0.0)
        f = make_features(o, None, (2, 1), (2, 1), [], "ext30", w)
        self.assertAlmostEqual(f[22], 0.4, places=5)         # ahead: 1.5 - 1.0 - 0.1
        self.assertAlmostEqual(f[26], 0.9, places=5)         # behind: wall at x = 0
        self.assertTrue(np.all(f[22:30] <= 1.0) and np.all(f[22:30] >= 0.0))


class TestMLP(unittest.TestCase):
    def test_gradients_match_finite_differences(self):
        rng = np.random.default_rng(0)
        net = MLP([4, 5, 3, 2], seed=1)
        for W in net.W:
            W[:] = W.astype(np.float64)
        X = rng.normal(size=(6, 4)).astype(np.float32)
        Y = rng.normal(size=(6, 2)).astype(np.float32)
        _, gW, gb = net.loss_and_grads(X, Y)
        eps = 1e-3
        for layer in range(3):
            i, j = 0, 1
            old = net.W[layer][i, j]
            net.W[layer][i, j] = old + eps
            lp = net.loss_and_grads(X, Y)[0]
            net.W[layer][i, j] = old - eps
            lm = net.loss_and_grads(X, Y)[0]
            net.W[layer][i, j] = old
            self.assertAlmostEqual((lp - lm) / (2 * eps), gW[layer][i, j], places=2)
            old = net.b[layer][0]
            net.b[layer][0] = old + eps
            lp = net.loss_and_grads(X, Y)[0]
            net.b[layer][0] = old - eps
            lm = net.loss_and_grads(X, Y)[0]
            net.b[layer][0] = old
            self.assertAlmostEqual((lp - lm) / (2 * eps), gb[layer][0], places=2)

    def test_learns_a_simple_function(self):
        rng = np.random.default_rng(0)
        X = rng.uniform(-1, 1, (3000, 3)).astype(np.float32)
        Y = np.stack([np.maximum(X[:, 0], 0) * 0.8, 0.5 * X[:, 1] - 0.3 * X[:, 2]], 1).astype(np.float32)
        net = MLP([3, 16, 16, 2], seed=0)
        hist = train(net, X, Y, X, Y, epochs=30, batch=64, log=None)
        self.assertLess(hist[-1][2], 0.002)
        self.assertLess(hist[-1][2], hist[0][2] / 10)

    def test_save_load_roundtrip(self):
        net = MLP([14, 8, 2], seed=3)
        x = np.random.default_rng(0).normal(size=(5, 14)).astype(np.float32)
        with tempfile.TemporaryDirectory() as d:
            p = net.save(Path(d) / "m.npz", note="x")
            back = MLP.load(p)
        np.testing.assert_allclose(net(x), back(x))
        self.assertEqual(back.feature_set, "base14")
        self.assertEqual(back.meta["note"], "x")


class TestInt8(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(0)
        self.X = rng.uniform(-1, 1, (2000, 14)).astype(np.float32)
        Y = np.stack([np.tanh(self.X[:, 0] + self.X[:, 1]), self.X[:, 2] * self.X[:, 3]], 1)
        self.net = MLP([14, 32, 32, 2], seed=0)
        train(self.net, self.X, Y.astype(np.float32), epochs=10, log=None)
        self.q = Int8MLP(self.net, self.X)

    def test_zero_is_exact(self):
        for lo, hi in ((-1, 1), (0, 3.2), (-0.5, 0.1)):
            s, zp = _qparams(lo, hi)
            self.assertEqual(round(0 / s) + zp, zp)
            self.assertTrue(-128 <= zp <= 127)

    def test_close_to_float(self):
        f, q = self.net(self.X), self.q(self.X)
        rng = np.abs(f).max()
        self.assertLess(np.abs(f - q).mean(), 0.02 * rng)

    def test_weights_are_int8_and_small(self):
        for L in self.q.layers:
            self.assertEqual(L["Wq"].dtype, np.int8)
            self.assertLessEqual(np.abs(L["Wq"].astype(int)).max(), 127)
        self.assertLess(self.q.size_bytes, 100 * 1024)       # AIR2: <= 100 KB

    def test_single_vector(self):
        y = self.q(self.X[0])
        self.assertEqual(y.shape, (2,))
        np.testing.assert_allclose(y, self.q(self.X[:1])[0])

    def test_c_header(self):
        with tempfile.TemporaryDirectory() as d:
            p = self.q.to_c_header(Path(d) / "m.h", BASE14)
            text = Path(p).read_text()
        self.assertIn("#define MLP_N_IN 14", text)
        self.assertIn("static const int8_t L0_W[32][14]", text)
        self.assertIn("static const int8_t L2_W[2][32]", text)
        self.assertIn("carrot_bearing", text)


class TestPlanners(unittest.TestCase):
    def _single(self, planner_cls, seed=3, **kw):
        w = World(3, 3)
        w.add_box(Box.from_center(1.5, 1.5, 0.3, 0.3))
        path = [(0.5, 1.4), (1.5, 1.0), (2.5, 1.4)]
        tasks = [((0.5, 1.4), -0.4, (2.5, 1.4), path)]
        return run_multi_trial(w, tasks, planner_cls, seed=seed, planner_kwargs=kw or None,
                               agents_out=(ag := []), time_limit=40), ag[0]

    def test_teacher_without_model_drives_exactly_like_expert(self):
        rng = random.Random(5)
        world, grid, tasks = random_multi_arena(rng, 3)
        a = run_multi_trial(world, tasks, DWAMulti, seed=7)
        b = run_multi_trial(world, tasks, MLPPlanner, seed=7,
                            planner_kwargs=dict(teacher=True, model=False, beta=1.0))
        for ra, rb in zip(a, b):
            self.assertEqual(ra["final_error"], rb["final_error"])
            self.assertEqual(ra["time"], rb["time"])

    def test_teacher_records_samples(self):
        rows, agent = self._single(MLPPlanner, teacher=True, model=False, beta=1.0)
        p = agent.planner
        self.assertTrue(rows[0]["success"])
        self.assertGreater(len(p.samples_x), 50)
        self.assertEqual(len(p.samples_x), len(p.samples_y))
        self.assertEqual(len(p.samples_x[0]), 30)
        y = np.array(p.samples_y)
        self.assertTrue(np.all(y[:, 0] >= 0) and np.all(y[:, 0] <= 1.0 + 1e-6))

    def test_mlp_output_is_clipped_and_slows_at_goal(self):
        class Const:
            sizes = [14, 2]
            feature_set = "base14"

            def __call__(self, X):
                return np.array([[5.0, -9.0]], np.float32)     # far outside the limits
        p = MLPPlanner([(0, 0), (1, 0)], policy=Const())
        v, w = p(obs(0.0, 0.2, 0.0, 0.0))
        self.assertAlmostEqual(v, 0.2)
        self.assertAlmostEqual(w, -2.0)
        v, w = p(obs(0.1, 0.9, 0.0, 0.0))                     # 0.1 m from the goal
        self.assertLess(v, 0.1)

    def test_rule_stops_and_turns_to_free_side(self):
        p = RuleBased([(0, 1), (2, 1)])
        v, w = p(obs(0.0, 0.5, 1.0, 0.0, d=(0.15, 0.3, 1.0)))
        self.assertEqual(v, 0.0)
        self.assertLess(w, 0)                                  # right side is free
        v, w = p(obs(0.1, 0.5, 1.0, 0.0, d=(1.2, 1.2, 1.2)))
        self.assertGreater(v, 0.1)

    def test_rule_stops_for_neighbour_ahead(self):
        p = RuleBased([(0, 1), (2, 1)])
        p.neighbours = [nb(1, 0.8, 1.0, math.pi, 0.1)]
        v, w = p(obs(0.0, 0.5, 1.0, 0.0))
        self.assertEqual(v, 0.0)
        self.assertLess(w, 0)                                  # keep right

    def test_rule_reaches_goal(self):
        rows, _ = self._single(RuleBased)
        self.assertTrue(rows[0]["success"])


class _Const:
    """Fake policy: always the same (v/0.2, omega/2.0) output."""
    sizes = [14, 2]
    feature_set = "base14"

    def __init__(self, v, w=0.0):
        self.y = np.array([[v / 0.2, w / 2.0]], np.float32)

    def __call__(self, X):
        return self.y


class TestShield(unittest.TestCase):
    """M20b: the shield keeps a safe MLP command, and hands an unsafe one to DWA."""

    def _planner(self, v, mode="dwa", box=None):
        w = World(3, 3)
        if box:
            w.add_box(Box.from_center(*box))
        return MLPPlanner([(0.5, 1.5), (2.5, 1.5)], policy=_Const(v), world_map=w,
                          shield=True, shield_mode=mode)

    def test_safe_command_is_kept(self):
        p = self._planner(0.15)
        v, w = p(obs(0.0, 0.5, 1.5, 0.0, v=0.15))
        self.assertAlmostEqual(v, 0.15, places=5)
        self.assertAlmostEqual(w, 0.0, places=5)
        self.assertEqual(p.shield_fixes, 0)

    def test_unsafe_command_goes_to_dwa(self):
        # a box 0.3 m ahead and the MLP says "full speed straight on"
        p = self._planner(0.2, box=(0.95, 1.5, 0.2, 0.6))
        o = obs(0.0, 0.5, 1.5, 0.0, v=0.2)
        v, w = p(o)
        self.assertEqual(p.shield_fixes, 1)
        # the answer is exactly what the DWA expert picks in this state
        ref = self._planner(0.2, box=(0.95, 1.5, 0.2, 0.6))
        ref._obs = o
        ref._perceive(o)
        ev, ew = ref._choose(o)
        self.assertAlmostEqual(v, ev, places=6)
        self.assertAlmostEqual(w, ew, places=6)
        self.assertLess(v, 0.2)

    def test_dwa_shield_robot_with_reckless_policy_never_crashes(self):
        # the policy always drives full speed straight; a box is on the way
        w = World(3, 3)
        w.add_box(Box.from_center(1.5, 1.5, 0.3, 0.3))
        path = [(0.5, 1.4), (1.5, 1.0), (2.5, 1.4)]
        tasks = [((0.5, 1.4), 0.0, (2.5, 1.4), path)]
        for mode in ("dwa", "arcs"):
            rows = run_multi_trial(w, tasks, MLPPlanner, seed=3, time_limit=20,
                                   planner_kwargs=dict(policy=_Const(0.2), shield=True,
                                                       shield_mode=mode))
            self.assertFalse(rows[0]["collided"], mode)

    def test_batch_planner_uses_dwa_shield(self):
        from multi_trials import PLANNER_KWARGS
        self.assertTrue(PLANNER_KWARGS["mlp_int8_shield"]["shield"])
        self.assertEqual(MLPPlanner([(0, 0), (1, 0)], policy=_Const(0.1)).shield_mode, "dwa")
        rows = run_multi_batch(2, 3, seed=2, planner="mlp_int8_shield")
        self.assertFalse(any(r["collided"] for r in rows))


class TestPipeline(unittest.TestCase):
    def test_collect_train_and_drive(self):
        X, Y, ok = collect(2, robots=(3,), seed=11)
        self.assertEqual(X.shape[1], 30)
        self.assertEqual(len(X), len(Y))
        self.assertGreater(ok, 0.5)
        with tempfile.TemporaryDirectory() as d:
            data = Path(d) / "r.npz"
            np.savez(data, X=X, Y=Y)
            model = Path(d) / "m.npz"
            net, res = fit_and_export([data], "base14", [16, 16], model, epochs=3, log=None)
            for f in ("m_int8.h", "m_calib.npy", "m.npz"):
                self.assertTrue((Path(d) / f).exists())
            self.assertLess(res["int8_bytes"], 100 * 1024)
            for name in ("mlp", "mlp_int8"):
                rows = run_multi_batch(1, 2, seed=4, planner=name,
                                       planner_kwargs={"model": str(model)})
                self.assertEqual(len(rows), 2)

    def test_rule_batch(self):
        rows = run_multi_batch(2, 3, seed=1, planner="rule")
        self.assertEqual(len(rows), 6)


if __name__ == "__main__":
    unittest.main()
