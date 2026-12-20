"""Tests for M17b (3D demo). Run:  python -m unittest -v test_demo3d

The DemoRun tests need only numpy. The Scene3D tests need PyVista
(pip install -r requirements-3d.txt) and are skipped without it."""
import math
import random
import unittest

import numpy as np

from demo3d import DemoRun, build_parser, pose_matrix, robot_parts
from multi_trials import PLANNER_KWARGS, PLANNERS, random_multi_arena, run_multi_trial

try:
    import pyvista as pv
except ImportError:          # the 3D library is optional for the other tests
    pv = None


def same_as_2d(planner, n_robots=5, seed=1):
    """Run one arena in the 3D demo loop and in the 2D trial code; return both."""
    world, _, tasks = random_multi_arena(random.Random(seed), n_robots, 3.0)
    demo = DemoRun(world=world, tasks=tasks, planner=planner, seed=seed)
    demo.run_to_end()
    world2, _, tasks2 = random_multi_arena(random.Random(seed), n_robots, 3.0)
    rows = run_multi_trial(world2, tasks2, PLANNERS[planner], seed=seed,
                           planner_kwargs=PLANNER_KWARGS.get(planner))
    return demo, rows


class TestSamePlannersAs2D(unittest.TestCase):
    """The 3D demo must drive the robots exactly like the 2D experiments."""

    def check(self, planner):
        demo, rows = same_as_2d(planner)
        for row in rows:
            r = demo.sim.robots[row["robot"]]
            self.assertEqual(demo.reached(row["robot"]), row["success"])
            self.assertEqual(demo.sim.collided[row["robot"]], row["collided"])
            self.assertAlmostEqual(math.dist((r.x, r.y), (row["goal_x"], row["goal_y"])),
                                   row["final_error"], places=3)

    def test_dwa_multi(self):
        self.check("dwa_multi")

    def test_mlp_int8_shield(self):
        self.check("mlp_int8_shield")


class TestDemoRun(unittest.TestCase):
    def setUp(self):
        self.run = DemoRun(n_robots=5, planner="dwa_multi", seed=1)

    def test_robots_move_and_trails_grow(self):
        start = [(r.x, r.y) for r in self.run.sim.robots]
        self.run.step(150)                     # 3 s
        self.assertAlmostEqual(self.run.sim.t, 3.0)
        moved = [math.dist(s, (r.x, r.y)) for s, r in zip(start, self.run.sim.robots)]
        self.assertTrue(all(m > 0.05 for m in moved))
        self.assertEqual(len(self.run.trails[0]), 1 + 150 // 5)

    def test_rays(self):
        self.run.step(50)
        for i in range(5):
            segs = self.run.ray_segments(i)
            self.assertEqual(len(segs), 3)
            for (a, b, hit), d in zip(segs, self.run.sim.distances[i]):
                self.assertAlmostEqual(math.dist(a, b), d, places=6)
                self.assertEqual(hit, d < 1.2 - 1e-6)

    def test_finishes_and_status(self):
        self.run.run_to_end()
        st = self.run.status()
        self.assertTrue(self.run.finished)
        self.assertEqual(st["robots"], 5)
        self.assertEqual(st["crashed"], 0)
        self.assertGreaterEqual(st["reached"], 4)
        t = self.run.sim.t
        self.run.step(100)                     # finished -> nothing moves any more
        self.assertEqual(self.run.sim.t, t)


class TestHelpers(unittest.TestCase):
    def test_pose_matrix(self):
        m = pose_matrix(1.0, 2.0, math.pi / 2)
        p = m @ np.array([0.1, 0.0, 0.05, 1.0])   # a point 10 cm in front of the robot
        np.testing.assert_allclose(p[:3], [1.0, 2.1, 0.05], atol=1e-12)

    def test_parser_defaults(self):
        a = build_parser().parse_args([])
        self.assertEqual((a.robots, a.planner, a.seed), (5, "dwa_multi", 1))
        a = build_parser().parse_args(["--robots", "10", "--planner", "mlp_int8_shield"])
        self.assertEqual((a.robots, a.planner), (10, "mlp_int8_shield"))


@unittest.skipIf(pv is None, "PyVista not installed")
class TestScene3D(unittest.TestCase):
    def test_robot_model_size(self):
        parts = robot_parts()
        b = np.array(pv.merge([m for m, _, _ in parts]).bounds)
        self.assertLessEqual(b[1] - b[0], 0.20 + 1e-6)     # fits the 0.10 m body circle
        self.assertAlmostEqual(b[4], 0.0, places=3)        # wheels touch the floor
        self.assertLess(b[5], 0.12)                        # small robot

    def test_scene_follows_the_simulation(self):
        from demo3d import Scene3D
        run = DemoRun(n_robots=3, planner="dwa_multi", seed=2)
        pl = pv.Plotter(off_screen=True)
        scene = Scene3D(run, pl)
        run.step(100)
        scene.update()
        for r in run.sim.robots:
            for act, _ in scene.robot_actors[r.id]:
                np.testing.assert_allclose(np.array(act.user_matrix),
                                           pose_matrix(r.x, r.y, r.theta), atol=1e-9)
            for mesh, (a, b, _) in zip(scene.ray_meshes[r.id], run.ray_segments(r.id)):
                np.testing.assert_allclose(mesh.points[:, :2], [a, b], atol=1e-6)
        for cam in scene.CAMERAS:
            scene.set_camera(cam)
        n = len(pl.renderer.actors)
        self.assertGreater(n, 0)
        scene.remove()                          # N key: new arena in the same window
        self.assertEqual(len(pl.renderer.actors), 0)
        Scene3D(DemoRun(n_robots=3, seed=3), pl)
        self.assertEqual(len(pl.renderer.actors), n)
        pl.close()


if __name__ == "__main__":
    unittest.main()
