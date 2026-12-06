"""Tests for M11 step 3. Run:  python -m unittest -v test_run_trials"""
import csv
import math
import tempfile
import unittest
from pathlib import Path

import matplotlib
matplotlib.use("Agg")

from planners.astar import make_planning_grid
from robot import DiffDriveRobot
from run_trials import make_tasks, run_batch, run_trial, static_arena, summary
from simulator import Simulation


class TestTasks(unittest.TestCase):
    def test_tasks_are_valid_and_repeatable(self):
        world = static_arena()
        grid = make_planning_grid(world)
        a = make_tasks(30, 7, grid, world)
        b = make_tasks(30, 7, grid, world)
        self.assertEqual(a, b)                                  # same seed, same tasks
        for (s, heading, g) in a:
            self.assertGreaterEqual(math.dist(s, g), 1.0)
            self.assertFalse(world.hits_static(*s, 0.15))       # never squeezed against a box
            self.assertFalse(world.hits_static(*g, 0.15))
        self.assertNotEqual(a, make_tasks(30, 8, grid, world))  # other seed, other tasks


class TestTrials(unittest.TestCase):
    def test_single_trial(self):
        world = static_arena()
        r = run_trial(world, make_planning_grid(world), (0.3, 0.3), 0.0, (2.7, 2.7))
        self.assertTrue(r["success"])
        self.assertLess(r["final_error"], 0.20)

    def test_goal_in_box_has_no_path(self):
        world = static_arena()
        r = run_trial(world, make_planning_grid(world), (0.3, 0.3), 0.0, (1.0, 1.0))
        self.assertFalse(r["path_found"])
        self.assertFalse(r["success"])

    def test_batch_pass_criterion(self):
        """M11 pass: reaches the goal within 20 cm in the static map."""
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "trials.csv"
            res = run_batch(50, seed=0, out=out)
            with open(out, newline="") as f:
                rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 50)
        self.assertEqual(sum(r["success"] for r in res), 50)
        self.assertEqual(sum(r["collided"] for r in res), 0)
        self.assertIn("success: 50 (100 %)", summary(res))


class TestViewerGoal(unittest.TestCase):
    def test_click_goal_drives_robot_there(self):
        import matplotlib.pyplot as plt
        from viewer import Viewer
        world = static_arena()
        sim = Simulation(world, seed=0)
        r = sim.add_robot(DiffDriveRobot(0.3, 0.3, 0.0))
        view = Viewer(sim, controllers={}, log_name="test", log_dir="m11")
        view.saved = True
        self.assertEqual(view.log_path.parent.name, "m11")
        self.assertFalse(view.set_goal(1.0, 1.0))               # inside a box: refused
        self.assertTrue(view.set_goal(2.5, 0.5))
        for _ in range(500):                                    # up to 40 s
            view.update()
            if view.follower.done:
                break
        self.assertTrue(view.follower.done)
        self.assertLess(math.dist((r.x, r.y), (2.5, 0.5)), 0.20)
        self.assertIn("REACHED", view.info.get_text())
        plt.close(view.fig)


class TestDWATrials(unittest.TestCase):
    def test_random_box_arenas(self):
        import random
        from planners.astar import plan_path
        from run_trials import random_box_arena
        a = [random_box_arena(random.Random(4)) for _ in range(2)]
        self.assertEqual([b.xmin for b in a[0][0].boxes], [b.xmin for b in a[1][0].boxes])
        rng = random.Random(0)
        for _ in range(20):
            w, s, h, g = random_box_arena(rng)
            self.assertTrue(3 <= len(w.boxes) <= 5)
            for b in w.boxes:
                self.assertGreaterEqual(b.distance_to(*s), 0.35)   # start and goal are clear
                self.assertGreaterEqual(b.distance_to(*g), 0.35)
                self.assertTrue(0.19 <= b.xmax - b.xmin <= 0.41)
            self.assertIsNotNone(plan_path(make_planning_grid(w), s, g, world=w))  # solvable

    def test_small_dwa_batch(self):
        from run_trials import run_dwa_batch
        res = run_dwa_batch(10, seed=0)
        self.assertGreaterEqual(sum(r["success"] for r in res), 8)
        for r in res:
            if r["success"]:
                self.assertLess(r["final_error"], 0.20)

    def test_viewer_shows_dwa_memory(self):
        import random
        import matplotlib.pyplot as plt
        from planners.dwa import DWA
        from run_trials import random_box_arena
        from viewer import Viewer
        w, s, h, g = random_box_arena(random.Random(3))
        sim = Simulation(w, seed=3)
        sim.add_robot(DiffDriveRobot(*s, h))
        view = Viewer(sim, controllers={0: DWA([s, g])}, log_dir="m12")
        view.saved = True
        for _ in range(100):
            view.update()
        self.assertGreater(len(view.memory_dots.get_xdata()), 0)   # red dots drawn
        self.assertIn("detours", view.info.get_text())
        # a click in DWA mode gives DWA a new goal (no A*, no map knowledge)
        r = sim.robots[0]
        self.assertTrue(view.set_goal(r.x + 0.03, r.y + 0.08))   # even a very close goal
        self.assertIsInstance(view.controllers[0], DWA)
        self.assertIsNone(view.follower)
        for _ in range(50):
            view.update()
        plt.close(view.fig)

    def test_astar_click_very_close_goal_does_not_crash(self):
        import matplotlib.pyplot as plt
        from viewer import Viewer
        sim = Simulation(static_arena(), seed=0)
        r = sim.add_robot(DiffDriveRobot(0.3, 0.3, 0.0))
        view = Viewer(sim, controllers={}, log_dir="m11")
        view.saved = True
        self.assertTrue(view.set_goal(0.33, 0.35))             # same 10 cm cell as the robot
        for _ in range(50):
            view.update()
        plt.close(view.fig)


class TestMovingObstacleArenas(unittest.TestCase):
    def test_add_moving_obstacles(self):
        import random
        from run_trials import add_moving_obstacles, random_box_arena
        rng = random.Random(0)
        for k in (1, 2, 3):
            w, s, h, g = random_box_arena(rng)
            add_moving_obstacles(w, rng, k, s, g)
            self.assertEqual(len(w.moving), k)
            for m in w.moving:
                speed = math.hypot(m.vx, m.vy)
                self.assertTrue(0.1 <= speed <= 0.2)
                self.assertGreaterEqual(math.dist((m.x, m.y), s), 0.6)
                self.assertGreaterEqual(math.dist((m.x, m.y), g), 0.6)
                self.assertFalse(w.hits_static(m.x, m.y, m.radius))

    def test_batch_counts_moving_hits(self):
        from run_trials import run_dwa_batch
        res = run_dwa_batch(5, seed=0, n_moving=1)
        self.assertTrue(all(r["moving"] == 1 for r in res))
        self.assertIn("hit a moving obstacle", summary(res))
        for r in res:
            if r["hit_moving"]:
                self.assertTrue(r["collided"])


if __name__ == "__main__":
    unittest.main()
