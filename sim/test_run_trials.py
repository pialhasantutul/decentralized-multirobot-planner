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


if __name__ == "__main__":
    unittest.main()
