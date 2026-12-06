"""Tests for M10 step 5. Run:  python -m unittest -v test_simulator"""
import csv
import math
import tempfile
import unittest
from pathlib import Path

import matplotlib
matplotlib.use("Agg")   # no window during tests

from robot import DiffDriveRobot
from simulator import LOG_COLUMNS, Simulation, square_script
from world import World, default_arena


def go(v, w):
    return lambda obs: (v, w)


class TestSimulation(unittest.TestCase):
    def test_drives_and_logs(self):
        sim = Simulation(World(), seed=0)
        r = sim.add_robot(DiffDriveRobot(0.5, 1.5, 0.0))
        sim.run({0: go(0.2, 0.0)}, duration=2.0)
        self.assertEqual(sim.steps, 100)          # 2 s at 50 Hz
        self.assertEqual(len(sim.log), 100)
        self.assertAlmostEqual(sim.t, 2.0)
        # 0.4 s to speed up (covers 0.04 m) + 1.6 s at 0.2 m/s = about 0.36 m
        self.assertAlmostEqual(r.x, 0.5 + 0.36, delta=0.01)
        self.assertFalse(sim.collided[0])

    def test_planner_runs_at_10_hz(self):
        calls = []
        sim = Simulation(World(), seed=0)
        sim.add_robot(DiffDriveRobot(1.5, 1.5))
        sim.run({0: lambda obs: calls.append(obs.t) or (0.0, 0.0)}, duration=1.0)
        self.assertEqual(len(calls), 10)
        self.assertAlmostEqual(calls[1] - calls[0], 0.1)

    def test_sensors_update_at_10_hz(self):
        sim = Simulation(World(), seed=0)
        sim.add_robot(DiffDriveRobot(2.4, 1.5, 0.0))  # wall 0.5 m ahead, noisy readings
        sim.run({}, duration=1.0)
        fronts = [row["d_front"] for row in sim.log]
        self.assertEqual(len(fronts), 50)
        for i in range(4, 50, 5):   # a new reading every 5th step, same value in between
            self.assertEqual(len(set(fronts[i:i + 5])), 1)
        self.assertGreater(len(set(fronts)), 5)  # but new readings do differ (noise)

    def test_observation_has_sensor_data(self):
        sim = Simulation(World(), seed=0)
        sim.add_robot(DiffDriveRobot(2.4, 1.5, 0.0))
        obs = sim.observe(sim.robots[0])
        self.assertEqual(len(obs.distances), 3)
        self.assertAlmostEqual(obs.distances[0], 0.5, delta=0.08)

    def test_crash_into_wall_stops_robot(self):
        sim = Simulation(World(), seed=0)
        r = sim.add_robot(DiffDriveRobot(2.5, 1.5, 0.0))
        sim.run({0: go(0.25, 0.0)}, duration=5.0)
        self.assertTrue(sim.collided[0])
        self.assertEqual(r.v, 0.0)
        self.assertLess(r.x, 2.92)               # stopped at the wall, not through it
        self.assertEqual(sim.log[-1]["collided"], 1)

    def test_two_robots_head_on(self):
        sim = Simulation(World(), seed=0)
        sim.add_robot(DiffDriveRobot(1.0, 1.5, 0.0, robot_id=0))
        sim.add_robot(DiffDriveRobot(2.0, 1.5, math.pi, robot_id=1))
        sim.run({0: go(0.2, 0.0), 1: go(0.2, 0.0)}, duration=5.0)
        self.assertTrue(sim.collided[0] and sim.collided[1])
        self.assertEqual(len(sim.log), 2 * 250)  # one row per robot per step

    def test_same_seed_same_log(self):
        logs = []
        for _ in range(2):
            sim = Simulation(default_arena(), seed=3)
            sim.add_robot(DiffDriveRobot(0.3, 1.5, 0.0))
            sim.run({0: square_script}, duration=5.0)
            logs.append(sim.log)
        self.assertEqual(logs[0], logs[1])

    def test_square_script_returns_home(self):
        sim = Simulation(default_arena(), seed=1)
        r = sim.add_robot(DiffDriveRobot(0.3, 1.5, 0.0))
        sim.run({0: square_script}, duration=16.0)
        self.assertFalse(sim.collided[0])
        self.assertAlmostEqual(r.x, 0.3, delta=0.05)
        self.assertAlmostEqual(r.y, 1.5, delta=0.05)

    def test_csv_file(self):
        sim = Simulation(World(), seed=0)
        sim.add_robot(DiffDriveRobot(1.5, 1.5))
        sim.run({0: go(0.1, 0.5)}, duration=1.0)
        with tempfile.TemporaryDirectory() as tmp:
            path = sim.save_csv(Path(tmp) / "sub" / "run.csv")
            with open(path, newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(list(rows[0].keys()), LOG_COLUMNS)
            self.assertEqual(len(rows), 50)
            self.assertAlmostEqual(float(rows[-1]["t"]), 1.0)


class TestViewer(unittest.TestCase):
    def test_keyboard_drives_robot(self):
        from viewer import Viewer
        sim = Simulation(default_arena(), seed=0)
        r = sim.add_robot(DiffDriveRobot(0.3, 1.5, 0.0))
        view = Viewer(sim, log_name="test_run")
        view.held.add("up")                 # pretend the Up key is held down
        for _ in range(25):                 # 25 frames = 1 s
            view.update()
        self.assertGreater(r.x, 0.4)
        view.held.clear()
        view.held.add("left")
        for _ in range(25):
            view.update()
        self.assertGreater(r.theta, 0.5)    # turned left
        view.saved = True                   # don't write a CSV during tests
        import matplotlib.pyplot as plt
        plt.close(view.fig)


    def test_script_stops_after_max_time(self):
        from viewer import Viewer
        sim = Simulation(default_arena(), seed=1)
        sim.add_robot(DiffDriveRobot(0.3, 1.5, 0.0))
        view = Viewer(sim, controllers={0: square_script}, max_time=16.0)
        for _ in range(500):                # 500 frames would be 20 s
            view.update()
        self.assertAlmostEqual(sim.t, 16.0)
        self.assertTrue(view.finished())
        self.assertIn("DONE", view.info.get_text())
        view.saved = True
        import matplotlib.pyplot as plt
        plt.close(view.fig)

    def test_ctrl_c_closes_window(self):
        from viewer import Viewer
        import matplotlib.pyplot as plt
        sim = Simulation(default_arena(), seed=0)
        sim.add_robot(DiffDriveRobot(0.3, 1.5, 0.0))
        view = Viewer(sim)
        view.saved = True
        view.stop_requested = True          # what the Ctrl+C handler does
        view.update()
        self.assertFalse(plt.fignum_exists(view.fig.number))
        self.assertEqual(sim.steps, 0)      # nothing simulated after Ctrl+C


if __name__ == "__main__":
    unittest.main()
