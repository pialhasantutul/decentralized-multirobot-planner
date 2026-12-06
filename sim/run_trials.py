"""
M11 step 3: batch trial runner.

Runs many start -> goal trips with random (but seeded, so repeatable) start
and goal points, and records for each trip: success, time, final distance
to the goal, path length, collision. Saves a CSV in experiments/ and prints
a summary. Later modules (DWA, ORCA, MLP) will reuse this.

Run:   python run_trials.py            (100 trials, A* + pure pursuit)
       python run_trials.py --n 20 --seed 5
"""
import argparse
import csv
import math
import random
from pathlib import Path

from planners.astar import make_planning_grid, path_length, plan_path, world_to_cell
from planners.pure_pursuit import PurePursuit
from robot import DiffDriveRobot
from simulator import REPO_ROOT, Simulation
from world import default_arena

GOAL_RADIUS = 0.20       # FR5: goal reached = within 0.20 m
TIME_LIMIT = 60.0        # s
MIN_TRIP = 1.0           # m, start and goal at least this far apart


def static_arena():
    w = default_arena()
    w.moving.clear()     # M11 = static map
    return w


def random_free_point(rng, grid, world, margin=0.3, clearance=0.15):
    """A random point whose cell is free AND that is >= clearance from walls/boxes
    (like placing the real robot: never squeezed against a box)."""
    while True:
        x = rng.uniform(margin, world.width - margin)
        y = rng.uniform(margin, world.height - margin)
        if grid.is_free(world_to_cell(x, y)) and not world.hits_static(x, y, clearance):
            return (x, y)


def make_tasks(n, seed, grid, world):
    """n (start, heading, goal) tasks, same every time for the same seed."""
    rng = random.Random(seed)
    tasks = []
    while len(tasks) < n:
        s = random_free_point(rng, grid, world)
        g = random_free_point(rng, grid, world)
        if math.dist(s, g) >= MIN_TRIP:
            tasks.append((s, rng.uniform(-math.pi, math.pi), g))
    return tasks


def run_trial(world, grid, start, heading, goal, seed=0):
    """One trip with A* + pure pursuit. Returns a result dict."""
    path = plan_path(grid, start, goal, world=world)
    result = {"start_x": round(start[0], 3), "start_y": round(start[1], 3),
              "goal_x": round(goal[0], 3), "goal_y": round(goal[1], 3),
              "path_found": path is not None, "path_length": None,
              "success": False, "collided": False, "time": None, "final_error": None}
    if path is None:
        return result
    sim = Simulation(world, seed=seed)
    robot = sim.add_robot(DiffDriveRobot(*start, heading))
    pp = PurePursuit(path)
    while not pp.done and not sim.collided[0] and sim.t < TIME_LIMIT:
        sim.step({0: pp})
    sim.run({0: pp}, 0.5)                       # come to a stop
    err = math.dist((robot.x, robot.y), goal)
    result.update(path_length=round(path_length(path), 3), collided=sim.collided[0],
                  time=round(sim.t, 2), final_error=round(err, 4),
                  success=(not sim.collided[0]) and err <= GOAL_RADIUS and sim.t <= TIME_LIMIT)
    return result


def run_batch(n=100, seed=0, out=None):
    world = static_arena()
    grid = make_planning_grid(world)
    results = []
    for i, (s, h, g) in enumerate(make_tasks(n, seed, grid, world)):
        r = run_trial(static_arena(), grid, s, h, g, seed=seed * 1000 + i)
        r["trial"] = i
        results.append(r)
    if out:
        out = Path(out)
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["trial"] + [k for k in results[0] if k != "trial"])
            w.writeheader()
            w.writerows(results)
    return results


def summary(results):
    ok = [r for r in results if r["success"]]
    lines = [f"Trials: {len(results)}   success: {len(ok)} ({100 * len(ok) / len(results):.0f} %)",
             f"Collisions: {sum(r['collided'] for r in results)}   "
             f"no path: {sum(not r['path_found'] for r in results)}"]
    if ok:
        errs = [r["final_error"] * 100 for r in ok]
        times = [r["time"] for r in ok]
        lines.append(f"Final error: mean {sum(errs) / len(errs):.1f} cm, max {max(errs):.1f} cm")
        lines.append(f"Time: mean {sum(times) / len(times):.1f} s, max {max(times):.1f} s")
    return "\n".join(lines)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    out = REPO_ROOT / "experiments" / "m11" / f"astar_pp_trials_seed{args.seed}.csv"
    res = run_batch(args.n, args.seed, out)
    print(summary(res))
    print(f"CSV saved to {out}")
