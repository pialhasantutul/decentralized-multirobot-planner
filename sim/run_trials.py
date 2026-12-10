"""
M11 step 3: batch trial runner.

Runs many start -> goal trips with random (but seeded, so repeatable) start
and goal points, and records for each trip: success, time, final distance
to the goal, path length, collision. Saves a CSV in experiments/ and prints
a summary. Later modules (DWA, ORCA, MLP) will reuse this.

Run:   python run_trials.py                  (M11: 100 trials, known map, A* + pure pursuit)
       python run_trials.py --planner dwa    (M12: 100 random arenas with UNKNOWN boxes, DWA)
       python run_trials.py --planner dwa --moving 1     (M13: + 1 moving obstacle)
       python run_trials.py --planner dwa --moving 2-3   (M13 extra: 2 or 3 moving obstacles)
       python run_trials.py --planner dwa_moving --moving 1   (M13: DWA + moving-obstacle prediction)
       python run_trials.py --n 20 --seed 5
       python run_trials.py --robots 5                   (M17: 5 robots at once, DWA + ORCA)
       python run_trials.py --robots 10 --workers 4      (M17: 10 robots, 4 CPU cores)
       python run_trials.py --robots 5 --planner dwa     (M17 baseline: robots ignore messages)
       python run_trials.py --robots 5 --planner mlp     (M20: trained MLP instead of DWA+ORCA)
       python run_trials.py --robots 5 --planner mlp_int8   (M20: the int8 MLP, as on the ESP32)
       python run_trials.py --robots 5 --planner mlp_int8_shield   (M20: int8 MLP + 9-arc safety check)
       python run_trials.py --robots 5 --planner rule    (baseline: fixed-threshold rules)
"""
import argparse
import csv
import math
import random
from pathlib import Path

from planners.astar import make_planning_grid, path_length, plan_path, world_to_cell
from planners.dwa import DWA
from planners.dwa_moving import DWAMoving
from planners.pure_pursuit import PurePursuit
from robot import DiffDriveRobot
from simulator import REPO_ROOT, Simulation
from world import Box, MovingObstacle, World, default_arena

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


# ---------- M12: random arenas with boxes the robot does NOT know ----------
def random_box_arena(rng, min_boxes=3, max_boxes=5):
    """3 m x 3 m arena, start on one side, goal on the opposite side, 3-5 random
    cardboard boxes (0.2-0.4 m) in between, at least 0.3 m apart from each other
    and 0.35 m from start/goal. Only arenas where a path really exists are used."""
    while True:
        w = World(3.0, 3.0)
        start = (0.4, rng.uniform(0.5, 2.5))
        goal = (2.6, rng.uniform(0.5, 2.5))
        if rng.random() < 0.5:                     # half the time: bottom -> top
            start, goal = (start[1], start[0]), (goal[1], goal[0])
        n, tries = rng.randint(min_boxes, max_boxes), 0
        while len(w.boxes) < n and tries < 500:
            tries += 1
            b = Box.from_center(rng.uniform(0.6, 2.4), rng.uniform(0.6, 2.4),
                                rng.uniform(0.2, 0.4), rng.uniform(0.2, 0.4))
            if b.distance_to(*start) < 0.35 or b.distance_to(*goal) < 0.35:
                continue
            if any(max(b.xmin - o.xmax, o.xmin - b.xmax, b.ymin - o.ymax, o.ymin - b.ymax) < 0.3
                   for o in w.boxes):
                continue
            w.add_box(b)
        if plan_path(make_planning_grid(w), start, goal, world=w) is not None:
            heading = math.atan2(goal[1] - start[1], goal[0] - start[0])
            return w, start, heading, goal


def add_moving_obstacles(world, rng, k, start, goal):
    """M13: k moving obstacles (radius 0.1 m, 0.1-0.2 m/s, random direction).
    They start >= 0.6 m from the robot's start and goal, not inside a box, and
    bounce off walls and boxes. Half of them are aimed across the start-goal line."""
    mid = ((start[0] + goal[0]) / 2, (start[1] + goal[1]) / 2)
    while len(world.moving) < k:
        x, y = rng.uniform(0.3, 2.7), rng.uniform(0.3, 2.7)
        if world.hits_static(x, y, 0.15) or min(math.dist((x, y), start),
                                                math.dist((x, y), goal)) < 0.6:
            continue
        speed = rng.uniform(0.1, 0.2)
        if len(world.moving) % 2 == 0:        # aim roughly at the middle of the route
            a = math.atan2(mid[1] - y, mid[0] - x) + rng.uniform(-0.5, 0.5)
        else:
            a = rng.uniform(-math.pi, math.pi)
        world.add_moving(MovingObstacle(x, y, speed * math.cos(a), speed * math.sin(a), 0.1))
    return world


def run_dwa_trial(world, start, heading, goal, seed=0, planner=None):
    """One trip with DWA (or another planner class with the same interface).
    The robot only knows start and goal (straight line), NOT the boxes or the
    moving obstacles: it must find them with its 3 ToF sensors."""
    sim = Simulation(world, seed=seed)
    robot = sim.add_robot(DiffDriveRobot(*start, heading))
    dwa = (planner or DWA)([start, goal])
    while not dwa.done and not sim.collided[0] and sim.t < TIME_LIMIT:
        sim.step({0: dwa})
    sim.run({0: dwa}, 0.5)
    err = math.dist((robot.x, robot.y), goal)
    travelled = sum(math.dist((a["x"], a["y"]), (b["x"], b["y"]))
                    for a, b in zip(sim.log, sim.log[1:]))
    min_gap = min(min((b.distance_to(r["x"], r["y"]) for b in world.boxes), default=9.9)
                  for r in sim.log) - robot.cfg.radius
    hit_moving = sim.collided[0] and any(m.overlaps_circle(robot.x, robot.y, robot.cfg.radius + 1e-3)
                                         for m in world.moving)
    return {"start_x": round(start[0], 3), "start_y": round(start[1], 3),
            "goal_x": round(goal[0], 3), "goal_y": round(goal[1], 3),
            "boxes": len(world.boxes), "path_found": True,
            "path_length": round(travelled, 3), "success": (not sim.collided[0]) and err <= GOAL_RADIUS
            and dwa.done, "collided": sim.collided[0], "time": round(sim.t, 2),
            "final_error": round(err, 4), "detours": dwa.detours, "min_gap": round(min_gap, 4),
            "moving": len(world.moving), "hit_moving": hit_moving}


def run_dwa_batch(n=100, seed=0, out=None, n_moving=0, planner=None):
    """n_moving = how many moving obstacles (0 for M12). n_moving can also be a
    (low, high) range, e.g. (2, 3)."""
    rng = random.Random(seed)
    results = []
    for i in range(n):
        world, s, h, g = random_box_arena(rng)
        k = rng.randint(*n_moving) if isinstance(n_moving, tuple) else n_moving
        if k:
            add_moving_obstacles(world, rng, k, s, g)
        r = run_dwa_trial(world, s, h, g, seed=seed * 1000 + i, planner=planner)
        r["trial"] = i
        results.append(r)
    _save(results, out)
    return results


def _save(results, out):
    if not out:
        return
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["trial"] + [k for k in results[0] if k != "trial"])
        w.writeheader()
        w.writerows(results)


def run_batch(n=100, seed=0, out=None):
    world = static_arena()
    grid = make_planning_grid(world)
    results = []
    for i, (s, h, g) in enumerate(make_tasks(n, seed, grid, world)):
        r = run_trial(static_arena(), grid, s, h, g, seed=seed * 1000 + i)
        r["trial"] = i
        results.append(r)
    _save(results, out)
    return results


def summary(results):
    ok = [r for r in results if r["success"]]
    timeouts = sum(not r["success"] and not r["collided"] and r["path_found"] for r in results)
    hit_moving = sum(r.get("hit_moving", False) for r in results)
    lines = [f"Trials: {len(results)}   success: {len(ok)} ({100 * len(ok) / len(results):.0f} %)",
             f"Collisions: {sum(r['collided'] for r in results)}   "
             f"no path: {sum(not r['path_found'] for r in results)}   timeouts: {timeouts}"
             + (f"   (hit a moving obstacle: {hit_moving})" if "hit_moving" in results[0] else "")]
    if ok:
        errs = [r["final_error"] * 100 for r in ok]
        times = [r["time"] for r in ok]
        lines.append(f"Final error: mean {sum(errs) / len(errs):.1f} cm, max {max(errs):.1f} cm")
        lines.append(f"Time: mean {sum(times) / len(times):.1f} s, max {max(times):.1f} s")
    if results and "min_gap" in results[0]:
        gaps = [r["min_gap"] * 100 for r in results if not r["collided"]]
        if gaps:
            lines.append(f"Closest gap to a box: min {min(gaps):.1f} cm, "
                         f"mean {sum(gaps) / len(gaps):.1f} cm")
    return "\n".join(lines)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--planner", choices=["astar_pp", "dwa", "dwa_moving", "dwa_multi",
                                              "rule", "mlp", "mlp_int8", "mlp_shield",
                                              "mlp_int8_shield", "mlp_int8_shield_arcs"],
                    default="astar_pp")
    ap.add_argument("--moving", default="0", help="moving obstacles: 0, 1, or a range like 2-3")
    ap.add_argument("--robots", type=int, default=0,
                    help="M17: number of robots driving at the same time (e.g. 5 or 10)")
    ap.add_argument("--arena", type=float, default=3.0, help="M17: arena side in metres")
    ap.add_argument("--loss", type=float, default=0.0, help="M17: packet loss 0..1")
    ap.add_argument("--workers", type=int, default=1, help="M17: CPU cores to use")
    ap.add_argument("--model", default=None, help="M20: MLP model .npz (default ai/models/mlp_policy.npz)")
    args = ap.parse_args()
    if (args.planner in ("dwa_multi", "rule") or args.planner.startswith("mlp")) and not args.robots:
        ap.error(f"--planner {args.planner} needs --robots N (e.g. --robots 5)")
    if args.robots:
        from multi_trials import multi_summary, run_multi_batch
        planner = "dwa_multi" if args.planner == "astar_pp" else args.planner
        tag = f"_loss{args.loss:g}" if args.loss else ""
        if args.model:
            tag += "_" + Path(args.model).stem
        folder = "m20" if planner == "rule" or planner.startswith("mlp") else "m17"
        out = (REPO_ROOT / "experiments" / folder /
               f"{planner}_{args.robots}robots_arena{args.arena:g}{tag}_seed{args.seed}.csv")
        res = run_multi_batch(args.n, args.robots, args.seed, args.arena, planner, out,
                              loss=args.loss, workers=args.workers,
                              planner_kwargs={"model": args.model} if args.model else None)
        print(multi_summary(res))
        print(f"CSV saved to {out}")
        raise SystemExit(0)
    if args.planner in ("dwa", "dwa_moving"):
        planner = DWAMoving if args.planner == "dwa_moving" else DWA
        lo, _, hi = args.moving.partition("-")
        moving = (int(lo), int(hi)) if hi else int(lo)
        if moving == 0 and planner is DWA:
            out = REPO_ROOT / "experiments" / "m12" / f"dwa_random_boxes_seed{args.seed}.csv"
        else:
            out = (REPO_ROOT / "experiments" / "m13" /
                   f"{args.planner}_moving{args.moving}_seed{args.seed}.csv")
        res = run_dwa_batch(args.n, args.seed, out, n_moving=moving, planner=planner)
    else:
        out = REPO_ROOT / "experiments" / "m11" / f"astar_pp_trials_seed{args.seed}.csv"
        res = run_batch(args.n, args.seed, out)
    print(summary(res))
    print(f"CSV saved to {out}")
