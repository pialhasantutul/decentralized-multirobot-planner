"""
M17 step 4: batch trials with MANY robots at the same time (decentralized).

Each trial: one random arena with 3-5 cardboard boxes, N robots, each with
its own random start and goal. All robots drive AT THE SAME TIME. Every robot
runs its own planner and its own safety layer, and talks to the others only
through the simulated WiFi broadcast (comm.InProcessBus: 10 Hz, 20 ms delay,
optional packet loss). There is no central computer giving orders.

The boxes are part of the known arena map (like M11): each robot plans its own
A* path once, then DWA follows it. The ToF sensors still watch for anything
unexpected. Other robots are NOT in the map: a robot only knows about them
from their messages and its own 3 ToF rays.

A robot succeeds if it ends within 0.20 m of its goal, never touched anything,
and arrived within the time limit. We report
  - robot success rate  = successful robots / all robots (the main number)
  - trial success rate  = trials where EVERY robot succeeded (much stricter)

Run (from sim/):
    python run_trials.py --robots 5                     (100 trials x 5 robots)
    python run_trials.py --robots 10 --arena 4
    python run_trials.py --robots 5 --planner dwa       (baseline: no messages used)
    python run_trials.py --robots 5 --loss 0.2          (20 % packet loss)
"""
import csv
import math
import random
from pathlib import Path

from comm import InProcessBus, NeighbourTable, StateMessage
from planners.astar import make_planning_grid, plan_path
from planners.dwa import DWA
from planners.dwa_moving import DWAMoving
from planners.dwa_multi import DWAMulti
from planners.mlp import MLPPlanner
from planners.rule_based import RuleBased
from planners.safety import SafetyLayer
from robot import DiffDriveRobot
from simulator import Simulation
from world import Box, World

GOAL_RADIUS = 0.20
BROADCAST_PERIOD = 0.1       # 10 Hz (same as the planner tick)
PLANNERS = {"dwa": DWA, "dwa_moving": DWAMoving, "dwa_multi": DWAMulti,
            "rule": RuleBased, "mlp": MLPPlanner, "mlp_int8": MLPPlanner,
            "mlp_shield": MLPPlanner, "mlp_int8_shield": MLPPlanner,
            "mlp_int8_shield_arcs": MLPPlanner}
# extra planner arguments per name (M20: the int8 MLP is the same class)
PLANNER_KWARGS = {"mlp_int8": {"int8": True}, "mlp_shield": {"shield": True},
                  "mlp_int8_shield": {"int8": True, "shield": True},
                  # M20 first shield (9 arcs, no DWA fallback), kept to compare with
                  "mlp_int8_shield_arcs": {"int8": True, "shield": True, "shield_mode": "arcs"}}


def random_multi_arena(rng, n_robots, size=3.0, min_boxes=3, max_boxes=5,
                       min_sep=0.5, min_trip=1.0):
    """Random arena + n_robots (start, heading, goal) tasks.
    Starts are >= min_sep apart, goals are >= min_sep apart, every start and
    goal is >= 0.2 m from walls/boxes, every trip is >= min_trip long and has
    an A* path. Returns (world, grid, tasks) or tries again."""
    while True:
        w = World(size, size)
        n, tries = rng.randint(min_boxes, max_boxes), 0
        while len(w.boxes) < n and tries < 500:
            tries += 1
            b = Box.from_center(rng.uniform(0.6, size - 0.6), rng.uniform(0.6, size - 0.6),
                                rng.uniform(0.2, 0.4), rng.uniform(0.2, 0.4))
            if any(max(b.xmin - o.xmax, o.xmin - b.xmax, b.ymin - o.ymax, o.ymin - b.ymax) < 0.3
                   for o in w.boxes):
                continue
            w.add_box(b)
        grid = make_planning_grid(w)

        def free_point(taken):
            for _ in range(2000):
                p = (rng.uniform(0.25, size - 0.25), rng.uniform(0.25, size - 0.25))
                if not w.hits_static(*p, 0.2) and all(math.dist(p, q) >= min_sep for q in taken):
                    return p
            return None

        starts, goals, tasks, ok = [], [], [], True
        for _ in range(n_robots):
            found = False
            for _ in range(200):
                s = free_point(starts)
                g = free_point(goals)
                if s is None or g is None or math.dist(s, g) < min_trip:
                    continue
                # a goal must not sit on another robot's start (and the other way round)
                if any(math.dist(g, q) < min_sep for q in starts) or \
                        any(math.dist(s, q) < min_sep for q in goals):
                    continue
                path = plan_path(grid, s, g, world=w)
                if path is None:
                    continue
                heading = math.atan2(path[1][1] - s[1], path[1][0] - s[0])
                starts.append(s)
                goals.append(g)
                tasks.append((s, heading, g, path))
                found = True
                break
            if not found:
                ok = False
                break
        if ok:
            return w, grid, tasks


class Agent:
    """One robot's on-board software: radio + neighbour table + planner + safety."""

    def __init__(self, robot_id, path, bus, planner_cls=DWAMulti, use_comm=True,
                 safety=True, comm_timeout=1.0, world_map=None, planner_kwargs=None):
        self.id = robot_id
        self.goal = tuple(path[-1])
        self.bus = bus
        self.table = NeighbourTable(robot_id, timeout=comm_timeout)
        self.planner = (planner_cls(path, world_map=world_map, **(planner_kwargs or {}))
                        if issubclass(planner_cls, DWAMulti) else planner_cls(path))
        self.use_comm = use_comm
        self.layer = SafetyLayer(self.planner, self.table if use_comm else None) if safety else None

    @property
    def done(self):
        # a robot that stepped aside for another one is not finished yet
        return getattr(self.planner, "at_home", self.planner.done)

    def __call__(self, obs):
        # 1) broadcast my state (what the ESP32 sends over UDP)
        self.bus.send(StateMessage(self.id, obs.t, obs.x, obs.y, obs.theta, obs.v, obs.omega,
                                   self.goal[0], self.goal[1]), obs.t)
        # 2) read what has arrived from the others
        self.table.update(self.bus.receive(self.id, obs.t), obs.t)
        if self.use_comm and hasattr(self.planner, "neighbours"):
            self.planner.neighbours = self.table.fresh(obs.t)
        # 3) plan + safety check
        return self.layer(obs) if self.layer else self.planner(obs)


def run_multi_trial(world, tasks, planner_cls=DWAMulti, seed=0, time_limit=60.0,
                    loss=0.0, latency=0.02, use_comm=True, safety=True, planner_kwargs=None,
                    agents_out=None):
    """All robots drive at once. Returns one result dict per robot.
    planner_kwargs: extra arguments for every robot's planner (M20: MLP model ...).
    agents_out: if a list, the Agent objects are appended to it (M19: dataset)."""
    sim = Simulation(world, seed=seed)
    bus = InProcessBus(latency=latency, drop_prob=loss, seed=seed)
    agents = {}
    for i, (s, h, g, path) in enumerate(tasks):
        sim.add_robot(DiffDriveRobot(*s, h, robot_id=i))
        bus.join(i)
        kw = dict(planner_kwargs or {})
        if "seed" in kw:                        # different random stream per robot
            kw["seed"] = kw["seed"] * 100 + i
        agents[i] = Agent(i, path, bus, planner_cls, use_comm, safety, world_map=world,
                          planner_kwargs=kw)
    if agents_out is not None:
        agents_out.extend(agents.values())
    arrive = {}
    while sim.t < time_limit:
        sim.step(agents)
        for i, a in agents.items():
            if a.done and i not in arrive:
                arrive[i] = sim.t
        if all(a.done or sim.collided[i] for i, a in agents.items()):
            break
    sim.run(agents, 0.5)                    # let everybody come to a stop
    robots = {r.id: r for r in sim.robots}
    out = []
    for i, (s, h, g, path) in enumerate(tasks):
        r = robots[i]
        err = math.dist((r.x, r.y), g)
        kind = ""
        if sim.collided[i]:
            if world.hits_static(r.x, r.y, r.cfg.radius + 1e-3):
                kind = "static"
            elif any(m.overlaps_circle(r.x, r.y, r.cfg.radius + 1e-3) for m in world.moving):
                kind = "moving"
            else:
                kind = "robot"
        a = agents[i]
        others = [o for o in sim.robots if o.id != i]
        near = min(others, key=lambda o: math.dist((o.x, o.y), (r.x, r.y))) if others else None
        out.append({"nearest_robot": round(math.dist((near.x, near.y), (r.x, r.y)), 3) if near else None,
                    "nearest_parked": bool(near is not None and agents[near.id].done),"robot": i, "start_x": round(s[0], 3), "start_y": round(s[1], 3),
                    "goal_x": round(g[0], 3), "goal_y": round(g[1], 3),
                    "success": (not sim.collided[i]) and a.done and err <= GOAL_RADIUS,
                    "collided": sim.collided[i], "collision_with": kind,
                    "timeout": (not sim.collided[i]) and not a.done,
                    "time": round(arrive.get(i, sim.t), 2), "final_error": round(err, 4),
                    "detours": a.planner.detours,
                    "fr7_stops": a.layer.stops if a.layer else 0,
                    "fr8_slow": a.layer.slow_ticks if a.layer else 0})
    return out


def _run_one(job):
    trial, world, tasks, cls, seed, kwargs = job
    rows = run_multi_trial(world, tasks, cls, seed=seed, **kwargs)
    for r in rows:
        r["trial"] = trial
    return rows


def run_multi_batch(n=100, n_robots=5, seed=0, size=3.0, planner="dwa_multi", out=None,
                    loss=0.0, time_limit=60.0, use_comm=True, safety=True, workers=1,
                    planner_kwargs=None):
    """workers > 1 runs trials in parallel on several CPU cores. The arenas are
    made first, in order, so the result is the same for any number of workers."""
    rng = random.Random(seed)
    cls = PLANNERS[planner]
    pk = dict(PLANNER_KWARGS.get(planner, {}), **(planner_kwargs or {}))
    kwargs = dict(time_limit=time_limit, loss=loss, use_comm=use_comm, safety=safety,
                  planner_kwargs=pk or None)
    jobs = []
    for trial in range(n):
        world, grid, tasks = random_multi_arena(rng, n_robots, size)
        jobs.append((trial, world, tasks, cls, seed * 1000 + trial, kwargs))
    if workers > 1:
        from multiprocessing import Pool
        with Pool(workers) as pool:
            results = pool.map(_run_one, jobs)
    else:
        results = [_run_one(j) for j in jobs]
    rows = [r for res in results for r in res]
    if out:
        out = Path(out)
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=["trial"] + [k for k in rows[0] if k != "trial"])
            wr.writeheader()
            wr.writerows(rows)
    return rows


def multi_summary(rows):
    n = len(rows)
    ok = sum(r["success"] for r in rows)
    trials = sorted({r["trial"] for r in rows})
    all_ok = sum(all(r["success"] for r in rows if r["trial"] == t) for t in trials)
    coll = [r for r in rows if r["collided"]]
    kinds = {k: sum(r["collision_with"] == k for r in coll) for k in ("robot", "static", "moving")}
    timeouts = sum(r["timeout"] for r in rows)
    far = sum(not r["success"] and not r["collided"] and not r["timeout"] for r in rows)
    lines = [f"Trials: {len(trials)}   robots: {n}   robot success: {ok} ({100 * ok / n:.1f} %)",
             f"Trials where EVERY robot succeeded: {all_ok} ({100 * all_ok / len(trials):.0f} %)",
             f"Robots that collided: {len(coll)}  (robot-robot {kinds['robot']}, "
             f"box/wall {kinds['static']}, moving obstacle {kinds['moving']})   "
             f"timeouts: {timeouts}   stopped too far: {far}"]
    good = [r for r in rows if r["success"]]
    if good:
        times = [r["time"] for r in good]
        errs = [r["final_error"] * 100 for r in good]
        lines.append(f"Time to goal: mean {sum(times) / len(times):.1f} s, max {max(times):.1f} s"
                     f"   final error: mean {sum(errs) / len(errs):.1f} cm")
    return "\n".join(lines)
