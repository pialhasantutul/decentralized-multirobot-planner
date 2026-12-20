"""
M17b: 3D "real world" demo of the multi-robot planners (visual only).

The robots, sensors, radio and planners are EXACTLY the ones of the 2D
simulator (multi_trials.run_multi_trial): same Simulation, same Agent, same
DWA+ORCA / MLP code, same seeds. This file only draws them in 3D, the way the
real arena looks: a 3 x 3 m floor with low walls, cardboard boxes, and small
two-wheel robots (two acrylic decks, yellow TT motors, 3x18650 pack,
ESP32-S3 board, 3 VL53L0X ToF sensors at 0 / +45 / -45 deg).
All experiments and numbers stay in the 2D simulator; this is for showing.

3D library: PyVista (on top of VTK). Why: PyBullet and Panda3D have no
Python 3.15 wheels for Windows; VTK 9.7 and PyVista do.
Install once (inside sim/):
    pip install -r requirements-3d.txt

Run (from sim/):
    python demo3d.py --robots 5                            DWA + ORCA (M17)
    python demo3d.py --robots 5 --planner mlp_int8_shield  int8 MLP + shield (M20b)
    python demo3d.py --robots 10 --seed 3                  another arena
    python demo3d.py --robots 5 --record demo_5robots.mp4  save a video, no window
    python demo3d.py --robots 5 --screenshot shot.png --at 12

Keys (click the window first):
    Space  pause / play      C  camera: corner -> top -> follow robot 0
    N      new arena         + / -  faster / slower      Q  quit
    Mouse: left drag = rotate, wheel = zoom, shift + drag = move.

ToF rays: green = nothing in range (1.2 m), red = something detected.
"""
import argparse
import math
import random
import sys
from pathlib import Path

import numpy as np

from comm import InProcessBus
from multi_trials import PLANNER_KWARGS, PLANNERS, Agent, random_multi_arena
from robot import DiffDriveRobot
from simulator import REPO_ROOT, Simulation

MULTI_PLANNERS = ["dwa_multi", "rule", "mlp", "mlp_int8", "mlp_shield", "mlp_int8_shield"]
COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd",
          "#8c564b", "#e377c2", "#17becf", "#bcbd22", "#7f7f7f"]
BOX_HEIGHT = 0.30      # cardboard boxes
WALL_HEIGHT = 0.15
RAY_Z = 0.06           # height of the ToF sensors


# ------------------------------------------------------------------ the run
class DemoRun:
    """One multi-robot run, built exactly like multi_trials.run_multi_trial.
    No graphics here, so it can be tested without a screen."""

    def __init__(self, n_robots=5, planner="dwa_multi", seed=1, size=3.0, loss=0.0,
                 time_limit=60.0, model=None, world=None, tasks=None):
        if world is None:
            world, _, tasks = random_multi_arena(random.Random(seed), n_robots, size)
        self.world, self.tasks = world, tasks
        self.planner, self.seed, self.time_limit = planner, seed, time_limit
        kwargs = dict(PLANNER_KWARGS.get(planner, {}))
        if model:
            kwargs["model"] = model
        self.sim = Simulation(world, seed=seed)
        self.bus = InProcessBus(latency=0.02, drop_prob=loss, seed=seed)
        self.agents = {}
        for i, (s, h, g, path) in enumerate(tasks):
            self.sim.add_robot(DiffDriveRobot(*s, h, robot_id=i))
            self.bus.join(i)
            kw = dict(kwargs)
            if "seed" in kw:
                kw["seed"] = kw["seed"] * 100 + i
            self.agents[i] = Agent(i, path, self.bus, PLANNERS[planner], world_map=world,
                                   planner_kwargs=kw or None)
        self.arrive = {}
        self.tail = 0                  # steps run after everybody finished
        self.trails = {r.id: [(r.x, r.y)] for r in self.sim.robots}

    @property
    def finished(self):
        """Same end rule as run_multi_trial: all done / crashed (or time up),
        then 0.5 s more so everybody comes to a stop."""
        return self.tail >= round(0.5 / self.sim.dt)

    def _all_stopped(self):
        return self.sim.t >= self.time_limit or all(
            a.done or self.sim.collided[i] for i, a in self.agents.items())

    def step(self, n=1):
        for _ in range(n):
            if self.finished:
                return
            ended = self._all_stopped()
            self.sim.step(self.agents)
            if ended:
                self.tail += 1
            else:
                for i, a in self.agents.items():
                    if a.done and i not in self.arrive:
                        self.arrive[i] = self.sim.t
            if self.sim.steps % 5 == 0:
                for r in self.sim.robots:
                    self.trails[r.id].append((r.x, r.y))

    def run_to_end(self):
        while not self.finished:
            self.step()

    def reached(self, i):
        r = self.sim.robots[i]
        g = self.tasks[i][2]
        return (not self.sim.collided[i]) and self.agents[i].done and math.dist((r.x, r.y), g) <= 0.20

    def status(self):
        n = len(self.tasks)
        ok = sum(self.reached(i) for i in range(n))
        crashed = sum(self.sim.collided.values())
        return {"t": self.sim.t, "reached": ok, "crashed": crashed, "robots": n}

    def ray_segments(self, i):
        """[(start_xy, end_xy, detected)] for robot i's 3 ToF sensors."""
        r = self.sim.robots[i]
        tof = self.sim.tof[r.id]
        d = self.sim.distances[r.id]
        segs = tof.rays(r, d)
        return [(a, b, dist < s.max_range - 1e-6) for (a, b), dist, s in zip(segs, d, tof.sensors)]


# ---------------------------------------------------------------- 3D models
def robot_parts():
    """The robot in its own frame (x forward, y left, z up, metres).
    Returns [(mesh, colour or None = robot colour, opacity)]."""
    import pyvista as pv
    parts = []
    deck = lambda z: pv.Cylinder(center=(0, 0, z), direction=(0, 0, 1), radius=0.095,
                                 height=0.005, resolution=48)
    parts.append((deck(0.040) + deck(0.090), None, 1.0))                     # 2 acrylic decks
    posts = pv.merge([pv.Cylinder(center=(x, y, 0.065), direction=(0, 0, 1), radius=0.003,
                                  height=0.05) for x in (-0.055, 0.055) for y in (-0.055, 0.055)])
    parts.append((posts, "#c9a227", 1.0))                                    # brass standoffs
    motors = pv.merge([pv.Box((-0.04, 0.025, s * 0.065 - 0.011, s * 0.065 + 0.011, 0.012, 0.035))
                       for s in (-1, 1)])
    parts.append((motors, "#f2c400", 1.0))                                   # yellow TT motors
    tyres = pv.merge([pv.Cylinder(center=(0, s * 0.082, 0.0325), direction=(0, 1, 0),
                                  radius=0.0325, height=0.026, resolution=40) for s in (-1, 1)])
    parts.append((tyres, "#1a1a1a", 1.0))
    hubs = pv.merge([pv.Cylinder(center=(0, s * 0.0955, 0.0325), direction=(0, 1, 0),
                                 radius=0.018, height=0.002, resolution=24) for s in (-1, 1)])
    parts.append((hubs, "#f2c400", 1.0))
    parts.append((pv.Sphere(radius=0.012, center=(-0.07, 0, 0.012)), "#c0c0c0", 1.0))  # caster
    parts.append((pv.Box((-0.06, 0.02, -0.03, 0.03, 0.043, 0.065)), "#203a70", 1.0))  # 3S pack
    parts.append((pv.Box((-0.045, 0.02, -0.014, 0.014, 0.0925, 0.0965)), "#151515", 1.0))  # ESP32-S3
    parts.append((pv.Box((-0.075, -0.05, -0.012, 0.012, 0.0925, 0.0955)), "#b0182a", 1.0))  # TB6612
    parts.append((pv.Cone(center=(0.06, 0, 0.096), direction=(1, 0, 0), height=0.025,
                          radius=0.008, resolution=16), "#ffffff", 1.0))                # heading mark
    tofs = []
    for a in (0, 45, -45):                                                   # 3 ToF boards
        b = pv.Box((-0.004, 0.004, -0.009, 0.009, RAY_Z - 0.008, RAY_Z + 0.008))
        b = b.translate((0.092, 0, 0), inplace=False).rotate_z(a, point=(0, 0, 0), inplace=False)
        tofs.append(b)
    parts.append((pv.merge(tofs), "#5b2a86", 1.0))
    return parts


def pose_matrix(x, y, theta):
    c, s = math.cos(theta), math.sin(theta)
    m = np.eye(4)
    m[:2, :2] = [[c, -s], [s, c]]
    m[0, 3], m[1, 3] = x, y
    return m


class _Tracker:
    """Wraps a plotter: add_mesh / add_text also keep the actor in a list."""

    def __init__(self, plotter):
        self._pl, self.actors = plotter, []

    def add_mesh(self, *a, **k):
        act = self._pl.add_mesh(*a, render=False, **k)
        self.actors.append(act)
        return act

    def add_text(self, *a, **k):
        act = self._pl.add_text(*a, render=False, **k)
        self.actors.append(act)
        return act

    def __getattr__(self, name):
        return getattr(self._pl, name)


class Scene3D:
    """Draws a DemoRun in a PyVista plotter and keeps it up to date."""

    CAMERAS = ("corner", "top", "follow")

    def __init__(self, run, plotter, show_trails=True):
        import pyvista as pv
        self.pv, self.run = pv, run
        self.pl = _Tracker(plotter)          # remembers every actor, for remove()
        self.camera = "corner"
        self.show_trails = show_trails
        w = run.world
        W, H = w.width, w.height
        pl = self.pl
        pl.set_background("#dfe6ee", top="#9fb3c8")
        # floor (grey lab tiles) + 0.5 m grid lines
        pl.add_mesh(pv.Plane(center=(W / 2, H / 2, -0.001), i_size=W + 1.2, j_size=H + 1.2),
                    color="#8a8f96", ambient=0.25)
        pl.add_mesh(pv.Plane(center=(W / 2, H / 2, 0), i_size=W, j_size=H), color="#d9d4c7",
                    ambient=0.3)
        grid = []
        for k in np.arange(0, max(W, H) + 1e-9, 0.5):
            if k <= W:
                grid.append(pv.Line((k, 0, 0.001), (k, H, 0.001)))
            if k <= H:
                grid.append(pv.Line((0, k, 0.001), (W, k, 0.001)))
        pl.add_mesh(pv.merge(grid), color="#b8b2a2", line_width=1)
        # walls
        t = 0.02
        walls = [(-t, W + t, -t, 0), (-t, W + t, H, H + t), (-t, 0, 0, H), (W, W + t, 0, H)]
        pl.add_mesh(pv.merge([pv.Box((a, b, c, d, 0, WALL_HEIGHT)) for a, b, c, d in walls]),
                    color="#f4f1ea", specular=0.2)
        # cardboard boxes (tape stripe on top)
        for b in w.boxes:
            pl.add_mesh(pv.Box((b.xmin, b.xmax, b.ymin, b.ymax, 0, BOX_HEIGHT)), color="#b98a55",
                        specular=0.05)
            cx = (b.xmin + b.xmax) / 2
            pl.add_mesh(pv.Box((cx - 0.02, cx + 0.02, b.ymin - 0.0005, b.ymax + 0.0005,
                                BOX_HEIGHT - 0.0005, BOX_HEIGHT + 0.001)), color="#d8c49a")
        # goals: flat disc + flag, robot colour
        for i, (s, h, g, path) in enumerate(run.tasks):
            col = COLORS[i % len(COLORS)]
            pl.add_mesh(pv.Disc(center=(g[0], g[1], 0.002), inner=0.15, outer=0.20, c_res=48),
                        color=col, opacity=0.8)
            pl.add_mesh(pv.Cylinder(center=(g[0], g[1], 0.15), direction=(0, 0, 1),
                                    radius=0.004, height=0.30), color="#444444")
            pl.add_mesh(pv.Triangle([(g[0], g[1], 0.30), (g[0], g[1], 0.22),
                                     (g[0] + 0.09, g[1], 0.26)]), color=col)
        # robots
        parts = robot_parts()
        self.robot_actors, self.ray_meshes, self.ray_actors, self.trail_meshes = {}, {}, {}, {}
        for r in run.sim.robots:
            col = COLORS[r.id % len(COLORS)]
            acts = []
            for mesh, c, op in parts:
                acts.append((pl.add_mesh(mesh.copy(), color=c or col, opacity=op,
                                         specular=0.3, ambient=0.25,
                                         smooth_shading=True), c is None))
            self.robot_actors[r.id] = acts
            self.ray_meshes[r.id] = [pv.Line((0, 0, RAY_Z), (0.1, 0, RAY_Z)) for _ in range(3)]
            self.ray_actors[r.id] = [pl.add_mesh(m, color="#22aa44", line_width=2,
                                                 opacity=0.75)
                                     for m in self.ray_meshes[r.id]]
            if show_trails:
                self.trail_meshes[r.id] = pv.PolyData(np.array([[r.x, r.y, 0.003]] * 2))
                pl.add_mesh(self.trail_meshes[r.id], color=col, line_width=3, opacity=0.6)
        self.hud = pl.add_text("", position="upper_left", font_size=11, color="black")
        pl.add_text("Space pause | C camera | N new arena | +/- speed | Q quit",
                    position="lower_left", font_size=8, color="#333333")
        self.paused_txt = ""
        self.speed = 1.0
        self.update()
        self.set_camera("corner")

    def remove(self):
        """Take this scene out of the plotter (N = new arena)."""
        for act in self.pl.actors:
            self.pl.remove_actor(act, render=False)
        self.pl.actors.clear()

    def set_camera(self, name):
        self.camera = name
        W, H = self.run.world.width, self.run.world.height
        cam = self.pl.camera
        if name == "corner":
            cam.position = (0.05 * W, -0.55 * H, 0.9 * max(W, H))
            cam.focal_point = (W / 2, H / 2 - 0.05 * H, 0)
            cam.up = (0, 0, 1)
            cam.view_angle = 45
        elif name == "top":
            cam.position = (W / 2, H / 2, 2.2 * max(W, H) + 0.5)
            cam.focal_point = (W / 2, H / 2, 0)
            cam.up = (0, 1, 0)
            cam.view_angle = 30
        self._follow()

    def _follow(self):
        if self.camera != "follow":
            return
        r = self.run.sim.robots[0]
        c, s = math.cos(r.theta), math.sin(r.theta)
        cam = self.pl.camera
        cam.position = (r.x - 0.55 * c, r.y - 0.55 * s, 0.35)
        cam.focal_point = (r.x + 0.4 * c, r.y + 0.4 * s, 0.05)
        cam.up = (0, 0, 1)
        cam.view_angle = 60

    def update(self):
        run, pv = self.run, self.pv
        for r in run.sim.robots:
            m = pose_matrix(r.x, r.y, r.theta)
            crashed = run.sim.collided[r.id]
            for act, body in self.robot_actors[r.id]:
                act.user_matrix = m
                if body and crashed:
                    act.prop.color = "#222222"
            for mesh, act, (a, b, hit) in zip(self.ray_meshes[r.id], self.ray_actors[r.id],
                                              run.ray_segments(r.id)):
                mesh.points = np.array([[a[0], a[1], RAY_Z], [b[0], b[1], RAY_Z]])
                act.prop.color = "#e0242b" if hit else "#22aa44"
            if self.show_trails:
                pts = run.trails[r.id] + [(r.x, r.y)]
                if len(pts) >= 2:
                    arr = np.column_stack([np.array(pts), np.full(len(pts), 0.003)])
                    self.trail_meshes[r.id].copy_from(pv.lines_from_points(arr))
        st = run.status()
        state = "FINISHED" if run.finished else self.paused_txt
        self.hud.set_text("upper_left",
                          f"M17b 3D demo   planner: {run.planner}   arena seed {run.seed}\n"
                          f"t = {st['t']:5.1f} s   reached goal: {st['reached']}/{st['robots']}"
                          f"   crashed: {st['crashed']}   speed x{self.speed:g}   {state}")
        self._follow()


# -------------------------------------------------------------- entry point
def build_parser():
    ap = argparse.ArgumentParser(description="M17b 3D demo of the multi-robot planners")
    ap.add_argument("--robots", type=int, default=5)
    ap.add_argument("--planner", default="dwa_multi", choices=MULTI_PLANNERS)
    ap.add_argument("--seed", type=int, default=1, help="arena number (same as viewer.py --seed)")
    ap.add_argument("--arena", type=float, default=3.0, help="arena side (m)")
    ap.add_argument("--loss", type=float, default=0.0, help="packet loss 0..1")
    ap.add_argument("--model", default=None, help="MLP model .npz (default ai/models/mlp_policy.npz)")
    ap.add_argument("--speed", type=float, default=1.0, help="1 = real time")
    ap.add_argument("--no-trails", action="store_true")
    ap.add_argument("--camera", default="corner", choices=Scene3D.CAMERAS)
    ap.add_argument("--record", default=None, help="save a video (.mp4 or .gif) instead of a window")
    ap.add_argument("--screenshot", default=None, help="save one picture (.png) at --at seconds")
    ap.add_argument("--at", type=float, default=10.0)
    ap.add_argument("--size", default="1280x720", help="window / video size")
    ap.add_argument("--aa", default=None, choices=["ssaa", "msaa", "fxaa", "none"],
                    help="anti-aliasing: default msaa in the window (ssaa breaks when the "
                         "window is minimized on some graphics cards), ssaa for videos")
    ap.add_argument("--safe-render", action="store_true",
                    help="turn off all anti-aliasing (use if your graphics card still "
                         "shows OpenGL / framebuffer errors)")
    return ap


def set_anti_aliasing(pl, args, default):
    """Smooth edges. --safe-render (or --aa none) turns it off."""
    aa = "none" if args.safe_render else (args.aa or default)
    if aa == "msaa":
        pl.enable_anti_aliasing("msaa", multi_samples=8)
    elif aa != "none":
        pl.enable_anti_aliasing(aa)


def window_hidden(pl):
    """True when the demo window is minimized or has zero size."""
    try:
        w, h = pl.render_window.GetSize()
        if w <= 0 or h <= 0:
            return True
        if sys.platform == "win32":
            import ctypes
            wid = pl.render_window.GetGenericWindowId()
            if isinstance(wid, str):             # SWIG pointer like '_000001a2b3c4_p_void'
                wid = int(wid.split("_")[1], 16)
            if wid and ctypes.windll.user32.IsIconic(int(wid)):
                return True
    except Exception:
        return False
    return False


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        import pyvista as pv
    except ImportError:
        print("PyVista is not installed. Run:  pip install -r requirements-3d.txt")
        return 1
    win = tuple(int(v) for v in args.size.lower().split("x"))
    make_run = lambda seed: DemoRun(args.robots, args.planner, seed, args.arena, args.loss,
                                    model=args.model)
    run = make_run(args.seed)
    fps = 30
    steps_per_frame = lambda speed: speed * (1.0 / fps) / run.sim.dt

    if args.record or args.screenshot:
        pl = pv.Plotter(off_screen=True, window_size=win)
        set_anti_aliasing(pl, args, "ssaa")
        scene = Scene3D(run, pl, show_trails=not args.no_trails)
        scene.speed = args.speed
        scene.set_camera(args.camera)
        if args.screenshot:
            run.step(round(args.at / run.sim.dt))
            scene.update()
            pl.screenshot(args.screenshot)
            print(f"Picture saved to {args.screenshot}  ({run.status()})")
            return 0
        if args.record.lower().endswith(".gif"):
            pl.open_gif(args.record, fps=fps)
        else:
            pl.open_movie(args.record, framerate=fps, quality=8)
        acc = 0.0
        while not run.finished:
            acc += steps_per_frame(args.speed)
            run.step(int(acc))
            acc -= int(acc)
            scene.update()
            pl.write_frame()
        for _ in range(fps * 2):                # hold the last picture 2 s
            pl.write_frame()
        pl.close()
        st = run.status()
        print(f"Video saved to {args.record}: {st['reached']}/{st['robots']} robots reached "
              f"their goal, {st['crashed']} crashed, {st['t']:.1f} s")
        return 0

    pl = pv.Plotter(window_size=win, title="M17b 3D multi-robot demo")
    set_anti_aliasing(pl, args, "msaa")
    import time
    state = {"run": run, "scene": Scene3D(run, pl, show_trails=not args.no_trails),
             "paused": False, "acc": 0.0, "seed": args.seed, "last": None}
    state["scene"].speed = args.speed
    state["scene"].set_camera(args.camera)

    def tick(_step=None):
        if state.get("paused_build"):
            return
        sc, r = state["scene"], state["run"]
        now = time.perf_counter()
        # follow the real clock, so 1 s on the screen = 1 s of robot time even
        # when the computer draws fewer than 30 pictures per second
        wall = min(now - state["last"], 0.25) if state["last"] else 1.0 / fps
        state["last"] = now
        if not state["paused"] and not r.finished:
            state["acc"] += sc.speed * wall / r.sim.dt
            r.step(int(state["acc"]))
            state["acc"] -= int(state["acc"])
        sc.paused_txt = "PAUSED" if state["paused"] else ""
        sc.update()
        # A minimized window has no pixels: drawing into it (with SSAA) floods
        # the console with FRAMEBUFFER_INCOMPLETE errors. The robots keep
        # moving; we just skip the picture until the window is back.
        if not window_hidden(pl):
            pl.render()

    def toggle_pause():
        state["paused"] = not state["paused"]

    def next_camera():
        sc = state["scene"]
        cams = Scene3D.CAMERAS
        sc.set_camera(cams[(cams.index(sc.camera) + 1) % len(cams)])

    def new_arena():
        speed, cam = state["scene"].speed, state["scene"].camera
        state["seed"] += 1
        state["paused_build"] = True
        state["scene"].remove()
        state["run"] = make_run(state["seed"])
        state["scene"] = Scene3D(state["run"], pl, show_trails=not args.no_trails)
        state["scene"].speed = speed
        state["scene"].set_camera(cam)
        state["paused_build"] = False
        state["last"] = None
        print(f"New arena: seed {state['seed']}")

    def faster():
        state["scene"].speed = min(8.0, state["scene"].speed * 2)

    def slower():
        state["scene"].speed = max(0.125, state["scene"].speed / 2)

    pl.add_key_event("space", toggle_pause)
    pl.add_key_event("c", next_camera)
    pl.add_key_event("n", new_arena)
    pl.add_key_event("plus", faster)
    pl.add_key_event("equal", faster)
    pl.add_key_event("minus", slower)
    pl.add_key_event("KP_Add", faster)
    pl.add_key_event("KP_Subtract", slower)
    # Windows: a VTK timer made before the interactor has a window never
    # fires, so the robots would stand still. Initialize first.
    pl.iren.initialize()
    pl.add_timer_event(max_steps=10 ** 8, duration=int(1000 / fps), callback=tick)
    print(f"{args.robots} robots, planner {args.planner}, arena seed {args.seed}. "
          "Close the window or press Q to quit.")
    pl.show()
    st = state["run"].status()
    print(f"Last run: {st['reached']}/{st['robots']} reached, {st['crashed']} crashed, t = {st['t']:.1f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
