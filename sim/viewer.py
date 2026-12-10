"""
M10 step 5b: live matplotlib view + keyboard driving.

Run:
    python viewer.py            drive robot 0 with the keyboard
    python viewer.py --script   watch the scripted square drive
    python viewer.py --astar    click anywhere: A* plans a path, pure pursuit drives it
    python viewer.py --dwa      random arena with UNKNOWN boxes, DWA drives (--seed N)
    python viewer.py --multi 5  M17: 5 robots at once, each with its own planner (--seed N)
    python viewer.py --multi 5 --planner mlp_int8_shield   M20: same, the MLP drives

Stop: press Q or close the window. (Ctrl+C in the terminal also works now
and exits cleanly.)

Keys (click the window first):
    Up / W     forward          Down / S   backward
    Left / A   turn left        Right / D  turn right
    Space      stop             Q          quit (the CSV log is saved)
"""
import argparse
import math
import signal
import sys

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle, Rectangle

import random

from planners.astar import make_planning_grid, plan_path
from planners.dwa import DWA
from planners.pure_pursuit import PurePursuit
from robot import DiffDriveRobot
from simulator import REPO_ROOT, Simulation, square_script
from world import default_arena

# matplotlib uses some keys itself (e.g. 's' = save, Left arrow = back).
# Turn those shortcuts off so the keys only drive the robot.
for _name in list(plt.rcParams):
    if _name.startswith("keymap."):
        plt.rcParams[_name] = []

KEY_FORWARD = {"up", "w"}
KEY_BACK = {"down", "s"}
KEY_LEFT = {"left", "a"}
KEY_RIGHT = {"right", "d"}
RAY_COLORS = ["tab:red", "tab:orange", "tab:orange"]  # front, left, right


class Viewer:
    def __init__(self, sim, controllers=None, steps_per_frame=2, log_name="keyboard_run",
                 max_time=None, log_dir="m10"):
        self.sim = sim
        self.max_time = max_time                     # stop simulating after this (s)
        self.stop_requested = False                  # set by Ctrl+C
        self.steps_per_frame = steps_per_frame       # 2 x 0.02 s = one 40 ms frame
        self.held = set()                            # keys being held down
        self.log_path = REPO_ROOT / "experiments" / log_dir / f"{log_name}.csv"
        self.saved = False
        # robot 0 follows the keyboard unless a controller is given
        self.controllers = controllers or {0: self.keyboard_controller}

        self.fig, self.ax = plt.subplots(figsize=(7, 7))
        ax = self.ax
        w = sim.world
        ax.set_xlim(-0.05, w.width + 0.05)
        ax.set_ylim(-0.05, w.height + 0.05)
        ax.set_aspect("equal")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.add_patch(Rectangle((0, 0), w.width, w.height, fill=False, lw=3))   # walls
        for b in w.boxes:
            ax.add_patch(Rectangle((b.xmin, b.ymin), b.xmax - b.xmin, b.ymax - b.ymin,
                                   color="saddlebrown", alpha=0.7))
        self.moving_patches = [ax.add_patch(Circle((m.x, m.y), m.radius, color="purple",
                                                   alpha=0.6)) for m in w.moving]
        self.robot_patches, self.heading_lines, self.ray_lines, self.trails = [], [], [], []
        for r in sim.robots:
            self.robot_patches.append(ax.add_patch(Circle((r.x, r.y), r.cfg.radius,
                                                          color="tab:blue", alpha=0.8)))
            self.heading_lines.append(ax.plot([], [], color="white", lw=2)[0])
            self.ray_lines.append([ax.plot([], [], color=c, lw=1)[0] for c in RAY_COLORS])
            self.trails.append(ax.plot([], [], color="tab:blue", lw=0.8, alpha=0.4)[0])
        self.trail_xy = [([], []) for _ in sim.robots]
        self.path_line = ax.plot([], [], "--", color="tab:green", lw=1.5)[0]
        self.goal_marker = ax.plot([], [], marker="*", ms=14, color="tab:green", ls="")[0]
        self.goal_circle = ax.add_patch(Circle((0, 0), 0.20, fill=False, ls=":",
                                               color="tab:green", visible=False))
        self.follower = None
        self.planning_grid = None
        self.colors = None           # M17: one colour per robot (set by --multi)
        self.agents = None
        self.memory_dots = ax.plot([], [], ".", color="red", ms=3)[0]      # DWA memory
        self.best_arc = ax.plot([], [], "-", color="gold", lw=2)[0]        # DWA's chosen arc
        self.info = ax.text(0.02, 1.01, "", transform=ax.transAxes, family="monospace",
                            fontsize=9, va="bottom")

        self.fig.canvas.mpl_connect("key_press_event", self.on_press)
        self.fig.canvas.mpl_connect("key_release_event", self.on_release)
        self.fig.canvas.mpl_connect("close_event", lambda e: self.save())
        self.fig.canvas.mpl_connect("button_press_event", self.on_click)
        self.draw()

    # ---------- keyboard ----------
    def on_press(self, event):
        if event.key == "q":
            plt.close(self.fig)
        elif event.key == " ":
            self.held.clear()
        elif event.key:
            self.held.add(event.key.lower())

    def on_release(self, event):
        if event.key:
            self.held.discard(event.key.lower())

    # ---------- A* goal (mouse click) ----------
    def set_goal(self, x, y):
        """Plan an A* path from robot 0 to (x, y) and let pure pursuit follow it.
        In DWA mode: give DWA a new goal instead (it still does not know the boxes)."""
        r = self.sim.robots[0]
        if isinstance(self.controllers.get(0), DWA):
            if math.hypot(r.x - x, r.y - y) < 0.05:
                return False
            self.controllers = {0: DWA([(r.x, r.y), (x, y)])}
            self.goal_marker.set_data([x], [y])
            self.goal_circle.center = (x, y)
            self.goal_circle.set_visible(True)
            print(f"New DWA goal ({x:.2f}, {y:.2f})")
            return True
        if self.planning_grid is None:
            self.planning_grid = make_planning_grid(self.sim.world)
        path = plan_path(self.planning_grid, (r.x, r.y), (x, y), world=self.sim.world)
        if path is None:
            print(f"No path to ({x:.2f}, {y:.2f}) - too close to a wall or box?")
            return False
        self.follower = PurePursuit(path)
        self.controllers = {0: self.follower}
        self.path_line.set_data([p[0] for p in path], [p[1] for p in path])
        self.goal_marker.set_data([x], [y])
        self.goal_circle.center = (x, y)
        self.goal_circle.set_visible(True)
        print(f"New goal ({x:.2f}, {y:.2f}): path {len(path)} waypoints")
        return True

    def on_click(self, event):
        if event.inaxes is self.ax and event.button == 1:
            self.set_goal(event.xdata, event.ydata)

    def keyboard_controller(self, obs):
        cfg = self.sim.robots[0].cfg
        v = cfg.max_v * ((bool(self.held & KEY_FORWARD)) - (bool(self.held & KEY_BACK)))
        w = 1.5 * ((bool(self.held & KEY_LEFT)) - (bool(self.held & KEY_RIGHT)))
        return (v, w)

    # ---------- animation ----------
    def update(self, _frame=None):
        if self.stop_requested:                      # Ctrl+C was pressed
            plt.close(self.fig)
            return []
        for _ in range(self.steps_per_frame):
            if self.max_time is not None and self.sim.t >= self.max_time - 1e-9:
                break                                # finished: robot stays still
            self.sim.step(self.controllers)
        self.draw()
        return []

    def finished(self):
        return self.max_time is not None and self.sim.t >= self.max_time - 1e-9

    def draw(self):
        for patch, m in zip(self.moving_patches, self.sim.world.moving):
            patch.center = (m.x, m.y)
        for i, r in enumerate(self.sim.robots):
            crashed = self.sim.collided[r.id]
            self.robot_patches[i].center = (r.x, r.y)
            base = self.colors[i] if self.colors else "tab:blue"
            self.robot_patches[i].set_color("black" if crashed else base)
            self.heading_lines[i].set_data([r.x, r.x + r.cfg.radius * math.cos(r.theta)],
                                           [r.y, r.y + r.cfg.radius * math.sin(r.theta)])
            d = self.sim.distances[r.id]
            for line, ((sx, sy), (ex, ey)) in zip(self.ray_lines[i], self.sim.tof[r.id].rays(r, d)):
                line.set_data([sx, ex], [sy, ey])
            xs, ys = self.trail_xy[i]
            xs.append(r.x)
            ys.append(r.y)
            self.trails[i].set_data(xs, ys)
        ctrl = self.controllers.get(0)
        if isinstance(ctrl, DWA):
            pts = ctrl.memory.points()
            self.memory_dots.set_data([p[0] for p in pts], [p[1] for p in pts])
            if ctrl.last_best is not None:
                self.best_arc.set_data(*ctrl.last_best)
            self.path_line.set_data([p[0] for p in ctrl.path_follower.path],
                                    [p[1] for p in ctrl.path_follower.path])
        r = self.sim.robots[0]
        d = self.sim.distances[r.id]
        status = "  CRASHED!" if self.sim.collided[r.id] else ""
        if self.finished():
            status += "  DONE - press Q or close the window"
        if self.agents:
            done = sum(a.done for a in self.agents.values())
            crashed = sum(self.sim.collided.values())
            status = f"  robots at goal {done}/{len(self.agents)}  crashed {crashed}"
            if done + crashed == len(self.agents):
                status += "  ALL DONE"
        elif isinstance(ctrl, DWA):
            gx, gy = ctrl.goal
            status += (f"  goal {math.hypot(r.x - gx, r.y - gy) * 100:.0f} cm  detours {ctrl.detours}"
                       + ("  REACHED" if ctrl.done else ""))
        elif self.follower is not None:
            gx, gy = self.follower.goal
            dist = math.hypot(r.x - gx, r.y - gy)
            status += f"  goal {dist * 100:.0f} cm" + ("  REACHED" if self.follower.done else "")
        self.info.set_text(
            f"t={self.sim.t:5.1f}s  x={r.x:.2f} y={r.y:.2f} th={math.degrees(r.theta):4.0f}deg  "
            f"v={r.v:.2f} w={r.omega:.2f}\n"
            f"ToF front={d[0]:.2f} left={d[1]:.2f} right={d[2]:.2f} m{status}")

    def save(self):
        if not self.saved and self.sim.log:
            self.sim.save_csv(self.log_path)
            self.saved = True
            print(f"CSV log saved to {self.log_path} ({len(self.sim.log)} rows)")

    def run(self):
        # Ctrl+C: ask the animation to close the window at its next frame,
        # instead of crashing in the middle of drawing.
        signal.signal(signal.SIGINT, lambda *_: setattr(self, "stop_requested", True))
        self.anim = FuncAnimation(self.fig, self.update, interval=40,
                                  cache_frame_data=False)
        plt.show()
        self.save()


def main(argv=None):
    parser = argparse.ArgumentParser(description="M10 live simulator view")
    parser.add_argument("--script", action="store_true", help="scripted square drive")
    parser.add_argument("--astar", action="store_true", help="click to set an A* goal")
    parser.add_argument("--dwa", action="store_true", help="DWA in a random arena with unknown boxes")
    parser.add_argument("--multi", type=int, default=0, help="M17: number of robots")
    parser.add_argument("--arena", type=float, default=3.0, help="M17: arena side (m)")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--planner", default="dwa_multi",
                        choices=["dwa_multi", "rule", "mlp", "mlp_int8", "mlp_shield", "mlp_int8_shield"],
                        help="M20: local planner of every robot in --multi mode")
    args = parser.parse_args(argv)

    if args.multi:
        from comm import InProcessBus
        from multi_trials import PLANNER_KWARGS, PLANNERS, Agent, random_multi_arena
        world, _, tasks = random_multi_arena(random.Random(args.seed), args.multi, args.arena)
        sim = Simulation(world, seed=args.seed)
        bus = InProcessBus(seed=args.seed)
        agents = {}
        for i, (s, h, g, path) in enumerate(tasks):
            sim.add_robot(DiffDriveRobot(*s, h, robot_id=i))
            bus.join(i)
            agents[i] = Agent(i, path, bus, PLANNERS[args.planner], world_map=world,
                              planner_kwargs=PLANNER_KWARGS.get(args.planner))
        print(f"{args.multi} robots ({args.planner}), arena {args.seed}. Star = each robot's goal (same colour). "
              "Black = crashed. Q = quit.")
        name = "" if args.planner == "dwa_multi" else f"{args.planner}_"
        view = Viewer(sim, controllers=agents, log_name=f"{name}multi{args.multi}_seed{args.seed}",
                      log_dir="m17" if not name else "m20", max_time=60.0)
        view.agents = agents
        view.colors = [plt.cm.tab10(i % 10) for i in range(args.multi)]
        for i, (s, h, g, path) in enumerate(tasks):
            view.ax.plot([g[0]], [g[1]], marker="*", ms=14, color=view.colors[i], ls="")
            view.trails[i].set_color(view.colors[i])
        for lines in view.ray_lines:          # rays make 10 robots hard to read
            for ln in lines:
                ln.set_alpha(0.3)
        view.run()
        return

    if args.dwa:
        from run_trials import random_box_arena
        world, start, heading, goal = random_box_arena(random.Random(args.seed))
        sim = Simulation(world, seed=args.seed)
        sim.add_robot(DiffDriveRobot(*start, heading))
        dwa = DWA([start, goal])     # straight line: the robot does NOT know the boxes
        print(f"Random arena {args.seed}: {len(world.boxes)} unknown boxes. Red dots = what the "
              "robot remembers, gold = chosen arc, green = (detour) path.\n"
              "Click to give a new goal. Q = quit.")
        view = Viewer(sim, controllers={0: dwa}, log_name=f"dwa_seed{args.seed}", log_dir="m12")
        view.goal_marker.set_data([goal[0]], [goal[1]])
        view.goal_circle.center = goal
        view.goal_circle.set_visible(True)
        view.run()
        return
    sim = Simulation(default_arena(), seed=args.seed)
    sim.add_robot(DiffDriveRobot(0.3, 1.5, 0.0))
    if args.astar:
        sim.world.moving.clear()            # M11: static map only
        print("Click anywhere in the arena to send the robot there. Q = quit.")
        view = Viewer(sim, controllers={}, log_name="astar_click_run", log_dir="m11")
        view.set_goal(2.7, 2.7)             # a first goal so it starts moving
        view.run()
    elif args.script:
        # one full square (4 sides x 4 s), then the robot stops
        Viewer(sim, controllers={0: square_script}, log_name="scripted_square_live",
               max_time=16.0).run()
    else:
        print(__doc__)
        Viewer(sim).run()


if __name__ == "__main__":
    main(sys.argv[1:])
