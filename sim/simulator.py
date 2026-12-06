"""
M10 step 5a: the simulation loop (no graphics, so it can run fast and be tested).

Timing, same as the real robot:
  - control / odometry: 50 Hz  (dt = 0.02 s)
  - sensors + planner:  10 Hz  (every 0.1 s)

A "controller" (later: A*, DWA, ORCA, MLP...) is any function
    controller(observation) -> (v, omega)
that only uses what the real robot could know.
"""
import csv
import math
from dataclasses import dataclass, field
from pathlib import Path

from sensors import ToFArray

REPO_ROOT = Path(__file__).resolve().parent.parent
LOG_COLUMNS = ["t", "robot_id", "x", "y", "theta", "v", "omega",
               "v_cmd", "omega_cmd", "d_front", "d_left", "d_right", "collided"]


@dataclass
class Observation:
    """What one robot knows at a planner tick."""
    t: float
    robot_id: int
    x: float
    y: float
    theta: float
    v: float
    omega: float
    distances: list = field(default_factory=list)   # [front, left, right] in m


class Simulation:
    def __init__(self, world, dt=0.02, planner_period=0.1, seed=0):
        self.world = world
        self.dt = dt
        self.planner_every = max(1, round(planner_period / dt))  # 5 steps
        self.seed = seed
        self.t = 0.0
        self.steps = 0
        self.robots = []
        self.tof = {}          # robot_id -> ToFArray
        self.distances = {}    # robot_id -> latest [front, left, right]
        self.commands = {}     # robot_id -> (v_cmd, omega_cmd)
        self.collided = {}     # robot_id -> True/False
        self.log = []          # list of dicts, one per robot per step

    def add_robot(self, robot):
        self.robots.append(robot)
        self.tof[robot.id] = ToFArray(seed=self.seed * 1000 + robot.id)
        self.commands[robot.id] = (0.0, 0.0)
        self.collided[robot.id] = False
        self.distances[robot.id] = self.tof[robot.id].read(robot, self.world, self.robots)
        return robot

    def observe(self, robot):
        return Observation(self.t, robot.id, robot.x, robot.y, robot.theta,
                           robot.v, robot.omega, list(self.distances[robot.id]))

    def step(self, controllers=None):
        """Advance everything by one dt. controllers: {robot_id: function(obs)}."""
        controllers = controllers or {}
        # 1) planner tick (10 Hz): ask each controller for a new command
        if self.steps % self.planner_every == 0:
            for r in self.robots:
                if r.id in controllers and not self.collided[r.id]:
                    v, w = controllers[r.id](self.observe(r))
                    self.commands[r.id] = (v, w)
        # 2) move the obstacles and robots
        self.world.step(self.dt)
        for r in self.robots:
            if self.collided[r.id]:
                continue                      # a crashed robot stays stopped
            r.step(*self.commands[r.id], self.dt)
        # 3) check for contact
        for r in self.robots:
            if not self.collided[r.id] and self.world.robot_collides(r, self.robots):
                self.collided[r.id] = True
                r.v = r.omega = 0.0
                self.commands[r.id] = (0.0, 0.0)
        self.steps += 1
        self.t = self.steps * self.dt
        # 4) sensor tick (10 Hz)
        if self.steps % self.planner_every == 0:
            for r in self.robots:
                self.distances[r.id] = self.tof[r.id].read(r, self.world, self.robots)
        # 5) log one row per robot
        for r in self.robots:
            d = self.distances[r.id]
            v_cmd, w_cmd = self.commands[r.id]
            self.log.append({
                "t": round(self.t, 4), "robot_id": r.id,
                "x": round(r.x, 4), "y": round(r.y, 4), "theta": round(r.theta, 4),
                "v": round(r.v, 4), "omega": round(r.omega, 4),
                "v_cmd": round(v_cmd, 4), "omega_cmd": round(w_cmd, 4),
                "d_front": round(d[0], 4), "d_left": round(d[1], 4), "d_right": round(d[2], 4),
                "collided": int(self.collided[r.id]),
            })

    def run(self, controllers, duration):
        for _ in range(round(duration / self.dt)):
            self.step(controllers)

    def save_csv(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=LOG_COLUMNS)
            writer.writeheader()
            writer.writerows(self.log)
        return path


def square_script(obs):
    """Scripted demo: drive a 0.5 m square (4 s per side).
    For the first 2.5 s of a side: drive forward. For the last 1.5 s: turn left
    to the next side's heading. A small feedback rule (omega = 3 x heading error)
    keeps the heading right, like a simple real controller would."""
    side = int(obs.t // 4.0)
    phase = obs.t % 4.0
    if phase < 2.5:
        target, v = side * math.pi / 2, 0.2
    else:
        target, v = (side + 1) * math.pi / 2, 0.0
    error = math.atan2(math.sin(target - obs.theta), math.cos(target - obs.theta))
    return (v, 3.0 * error)


if __name__ == "__main__":
    from robot import DiffDriveRobot
    from world import default_arena

    sim = Simulation(default_arena(), seed=1)
    robot = sim.add_robot(DiffDriveRobot(0.3, 1.5, 0.0))
    sim.run({0: square_script}, duration=16.0)
    out = sim.save_csv(REPO_ROOT / "experiments" / "m10" / "scripted_square.csv")
    fronts = [row["d_front"] for row in sim.log]
    print(f"Simulated {sim.t:.1f} s in {sim.steps} steps, {len(sim.log)} log rows")
    print(f"Final pose: x={robot.x:.2f} m, y={robot.y:.2f} m, "
          f"theta={math.degrees(robot.theta):.0f} deg")
    print(f"Collided: {sim.collided[0]}   closest front reading: {min(fronts):.2f} m")
    print(f"CSV log saved to {out}")
