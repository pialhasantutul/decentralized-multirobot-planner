"""
M10 step 4: 3x VL53L0X time-of-flight (ToF) distance sensors.

Each sensor sends one straight "ray" from the robot's body edge and returns the
distance (m) to the first thing it hits: wall, box, moving obstacle or another
robot. Like the real VL53L0X it:
  - measures only 0.03 .. 1.2 m (nothing in range -> returns max_range),
  - has Gaussian noise (sigma about 1.5 cm),
  - sometimes drops out (returns max_range even if something is there).
"""
import math
import random
from dataclasses import dataclass


# ---------- ray geometry: distance along a ray (origin o, unit direction d) ----------
def ray_to_walls(ox, oy, dx, dy, width, height):
    """Ray from inside the arena to its walls."""
    if not (0 <= ox <= width and 0 <= oy <= height):
        return 0.0
    ts = []
    if dx > 0:
        ts.append((width - ox) / dx)
    elif dx < 0:
        ts.append(-ox / dx)
    if dy > 0:
        ts.append((height - oy) / dy)
    elif dy < 0:
        ts.append(-oy / dy)
    return min(ts)


def ray_to_box(ox, oy, dx, dy, box):
    """Slab method. Returns distance, or None if the ray misses the box."""
    t_near, t_far = -math.inf, math.inf
    for o, d, lo, hi in ((ox, dx, box.xmin, box.xmax), (oy, dy, box.ymin, box.ymax)):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None          # parallel and outside this slab
            continue
        t1, t2 = (lo - o) / d, (hi - o) / d
        t_near = max(t_near, min(t1, t2))
        t_far = min(t_far, max(t1, t2))
    if t_near > t_far or t_far < 0:
        return None
    return max(t_near, 0.0)          # 0 if the origin is inside the box


def ray_to_circle(ox, oy, dx, dy, cx, cy, r):
    """Returns distance, or None if the ray misses the circle."""
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    if c <= 0:
        return 0.0                   # origin inside the circle
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t >= 0 else None


# ---------- the sensor ----------
@dataclass
class ToFSensor:
    angle: float                  # rad, relative to robot heading (+ = left)
    min_range: float = 0.03
    max_range: float = 1.2
    noise_sigma: float = 0.015
    dropout_prob: float = 0.02

    def true_distance(self, robot, world, robots=()):
        """Exact distance with no noise (still capped at max_range)."""
        a = robot.theta + self.angle
        dx, dy = math.cos(a), math.sin(a)
        # sensor sits on the edge of the robot body
        ox = robot.x + robot.cfg.radius * dx
        oy = robot.y + robot.cfg.radius * dy
        best = ray_to_walls(ox, oy, dx, dy, world.width, world.height)
        for b in world.boxes:
            t = ray_to_box(ox, oy, dx, dy, b)
            if t is not None:
                best = min(best, t)
        circles = [(m.x, m.y, m.radius) for m in world.moving]
        circles += [(o.x, o.y, o.cfg.radius) for o in robots if o is not robot]
        for cx, cy, r in circles:
            t = ray_to_circle(ox, oy, dx, dy, cx, cy, r)
            if t is not None:
                best = min(best, t)
        return min(best, self.max_range)

    def read(self, robot, world, robots=(), rng=random):
        """A realistic reading: noise, dropouts, and range limits."""
        if rng.random() < self.dropout_prob:
            return self.max_range
        d = self.true_distance(robot, world, robots)
        if d >= self.max_range:
            return self.max_range
        d += rng.gauss(0.0, self.noise_sigma)
        return min(max(d, self.min_range), self.max_range)


class ToFArray:
    """The robot's 3 sensors: front (0 deg), left (+45 deg), right (-45 deg)."""

    def __init__(self, angles_deg=(0, 45, -45), seed=None, **sensor_kwargs):
        self.sensors = [ToFSensor(math.radians(a), **sensor_kwargs) for a in angles_deg]
        self.rng = random.Random(seed)   # own random generator -> reproducible runs

    def read(self, robot, world, robots=()):
        return [s.read(robot, world, robots, self.rng) for s in self.sensors]

    def rays(self, robot, distances):
        """(start, end) points of each ray, for drawing in the live view."""
        out = []
        for s, d in zip(self.sensors, distances):
            a = robot.theta + s.angle
            sx = robot.x + robot.cfg.radius * math.cos(a)
            sy = robot.y + robot.cfg.radius * math.sin(a)
            out.append(((sx, sy), (sx + d * math.cos(a), sy + d * math.sin(a))))
        return out


if __name__ == "__main__":
    from robot import DiffDriveRobot
    from world import default_arena

    world = default_arena()
    tof = ToFArray(seed=1)
    poses = [(0.5, 1.0, 0.0), (1.0, 0.5, math.pi / 2), (2.5, 2.5, math.pi / 4)]
    print("pose (x, y, heading)        front    left    right   (metres)")
    for x, y, th in poses:
        robot = DiffDriveRobot(x, y, th)
        true = [s.true_distance(robot, world) for s in tof.sensors]
        noisy = tof.read(robot, world)
        print(f"({x:.1f}, {y:.1f}, {math.degrees(th):3.0f} deg)  true : "
              + "  ".join(f"{d:6.3f}" for d in true))
        print("                      noisy: " + "  ".join(f"{d:6.3f}" for d in noisy))
