"""
M12 step 1: obstacle memory built only from the robot's own 3 ToF sensors.

The real robot has no map of unknown boxes. It only sees 3 distances, 10 times
a second. With just 3 rays, one reading alone says very little, so we
REMEMBER where the rays hit something (in world coordinates, using the
robot's odometry pose) for a few seconds. As the robot turns and moves, the
memory fills in the shape of nearby obstacles. DWA (step 2) avoids these points.

  - a reading < max_range  -> a hit point is stored
  - a reading = max_range  -> nothing seen (or a dropout): nothing stored
  - each ray also CLEARS old points it now passes through (the obstacle has
    moved away, or the old point was noise)
  - points older than max_age seconds are forgotten
"""
import math


class ObstacleMemory:
    def __init__(self, sensor_angles_deg=(0, 45, -45), mount_offset=0.10,
                 max_range=1.2, max_age=3.0, max_points=400, clear_halfwidth_deg=4.0):
        self.angles = [math.radians(a) for a in sensor_angles_deg]
        self.mount_offset = mount_offset        # sensors sit on the body edge
        self.max_range = max_range
        self.max_age = max_age
        self.max_points = max_points
        self.clear_halfwidth = math.radians(clear_halfwidth_deg)
        self.pts = []                            # list of (x, y, time)

    def update(self, obs, skip=None):
        """Add this cycle's readings. obs needs t, x, y, theta, distances.
        skip[i] = True: reading i hit a MOVING obstacle (M13) - still use the ray
        to clear space, but do not remember the point as a fixed obstacle."""
        skip = skip or [False] * len(obs.distances)
        for angle, d, sk in zip(self.angles, obs.distances, skip):
            a = obs.theta + angle
            sx = obs.x + self.mount_offset * math.cos(a)
            sy = obs.y + self.mount_offset * math.sin(a)
            self._clear_along_ray(sx, sy, a, d)
            if d < self.max_range - 1e-6 and not sk:
                self.pts.append((sx + d * math.cos(a), sy + d * math.sin(a), obs.t))
        # forget old points, and keep the list small
        self.pts = [p for p in self.pts if obs.t - p[2] <= self.max_age]
        if len(self.pts) > self.max_points:
            self.pts = self.pts[-self.max_points:]

    def _clear_along_ray(self, sx, sy, a, d):
        """Remove remembered points that this ray now 'sees through'."""
        keep = []
        for px, py, t in self.pts:
            dx, dy = px - sx, py - sy
            dist = math.hypot(dx, dy)
            off = abs(math.atan2(math.sin(math.atan2(dy, dx) - a), math.cos(math.atan2(dy, dx) - a)))
            if dist < d - 0.05 and off < self.clear_halfwidth:
                continue                         # the ray passes through it: gone
            keep.append((px, py, t))
        self.pts = keep

    def points(self):
        return [(x, y) for x, y, _ in self.pts]

    def nearest_distance(self, x, y):
        """Distance from (x, y) to the closest remembered point (inf if none)."""
        return min((math.hypot(px - x, py - y) for px, py, _ in self.pts), default=math.inf)


if __name__ == "__main__":
    # run from the sim folder:  python -m planners.local_map
    from robot import DiffDriveRobot
    from simulator import Simulation
    from world import default_arena

    world = default_arena()
    world.moving.clear()
    sim = Simulation(world, seed=2)
    sim.add_robot(DiffDriveRobot(0.3, 1.0, 0.0))     # facing box 1 at x = 0.85
    memory = ObstacleMemory()
    # slowly turn on the spot for 3 s so the 3 rays sweep the surroundings
    for _ in range(150):
        sim.step({0: lambda o: (0.0, 1.0)})
        if sim.steps % sim.planner_every == 0:
            memory.update(sim.observe(sim.robots[0]))
    pts = memory.points()
    near_box = [p for p in pts if world.boxes[0].distance_to(*p) < 0.05]
    near_wall = [p for p in pts if min(p[0], p[1], 3 - p[0], 3 - p[1]) < 0.05]
    print(f"Remembered points: {len(pts)}")
    print(f"  on box 1 (within 5 cm): {len(near_box)}")
    print(f"  on a wall (within 5 cm): {len(near_wall)}")
    print(f"  elsewhere (noise): {len(pts) - len(near_box) - len(near_wall)}")
    print(f"Closest point to the robot: {memory.nearest_distance(0.3, 1.0):.2f} m")
