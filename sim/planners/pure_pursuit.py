"""
M11 step 2: pure-pursuit path follower.

Idea: like a person walking along a line on the floor, the robot looks a fixed
distance ahead along the path (the "lookahead point", ~0.25 m) and steers along
the circle arc that ends at that point.

    alpha     = angle to the lookahead point, seen from the robot's heading
    curvature = 2 * sin(alpha) / L          (L = distance to the lookahead point)
    omega     = v * curvature

Extra rules for a real robot:
  - if the point is far to the side or behind (|alpha| > 30 deg): turn in place first
    (a wide swinging arc could clip a nearby box),
  - slow down near the goal, stop when closer than goal_tolerance,
  - if omega would be too big, lower v instead (keep the same curve).

It only uses what the real robot knows: its own odometry pose and the path.
"""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PurePursuit:
    def __init__(self, path, lookahead=0.25, v_max=0.2, omega_max=2.0,
                 goal_tolerance=0.05, slow_radius=0.3, turn_in_place_angle=math.radians(30)):
        if len(path) < 2:
            raise ValueError("path needs at least 2 points")
        self.path = [tuple(p) for p in path]
        self.lookahead = lookahead
        self.v_max = v_max
        self.omega_max = omega_max
        self.goal_tolerance = goal_tolerance
        self.slow_radius = slow_radius
        self.turn_in_place_angle = turn_in_place_angle
        self.segment = 0          # index of the path segment we are on (never goes back)
        self.done = False

    @property
    def goal(self):
        return self.path[-1]

    def _closest_on_segment(self, i, x, y):
        """Closest point to (x, y) on segment i, and how far along it (0..1)."""
        (ax, ay), (bx, by) = self.path[i], self.path[i + 1]
        dx, dy = bx - ax, by - ay
        seg_len2 = dx * dx + dy * dy
        t = 0.0 if seg_len2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / seg_len2))
        return (ax + t * dx, ay + t * dy), t

    def lookahead_point(self, x, y):
        """Walk forward along the path from the robot's closest point by `lookahead` metres."""
        # move to the next segment once we are at the end of the current one
        # (or the next segment is closer to us)
        while self.segment < len(self.path) - 2:
            p_now, t = self._closest_on_segment(self.segment, x, y)
            p_next, _ = self._closest_on_segment(self.segment + 1, x, y)
            if t >= 1.0 or math.dist((x, y), p_next) < math.dist((x, y), p_now):
                self.segment += 1
            else:
                break
        point, _ = self._closest_on_segment(self.segment, x, y)
        remaining = self.lookahead
        i = self.segment
        while True:
            end = self.path[i + 1]
            d = math.dist(point, end)
            if d >= remaining:
                f = remaining / d
                return (point[0] + f * (end[0] - point[0]), point[1] + f * (end[1] - point[1]))
            remaining -= d
            point = end
            i += 1
            if i >= len(self.path) - 1:
                return self.goal              # past the end: aim at the goal

    def __call__(self, obs):
        """Controller interface: observation -> (v, omega)."""
        x, y, theta = obs.x, obs.y, obs.theta
        dist_goal = math.dist((x, y), self.goal)
        if self.done or dist_goal < self.goal_tolerance:
            self.done = True
            return (0.0, 0.0)
        lx, ly = self.lookahead_point(x, y)
        alpha = wrap(math.atan2(ly - y, lx - x) - theta)
        if abs(alpha) > self.turn_in_place_angle:
            # facing the wrong way: turn on the spot first
            return (0.0, max(-self.omega_max, min(self.omega_max, 2.0 * alpha)))
        v = self.v_max
        if dist_goal < self.slow_radius:      # slow down near the goal
            v = max(0.05, self.v_max * dist_goal / self.slow_radius)
        L = max(math.dist((x, y), (lx, ly)), 1e-6)
        curvature = 2.0 * math.sin(alpha) / L
        omega = v * curvature
        if abs(omega) > self.omega_max:       # too sharp: slow down, keep the curve
            v = self.omega_max / abs(curvature)
            omega = math.copysign(self.omega_max, omega)
        return (v, omega)


def distance_to_path(path, x, y):
    """Shortest distance from (x, y) to the path polyline (for checking tracking error)."""
    best = math.inf
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
        best = min(best, math.hypot(x - (ax + t * dx), y - (ay + t * dy)))
    return best


if __name__ == "__main__":
    # run from the sim folder:  python -m planners.pure_pursuit
    from planners.astar import make_planning_grid, path_length, plan_path
    from robot import DiffDriveRobot
    from simulator import Simulation
    from world import default_arena

    world = default_arena()
    world.moving.clear()                    # M11 = static map only
    start, goal = (0.3, 0.3), (2.7, 2.7)
    path = plan_path(make_planning_grid(world), start, goal, world=world)
    follower = PurePursuit(path)
    sim = Simulation(world, seed=1)
    robot = sim.add_robot(DiffDriveRobot(*start, 0.0))
    while not follower.done and not sim.collided[0] and sim.t < 60:
        sim.step({0: follower})
    errors = [distance_to_path(path, row["x"], row["y"]) for row in sim.log]
    print(f"Path: {len(path)} waypoints, {path_length(path):.2f} m")
    print(f"Reached goal: {follower.done}   time: {sim.t:.1f} s   collided: {sim.collided[0]}")
    print(f"Final position: ({robot.x:.3f}, {robot.y:.3f})   "
          f"distance to goal: {math.dist((robot.x, robot.y), goal) * 100:.1f} cm")
    print(f"Max distance from the path: {max(errors) * 100:.1f} cm")
