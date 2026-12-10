"""
M12 step 2: DWA (Dynamic Window Approach) local planner.

Every planner tick (0.1 s):
 1. Update the obstacle memory with the 3 ToF readings.
 2. DYNAMIC WINDOW: the (v, omega) pairs the robot can actually reach in the
    next 0.3 s, given its current speed and its acceleration limits.
 3. For each candidate pair, IMAGINE driving it for `horizon` seconds
    (a short arc) and score it:
       heading   - does the arc end pointing at the goal (carrot point)?
       progress  - how much closer to the carrot does it get?
       clearance - how far from the nearest remembered obstacle point?
                   (0 at the safety limit, full score from 0.3 m extra)
       speed     - faster is better (so it doesn't dawdle)
    Arcs that come closer than robot radius + margin to an obstacle point, or
    that could not stop in time, are thrown away.
 4. Drive the best pair. If none is safe: turn on the spot, away from the
    closest obstacle.
 5. STUCK? If the robot has not got 5 cm closer to the goal for 3 s (it is
    trapped in front of an obstacle), add a detour waypoint 0.7 m to one side
    and go around. Next time, try the other side.

Weights were tuned on 40-100 random arenas (see docs/test-reports/M12).

Inputs are only what the real robot knows: odometry pose, current v/omega,
3 ToF distances, and the goal / global path.
"""
import math

import numpy as np

from planners.local_map import ObstacleMemory
from planners.pure_pursuit import PurePursuit


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class DWA:
    def __init__(self, path, v_max=0.2, omega_max=2.0, accel=0.5, alpha=3.0,
                 window_time=0.3, horizon=2.0, sim_dt=0.1, n_v=7, n_omega=21,
                 robot_radius=0.10, margin=0.04, goal_tolerance=0.08, carrot=0.6,
                 w_heading=0.6, w_progress=1.0, w_clearance=1.0, w_speed=0.3,
                 clear_scale=0.3, stuck_time=3.0, detour_dist=0.7, detour_angle_deg=70,
                 memory=None):
        self.path_follower = PurePursuit(path, lookahead=carrot)   # only used for the carrot
        self.v_max, self.omega_max = v_max, omega_max
        self.accel, self.alpha, self.window_time = accel, alpha, window_time
        self.horizon, self.sim_dt = horizon, sim_dt
        self.n_v, self.n_omega = n_v, n_omega
        self.safe_dist = robot_radius + margin
        self.goal_tolerance = goal_tolerance
        self.w = (w_heading, w_progress, w_clearance, w_speed)
        self.clear_scale = clear_scale
        self.final_goal = tuple(path[-1])
        self.carrot_dist = carrot
        self.stuck_time = stuck_time
        self.detour_dist = detour_dist
        self.detour_angle = math.radians(detour_angle_deg)
        self.best_goal_dist = math.inf  # closest we have been to the goal so far
        self.best_time = 0.0            # when that was
        self.detours = 0                # how many times we got stuck
        self.last_side = 0
        self.memory = memory or ObstacleMemory()
        self.done = False
        self.last_best = None          # best arc (for drawing)
        self.dyn_in_clearance = True   # M13: moving obstacles also count in the clearance score
        self.flee_moving = True        # M13: no safe arc -> drive away from the moving obstacle
        self.fallback_dyn_margin = 0.0 # M17: compare both clearances with the same margin
        self.goal_relax = 0.0          # M17: > 0 -> clearance score fades out this close to the goal

    @property
    def goal(self):
        return self.final_goal

    # ---------- getting unstuck ----------
    def _check_stuck(self, obs):
        """DWA can get stuck in front of an obstacle (a 'local minimum'): every arc
        either hits it or moves away from the goal. If we have not come 5 cm closer
        to the goal for `stuck_time` seconds, add a DETOUR waypoint to one side."""
        d = math.dist((obs.x, obs.y), self.goal)
        if d < self.best_goal_dist - 0.05:
            self.best_goal_dist, self.best_time = d, obs.t
            return
        if obs.t - self.best_time < self.stuck_time:
            return
        to_goal = math.atan2(self.goal[1] - obs.y, self.goal[0] - obs.x)
        # first try the side whose sensor sees more free space; next time, the other side
        if self.last_side == 0:
            side = 1 if obs.distances[1] >= obs.distances[2] else -1
        else:
            side = -self.last_side
        a = to_goal + side * self.detour_angle
        detour = (obs.x + self.detour_dist * math.cos(a), obs.y + self.detour_dist * math.sin(a))
        self.path_follower = PurePursuit([(obs.x, obs.y), detour, self.goal],
                                         lookahead=self.carrot_dist)
        self.last_side = side
        self.detours += 1
        self.best_goal_dist, self.best_time = d, obs.t   # give the detour time to work

    # ---------- step 2: the dynamic window ----------
    def window(self, v, omega):
        dv, dw = self.accel * self.window_time, self.alpha * self.window_time
        v_lo, v_hi = max(0.0, v - dv), min(self.v_max, v + dv)
        w_lo, w_hi = max(-self.omega_max, omega - dw), min(self.omega_max, omega + dw)
        vs = np.linspace(v_lo, v_hi, self.n_v)
        ws = np.linspace(w_lo, w_hi, self.n_omega)
        V, W = np.meshgrid(vs, ws)
        return V.ravel(), W.ravel()

    # ---------- step 3: imagine the arcs ----------
    def rollout(self, x, y, theta, V, W):
        """Positions along every arc: arrays of shape (K, T)."""
        T = int(round(self.horizon / self.sim_dt))
        t = np.arange(1, T + 1) * self.sim_dt                 # (T,)
        th = theta + np.outer(W, t)                           # heading over time (K, T)
        # exact arc for constant (v, omega); straight line when omega ~ 0
        small = np.abs(W) < 1e-6
        Wsafe = np.where(small, 1.0, W)
        xs = np.where(small[:, None], x + np.outer(V, t) * np.cos(theta),
                      x + (V / Wsafe)[:, None] * (np.sin(th) - np.sin(theta)))
        ys = np.where(small[:, None], y + np.outer(V, t) * np.sin(theta),
                      y - (V / Wsafe)[:, None] * (np.cos(th) - np.cos(theta)))
        return xs, ys, th

    # ---------- hooks that M13 (planners/dwa_moving.py) overrides ----------
    def _perceive(self, obs):
        self.memory.update(obs)

    def _map_clearance(self, xs, ys):
        """Clearance of each arc to KNOWN boxes/walls (none in plain DWA: map unknown)."""
        return np.full(xs.shape[0], np.inf)

    def _dynamic_clearance(self, obs, xs, ys):
        """Clearance of each arc to MOVING obstacles (none in plain DWA)."""
        return np.full(xs.shape[0], np.inf)

    def _dynamic_score(self, dyn):
        """Extra score for keeping away from MOVING obstacles (0 in plain DWA)."""
        return 0.0

    def __call__(self, obs):
        self._perceive(obs)
        if self.done or math.dist((obs.x, obs.y), self.goal) < self.goal_tolerance:
            self.done = True
            return (0.0, 0.0)
        self._check_stuck(obs)
        return self._choose(obs)

    def _choose(self, obs):
        """Steps 2-4: window, arcs, scores -> (v, omega). No memory update and no
        stuck check (M20: the MLP shield calls this as its fallback)."""
        cx, cy = self.path_follower.lookahead_point(obs.x, obs.y)

        V, W = self.window(obs.v, obs.omega)
        xs, ys, th = self.rollout(obs.x, obs.y, obs.theta, V, W)

        # clearance of each arc = closest approach to any remembered point (within 1.5 m)
        pts = np.array([p for p in self.memory.points()
                        if math.dist(p, (obs.x, obs.y)) < 1.5 + self.v_max * self.horizon])
        if len(pts):
            d = np.hypot(xs[:, :, None] - pts[:, 0], ys[:, :, None] - pts[:, 1])  # (K, T, N)
            clearance = d.min(axis=(1, 2))
        else:
            clearance = np.full(len(V), np.inf)
        clearance = np.minimum(clearance, self._map_clearance(xs, ys))

        # admissible: no contact, and able to stop before the obstacle
        stop_dist = V ** 2 / (2 * self.accel)
        ok = (clearance > self.safe_dist) & (stop_dist < clearance - self.safe_dist + 1e-9)
        dyn = self._dynamic_clearance(obs, xs, ys)
        ok &= dyn > self.safe_dist
        if not ok.any():
            if self.flee_moving and np.isfinite(dyn).any():
                # a moving obstacle is coming: take the arc that keeps us furthest away
                k = int(np.argmax(np.minimum(clearance - self.safe_dist,
                                             dyn - self.fallback_dyn_margin)))
                self.last_best = (xs[k], ys[k])
                return (float(V[k]), float(W[k]))
            self.last_best = None
            return (0.0, self._escape_turn(obs))
        static_clearance = clearance
        if self.dyn_in_clearance:
            clearance = np.minimum(clearance, dyn)

        # scores (each scaled to about 0..1)
        goal_dir = np.arctan2(cy - ys[:, -1], cx - xs[:, -1])
        heading = 1.0 - np.abs(np.arctan2(np.sin(goal_dir - th[:, -1]),
                                          np.cos(goal_dir - th[:, -1]))) / math.pi
        d_now = math.dist((obs.x, obs.y), (cx, cy))
        d_end = np.hypot(cx - xs[:, -1], cy - ys[:, -1])
        progress = np.clip((d_now - d_end) / (self.v_max * self.horizon), -1.0, 1.0)
        # 0 at the safety limit, 1 when at least clear_scale metres further away
        clear = np.clip((clearance - self.safe_dist) / self.clear_scale, 0.0, 1.0)
        speed = V / self.v_max
        wh, wp, wc, ws = self.w
        if self.goal_relax:
            # close to the goal, being near a box/wall must not stop us from arriving
            wc *= min(1.0, math.dist((obs.x, obs.y), self.goal) / self.goal_relax)
        score = wh * heading + wp * progress + wc * clear + ws * speed
        score += self._dynamic_score(dyn)
        score[~ok] = -np.inf
        self.last_scores = (V, W, score, ok)           # for debugging / tests

        # near the goal: slow down so we don't overshoot
        k = int(np.argmax(score))
        v, w = float(V[k]), float(W[k])
        dist_goal = math.dist((obs.x, obs.y), self.goal)
        if dist_goal < 0.3:
            v = min(v, max(0.05, self.v_max * dist_goal / 0.3))
        self.last_best = (xs[k], ys[k])
        return (v, w)

    def _escape_turn(self, obs):
        """No safe arc: turn on the spot, away from the side with the closer obstacle."""
        left, right = obs.distances[1], obs.distances[2]
        return self.omega_max * 0.5 * (1 if left >= right else -1)


if __name__ == "__main__":
    # run from the sim folder:  python -m planners.dwa
    # An UNKNOWN box sits on the straight line from start to goal.
    from robot import DiffDriveRobot
    from simulator import Simulation
    from world import Box, World

    world = World(3.0, 3.0)
    world.add_box(Box.from_center(1.5, 1.5, 0.3, 0.4))
    start, goal = (0.4, 1.5), (2.6, 1.5)
    dwa = DWA([start, goal])          # straight path: the robot does NOT know the box
    sim = Simulation(world, seed=1)
    robot = sim.add_robot(DiffDriveRobot(*start, 0.0))
    while not dwa.done and not sim.collided[0] and sim.t < 60:
        sim.step({0: dwa})
    gap = min(world.boxes[0].distance_to(row["x"], row["y"]) for row in sim.log) - 0.10
    print(f"Reached goal: {dwa.done}   time: {sim.t:.1f} s   collided: {sim.collided[0]}")
    print(f"Distance to goal: {math.dist((robot.x, robot.y), goal) * 100:.1f} cm")
    print(f"Closest gap between robot body and the box: {gap * 100:.1f} cm")
    print(f"Went around on the {'left' if max(r['y'] for r in sim.log) > 1.75 else 'right'} side")
