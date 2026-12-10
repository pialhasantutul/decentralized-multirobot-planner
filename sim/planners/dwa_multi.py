"""
M17 step 2: DWA for MANY robots (decentralized).

Each robot runs its own copy of this planner. Nobody gives orders: a robot
only knows
  - its own odometry pose and speed,
  - its 3 ToF readings,
  - the STATE MESSAGES of the other robots (M16, comm.py): position, heading,
    speed, turn rate and goal, 10 times a second, forgotten after 1 s.

Compared with DWAMoving (M13), the neighbours' motion is now KNOWN instead of
guessed from 3 rays, which removes the main reason M13 stayed at 53 %.

On top of DWA (M12) this adds, for every neighbour heard in the last second:
 1. Prediction: where the neighbour will be along the 2 s horizon
    (constant v and omega from its message, moved forward by the message age).
    Arcs that come closer than safe distance to it are thrown away
    (same as M13, but with the true velocity).
 2. ORCA layer (planners/orca.py): each neighbour gives an allowed half-plane
    of velocities. Arcs whose velocity leaves the half-planes are penalised.
    Because both robots do this, each takes half of the avoidance, so they
    do not both swerve the same way. A neighbour that is parked at its goal
    will not move, so we take the whole avoidance (share = 1).
 3. Keep-right rule: when two robots approach each other, arcs that pass the
    other robot on the right get a small bonus. This breaks the symmetric
    "both step to the same side" deadlock, like people in a corridor.
 4. ToF readings that hit a known neighbour are not stored as fixed obstacles
    (otherwise a moving robot leaves a trail of fake walls).
 5. The arena map (walls + boxes) is known, like in M11: arcs are also
    checked against it, not only against the ToF memory.
 6. Re-planning instead of blind detours: if a robot that is standing still
    (e.g. parked at its goal) blocks our A* path, or we are stuck, we run A*
    again with the standing robots marked as blocked cells. While a moving
    robot is close we first wait a little (it will pass) before re-planning.
 7. Parked robots make way: a robot already at its goal moves aside for a
    robot that is stuck next to it, then comes back (see _parked_step).
    It only counts as finished (at_home) once it is back.
 8. Settle: within 15 cm of the goal for 2 s (inside the 20 cm FR5 radius) but
    unable to get the last few cm (e.g. a parked robot next to the goal) -> stop.
"""
import math

import numpy as np

from planners.astar import (cell_to_world, make_planning_grid, path_length, plan_path,
                            world_to_cell)
from planners.dwa import DWA
from planners.orca import orca_halfplane, violations
from planners.pure_pursuit import PurePursuit


class DWAMulti(DWA):
    def __init__(self, path, neighbour_radius=0.10, margin=0.05, tau=2.0,
                 w_orca=2.0, w_dynamic=0.5, dyn_scale=0.25, w_right=0.3,
                 orca_margin=0.03, orca_time=0.5, near_dist=0.8, parked_dist=0.18, wait_time=3.0,
                 right_angle_deg=70, world_map=None, block_radius=0.25,
                 replan_period=1.0, right_dist=1.5, right_shift=0.5,
                 map_margin=0.02, max_detour=1.0, priority_bias=0.0, settle_radius=0.15,
                 settle_time=2.0, yield_dist=0.5, yield_wait=1.5, yield_timeout=10.0, **kwargs):
        super().__init__(path, margin=margin, **kwargs)
        self.robot_radius = kwargs.get("robot_radius", 0.10)
        # robots are scored by _dynamic_score only (not twice, via the clearance score too):
        # counting them twice made a robot refuse to drive past a parked robot
        self.dyn_in_clearance = False
        # goals can be 0.2 m from a box: fade out the clearance score in the last 0.4 m
        self.goal_relax = 0.4
        # no safe arc: take the arc that keeps furthest from the robots (as in M13).
        # Tested: stopping and turning on the spot instead caused many deadlocks.
        self.flee_moving = True
        # ...but compare robot clearance and box clearance on the same scale (both minus
        # the safety distance); otherwise a robot squeezed near a box drove into a robot
        self.fallback_dyn_margin = self.safe_dist
        self.neighbour_radius = neighbour_radius
        self.tau = tau
        self.w_orca, self.w_dynamic, self.dyn_scale = w_orca, w_dynamic, dyn_scale
        self.w_right = w_right
        self.orca_margin = orca_margin
        self.orca_time = orca_time          # velocity of an arc = its mean over the first 0.5 s
        self.near_dist = near_dist
        self.parked_dist = parked_dist
        self.wait_time = wait_time
        self.right_dist, self.right_shift = right_dist, right_shift
        self.yield_dist, self.yield_wait, self.yield_timeout = yield_dist, yield_wait, yield_timeout
        self.map_margin = map_margin
        self.max_detour = max_detour
        self.priority_bias = priority_bias
        self.settle_radius, self.settle_time = settle_radius, settle_time
        self._near_since = None
        self.home = tuple(path[-1])         # the real goal
        self.mode = "drive"                 # drive -> parked (-> yield -> return -> parked)
        self.yields = 0
        self.yield_for = None
        self.yield_start = 0.0
        self._close_since = {}
        self.right_angle = math.radians(right_angle_deg)
        self.world_map = world_map          # known arena (walls + boxes), or None
        self.block_radius = block_radius    # cells this close to a standing robot are blocked
        self.replan_period = replan_period
        self.last_replan = -math.inf
        self.replans = 0
        self._base_grid = make_planning_grid(world_map) if world_map is not None else None
        self.neighbours = []                # list of StateMessage, set before every call
        self.path_follower = VisibleCarrot(path, lookahead=self.carrot_dist, world=world_map)
        self.last_orca_violation = 0.0

    # ---------- neighbour prediction ----------
    def _predict(self, m, now, tau):
        """Neighbour centre after (message age + tau) seconds, constant v and omega."""
        t = (now - m.t) + tau
        if abs(m.omega) < 1e-3:
            return (m.x + m.v * np.cos(m.theta) * t, m.y + m.v * np.sin(m.theta) * t)
        th = m.theta + m.omega * t
        return (m.x + m.v / m.omega * (np.sin(th) - math.sin(m.theta)),
                m.y - m.v / m.omega * (np.cos(th) - math.cos(m.theta)))

    def _parked(self, m):
        return abs(m.v) < 0.01 and math.dist((m.x, m.y), (m.goal_x, m.goal_y)) < self.parked_dist

    # ---------- DWA hooks ----------
    def _perceive(self, obs):
        skip = []
        for angle, d in zip(self.memory.angles, obs.distances):
            a = obs.theta + angle
            hx = obs.x + (self.memory.mount_offset + d) * math.cos(a)
            hy = obs.y + (self.memory.mount_offset + d) * math.sin(a)
            on_robot = d < self.memory.max_range - 1e-6 and any(
                math.dist((hx, hy), self._predict(m, obs.t, 0.0)) < self.neighbour_radius + 0.08
                for m in self.neighbours)
            skip.append(on_robot)
        self.memory.update(obs, skip=skip)

    def _dynamic_clearance(self, obs, xs, ys):
        K, T = xs.shape
        best = np.full(K, np.inf)
        moving = np.full(K, np.inf)        # same, but only robots that are not parked
        tau = np.arange(1, T + 1) * self.sim_dt
        for m in self.neighbours:
            if math.dist((m.x, m.y), (obs.x, obs.y)) > 2.0:
                continue
            px, py = self._predict(m, obs.t, tau)
            d = (np.hypot(xs - px, ys - py) - self.neighbour_radius).min(axis=1)
            best = np.minimum(best, d)
            if not self._parked(m):
                moving = np.minimum(moving, d)
        self._dyn_moving = moving
        return best

    def _dynamic_score(self, dyn):
        # keep-away score only for robots that are driving; a parked robot never
        # moves, so the hard safety check is enough (otherwise a robot whose goal
        # is next to a parked robot would not dare to drive to it)
        extra = 0.0
        dyn = self._dyn_moving
        if np.isfinite(dyn).any():
            extra = self.w_dynamic * np.clip((dyn - self.safe_dist) / self.dyn_scale, 0.0, 1.0)
        return extra + self._orca_and_right_score()

    def _map_clearance(self, xs, ys):
        if self.world_map is None:
            return np.full(xs.shape[0], np.inf)
        w = self.world_map
        d = np.minimum(np.minimum(xs, w.width - xs), np.minimum(ys, w.height - ys))
        for b in w.boxes:
            dx = np.maximum(np.maximum(b.xmin - xs, 0.0), xs - b.xmax)
            dy = np.maximum(np.maximum(b.ymin - ys, 0.0), ys - b.ymax)
            d = np.minimum(d, np.hypot(dx, dy))
        # the map is exact (no sensor noise), so allow map_margin (2 cm) instead of
        # the full ToF margin: the robot can then squeeze past a box corner
        return d.min(axis=1) + (self.safe_dist - self.robot_radius - self.map_margin)

    # ---------- re-planning around standing robots ----------
    def _standing(self, obs, max_dist=2.0):
        return [m for m in self.neighbours if abs(m.v) < 0.02
                and math.dist((m.x, m.y), (obs.x, obs.y)) < max_dist]

    def _path_blocked(self, obs):
        """Is a standing robot sitting on the rest of our path (within 1.5 m)?"""
        path = self.path_follower.path[self.path_follower.segment:]
        pts = [(obs.x, obs.y)] + list(path[1:])
        for m in self._standing(obs, 1.5):
            for a, b in zip(pts, pts[1:]):
                if _seg_dist((m.x, m.y), a, b) < self.robot_radius + self.neighbour_radius + 0.02:
                    return True
        return False

    def _replan(self, obs, block, max_extra=None):
        """A* again, with the given neighbours as blocked cells. True if a new path was set.
        max_extra: refuse a new path that is more than this many metres longer than the
        current one (better to wait: a parked robot will make way)."""
        self.last_replan = obs.t
        if self._base_grid is None:
            return False
        grid = self._base_grid.copy()
        res = 0.1
        reach = int(math.ceil(self.block_radius / res)) + 1
        own = world_to_cell(obs.x, obs.y, res)
        for m in block:
            r0, c0 = world_to_cell(m.x, m.y, res)
            for r in range(r0 - reach, r0 + reach + 1):
                for c in range(c0 - reach, c0 + reach + 1):
                    if (r, c) != own and grid.in_bounds((r, c)) and math.dist(cell_to_world((r, c), res), (m.x, m.y)) \
                            < self.block_radius:
                        grid.add_obstacle((r, c))
        path = plan_path(grid, (obs.x, obs.y), self.goal, world=self.world_map)
        if path is None or len(path) < 2:
            return False
        if max_extra is not None:
            pf = self.path_follower
            old = [(obs.x, obs.y)] + list(pf.path[pf.segment + 1:])
            if path_length(path) > path_length(old) + max_extra:
                return False
        self.path_follower = VisibleCarrot(path, lookahead=self.carrot_dist, world=self.world_map)
        self.replans += 1
        return True

    def _check_stuck(self, obs):
        d = math.dist((obs.x, obs.y), self.goal)
        if d < self.best_goal_dist - 0.05:
            self.best_goal_dist, self.best_time = d, obs.t
        # close enough (FR5 counts <= 0.20 m as arrived) for settle_time seconds but
        # still not within goal_tolerance (e.g. the last few cm are next to a parked
        # robot): stop here instead of circling around the goal
        if d < self.settle_radius:
            if self._near_since is None:
                self._near_since = obs.t
            if obs.t - self._near_since > self.settle_time:
                self.done = True
                return
        else:
            self._near_since = None
        # a standing robot (e.g. parked at its goal) is on our path: go around it
        if obs.t - self.last_replan >= self.replan_period and self._path_blocked(obs):
            self._replan(obs, self._standing(obs), max_extra=self.max_detour)
            return
        near = any(math.dist((m.x, m.y), (obs.x, obs.y)) < self.near_dist for m in self.neighbours)
        # a robot is near: waiting a little is fine, it will pass (not a local minimum)
        limit = self.wait_time if near else self.stuck_time
        if obs.t - self.best_time < limit:
            return
        # really stuck: re-plan treating every close robot as blocked; else M12 detour
        close = [m for m in self.neighbours if math.dist((m.x, m.y), (obs.x, obs.y)) < 1.0]
        if not self._replan(obs, close):
            saved, self.stuck_time = self.stuck_time, 0.0
            super()._check_stuck(obs)
            self.stuck_time = saved
        else:
            self.detours += 1
        self.best_goal_dist, self.best_time = d, obs.t

    # ---------- ORCA + keep right ----------
    def __call__(self, obs):
        self._obs = obs
        if self.done or self.mode != "drive":
            cmd = self._parked_step(obs)
            if cmd is not None:
                return cmd
        self.path_follower.shift = self._keep_right_shift(obs)
        return super().__call__(obs)

    @property
    def at_home(self):
        """Arrived at the REAL goal (not just at a spot where we make way)."""
        return self.done and self.mode in ("drive", "parked", "return") \
            and tuple(self.final_goal) == self.home

    # ---------- parked robots make way ----------
    def _parked_step(self, obs):
        """A robot that has arrived must not block the others forever. If a driving
        robot stays within yield_dist of us for yield_wait seconds, we drive to a
        free spot 0.35-0.5 m to the side (away from that robot's way to its goal),
        wait there until it has passed, then return to our goal.
        Returns a command, or None to let DWA drive to the current target."""
        if self.mode == "drive":                     # just parked at the real goal
            self.mode = "parked"
        if self.mode == "parked":
            if not self._should_yield(obs):
                return (0.0, 0.0)
            target = self._yield_point(obs)
            if target is None:
                return (0.0, 0.0)
            self.yields += 1
            self.mode, self.yield_start = "yield", obs.t
            self._go_to(obs, target)
            return None
        if self.mode == "yield":
            other = next((m for m in self.neighbours if m.id == self.yield_for), None)
            passed = other is None or math.dist((other.x, other.y), self.home) > 0.7 \
                or self._parked(other)
            if passed or obs.t - self.yield_start > self.yield_timeout:
                self.mode = "return"
                self._go_to(obs, self.home)
                return None
            return (0.0, 0.0) if self.done else None
        if self.mode == "return":
            if self.done:
                self.mode = "parked"
                self._close_since.clear()
                return (0.0, 0.0)
            return None
        return None

    def _go_to(self, obs, target):
        self._near_since = None
        self.final_goal = tuple(target)
        self.done = False
        self.path_follower = VisibleCarrot([(obs.x, obs.y), tuple(target)],
                                           lookahead=self.carrot_dist, world=self.world_map)
        # use A* (around boxes and standing robots) when there is a map
        self._replan(obs, self._standing(obs))
        self.best_goal_dist, self.best_time = math.inf, obs.t

    def _should_yield(self, obs):
        for m in self.neighbours:
            # a robot that is close, (almost) not moving, and has us on its way to its goal
            close = (not self._parked(m)) and abs(m.v) < 0.05 \
                and math.dist((m.x, m.y), (obs.x, obs.y)) < self.yield_dist \
                and (_seg_dist((obs.x, obs.y), (m.x, m.y), (m.goal_x, m.goal_y)) < 0.35
                     or _facing(m, obs, math.radians(45)))
            if close:
                since = self._close_since.setdefault(m.id, obs.t)
                if obs.t - since >= self.yield_wait:
                    self.yield_for = m.id
                    return True
            else:
                self._close_since.pop(m.id, None)
        return False

    def _yield_point(self, obs):
        """Pick a free spot 0.35-0.7 m away (16 directions) that is as far as possible
        from the stuck robot's straight way to its goal, reachable in a straight line
        on the map, not towards that robot, and not too far (we have to come back)."""
        other = next(m for m in self.neighbours if m.id == self.yield_for)
        their_way = ((other.x, other.y), (other.goal_x, other.goal_y))
        to_other = math.atan2(other.y - obs.y, other.x - obs.x)
        best, best_score = None, -math.inf
        for dist in (0.35, 0.5, 0.7):
            for k in range(16):
                a = k * math.pi / 8
                if abs(math.atan2(math.sin(a - to_other), math.cos(a - to_other))) < math.radians(60):
                    continue                      # do not drive towards the robot we make way for
                p = (obs.x + dist * math.cos(a), obs.y + dist * math.sin(a))
                if self.world_map is not None:
                    w = self.world_map
                    if w.hits_static(*p, self.robot_radius + 0.06) or any(
                            w.hits_static(obs.x + (p[0] - obs.x) * f, obs.y + (p[1] - obs.y) * f,
                                          self.robot_radius + 0.02) for f in (0.25, 0.5, 0.75)):
                        continue
                if any(math.dist(p, (m.x, m.y)) < 0.3 for m in self.neighbours):
                    continue
                if math.dist(p, (other.goal_x, other.goal_y)) < 0.4:
                    continue                      # that is where it wants to park
                score = min(_seg_dist(p, *their_way), 0.5) - 0.1 * dist
                if score > best_score:
                    best, best_score = p, score
        return best

    def _keep_right_shift(self, obs):
        """Keep right, part 1: if a driving robot is ahead of us (in the direction
        of our path) and closer than right_dist, move our carrot point sideways to
        the RIGHT - more the closer it is. Both robots do this, so two robots that
        meet head-on pass each other left-to-left, like cars on a road (part 2 is
        the small score bonus in _orca_and_right_score)."""
        self.path_follower.shift = (0.0, 0.0)
        cx, cy = self.path_follower.lookahead_point(obs.x, obs.y)
        goal_dir = math.atan2(cy - obs.y, cx - obs.x)
        sx = sy = 0.0
        for m in self.neighbours:
            if self._parked(m):
                continue
            rel = (m.x - obs.x, m.y - obs.y)
            dist = math.hypot(*rel)
            bearing = math.atan2(rel[1], rel[0])
            off = abs(math.atan2(math.sin(bearing - goal_dir), math.cos(bearing - goal_dir)))
            # only robots coming towards us (or standing in our way)
            closing = -((m.vx - obs.v * math.cos(obs.theta)) * rel[0]
                        + (m.vy - obs.v * math.sin(obs.theta)) * rel[1]) / max(dist, 1e-6)
            if dist < self.right_dist and off < self.right_angle and closing > -0.02 \
                    and _approaching(m, obs):
                k = self.right_shift * (1.0 - dist / self.right_dist) * math.cos(off)
                sx += k * math.sin(goal_dir)          # right of goal_dir = (sin, -cos)
                sy -= k * math.cos(goal_dir)
        return (sx, sy)

    def rollout(self, x, y, theta, V, W):
        xs, ys, th = super().rollout(x, y, theta, V, W)
        self._arcs = (xs, ys)
        return xs, ys, th

    def _orca_and_right_score(self):
        obs = self._obs
        xs, ys = self._arcs
        near = [m for m in self.neighbours
                if math.dist((m.x, m.y), (obs.x, obs.y)) < self.near_dist + 1.0]
        if not near:
            self.last_orca_violation = 0.0
            return 0.0
        k = max(0, int(round(self.orca_time / self.sim_dt)) - 1)
        t_k = (k + 1) * self.sim_dt
        vx = (xs[:, k] - obs.x) / t_k
        vy = (ys[:, k] - obs.y) / t_k
        me_p = (obs.x, obs.y)
        me_v = (obs.v * math.cos(obs.theta), obs.v * math.sin(obs.theta))
        planes = []
        right = np.zeros(len(vx))
        cx, cy = self.path_follower.lookahead_point(obs.x, obs.y)
        goal_dir = math.atan2(cy - obs.y, cx - obs.x)
        radius = self.robot_radius + self.neighbour_radius + self.orca_margin
        for m in near:
            p = self._predict(m, obs.t, 0.0)
            p = (float(p[0]), float(p[1]))
            if self._parked(m):
                share = 1.0
            else:
                # priority by robot id (lower id = right of way): the robot with the
                # higher id takes more of the avoidance, which breaks symmetric stand-offs
                share = 0.5 + (self.priority_bias if m.id < obs.robot_id else -self.priority_bias)
            planes.append(orca_halfplane(me_p, me_v, p, (m.vx, m.vy), radius, self.tau,
                                         dt=self.sim_dt, share=share))
            # keep right: for a robot that is close and roughly in the direction we
            # want to go (moving or not), prefer arcs that pass it on our right side
            dist = math.hypot(*rel) if (rel := (p[0] - obs.x, p[1] - obs.y)) else 0.0
            bearing = math.atan2(rel[1], rel[0])
            off = abs(math.atan2(math.sin(bearing - goal_dir), math.cos(bearing - goal_dir)))
            if dist < self.near_dist + 0.4 and off < self.right_angle and not self._parked(m):
                ex, ey = xs[:, -1] - obs.x, ys[:, -1] - obs.y
                side = (rel[0] * ey - rel[1] * ex) / max(dist, 1e-6)   # > 0: end point to our left
                right += np.clip(-side / 0.3, -1.0, 1.0)
        viol = violations(vx, vy, planes)
        self.last_orca_violation = float(viol.min())
        return -self.w_orca * viol / self.v_max + self.w_right * right


class VisibleCarrot(PurePursuit):
    """Carrot point that the robot can drive to in a straight line on the known map.
    With the normal 0.6 m carrot, a path that bends around a box corner puts the
    carrot BEHIND the corner; DWA then tries to cut the corner and gets wedged.
    Here the carrot is moved back along the path until the straight line from
    the robot to it keeps `clearance` from every box and wall."""

    def __init__(self, path, lookahead=0.6, world=None, clearance=0.12, **kwargs):
        super().__init__(path, lookahead=lookahead, **kwargs)
        self.world = world
        self.clearance = clearance
        self.full_lookahead = lookahead

    def _line_free(self, a, b, step=0.03):
        n = max(1, int(math.dist(a, b) / step))
        return not any(self.world.hits_static(a[0] + (b[0] - a[0]) * i / n,
                                              a[1] + (b[1] - a[1]) * i / n, self.clearance)
                       for i in range(1, n + 1))

    shift = (0.0, 0.0)      # sideways nudge (keep right), set by DWAMulti every tick

    def lookahead_point(self, x, y):
        p = self._visible_point(x, y)
        return (p[0] + self.shift[0], p[1] + self.shift[1])

    def _visible_point(self, x, y):
        if self.world is None:
            return super().lookahead_point(x, y)
        best = None
        for f in (1.0, 0.75, 0.5, 0.3, 0.15):
            self.lookahead = self.full_lookahead * f
            p = super().lookahead_point(x, y)
            best = p if best is None else best
            if self._line_free((x, y), p):
                best = p
                break
        self.lookahead = self.full_lookahead
        return best


def _facing(m, obs, max_angle):
    """Is neighbour m pointing at us (within max_angle)?"""
    to_us = math.atan2(obs.y - m.y, obs.x - m.x)
    return abs(math.atan2(math.sin(to_us - m.theta), math.cos(to_us - m.theta))) < max_angle


def _approaching(m, obs):
    """True if neighbour m is standing still or driving roughly towards us
    (not when it drives away from us or is just crossing far ahead)."""
    if abs(m.v) < 0.02:
        return True
    to_us = math.atan2(obs.y - m.y, obs.x - m.x)
    return abs(math.atan2(math.sin(to_us - m.theta), math.cos(to_us - m.theta))) < math.radians(80)


def _seg_dist(p, a, b):
    """Distance from point p to segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.dist(p, (a[0] + t * dx, a[1] + t * dy))
