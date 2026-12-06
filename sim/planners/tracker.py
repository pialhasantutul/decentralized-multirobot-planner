"""
M13 step 2: spotting MOVING obstacles with only 3 ToF sensors, and guessing
their velocity.

Idea ("it was empty a moment ago"):
  - Every ray that hits something tells us the space it passed through was
    EMPTY at that moment. We keep these rays for 2 s.
  - A new hit point lying right on (within 2 cm of) such an older ray, well
    before that ray's end, is in a place that was empty a moment ago. Boxes
    and walls never move, so it must be something MOVING.
  - Max-range readings mark nothing: they may be dropouts (sensor missed a box).
  - Hits within 6 cm of the arena walls are never "moving" (the arena is known).

Tracking:
  - The obstacle's centre is guessed to be `assumed_radius` behind the hit point
    (along the ray), because the sensor sees its near surface.
  - Each new moving hit is matched to the nearest existing track (if it is close
    to where that track should be now), otherwise a new track starts.
  - Velocity = straight-line fit (least squares) through the track's positions
    of the last `fit_window` seconds. One hit point jumps around on the
    obstacle's surface, so fitting many points is much steadier than using
    only the last two. Capped at max_speed. Tracks not seen for `lost_after` s
    are dropped.
The DWA (step 3) uses the tracks to predict where each obstacle will be.
"""
import math
from dataclasses import dataclass, field


@dataclass
class Track:
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    t_last: float = 0.0
    hits: int = 1
    history: list = field(default_factory=list)   # recent (t, x, y) observations

    def predict(self, t):
        """Where the obstacle should be at time t (seconds, same clock as obs.t)."""
        dt = t - self.t_last
        return (self.x + self.vx * dt, self.y + self.vy * dt)

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


class MovingTracker:
    def __init__(self, sensor_angles_deg=(0, 45, -45), mount_offset=0.10, max_range=1.2,
                 free_window=2.0, free_margin=0.08, wall_margin=0.06,
                 arena=(3.0, 3.0), assumed_radius=0.10, gate=0.35, fit_window=1.5,
                 max_speed=0.3, lost_after=0.7, lateral_tol=0.02):
        self.angles = [math.radians(a) for a in sensor_angles_deg]
        self.mount_offset, self.max_range = mount_offset, max_range
        self.free_window, self.free_margin = free_window, free_margin
        self.wall_margin, self.arena = wall_margin, arena
        self.assumed_radius, self.gate, self.fit_window = assumed_radius, gate, fit_window
        self.max_speed, self.lost_after = max_speed, lost_after
        self.lateral_tol = lateral_tol
        self.rays = []             # recent rays that hit something: (t, sx, sy, cos, sin, free_len)
        self.tracks = []
        self.last_dynamic = []     # which of this cycle's readings were moving hits

    def _seen_empty(self, x, y, t):
        """Did a recent ray pass right through (x, y), i.e. within lateral_tol
        of its line and well before its end? Then (x, y) was empty back then."""
        for (rt, sx, sy, ca, sa, free_len) in self.rays:
            if t - rt > self.free_window or rt == t:
                continue
            dx, dy = x - sx, y - sy
            along = dx * ca + dy * sa
            if 0.0 <= along <= free_len and abs(dx * sa - dy * ca) <= self.lateral_tol:
                return True
        return False

    def _near_arena_wall(self, x, y):
        w, h = self.arena
        m = self.wall_margin
        return x < m or y < m or x > w - m or y > h - m

    def update(self, obs):
        """Process one planner tick. Returns a list of True/False per sensor:
        True = that reading hit a MOVING obstacle."""
        t = obs.t
        hits, dynamic, new_rays = [], [], []
        for angle, d in zip(self.angles, obs.distances):
            a = obs.theta + angle
            ca, sa = math.cos(a), math.sin(a)
            sx, sy = obs.x + self.mount_offset * ca, obs.y + self.mount_offset * sa
            is_hit = d < self.max_range - 1e-6
            is_dyn = False
            if is_hit:
                hx, hy = sx + d * ca, sy + d * sa
                is_dyn = self._seen_empty(hx, hy, t) and not self._near_arena_wall(hx, hy)
                if is_dyn:
                    r = self.assumed_radius
                    hits.append((hx + r * ca, hy + r * sa))
            dynamic.append(is_dyn)
            # a max-range reading may be a DROPOUT (sensor missed a real box), so it
            # proves nothing: only rays that really hit something prove free space
            if is_hit and d > self.free_margin:
                new_rays.append((t, sx, sy, ca, sa, d - self.free_margin))
        self.rays = [r for r in self.rays if t - r[0] <= self.free_window] + new_rays
        self._update_tracks(hits, t)
        self.last_dynamic = dynamic
        return dynamic

    def _update_tracks(self, hits, t):
        for hx, hy in hits:
            best, best_d = None, self.gate
            for tr in self.tracks:
                px, py = tr.predict(t)
                d = math.hypot(hx - px, hy - py)
                if d < best_d:
                    best, best_d = tr, d
            if best is None:
                self.tracks.append(Track(hx, hy, t_last=t, history=[(t, hx, hy)]))
                continue
            best.history.append((t, hx, hy))
            best.history = [h for h in best.history if t - h[0] <= self.fit_window]
            best.vx, best.vy = self._fit_velocity(best.history)
            best.x, best.y, best.t_last = hx, hy, t
            best.hits += 1
        self.tracks = [tr for tr in self.tracks if t - tr.t_last <= self.lost_after]

    def _fit_velocity(self, history):
        """Least-squares slope of x(t) and y(t). Needs points spread over >= 0.3 s."""
        if len(history) < 3 or history[-1][0] - history[0][0] < 0.3:
            return (0.0, 0.0)
        n = len(history)
        mt = sum(h[0] for h in history) / n
        mx = sum(h[1] for h in history) / n
        my = sum(h[2] for h in history) / n
        stt = sum((h[0] - mt) ** 2 for h in history)
        vx = sum((h[0] - mt) * (h[1] - mx) for h in history) / stt
        vy = sum((h[0] - mt) * (h[2] - my) for h in history) / stt
        s = math.hypot(vx, vy)
        if s > self.max_speed:
            vx, vy = vx * self.max_speed / s, vy * self.max_speed / s
        return (vx, vy)


if __name__ == "__main__":
    # run from the sim folder:  python -m planners.tracker
    # A robot stands still; an obstacle crosses in front of it at 0.15 m/s.
    from robot import DiffDriveRobot
    from simulator import Simulation
    from world import MovingObstacle, World

    world = World(3.0, 3.0)
    m = world.add_moving(MovingObstacle(1.0, 0.6, 0.0, 0.15, radius=0.1))  # moving up
    sim = Simulation(world, seed=4)
    sim.add_robot(DiffDriveRobot(0.4, 1.4, 0.0))      # looking along +x
    tracker = MovingTracker()
    flagged = 0
    for _ in range(int(10 / sim.dt)):                 # 10 s
        sim.step()
        if sim.steps % sim.planner_every == 0:
            flagged += sum(tracker.update(sim.observe(sim.robots[0])))
        if sim.steps % 100 == 0 and tracker.tracks:
            tr = max(tracker.tracks, key=lambda k: k.hits)
            print(f"t={sim.t:4.1f}s  true ({m.x:.2f}, {m.y:.2f}) v=({m.vx:.2f}, {m.vy:.2f})   "
                  f"track ({tr.x:.2f}, {tr.y:.2f}) v=({tr.vx:.2f}, {tr.vy:.2f})  hits {tr.hits}")
    print(f"Readings flagged as moving: {flagged}")
