"""
M13 step 3: DWA that predicts MOVING obstacles.

Same as DWA (M12), plus:
  - MovingTracker (step 2) flags readings that hit something moving; those
    points are NOT stored as fixed obstacles (so they don't leave a trail of
    fake walls behind the obstacle).
  - For every imagined arc, at every moment tau of the 2 s horizon, we check the
    distance to where each tracked obstacle WILL be:
        predicted centre = last seen centre + velocity * (age + tau)
        danger radius    = assumed radius + growth * (age + tau)
    (growth = 0 by default: a growing radius made the robot freeze, and a
    still robot gets hit more often - tested on 200 runs.)
  - Extra score for arcs that stay far from predicted moving obstacles
    (w_dynamic), and a 6 cm (instead of 4 cm) safety margin.
  - If no arc is safe and a moving obstacle is near, take the arc that stays
    furthest away from it (get out of its way) instead of standing still.
"""
import numpy as np

from planners.dwa import DWA
from planners.tracker import MovingTracker


class DWAMoving(DWA):
    def __init__(self, path, growth=0.0, extra_margin=0.0, w_dynamic=1.0, dyn_scale=0.6,
                 tracker=None, margin=0.06, **kwargs):
        super().__init__(path, margin=margin, **kwargs)
        self.tracker = tracker or MovingTracker()
        self.growth = growth
        self.extra_margin = extra_margin     # keep further away from MOVING things
        self.w_dynamic, self.dyn_scale = w_dynamic, dyn_scale

    def _perceive(self, obs):
        dynamic = self.tracker.update(obs)
        self.memory.update(obs, skip=dynamic)

    def _dynamic_clearance(self, obs, xs, ys):
        K, T = xs.shape
        best = np.full(K, np.inf)
        tau = np.arange(1, T + 1) * self.sim_dt
        for tr in self.tracker.tracks:
            age = obs.t - tr.t_last
            px = tr.x + tr.vx * (age + tau)                       # (T,)
            py = tr.y + tr.vy * (age + tau)
            radius = (self.tracker.assumed_radius + self.extra_margin
                      + self.growth * (age + tau))
            d = np.hypot(xs - px, ys - py) - radius               # (K, T)
            best = np.minimum(best, d.min(axis=1))
        return best

    def _dynamic_score(self, dyn):
        """Arcs that keep far from where a moving obstacle WILL be score higher,
        so the robot gets out of its way early instead of waiting to be hit."""
        if not np.isfinite(dyn).any():
            return 0.0
        return self.w_dynamic * np.clip((dyn - self.safe_dist) / self.dyn_scale, 0.0, 1.0)
