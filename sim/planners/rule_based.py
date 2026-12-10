"""
Baseline: rule-based, FIXED-THRESHOLD local controller (no arcs, no learning).

Same high-level logic as M17 (A* path, carrot, re-planning, make way; see
policy_base.py). Only the local "where do I steer now" part is a few if-rules,
the kind of thing one writes first on a microcontroller:

  1. Steer to the carrot: omega = k * bearing, v = v_max * cos(bearing) (>= 0).
  2. Front ToF < slow_dist (0.35 m): slow down.  < turn_dist (0.20 m): stop and
     turn on the spot towards the side ToF that sees more free space.
  3. Side ToF (+-45 deg) < side_dist (0.20 m): steer away from that side.
  4. A neighbour (from its broadcast, centre to centre) closer than nb_slow (0.6 m) and in front
     (+-60 deg): slow down and keep right; closer than nb_stop (0.35 m): stop
     forward motion, only turn right.
"""
import math

from planners.features import neighbour_now
from planners.policy_base import LocalSwap


class RuleBased(LocalSwap):
    def __init__(self, path, k_turn=2.0, slow_dist=0.35, turn_dist=0.20, side_dist=0.20,
                 side_turn=1.0, nb_slow=0.6, nb_stop=0.35, nb_cone_deg=60, keep_right=0.8,
                 **kwargs):
        super().__init__(path, **kwargs)
        self.k_turn = k_turn
        self.slow_dist, self.turn_dist, self.side_dist = slow_dist, turn_dist, side_dist
        self.side_turn = side_turn
        self.nb_slow, self.nb_stop = nb_slow, nb_stop
        self.nb_cone = math.radians(nb_cone_deg)
        self.keep_right = keep_right

    def _local(self, obs, carrot, expert):
        front, left, right = obs.distances
        bearing = math.atan2(carrot[1] - obs.y, carrot[0] - obs.x) - obs.theta
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        w = self.k_turn * bearing
        v = self.v_max * max(0.0, math.cos(bearing)) if abs(bearing) < math.pi / 3 else 0.0
        # 2) front
        if front < self.turn_dist:
            return 0.0, 0.5 * self.omega_max * (1 if left >= right else -1)
        if front < self.slow_dist:
            v *= 0.4
        # 3) sides
        if left < self.side_dist:
            w -= self.side_turn
        if right < self.side_dist:
            w += self.side_turn
        # 4) neighbours (fixed distance thresholds)
        for m in self.neighbours:
            mx, my = neighbour_now(m, obs.t)
            dist = math.dist((mx, my), (obs.x, obs.y))   # centre to centre
            rel = math.atan2(my - obs.y, mx - obs.x) - obs.theta
            if abs(math.atan2(math.sin(rel), math.cos(rel))) > self.nb_cone:
                continue
            if dist < self.nb_stop:
                v = 0.0
                w = min(w, -self.keep_right)
            elif dist < self.nb_slow:
                v *= 0.5
                w -= self.keep_right * 0.5
        return v, w
