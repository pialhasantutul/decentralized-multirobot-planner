"""
M17 step 3: safety layer (FR7, FR8) - the last check before the wheels.

Wraps any planner (DWA, DWAMulti, MLP later). Same rules as the firmware will use:
  FR7  front ToF gap < stop_dist (0.10 m)  -> no forward motion (turning is allowed,
       so the robot can still turn away).
  FR7b (multi-robot) a neighbour's broadcast position says its body is closer than
       neighbour_stop (5 cm) to ours and it is within +-60 deg of our heading -> no forward motion.
       This covers the sides and the back, which the 3 ToF sensors cannot see.
  FR8  other robots are expected but no neighbour message for > 1 s
       -> drive at most slow_factor x normal speed until messages come back.
"""
import math


class SafetyLayer:
    def __init__(self, planner, table=None, stop_dist=0.10, slow_factor=0.5,
                 expect_neighbours=True, body_radius=0.10,
                 neighbour_stop=0.05):
        self.planner = planner
        self.table = table                  # comm.NeighbourTable (None = single robot)
        self.stop_dist = stop_dist
        self.slow_factor = slow_factor
        self.expect_neighbours = expect_neighbours
        self.body_radius = body_radius
        self.neighbour_stop = neighbour_stop
        self.stops = 0                      # how many ticks FR7 blocked forward motion
        self.slow_ticks = 0                 # how many ticks FR8 slowed us down

    @property
    def done(self):
        return self.planner.done

    def __call__(self, obs):
        v, w = self.planner(obs)
        if v > 0 and ((obs.distances and obs.distances[0] < self.stop_dist)
                      or self._neighbour_too_close(obs)):
            v = 0.0
            self.stops += 1
        if self.expect_neighbours and self.table is not None and self.table.comm_lost(obs.t):
            v_cap = self.slow_factor * getattr(self.planner, "v_max", 0.2)
            if v > v_cap:
                v = v_cap
            self.slow_ticks += 1
        return v, w

    def _neighbour_too_close(self, obs):
        if self.table is None:
            return False
        for m in self.table.fresh(obs.t):
            age = obs.t - m.t
            mx, my = m.x + m.vx * age, m.y + m.vy * age          # where it is now
            dx, dy = mx - obs.x, my - obs.y
            gap = math.hypot(dx, dy) - 2 * self.body_radius
            # "towards" = the neighbour is within +-60 deg of our heading
            towards = dx * math.cos(obs.theta) + dy * math.sin(obs.theta) > 0.5 * math.hypot(dx, dy)
            if gap < self.neighbour_stop and towards:
                return True
        return False
