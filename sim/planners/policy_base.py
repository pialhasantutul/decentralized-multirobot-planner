"""
M19/M20 helper: a DWAMulti robot whose LOCAL controller is swapped out.

DWAMulti (M17) = high-level logic (A* path, visible carrot + keep-right shift,
re-planning around standing robots, settle, parked robots make way)
               + local controller (DWA arcs + ORCA scoring -> v, omega).

Subclasses keep the high-level logic and replace only the local controller
with `_local(obs, carrot)`. Used by:
  - planners/rule_based.py  RuleBased   fixed-threshold baseline
  - planners/mlp.py         MLPPlanner  the imitation-learned MLP
So all three are compared on exactly the same footing.
"""
import math

from planners.dwa import DWA
from planners.dwa_multi import DWAMulti


class LocalSwap(DWAMulti):
    teacher = False          # True: also run the DWA expert every tick (MLPPlanner)

    def __call__(self, obs):
        # same as DWAMulti.__call__, but the last line calls _drive instead of DWA
        self._obs = obs
        if self.done or self.mode != "drive":
            cmd = self._parked_step(obs)
            if cmd is not None:
                return cmd
        self.path_follower.shift = self._keep_right_shift(obs)
        return self._drive(obs)

    def _drive(self, obs):
        expert = None
        if self.teacher:
            # the full DWA+ORCA expert, on exactly this robot state (for DAgger labels)
            expert = DWA.__call__(self, obs)
            if self.done:
                return (0.0, 0.0)
        else:
            self._perceive(obs)          # keeps ToF memory: used by the stuck/detour logic
            if self.done or math.dist((obs.x, obs.y), self.goal) < self.goal_tolerance:
                self.done = True
                return (0.0, 0.0)
            self._check_stuck(obs)
            self.last_best = None
        carrot = self.path_follower.lookahead_point(obs.x, obs.y)
        v, w = self._local(obs, carrot, expert)
        v = min(max(v, 0.0), self.v_max)
        w = min(max(w, -self.omega_max), self.omega_max)
        dist_goal = math.dist((obs.x, obs.y), self.goal)
        if dist_goal < 0.3:                 # same "slow down near the goal" rule as DWA
            v = min(v, max(0.05, self.v_max * dist_goal / 0.3))
        return (v, w)

    def _local(self, obs, carrot, expert):
        raise NotImplementedError
