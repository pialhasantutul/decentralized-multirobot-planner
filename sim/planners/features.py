"""
M19 step 1: MLP input features (what the ESP32 can compute on board).

The MLP replaces only the LOCAL planner (DWA + ORCA arc search). Everything
around it stays the same as M17: A* path on the robot's 10 cm map, carrot point
on that path (with the keep-right shift), re-planning, parking / making way,
and the FR7/FR8 safety layer. So the "goal" the MLP sees is the CARROT point
(0.6 m ahead on the A* path), not the far final goal: going around boxes is
A*'s job, avoiding things close by is the MLP's job.

Feature set "base14" (the 14 inputs from SIMULATION_BRIEF.md, M20):
   0  d_front        ToF front  / 1.2 m            (0..1)
   1  d_left         ToF +45 deg / 1.2 m
   2  d_right        ToF -45 deg / 1.2 m
   3  d_front_prev   same 3 readings from the previous 0.1 s tick
   4  d_left_prev
   5  d_right_prev
   6  carrot_dist    distance to the carrot point / 0.6 m, capped at 1
   7  carrot_bearing angle to the carrot, robot frame / pi  (-1..1, + = left)
   8  v              own speed / 0.2 m/s
   9  omega          own turn rate / 2 rad/s
  10  nb_x           nearest neighbour (from its broadcast message), robot frame, / 2 m
  11  nb_y              (+x = ahead, +y = left)
  12  nb_vx          its velocity MINUS ours, robot frame, / 0.4 m/s
  13  nb_vy             (all four are 0 when no neighbour is heard within 2 m)

Feature set "ext30" = base14 plus 16 more (an experiment, see the M19-M20 report):
  14  goal_dist      distance to the FINAL goal / 1 m, capped at 1 (to slow down)
  15  nb_parked      1 if the nearest neighbour is parked at its goal
  16..21  2nd nearest neighbour: x, y, vx, vy, parked, present   (same scaling)
  22..29  8 "map rays": free distance from the robot's body edge to the nearest
          wall/box of the KNOWN arena map, at 0, 45, 90, ... 315 deg from the
          heading, / 1 m, capped at 1. The ESP32 already holds this map for A*.

Every value is plain arithmetic on numbers the ESP32 has, so the same code can
be written in C++ (firmware) line by line.
"""
import math

import numpy as np

V_MAX, W_MAX = 0.2, 2.0
TOF_MAX = 1.2
CARROT_SCALE = 0.6
NB_RANGE = 2.0
NB_VSCALE = 0.4
MAP_RAY_MAX = 1.0
MAP_RAY_ANGLES = [k * math.pi / 4 for k in range(8)]

BASE14 = ["d_front", "d_left", "d_right", "d_front_prev", "d_left_prev", "d_right_prev",
          "carrot_dist", "carrot_bearing", "v", "omega", "nb_x", "nb_y", "nb_vx", "nb_vy"]
EXT30 = BASE14 + ["goal_dist", "nb_parked",
                  "nb2_x", "nb2_y", "nb2_vx", "nb2_vy", "nb2_parked", "nb2_present"] + \
    [f"map_{k * 45}" for k in range(8)]
FEATURE_SETS = {"base14": BASE14, "ext30": EXT30}


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def neighbour_now(m, t):
    """Neighbour position now: last message moved forward by its age (like DWAMulti)."""
    age = max(0.0, t - m.t)
    return m.x + m.vx * age, m.y + m.vy * age


def _neighbour_feats(obs, m, parked):
    c, s = math.cos(obs.theta), math.sin(obs.theta)
    mx, my = neighbour_now(m, obs.t)
    dx, dy = mx - obs.x, my - obs.y
    rvx, rvy = m.vx - obs.v * c, m.vy - obs.v * s
    return [(dx * c + dy * s) / NB_RANGE, (-dx * s + dy * c) / NB_RANGE,
            (rvx * c + rvy * s) / NB_VSCALE, (-rvx * s + rvy * c) / NB_VSCALE, float(parked)]


def ray_to_map(world, x, y, angle, start=0.10, max_range=MAP_RAY_MAX):
    """Free distance along one ray from the robot's body edge to the known walls/boxes."""
    from sensors import ray_to_box, ray_to_walls   # sim/ is on the path when this runs
    dx, dy = math.cos(angle), math.sin(angle)
    ox, oy = x + start * dx, y + start * dy
    best = ray_to_walls(ox, oy, dx, dy, world.width, world.height)
    for b in world.boxes:
        t = ray_to_box(ox, oy, dx, dy, b)
        if t is not None:
            best = min(best, t)
    return min(max(best, 0.0), max_range)


def make_features(obs, prev_distances, carrot, goal, neighbours, feature_set="base14",
                  world_map=None, parked_fn=None):
    """One input vector (float32). neighbours: fresh StateMessages; parked_fn(m) -> bool."""
    d = list(obs.distances)
    p = list(prev_distances) if prev_distances is not None else d
    rel_c = math.dist((obs.x, obs.y), carrot)
    bearing = _wrap(math.atan2(carrot[1] - obs.y, carrot[0] - obs.x) - obs.theta)
    f = [d[0] / TOF_MAX, d[1] / TOF_MAX, d[2] / TOF_MAX,
         p[0] / TOF_MAX, p[1] / TOF_MAX, p[2] / TOF_MAX,
         min(rel_c / CARROT_SCALE, 1.0), bearing / math.pi,
         obs.v / V_MAX, obs.omega / W_MAX]
    near = sorted(((math.dist(neighbour_now(m, obs.t), (obs.x, obs.y)), i, m)
                   for i, m in enumerate(neighbours)), key=lambda e: (e[0], e[1]))
    near = [m for dist, _, m in near if dist < NB_RANGE]
    parked_fn = parked_fn or (lambda m: False)
    nb = [_neighbour_feats(obs, m, parked_fn(m)) for m in near[:2]]
    f += nb[0][:4] if nb else [0.0] * 4
    if feature_set == "ext30":
        f.append(min(math.dist((obs.x, obs.y), goal) / 1.0, 1.0))
        f.append(nb[0][4] if nb else 0.0)
        f += (nb[1] + [1.0]) if len(nb) > 1 else [0.0] * 6
        if world_map is None:
            f += [1.0] * 8
        else:
            f += [ray_to_map(world_map, obs.x, obs.y, obs.theta + a) / MAP_RAY_MAX
                  for a in MAP_RAY_ANGLES]
    elif feature_set != "base14":
        raise ValueError(f"unknown feature set {feature_set!r}")
    return np.asarray(f, dtype=np.float32)


def encode_command(v, w):
    """(v, omega) -> training target, both about -1..1."""
    return np.asarray([v / V_MAX, w / W_MAX], dtype=np.float32)


def decode_command(y):
    return float(y[0]) * V_MAX, float(y[1]) * W_MAX
