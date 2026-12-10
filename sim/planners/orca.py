"""
M17 step 1: ORCA (Optimal Reciprocal Collision Avoidance) half-planes.

Idea (van den Berg et al., 2011): two robots A and B that both know each
other's position and velocity (from the M16 broadcast) can each take HALF of
the responsibility for avoiding a collision. For every neighbour, robot A
gets one "allowed half-plane" of velocities:

    ORCA_A|B = { v :  (v - (v_A + u/2)) . n >= 0 }

where u is the smallest change to the relative velocity that keeps the two
robots apart for the next `tau` seconds, and n is the direction of u. If
both robots pick a velocity inside their own half-plane, they will not
collide within tau seconds - without talking about who goes where.

Our robots are differential-drive (they cannot slide sideways), so ORCA is
not used to command the wheels directly. Instead DWA (M12) scores its arcs
by how well the arc's velocity respects all ORCA half-planes
(planners/dwa_multi.py). This is the "ORCA layer on top of DWA".

Everything here uses plain 2-D vectors as (x, y) tuples.
"""
import math


def _det(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def orca_halfplane(p_a, v_a, p_b, v_b, radius, tau, dt=0.1, share=0.5):
    """One ORCA half-plane for robot A because of neighbour B.

    p_a, v_a, p_b, v_b: positions and velocities (x, y)
    radius:  combined radius (r_A + r_B + safety margin)
    tau:     time horizon in seconds
    dt:      planner period (used only when the robots already overlap)
    share:   A's share of the avoidance (0.5 = reciprocal; 1.0 if B will not
             react, e.g. a robot that is parked at its goal)
    Returns (point, normal): allowed velocities v satisfy (v - point) . normal >= 0.
    """
    rel_p = (p_b[0] - p_a[0], p_b[1] - p_a[1])
    rel_v = (v_a[0] - v_b[0], v_a[1] - v_b[1])
    dist_sq = _dot(rel_p, rel_p)
    r_sq = radius * radius

    if dist_sq > r_sq:
        # no collision now. w = relative velocity relative to the cut-off circle centre
        w = (rel_v[0] - rel_p[0] / tau, rel_v[1] - rel_p[1] / tau)
        w_len_sq = _dot(w, w)
        dot1 = _dot(w, rel_p)
        if dot1 < 0 and dot1 * dot1 > r_sq * w_len_sq:
            # project on the cut-off circle (the "front" of the velocity obstacle)
            w_len = math.sqrt(w_len_sq) or 1e-9
            n = (w[0] / w_len, w[1] / w_len)
            u_len = radius / tau - w_len
            u = (n[0] * u_len, n[1] * u_len)
        else:
            # project on one of the two legs of the cone
            leg = math.sqrt(max(dist_sq - r_sq, 0.0))
            if _det(rel_p, w) > 0:      # left leg
                d = ((rel_p[0] * leg - rel_p[1] * radius) / dist_sq,
                     (rel_p[0] * radius + rel_p[1] * leg) / dist_sq)
            else:                       # right leg
                d = (-(rel_p[0] * leg + rel_p[1] * radius) / dist_sq,
                     -(-rel_p[0] * radius + rel_p[1] * leg) / dist_sq)
            proj = _dot(rel_v, d)
            u = (proj * d[0] - rel_v[0], proj * d[1] - rel_v[1])
            # allowed side = left of the leg direction (as in the RVO2 library)
            n = (-d[1], d[0])
    else:
        # already overlapping: push apart within one planner period
        w = (rel_v[0] - rel_p[0] / dt, rel_v[1] - rel_p[1] / dt)
        w_len = math.hypot(*w) or 1e-9
        n = (w[0] / w_len, w[1] / w_len)
        u_len = radius / dt - w_len
        u = (n[0] * u_len, n[1] * u_len)

    point = (v_a[0] + share * u[0], v_a[1] + share * u[1])
    return point, n


def violation(v, planes):
    """How far velocity v is OUTSIDE the allowed half-planes (0 = fully allowed).
    The largest violation over all planes, in m/s."""
    worst = 0.0
    for point, n in planes:
        worst = max(worst, -((v[0] - point[0]) * n[0] + (v[1] - point[1]) * n[1]))
    return worst


def violations(vx, vy, planes):
    """Same as violation(), for numpy arrays of candidate velocities."""
    import numpy as np
    worst = np.zeros_like(vx)
    for (px, py), (nx, ny) in planes:
        worst = np.maximum(worst, -((vx - px) * nx + (vy - py) * ny))
    return worst
