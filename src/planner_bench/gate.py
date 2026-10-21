"""The 1 kHz gate, identical for every planner.

A trajectory passes only if, at every 1 ms sample:
  - no robot sphere penetrates an obstacle (exact shapes) and no checked sphere pair penetrates each other;
  - every joint is within its position limits (1e-5 tolerance);
  - |velocity|, |acceleration| and |jerk| are at most 1.01 times the limits;
and it starts at the query's start and ends at its goal, at rest (1e-3 tolerance per joint).
Velocity and acceleration are the generator's own when it supplies them, otherwise finite differences; jerk is always
the finite difference of acceleration.
"""
from __future__ import annotations

import numpy as np

from .traj import DT, Trajectory

TOL = 1.01
END_TOL = 1e-3
BOUND_TOL = 1e-5
REST_TOL = 1e-2  # rad/s at the last sample


def derivatives(tr: Trajectory):
    q = np.asarray(tr.q, float)
    qd = tr.qd if tr.qd is not None else np.gradient(q, DT, axis=0)
    qdd = tr.qdd if tr.qdd is not None else np.gradient(qd, DT, axis=0)
    jerk = np.gradient(np.asarray(qdd, float), DT, axis=0) if len(q) > 2 else np.zeros_like(q)
    return qd, qdd, jerk


def check(robot, scene, tr: Trajectory, limits, start=None, goal=None):
    vmax, amax, jmax = (np.asarray(limits[k], float) for k in ("velocity", "acceleration", "jerk"))
    q = np.asarray(tr.q, float)
    qd, qdd, jerk = derivatives(tr)
    lo, hi = robot.lower, robot.upper
    reasons = []
    bound = float(np.max(np.maximum(lo - q, 0) + np.maximum(q - hi, 0)))
    if bound > BOUND_TOL:
        reasons.append("joint limits")
    C = robot.spheres(q)
    d_scene = scene.distance(C) - robot.sphere_radius          # (n, S)
    scene_hits = int(np.count_nonzero((d_scene < 0).any(axis=1)))
    self_d = robot.self_distance(q)
    self_hits = int(np.count_nonzero(self_d < 0))
    if scene_hits:
        reasons.append("collision")
    if self_hits:
        reasons.append("self-collision")
    rv = float(np.max(np.abs(qd) / vmax)); ra = float(np.max(np.abs(qdd) / amax)); rj = float(np.max(np.abs(jerk) / jmax))
    for name, r in (("velocity", rv), ("acceleration", ra), ("jerk", rj)):
        if r > TOL:
            reasons.append(name)
    ends = {}
    if start is not None:
        ends["start_err"] = float(np.abs(q[0] - start).max())
        if ends["start_err"] > END_TOL:
            reasons.append("start")
    if goal is not None:
        ends["goal_err"] = float(np.abs(q[-1] - goal).max())
        if ends["goal_err"] > END_TOL:
            reasons.append("goal")
    if float(np.abs(qd[-1]).max()) > REST_TOL:
        reasons.append("not at rest")
    return {"valid": not reasons, "reasons": reasons, "n_samples": int(len(q)), "duration_s": float((len(q) - 1) * DT),
            "colliding_samples": scene_hits, "self_colliding_samples": self_hits, "bound_violation": bound,
            "max_vel_ratio": rv, "max_acc_ratio": ra, "max_jerk_ratio": rj,
            "min_clearance_m": float(d_scene.min()) if np.isfinite(d_scene).any() else None, **ends}


LIMIT_REASONS = {"velocity", "acceleration", "jerk"}


def slow_down_factor(r):
    """Uniform time scaling that brings vel/acc/jerk ratios to 1, or None if the failure is not limits-only."""
    if r["valid"] or not set(r["reasons"]) <= LIMIT_REASONS:
        return None
    return max(1.0, r["max_vel_ratio"], np.sqrt(r["max_acc_ratio"]), np.cbrt(r["max_jerk_ratio"]))
