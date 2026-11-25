"""The 1 kHz gate, identical for every planner.

A trajectory passes only if, at every 1 ms sample:
  - no robot sphere penetrates an obstacle (exact shapes) and no checked sphere pair penetrates each other
    (two verdicts: at zero tolerance, `valid`, and with penetrations of at most PEN_TOL accepted, `valid_tol`);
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
# The stated penetration tolerance, the same for every planner (docs/runs.md, run G1): 0.1 mm, the pose repeatability
# of the least repeatable robot in the benchmark. A sphere that enters an obstacle, or another sphere, by no more than
# this is reported with its depth and does not fail the `_tol` verdict; the zero-tolerance verdict is kept beside it.
PEN_TOL = 1e-4
BLOCK = 4000     # samples checked at a time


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
    # in blocks of samples: a two-minute trajectory against a thousand sphere pairs does not fit in memory at once
    scene_hits = self_hits = 0; scene_min = self_min = np.inf
    for i in range(0, len(q), BLOCK):
        c = q[i:i + BLOCK]
        d = scene.distance(robot.spheres(c)) - robot.sphere_radius          # (n, S)
        scene_hits += int(np.count_nonzero((d < 0).any(axis=1)))
        if d.size and np.isfinite(d).any():
            scene_min = min(scene_min, float(d.min()))
        sd = robot.self_distance(c)
        self_hits += int(np.count_nonzero(sd < 0))
        if np.isfinite(sd).any():
            self_min = min(self_min, float(sd.min()))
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
    pen = max(0.0, -scene_min) if np.isfinite(scene_min) else 0.0
    self_pen = max(0.0, -self_min) if np.isfinite(self_min) else 0.0
    forgiven = {"collision": pen <= PEN_TOL, "self-collision": self_pen <= PEN_TOL}
    reasons_tol = [r for r in reasons if not forgiven.get(r, False)]
    return {"valid": not reasons, "reasons": reasons, "valid_tol": not reasons_tol, "reasons_tol": reasons_tol,
            "penetration_m": pen, "self_penetration_m": self_pen,
            "n_samples": int(len(q)), "duration_s": float((len(q) - 1) * DT),
            "colliding_samples": scene_hits, "self_colliding_samples": self_hits, "bound_violation": bound,
            "max_vel_ratio": rv, "max_acc_ratio": ra, "max_jerk_ratio": rj,
            "min_clearance_m": scene_min if np.isfinite(scene_min) else None, **ends}


LIMIT_REASONS = {"velocity", "acceleration", "jerk"}


def slow_down_factor(r, tol=False):
    """Uniform time scaling that brings vel/acc/jerk ratios to 1, or None if the failure is not limits-only.
    tol=True: judged on the verdict that accepts penetrations of at most PEN_TOL."""
    valid, reasons = (r["valid_tol"], r["reasons_tol"]) if tol else (r["valid"], r["reasons"])
    if valid or not set(reasons) <= LIMIT_REASONS:
        return None
    return max(1.0, r["max_vel_ratio"], np.sqrt(r["max_acc_ratio"]), np.cbrt(r["max_jerk_ratio"]))
