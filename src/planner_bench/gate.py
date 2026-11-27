"""The 1 kHz gate, identical for every planner.

A trajectory passes only if, at every 1 ms sample:
  - no robot sphere penetrates an obstacle (exact shapes) and no checked sphere pair penetrates each other
    (two verdicts: at zero tolerance, `valid`, and with penetrations of at most PEN_TOL accepted, `valid_tol`);
  - every joint is within its position limits (1e-5 tolerance);
  - |velocity| is at most 1.01 times its limit, |acceleration| and |jerk| at most 1.05 times theirs;
and it starts at the query's start and ends at its goal (1e-3 rad per joint), at rest (under 0.01 rad/s at the last
sample, by a third-order backward difference of the positions at the same step, exact for a constant-jerk end).

Positions only (docs/decisions.md, decision 2). Velocity, acceleration and jerk are central differences of the 1 kHz
positions at one step for every planner, H_STEP = 2 samples (2 ms):
    v(t) = [q(t+h) - q(t-h)] / 2h                         (4 ms footprint)
    a(t) = [q(t+h) - 2 q(t) + q(t-h)] / h^2                (4 ms footprint)
    j(t) = [q(t+2h) - 2 q(t+h) + 2 q(t-h) - q(t-2h)] / 2h^3 (8 ms footprint)
A planner's own velocity and acceleration, when it supplies them, are never used: a controller that is sent positions
sees what the positions imply. These are the positions-only re-check's differences (metrics.recheck_limits: acceleration
over 4 ms, jerk over 8 ms) with velocity over 4 ms instead of 2 ms, and its tolerances (1.05 on acceleration and
jerk, for rounding noise). Why 2 ms: single-precision positions near pi are rounded by up to 1.2e-7 rad, which the jerk
difference turns into up to 3 * 1.2e-7 / h^3: 360 rad/s^3 at h = 1 ms (72% of a 500 rad/s^3 limit), 45 rad/s^3 at 2 ms. For a
trajectory whose samples are exact, each difference is a weighted average of the true derivative over its footprint,
so it never exceeds the true peak: a trajectory within its limits passes. Up to v0.5 the gate used the generator's
own velocity and acceleration where it supplied them (cuRobo, cuRobo V2, the PTP and LIN baselines, and the harness's
Ruckig and spline time laws) and differences at 1 ms otherwise.
"""
from __future__ import annotations

import numpy as np

from .traj import DT, Trajectory

TOL = 1.01       # velocity
TOL_FD = 1.05    # acceleration and jerk, differenced from positions
H_STEP = 2       # samples: the one differencing step of the gate, 2 ms
END_TOL = 1e-3
BOUND_TOL = 1e-5
REST_TOL = 1e-2  # rad/s at the last sample
# The stated penetration tolerance, the same for every planner (docs/runs.md, run G1): 0.1 mm, the pose repeatability
# of the least repeatable robot in the benchmark. A sphere that enters an obstacle, or another sphere, by no more than
# this is reported with its depth and does not fail the `_tol` verdict; the zero-tolerance verdict is kept beside it.
PEN_TOL = 1e-4
BLOCK = 4000     # samples checked at a time


def derivatives(tr: Trajectory):
    """The generator's own velocity and acceleration where it supplies them, else 1 ms differences; jerk the 1 ms
    difference of acceleration. Not used by the gate (position_derivatives is); kept for the measures that are defined
    on it (metrics.executed_jerk) and for planners that time their own output (chomp_planner)."""
    q = np.asarray(tr.q, float)
    qd = tr.qd if tr.qd is not None else np.gradient(q, DT, axis=0)
    qdd = tr.qdd if tr.qdd is not None else np.gradient(qd, DT, axis=0)
    jerk = np.gradient(np.asarray(qdd, float), DT, axis=0) if len(q) > 2 else np.zeros_like(q)
    return qd, qdd, jerk


def position_derivatives(q, h=H_STEP):
    """Velocity, acceleration and jerk of 1 kHz positions by central differences at step h samples (module docstring).
    Rows are the samples where the difference is defined: v and a for samples h..n-1-h, jerk for 2h..n-1-2h."""
    q = np.asarray(q, float); n = len(q); dt = h * DT
    if n <= 4 * h:                                   # too short to difference: judged as if at rest
        z = np.zeros((1, q.shape[1])); return z, z, z
    v = (q[2 * h:] - q[:-2 * h]) / (2 * dt)
    a = (q[2 * h:] - 2 * q[h:-h] + q[:-2 * h]) / dt ** 2
    j = (q[4 * h:] - 2 * q[3 * h:-h] + 2 * q[h:-3 * h] - q[:-4 * h]) / (2 * dt ** 3)
    return v, a, j


def end_velocity(q, h=H_STEP):
    """Largest |joint velocity| at the last sample, from the positions: the third-order backward difference at the
    gate's step, [11 q(T) - 18 q(T-h) + 9 q(T-2h) - 2 q(T-3h)] / 6h, exact when the trajectory's last 3h is a cubic, i.e.
    of constant jerk, as a jerk-limited profile's last phase and a clamped spline's last segment are. (G2 amendment 1:
    the second-order difference used at first is exact only for a parabola; a Ruckig profile's final constant-jerk phase
    at the Panda's jerk limits, up to 10,000 rad/s^3, read as up to 0.01 rad/s of velocity there. A one-sided first
    difference reads a stop with nonzero acceleration as motion.)"""
    q = np.asarray(q, float)
    if len(q) <= 3 * h:
        return float(np.abs(q[-1] - q[0]).max()) / max(DT, (len(q) - 1) * DT) if len(q) > 1 else 0.0
    return float(np.abs(11 * q[-1] - 18 * q[-1 - h] + 9 * q[-1 - 2 * h] - 2 * q[-1 - 3 * h]).max()) / (6 * h * DT)


def check(robot, scene, tr: Trajectory, limits, start=None, goal=None):
    vmax, amax, jmax = (np.asarray(limits[k], float) for k in ("velocity", "acceleration", "jerk"))
    q = np.asarray(tr.q, float)
    qd, qdd, jerk = position_derivatives(q)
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
    for name, r, tol in (("velocity", rv, TOL), ("acceleration", ra, TOL_FD), ("jerk", rj, TOL_FD)):
        if r > tol:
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
    if end_velocity(q) > REST_TOL:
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
    """Uniform time scaling that brings vel/acc/jerk ratios to 1 (ratios from the positions, as judged), or None if the failure is not limits-only.
    tol=True: judged on the verdict that accepts penetrations of at most PEN_TOL."""
    valid, reasons = (r["valid_tol"], r["reasons_tol"]) if tol else (r["valid"], r["reasons"])
    if valid or not set(reasons) <= LIMIT_REASONS:
        return None
    return max(1.0, r["max_vel_ratio"], np.sqrt(r["max_acc_ratio"]), np.cbrt(r["max_jerk_ratio"]))
