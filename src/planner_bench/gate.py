"""The 1 kHz gate, identical for every planner (rule G4, docs/record/runs.md "Fourth review"; G3 before it; docs/method/gate.md).

G4 differs from G3 only where jerk is judged (the Panda) and in the harness spline (traj.spline_through):
  - rest: the end acceleration tolerance is REST_ACC_FRAC of the limit on every robot (G3 raised it where jerk is judged
    above the Panda's acceleration limits); where jerk is judged it is read by end_acceleration_at_rest at 1 ms;
  - jerk, where judged, is libfranka's 1 ms difference (jerk_1ms), not the 2 ms central difference;
  - where jerk is judged, a knot-timed trajectory is slowed down by scaling its knot times (traj.slow_down);
  - the harness spline keeps a joint within its limits where the planner's knots are.
On the UR robots a G3 verdict can change under G4 only for a knot-timed trajectory that failed on joint limits.
The rest of this docstring is G3's text, which still holds except for those points.

A trajectory passes only if:
  - at every 1 ms sample no robot sphere penetrates an obstacle (exact shapes) and no checked sphere pair penetrates
    each other (two verdicts: at zero tolerance, `valid`, and with penetrations of at most PEN_TOL accepted,
    `valid_tol`), and every joint is within its position limits (BOUND_TOL);
  - it starts at the query's start and ends at its goal (END_TOL per joint), and has at least MIN_SAMPLES samples;
  - judged on its positions held still for PAD samples before its first and after its last sample ("padded"):
    |velocity| is at most TOL times its limit and |acceleration| at most TOL_FD times its limit everywhere, and
    |jerk| at most TOL_FD times its limit where the setup's jerk limit is judged (`jerk_judged`; only a published jerk
    limit is: the Panda's, from Franka). Elsewhere jerk is reported (`max_jerk_ratio`) and does not fail;
  - it starts and ends at rest: at its first and at its last sample, |velocity| under REST_TOL ("start not at rest",
    "not at rest") and |acceleration| ("start acceleration", "end acceleration") under
    REST_ACC_FRAC times its limit (where jerk is judged, the larger of that and the change of acceleration the jerk
    limit allows over the difference's span: the padded jerk then judges the stop), both read from the unpadded
    positions by one-sided differences at the gate's step that are exact for a cubic end.

Padding makes the start and the end of every trajectory part of what the limits judge, by the same mechanism for every
planner: a trajectory that starts or ends moving steps in velocity where the padding begins, which the acceleration
difference sees; one that stops with acceleration left steps in acceleration, which the jerk difference sees. The rest
condition adds the small residual motion those differences cannot resolve.

Positions only (docs/record/decisions.md, decision 2). Velocity, acceleration and jerk are central differences of the padded
1 kHz positions at one step for every planner, H_STEP = 2 samples (2 ms):
    v(t) = [q(t+h) - q(t-h)] / 2h                         (4 ms footprint)
    a(t) = [q(t+h) - 2 q(t) + q(t-h)] / h^2                (4 ms footprint)
    j(t) = [q(t+2h) - 2 q(t+h) + 2 q(t-h) - q(t-2h)] / 2h^3 (8 ms footprint)
A planner's own velocity and acceleration, when it supplies them, are never used. For a trajectory whose samples are
exact, each difference is a weighted average of the true derivative over its footprint, so it never exceeds the true
peak: a trajectory within its limits (and at rest at both ends, so that the padding continues it) passes. Why 2 ms:
single-precision positions near pi are rounded by up to 1.2e-7 rad, which the jerk difference turns into up to
3 * 1.2e-7 / h^3: 360 rad/s^3 at h = 1 ms, 45 rad/s^3 at 2 ms.

Slow-down (R2): a trajectory that fails only on judged limits is played uniformly slower (traj.slow_down) by the
smallest factor in [1, SLOW_CAP] that passes the limits, found by bisection to SLOW_REL_TOL (slow_down_search), and
judged again in full. A failure of anything else (collision, joint limits, start, goal, rest, length) is not slowed.
Up to v0.6 the factor was computed once from the ratios, assuming velocity, acceleration and jerk fall as 1/s, 1/s^2
and 1/s^3; positions that step in acceleration fall only as 1/s^2 in jerk, and steps in velocity as 1/s in
acceleration, so the one-shot factor could be too small.
"""
from __future__ import annotations

import numpy as np

from .traj import DT, Trajectory, slow_down

RULE = "G4"      # the gate's rule (docs/record/runs.md): recorded with every verdict
TOL = 1.01       # velocity
TOL_FD = 1.05    # acceleration and jerk, differenced from positions
H_STEP = 2       # samples: the differencing step of velocity and acceleration, and of jerk where it is only reported, 2 ms
JERK_STEP = 1    # samples: where jerk is judged, it is libfranka's difference of the 1 kHz positions (G4)
PAD = 20         # samples (20 ms) of the first and last position held before and after the trajectory
END_TOL = 1e-3
BOUND_TOL = 1e-5
REST_TOL = 1e-2       # rad/s at the first and the last sample
REST_ACC_FRAC = 0.25  # of the acceleration limit, at the first and the last sample
MIN_SAMPLES = 3 * H_STEP + 1   # the one-sided rest differences span 3 steps (item 7a)
SLOW_CAP = 10.0       # the largest slow-down tried
SLOW_REL_TOL = 0.005  # the bisection stops when the bracket is narrower than 0.5%
# The stated penetration tolerance, the same for every planner (docs/record/runs.md, run G1): 0.1 mm, the pose repeatability
# of the least repeatable robot in the benchmark. A sphere that enters an obstacle, or another sphere, by no more than
# this is reported with its depth and does not fail the `_tol` verdict; the zero-tolerance verdict is kept beside it.
PEN_TOL = 1e-4
BLOCK = 4000     # samples checked at a time

LIMIT_REASONS = {"velocity", "acceleration", "jerk"}
# Acceleration at the first or last sample is read by a difference exact only for a cubic end, which reads a smooth stop
# that is far too fast (beyond its limits) as a step. Beside a limit failure it is therefore judged again after the
# slow-down; on its own (the trajectory is within its limits) it fails. Velocity at an end is never slowed away.
END_ACC_REASONS = {"start acceleration", "end acceleration"}


def rule_summary():
    """The full rule, as recorded in every results file's `gate` block."""
    return {"rule": RULE, "rate_hz": 1000, "step_ms": H_STEP, "padding_ms": PAD, "differences": "central, positions only",
            "velocity_tolerance": TOL, "acceleration_tolerance": TOL_FD, "jerk_tolerance": TOL_FD,
            "jerk_pass_fail": "only where the setup's jerk limit is published (limits.jerk_judged); otherwise reported",
            "jerk_difference": {"where_judged": f"backward third difference at {JERK_STEP} ms, as libfranka differences commanded positions",
                                "where_reported_only": f"central at {H_STEP} ms"},
            "rest": {"velocity_rad_s": REST_TOL, "acceleration_fraction_of_limit": REST_ACC_FRAC,
                     "acceleration_tolerance": "the fraction of the limit on every robot (no jerk-based raise since G4)",
                     "at": "first and last sample",
                     "velocity_difference": f"one-sided, third order, at {H_STEP} ms",
                     "acceleration_difference": {"where_jerk_judged": f"[8 d1 - d2] / 2h^2 at h = {JERK_STEP} ms, exact for a cubic last 2 ms at zero velocity",
                                                 "elsewhere": f"one-sided, third order, at {H_STEP} ms"}},
            "harness_spline": "quintic, rest to rest; a joint whose spline leaves its limits while its knots do not is interpolated by a bounded C2 piecewise quintic (traj.spline_through)",
            "end_tolerance_rad": END_TOL, "bound_tolerance_rad": BOUND_TOL, "min_samples": MIN_SAMPLES,
            "penetration_tolerance_m": PEN_TOL,
            "slow_down": {"search": "bisection on the judged limits, then the full gate", "cap": SLOW_CAP, "relative_tolerance": SLOW_REL_TOL,
                          "applies_when": "every failure is a judged limit"}}


def derivatives(tr: Trajectory):
    """The generator's own velocity and acceleration where it supplies them, else 1 ms differences; jerk the 1 ms
    difference of acceleration. Not used by the gate (position_derivatives is); kept for the measures that are defined
    on it (metrics.executed_jerk) and for planners that time their own output (chomp_planner)."""
    q = np.asarray(tr.q, float)
    qd = tr.qd if tr.qd is not None else np.gradient(q, DT, axis=0)
    qdd = tr.qdd if tr.qdd is not None else np.gradient(qd, DT, axis=0)
    jerk = np.gradient(np.asarray(qdd, float), DT, axis=0) if len(q) > 2 else np.zeros_like(q)
    return qd, qdd, jerk


def padded(q, pad=PAD):
    """The positions with the first held for `pad` samples before and the last for `pad` samples after."""
    q = np.asarray(q, float)
    return np.concatenate([np.repeat(q[:1], pad, 0), q, np.repeat(q[-1:], pad, 0)])


def position_derivatives(q, h=H_STEP):
    """Velocity, acceleration and jerk of 1 kHz positions by central differences at step h samples (module docstring).
    Rows are the samples where the difference is defined: v and a for samples h..n-1-h, jerk for 2h..n-1-2h.
    Positions too short to difference raise ValueError (up to v0.6 they were judged as if at rest: item 7a)."""
    q = np.asarray(q, float); n = len(q); dt = h * DT
    if n <= 4 * h:
        raise ValueError(f"{n} samples are too few to difference at a step of {h}")
    v = (q[2 * h:] - q[:-2 * h]) / (2 * dt)
    a = (q[2 * h:] - 2 * q[h:-h] + q[:-2 * h]) / dt ** 2
    j = (q[4 * h:] - 2 * q[3 * h:-h] + 2 * q[h:-3 * h] - q[:-4 * h]) / (2 * dt ** 3)
    return v, a, j


def end_velocity(q, h=H_STEP):
    """Largest |joint velocity| at the last sample: the third-order backward difference at the gate's step,
    [11 q(T) - 18 q(T-h) + 9 q(T-2h) - 2 q(T-3h)] / 6h, exact when the last 3h is a cubic (G2 amendment 1)."""
    q = np.asarray(q, float)
    return float(np.abs(11 * q[-1] - 18 * q[-1 - h] + 9 * q[-1 - 2 * h] - 2 * q[-1 - 3 * h]).max()) / (6 * h * DT)


def end_acceleration(q, h=H_STEP):
    """|joint acceleration| at the last sample, per joint: [2 q(T) - 5 q(T-h) + 4 q(T-2h) - q(T-3h)] / h^2, exact when
    the last 3h is a cubic."""
    q = np.asarray(q, float)
    return np.abs(2 * q[-1] - 5 * q[-1 - h] + 4 * q[-1 - 2 * h] - q[-1 - 3 * h]) / (h * DT) ** 2


def end_acceleration_at_rest(q, h=JERK_STEP):
    """|joint acceleration| at the last sample, per joint, read where jerk is judged (G4): [8 d1 - d2] / 2h^2 with
    d_k = q(T-kh) - q(T), exact when the last 2h is a cubic that ends at zero velocity. A residual end velocity v adds
    about 3|v|/h, the acceleration that stopping it within the step takes. At the Panda's limits a jerk-limited stop
    changes its acceleration from the limit to zero within 2 ms (every joint: acceleration limit / jerk limit = 2 ms), so
    the 3-step difference of end_acceleration, exact only for a cubic over the last 3h, misreads such a stop by up to
    a third of the limit even at h = 1 ms; this difference reads it as zero."""
    q = np.asarray(q, float)
    d1, d2 = q[-1 - h] - q[-1], q[-1 - 2 * h] - q[-1]
    return np.abs(8 * d1 - d2) / (2 * (h * DT) ** 2)


def rest_acceleration_tolerance(limits):
    """REST_ACC_FRAC of the acceleration limit, on every robot (G4; G3 raised it, where jerk is judged, to the change
    of acceleration the jerk limit allows over 6 ms, which on the Panda was above the acceleration limit itself)."""
    return REST_ACC_FRAC * np.asarray(limits["acceleration"], float)


def jerk_judged(limits):
    return bool(np.asarray(limits.get("jerk_judged", True)).item())


def rest(q, limits):
    """Velocity and acceleration at the first and the last sample, and whether each end is at rest."""
    q = np.asarray(q, float); atol = rest_acceleration_tolerance(limits); judged = jerk_judged(limits)
    out = {}
    for end, x in (("start", q[::-1]), ("end", q)):
        v = end_velocity(x); a = end_acceleration_at_rest(x) if judged else end_acceleration(x)
        out[f"{end}_velocity"] = v; out[f"{end}_acc_ratio_to_rest_tol"] = float((a / atol).max())
        out[f"{end}_at_rest"] = bool(v <= REST_TOL and (a <= atol).all())
    return out


def jerk_1ms(q, h=JERK_STEP):
    """Jerk as libfranka differences commanded positions at 1 kHz (velocity, acceleration and jerk each the backward
    difference of the one before): [q(t) - 3 q(t-h) + 3 q(t-2h) - q(t-3h)] / h^3, 3 ms footprint (G4)."""
    q = np.asarray(q, float); dt = h * DT
    return (q[3 * h:] - 3 * q[2 * h:-h] + 3 * q[h:-2 * h] - q[:-3 * h]) / dt ** 3


def limit_ratios(q, limits):
    """Largest |v|, |a|, |j| over their limits, on the padded positions. Velocity and acceleration: central
    differences at H_STEP. Jerk: where it is judged, jerk_1ms (the difference the Panda's controller takes); elsewhere,
    where it is only reported, the central difference at H_STEP."""
    p = padded(q)
    v, a, j = position_derivatives(p)
    if jerk_judged(limits):
        j = jerk_1ms(p)
    return (float(np.max(np.abs(v) / np.asarray(limits["velocity"], float))),
            float(np.max(np.abs(a) / np.asarray(limits["acceleration"], float))),
            float(np.max(np.abs(j) / np.asarray(limits["jerk"], float))))


def limit_failures(ratios, limits):
    rv, ra, rj = ratios
    out = [name for name, r, tol in (("velocity", rv, TOL), ("acceleration", ra, TOL_FD)) if r > tol]
    if jerk_judged(limits) and rj > TOL_FD:
        out.append("jerk")
    return out


def check(robot, scene, tr: Trajectory, limits, start=None, goal=None):
    q = np.asarray(tr.q, float)
    if len(q) < MIN_SAMPLES:                         # too short to read rest from: rejected (item 7a)
        return {"valid": False, "reasons": ["too short"], "valid_tol": False, "reasons_tol": ["too short"], "n_samples": int(len(q)),
                "duration_s": float(max(len(q) - 1, 0) * DT), "penetration_m": 0.0, "self_penetration_m": 0.0, "colliding_samples": 0,
                "self_colliding_samples": 0, "bound_violation": 0.0, "max_vel_ratio": None, "max_acc_ratio": None, "max_jerk_ratio": None,
                "jerk_judged": jerk_judged(limits), "min_clearance_m": None, "rule": RULE}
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
    ratios = limit_ratios(q, limits)
    reasons += limit_failures(ratios, limits)
    ends = {}
    if start is not None:
        ends["start_err"] = float(np.abs(q[0] - start).max())
        if ends["start_err"] > END_TOL:
            reasons.append("start")
    if goal is not None:
        ends["goal_err"] = float(np.abs(q[-1] - goal).max())
        if ends["goal_err"] > END_TOL:
            reasons.append("goal")
    rs = rest(q, limits)
    for end, label in (("start", "start not at rest"), ("end", "not at rest")):
        if rs[f"{end}_velocity"] > REST_TOL:
            reasons.append(label)
    for end in ("start", "end"):
        if rs[f"{end}_acc_ratio_to_rest_tol"] > 1:
            reasons.append(f"{end} acceleration")
    pen = max(0.0, -scene_min) if np.isfinite(scene_min) else 0.0
    self_pen = max(0.0, -self_min) if np.isfinite(self_min) else 0.0
    forgiven = {"collision": pen <= PEN_TOL, "self-collision": self_pen <= PEN_TOL}
    reasons_tol = [r for r in reasons if not forgiven.get(r, False)]
    return {"valid": not reasons, "reasons": reasons, "valid_tol": not reasons_tol, "reasons_tol": reasons_tol,
            "penetration_m": pen, "self_penetration_m": self_pen,
            "n_samples": int(len(q)), "duration_s": float((len(q) - 1) * DT),
            "colliding_samples": scene_hits, "self_colliding_samples": self_hits, "bound_violation": bound,
            "max_vel_ratio": ratios[0], "max_acc_ratio": ratios[1], "max_jerk_ratio": ratios[2], "jerk_judged": jerk_judged(limits),
            "min_clearance_m": scene_min if np.isfinite(scene_min) else None, "rule": RULE, **rs, **ends}


def slow_down_factor(r, tol=False):
    """The v0.6 one-shot factor (max of the velocity ratio, the square root of the acceleration ratio and the cube
    root of the jerk ratio), kept to describe what it did; the gate uses slow_down_search."""
    if not slowable(r, tol):
        return None
    return max(1.0, r["max_vel_ratio"], np.sqrt(r["max_acc_ratio"]), np.cbrt(r["max_jerk_ratio"]))


def slowable(r, tol=False):
    """Whether a verdict may be slowed down: it failed, and only on judged limits. tol=True: on the verdict that
    accepts penetrations of at most PEN_TOL."""
    valid, reasons = (r["valid_tol"], r["reasons_tol"]) if tol else (r["valid"], r["reasons"])
    return (not valid) and set(reasons) <= LIMIT_REASONS | END_ACC_REASONS and bool(set(reasons) & LIMIT_REASONS)


def slow_down_search(tr: Trajectory, limits, cap=SLOW_CAP, rel_tol=SLOW_REL_TOL, lower=None, upper=None):
    """The smallest uniform slow-down s in [1, cap] whose positions pass the judged limits (padded, as check judges
    them), by bisection to rel_tol. Returns (s, number of trials), or (None, trials) if even `cap` does not pass.
    Ratios fall with s, but not always strictly at 1 kHz sampling, so this is the smallest found, not proven smallest.
    lower, upper: the joint limits, for trajectories traj.slow_down times again from their knots."""
    fk = jerk_judged(limits)
    ok = lambda s: not limit_failures(limit_ratios(slow_down(tr, s, lower, upper, fk).q, limits), limits)
    n = 1
    if not ok(cap):
        return None, n
    lo, hi = 1.0, float(cap)
    while hi / lo > 1 + rel_tol:
        mid = np.sqrt(lo * hi); n += 1
        if ok(mid):
            hi = mid
        else:
            lo = mid
    return hi, n


def judge(robot, scene, tr: Trajectory, limits, start=None, goal=None, tol=True):
    """R1 (as returned) and, if R1 fails only on judged limits, R2: the full gate on the trajectory slowed down by
    slow_down_search. Returns (r1, r2 or None, the trajectory that would be executed, seconds spent searching and
    rescaling). r2 carries `scale` (the factor, or None if even SLOW_CAP fails) and `trials`."""
    import time
    r1 = check(robot, scene, tr, limits, start, goal)
    if not slowable(r1, tol):
        return r1, None, tr, 0.0
    t0 = time.perf_counter()
    s, n = slow_down_search(tr, limits, lower=robot.lower, upper=robot.upper)
    if s is None:
        t = time.perf_counter() - t0
        r2 = dict(r1, scale=None, trials=n, t_scale_s=t, slow_down_cap_reached=True)
        r2["reasons"] = list(r1["reasons"]) + ["slow-down cap"]; r2["reasons_tol"] = list(r1["reasons_tol"]) + ["slow-down cap"]
        r2["valid"] = r2["valid_tol"] = False
        return r1, r2, tr, t
    ex = slow_down(tr, s, robot.lower, robot.upper, jerk_judged(limits)); t = time.perf_counter() - t0
    r2 = check(robot, scene, ex, limits, start, goal)
    r2.update(scale=float(s), trials=n, t_scale_s=t)
    return r1, r2, ex, t
