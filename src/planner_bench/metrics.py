"""Measures computed here, the same way for every planner, from a planner's 1 kHz trajectory and the scene.

Nothing in this module comes from a planner: lengths, clearance and the re-check use planner-bench's own forward
kinematics and exact obstacle shapes (robot.py, scene.py).

  path_lengths      joint-space length (rad) and Cartesian length of the end-effector origin (m)
  clearance         minimum and mean distance from the moving robot spheres to the obstacles, along the path
  executed_jerk     integrated squared jerk and peak jerk of the trajectory as it would be executed
  common_timing     the same two numbers after one time law applied to every planner's path (see below)
  recheck           a finer, positions-only re-check: violations counted by type
  success_vs_budget share of queries solved within each time budget
  repeatability     spread of time and length over repeated runs of one query, and how far apart the paths are
  cost_at           best cost an improving planner had reached by a given time
  energy            energy per plan from board power samples, with the conditions for trusting it

The common time law. A planner's path is reduced to its geometry: the polyline through its 1 kHz samples. That is
resampled at uniform joint-space arc length (COMMON_SPACING rad), a natural cubic spline is put through the samples,
and the spline is traversed with the minimum-jerk (quintic) rest-to-rest law in arc length. The duration is the
smallest for which every joint meets the shared velocity, acceleration and jerk limits. Corners are rounded over
about one spacing, so this is a measure of the path's shape, not an executable trajectory: it is not collision
checked. A straight line has dimensionless jerk exactly 720; anything above that is curvature.
"""
from __future__ import annotations

import numpy as np
from scipy.interpolate import CubicSpline

from .traj import DT, Trajectory

_trapz = getattr(np, "trapezoid", None) or np.trapz
COMMON_SPACING = 0.05      # rad of joint-space arc length between spline knots of the common time law
CLEARANCE_STEP = 0.01      # rad between clearance samples along the path
RECHECK_STEP = 1e-3        # rad: the re-check interpolates between 1 kHz samples until no joint moves more than this
RECHECK_MAX_UPSAMPLE = 16
RECHECK_TOL = 1.01         # the gate's tolerance on velocity
RECHECK_TOL_FD = 1.05      # acceleration and jerk from differenced positions carry rounding noise: 5% tolerance
BUDGETS_S = [0.001, 0.003, 0.01, 0.03, 0.1, 0.3, 1.0, 3.0, 10.0, 30.0]


# --------------------------------------------------------------------------------------------------- geometry
def polyline(q):
    """The path's geometry: its samples with repeats (waiting at a waypoint) removed."""
    q = np.asarray(q, float)
    keep = np.concatenate([[True], np.abs(np.diff(q, axis=0)).max(axis=1) > 1e-12])
    return q[keep]


def arc_length(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def resample(q, n=None, step=None):
    """Points at uniform joint-space arc length along the polyline through q: n points, or one every `step` rad."""
    p = polyline(q); s = arc_length(p); L = s[-1]
    if n is None:
        n = int(np.ceil(L / step)) + 1 if L > 0 else 1
    if L <= 0 or n < 2:
        return np.repeat(p[:1], max(n, 1), axis=0)
    u = np.linspace(0, L, n)
    return np.stack([np.interp(u, s, p[:, j]) for j in range(p.shape[1])], axis=1)


def path_lengths(robot, q, end_effector=None):
    p = polyline(q)
    out = {"joint_length_rad": float(arc_length(p)[-1]), "straight_rad": float(np.linalg.norm(p[-1] - p[0]))}
    link = end_effector or robot.joints[-1].child
    x = robot.link_pose(p, link)[:, :3, 3]
    out["cartesian_length_m"] = float(np.linalg.norm(np.diff(x, axis=0), axis=1).sum())
    out["cartesian_straight_m"] = float(np.linalg.norm(x[-1] - x[0]))
    return out


def moving_spheres(robot):
    """Spheres on links that some planned joint moves. The rest keep one distance to the scene whatever is planned."""
    moved = set(); planned = set(robot.dof_names)
    for j in robot.joints:                                   # parent before child
        if j.name in planned or j.parent in moved:
            moved.add(j.child)
    return np.array([robot.links[i] in moved for i in robot.sphere_link])


def clearance(robot, scene, q, step=CLEARANCE_STEP):
    """Distance from the nearest moving robot sphere to the nearest obstacle, sampled at uniform arc length.
    min: the closest approach. mean: the average over the path of that nearest distance. None with no obstacles."""
    if not scene.shapes:
        return {"clearance_min_m": None, "clearance_mean_m": None}
    m = moving_spheres(robot)
    p = resample(q, step=step)
    d = (scene.distance(robot.spheres(p)[:, m]) - robot.sphere_radius[m]).min(axis=1)
    mean = float(_trapz(d) / (len(d) - 1)) if len(d) > 1 else float(d[0])     # the path average, by the trapezoid rule
    return {"clearance_min_m": float(d.min()), "clearance_mean_m": mean}


# --------------------------------------------------------------------------------------------------- smoothness
def executed_jerk(tr: Trajectory):
    """Jerk of the trajectory as executed: the 1 ms difference of its acceleration (the generator's own when given)."""
    from .gate import derivatives
    _, _, jerk = derivatives(tr)
    return {"jerk_int_sq": float((jerk ** 2).sum() * DT), "jerk_peak": float(np.abs(jerk).max()) if len(jerk) else 0.0}


def _quintic(tau):
    u = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
    u1 = 30 * tau ** 2 - 60 * tau ** 3 + 30 * tau ** 4
    u2 = 60 * tau - 180 * tau ** 2 + 120 * tau ** 3
    u3 = 60 - 360 * tau + 360 * tau ** 2
    return u, u1, u2, u3


def common_timing(q, limits, spacing=COMMON_SPACING, n_eval=4001):
    """The common time law (module docstring). Returns its duration, integrated squared jerk (rad^2/s^5), peak jerk
    (rad/s^3) and the dimensionless jerk  integral * T^5 / L^2  (720 for a straight line)."""
    p = polyline(q); L = float(arc_length(p)[-1])
    if L < 1e-9:
        return {"common_duration_s": 0.0, "common_jerk_int_sq": 0.0, "common_jerk_peak": 0.0, "jerk_dimensionless": None}
    n = max(int(np.ceil(L / spacing)), 1) + 1
    K = resample(p, n=n)
    if n == 2:                                               # a spline needs three knots; a short path is a line
        K = np.stack([K[0], 0.5 * (K[0] + K[1]), K[1]])
    sp = CubicSpline(np.linspace(0, 1, len(K)), K, axis=0, bc_type="natural")
    tau = np.linspace(0, 1, n_eval)
    u, u1, u2, u3 = (a[:, None] for a in _quintic(tau))
    u = np.clip(u, 0, 1)
    s1, s2, s3 = sp(u[:, 0], 1), sp(u[:, 0], 2), sp(u[:, 0], 3)
    d1 = s1 * u1
    d2 = s2 * u1 ** 2 + s1 * u2
    d3 = s3 * u1 ** 3 + 3 * s2 * u1 * u2 + s1 * u3
    v, a, j = (np.asarray(limits[k], float) for k in ("velocity", "acceleration", "jerk"))
    T = float(max((np.abs(d1) / v).max(), np.sqrt((np.abs(d2) / a).max()), np.cbrt((np.abs(d3) / j).max())))
    integral = float(_trapz((d3 ** 2).sum(axis=1), tau))   # in units of tau
    return {"common_duration_s": T, "common_jerk_int_sq": integral / T ** 5, "common_jerk_peak": float(np.abs(d3).max() / T ** 3),
            "jerk_dimensionless": integral / L ** 2}


# --------------------------------------------------------------------------------------------------- re-check
def _fd(q, h):
    """Central differences of positions with a stride of h samples: velocity, acceleration, jerk (rows trimmed)."""
    v = (q[2 * h:] - q[:-2 * h]) / (2 * h * DT)
    a = (q[2 * h:] - 2 * q[h:-h] + q[:-2 * h]) / (h * DT) ** 2
    return v, a


def recheck(robot, scene, tr: Trajectory, limits, step=RECHECK_STEP):
    """A second check that trusts nothing the planner supplied except positions, and looks between the 1 kHz samples.

    Collision, self-collision and joint limits: positions are linearly interpolated until no joint moves more than
    `step` rad between checks (at most RECHECK_MAX_UPSAMPLE points per millisecond). Velocity, acceleration and jerk:
    central differences of the positions over 2, 4 and 8 ms. Differencing over a few milliseconds keeps the rounding
    noise of single-precision planners below the tolerance, and averages over spikes shorter than that. Counts are
    samples in violation, by type."""
    q = np.asarray(tr.q, float)
    out = {"upsample": 1, "checked_configurations": int(len(q)), "collision": 0, "self_collision": 0, "joint_limit": 0,
           "velocity": 0, "acceleration": 0, "jerk": 0, "max_penetration_m": 0.0}
    if len(q) > 1:
        k = int(min(RECHECK_MAX_UPSAMPLE, max(1, np.ceil(np.abs(np.diff(q, axis=0)).max() / step - 1e-6))))
        if k > 1:
            w = (np.arange(k) / k)[None, :, None]
            dense = (q[:-1, None] * (1 - w) + q[1:, None] * w).reshape(-1, q.shape[1])
            dense = np.concatenate([dense, q[-1:]])
        else:
            dense = q
        out["upsample"] = k; out["checked_configurations"] = int(len(dense))
    else:
        dense = q
    worst = 0.0
    for i in range(0, len(dense), 4000):                     # in blocks: the sphere array is large
        c = dense[i:i + 4000]
        d = (scene.distance(robot.spheres(c)) - robot.sphere_radius).min(axis=1)
        out["collision"] += int((d < 0).sum()); worst = min(worst, float(d.min())) if np.isfinite(d).any() else worst
        out["self_collision"] += int((robot.self_distance(c) < 0).sum())
        out["joint_limit"] += int(((c < robot.lower - 1e-5) | (c > robot.upper + 1e-5)).any(axis=1).sum())
    out["max_penetration_m"] = float(-worst)
    out.update(recheck_limits(q, limits))
    out["violations"] = [k for k in ("collision", "self_collision", "joint_limit", "velocity", "acceleration", "jerk") if out[k]]
    return out


def recheck_limits(q, limits):
    """The kinematic part of the re-check, from positions alone: samples over the limit and the worst ratio, with
    velocity differenced over 2 ms, acceleration over 4 ms and jerk over 8 ms (central differences)."""
    q = np.asarray(q, float); out = {"velocity": 0, "acceleration": 0, "jerk": 0}
    vmax, amax, jmax = (np.asarray(limits[k], float) for k in ("velocity", "acceleration", "jerk"))
    if len(q) > 16:
        v, _ = _fd(q, 1)
        _, a = _fd(q, 2)
        j = (a[4:] - a[:-4]) / (4 * DT)                    # jerk: acceleration differenced over 4 ms (8 ms footprint)
        out["velocity"] = int((np.abs(v) > RECHECK_TOL * vmax).any(axis=1).sum())
        out["acceleration"] = int((np.abs(a) > RECHECK_TOL_FD * amax).any(axis=1).sum())
        out["jerk"] = int((np.abs(j) > RECHECK_TOL_FD * jmax).any(axis=1).sum())
        out["max_vel_ratio"] = float((np.abs(v) / vmax).max()); out["max_acc_ratio"] = float((np.abs(a) / amax).max())
        out["max_jerk_ratio"] = float((np.abs(j) / jmax).max())
    return out


RECHECK_WINDOWS_MS = (2, 4, 10, 20, 50, 100)


def recheck_windows(q, limits, windows_ms=RECHECK_WINDOWS_MS):
    """Peak acceleration / limit implied by the positions alone, by central second differences over several windows.

    A window of w ms is the footprint of the difference: q(t - w/2) - 2 q(t) + q(t + w/2), over (w/2)^2. The re-check
    itself uses 4 ms. A short window sees a velocity step between two samples as a large acceleration; a long one
    averages over it (and over real peaks shorter than the window). {"4": ratio, ...}; None if the trajectory is
    shorter than the window."""
    q = np.asarray(q, float); amax = np.asarray(limits["acceleration"], float); out = {}
    for w in windows_ms:
        h = w // 2
        out[str(w)] = float((np.abs(_fd(q, h)[1]) / amax).max()) if len(q) > 2 * h else None
    return out


def trajectory_metrics(robot, scene, tr: Trajectory, limits, end_effector=None):
    """Every per-trajectory measure, in one dict."""
    m = path_lengths(robot, tr.q, end_effector)
    m["length_over_straight"] = m["joint_length_rad"] / m["straight_rad"] if m["straight_rad"] > 1e-9 else None
    m.update(clearance(robot, scene, tr.q))
    m.update(executed_jerk(tr))
    m.update(common_timing(tr.q, limits))
    m["recheck"] = recheck(robot, scene, tr, limits)
    return m


# --------------------------------------------------------------------------------------------------- aggregates
def success_vs_budget(times, n_total, budgets=BUDGETS_S):
    """times: time to trajectory of each solved run. Share of all n_total runs solved within each budget."""
    t = np.sort(np.asarray([x for x in times if x is not None], float))
    return [{"budget_s": float(b), "solved_share": float(np.searchsorted(t, b, side="right") / n_total) if n_total else None}
            for b in budgets]


def path_distance(a, b, n=64):
    """Mean joint-space distance (rad) between two paths, compared point by point at equal fractions of arc length."""
    return float(np.linalg.norm(resample(a, n=n) - resample(b, n=n), axis=1).mean())


def _spread(x):
    x = np.asarray(x, float)
    if len(x) < 2:
        return {"n": int(len(x)), "median": float(np.median(x)) if len(x) else None, "iqr": None, "cv": None, "min": None, "max": None}
    q1, q3 = np.percentile(x, [25, 75])
    return {"n": int(len(x)), "median": float(np.median(x)), "iqr": float(q3 - q1),
            "cv": float(np.std(x, ddof=1) / np.mean(x)) if np.mean(x) else None, "min": float(x.min()), "max": float(x.max())}


def repeatability(times, lengths, paths):
    """Repeated solved runs of one query. cv is the standard deviation over the mean. path_dispersion_rad is the mean
    path_distance over all pairs of runs (0: the same path every time); _rel divides it by the mean path length."""
    out = {"runs": int(len(times)), "time_s": _spread(times), "length_rad": _spread(lengths),
           "path_dispersion_rad": None, "path_dispersion_rel": None}
    if len(paths) >= 2:
        d = [path_distance(paths[i], paths[j]) for i in range(len(paths)) for j in range(i + 1, len(paths))]
        out["path_dispersion_rad"] = float(np.mean(d))
        out["path_dispersion_rel"] = float(np.mean(d) / np.mean(lengths)) if np.mean(lengths) > 0 else None
    return out


def cost_at(trace, t):
    """trace: [(time_s, cost), ...] of an improving planner, best cost so far. The cost reached by time t (None before
    the first solution)."""
    best = None
    for ti, c in trace:
        if ti <= t and (best is None or c < best):
            best = c
    return best


# --------------------------------------------------------------------------------------------------- energy
ENERGY_MIN_SAMPLES = 20


def energy(samples, intervals, idle_w, idle_std_w, n_plans):
    """Energy per plan from board power samples [(unix time, watts)] taken while planning.

    intervals: [(t0, t1)] during which the planner was planning; n_plans plans in total.
    gross: mean board power while planning x planning time / plans (the whole board, including what it draws idle).
    net: the same with the idle power, measured before the planner started, subtracted.
    reliable only if at least ENERGY_MIN_SAMPLES power samples fall inside the planning intervals and the rise over
    idle is at least three times the idle reading's own standard deviation; otherwise the numbers are still given,
    with reliable = False and the reason."""
    t = np.array([s[0] for s in samples]); p = np.array([s[1] for s in samples])
    inside = np.zeros(len(t), bool); total = 0.0
    for a, b in intervals:
        inside |= (t >= a) & (t <= b); total += b - a
    k = int(inside.sum())
    out = {"power_samples": k, "planning_time_s": float(total), "plans": int(n_plans), "idle_w": idle_w, "idle_std_w": idle_std_w,
           "mean_w": None, "gross_j_per_plan": None, "net_j_per_plan": None, "reliable": False, "why_not": None}
    if not k or not n_plans:
        out["why_not"] = "no power samples while planning"
        return out
    mean = float(p[inside].mean())
    out.update(mean_w=mean, gross_j_per_plan=mean * total / n_plans)
    if idle_w is not None:
        out["net_j_per_plan"] = (mean - idle_w) * total / n_plans
    why = []
    if k < ENERGY_MIN_SAMPLES:
        why.append(f"only {k} power samples while planning (need {ENERGY_MIN_SAMPLES})")
    if idle_w is None:
        why.append("no idle reading")
    elif mean - idle_w < 3 * (idle_std_w or 0.0):
        why.append("rise over idle is within three standard deviations of the idle reading")
    out["reliable"] = not why; out["why_not"] = "; ".join(why) or None
    return out
