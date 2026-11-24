"""Trajectories sampled at exactly 1 kHz, and the two ways a planner's output becomes one.

  ruckig_through(path)   a geometric path (waypoints) timed with Ruckig, rest to rest at each waypoint, each segment
                         exactly on the straight joint-space line the planner checked
  spline_through(t, q)   timed knots (an optimiser's output) through a C2 cubic spline with zero end velocities
  slow_down(traj, s)     the same trajectory played s times slower (R2)
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

DT = 1e-3


@dataclass
class Trajectory:
    q: np.ndarray                 # (n, dof) at 1 kHz
    qd: np.ndarray | None = None  # the generator's own derivatives, when it has them
    qdd: np.ndarray | None = None

    @property
    def duration(self):
        return (len(self.q) - 1) * DT

    def to_npz_dict(self):
        d = {"q": self.q}
        if self.qd is not None:
            d["qd"] = self.qd
        if self.qdd is not None:
            d["qdd"] = self.qdd
        return d


def spline_through(t, q):
    """The knots' times are stretched (by at most one sample period over the whole trajectory) so that the duration is a
    whole number of milliseconds and the last 1 kHz sample is the last knot, at rest. (Up to v0.2 the last sample could
    fall up to 1 ms before the end, where the spline is still moving: at 12 rad/s^2 that is 0.012 rad/s, which the
    gate's 0.01 rad/s rest check rejected. docs/runs.md, correction of 2026-11-23.)"""
    t = np.asarray(t, float); q = np.asarray(q, float)
    T = float(t[-1] - t[0]); n = max(int(np.ceil(T / DT - 1e-9)), 1)
    sp = CubicSpline((t - t[0]) * (n * DT / T), q, axis=0, bc_type="clamped")
    ts = np.arange(n + 1) * DT
    return Trajectory(sp(ts), sp(ts, 1), sp(ts, 2))


def ruckig_through(path, vmax, amax, jmax):
    """Waypoints -> a 1 kHz trajectory that stops at each waypoint and stays exactly on the straight joint-space line
    between consecutive waypoints, the line a waypoint planner checked.

    Each segment is one jerk-limited Ruckig profile in the scalar s in [0, 1] along the line, q = a + s (b - a), with
    the largest speed, acceleration and jerk of s for which every joint stays within its own limits. (Up to v0.1 this
    called Ruckig on all joints at once with Synchronization.Phase. When joints have different limits Ruckig cannot
    always phase-synchronise and then falls back, silently, to time synchronisation, which leaves the straight line:
    by up to 0.06 rad on the Panda example, enough to hit obstacles the planner had avoided.)"""
    from ruckig import InputParameter, Result, Ruckig, Trajectory as RT
    q = np.asarray(path, float)
    keep = [0] + [k for k in range(1, len(q)) if np.abs(q[k] - q[k - 1]).max() > 1e-9]
    q = q[keep]
    if len(q) == 1:
        return Trajectory(q.copy(), np.zeros_like(q), np.zeros_like(q))
    vmax, amax, jmax = (np.asarray(x, float) for x in (vmax, amax, jmax))
    otg = Ruckig(1); out_q, out_v, out_a = [], [], []
    for k in range(len(q) - 1):
        d = q[k + 1] - q[k]; n = np.abs(d); m = n > 1e-12
        inp = InputParameter(1)
        inp.current_position, inp.target_position = [0.0], [1.0]
        inp.current_velocity = inp.current_acceleration = inp.target_velocity = inp.target_acceleration = [0.0]
        inp.max_velocity = [float((vmax[m] / n[m]).min())]; inp.max_acceleration = [float((amax[m] / n[m]).min())]
        inp.max_jerk = [float((jmax[m] / n[m]).min())]
        tr = RT(1)
        if otg.calculate(inp, tr) not in (Result.Working, Result.Finished):
            raise RuntimeError(f"Ruckig failed on segment {k}")
        ts = np.arange(0, tr.duration, DT) if k < len(q) - 2 else np.arange(0, tr.duration + 1e-9, DT)
        if k == len(q) - 2 and ts[-1] < tr.duration - 1e-9:
            ts = np.append(ts, tr.duration)
        S = np.array([[x[0] for x in tr.at_time(min(t, tr.duration))] for t in ts])     # columns: s, s', s''
        out_q.append(q[k] + S[:, :1] * d); out_v.append(S[:, 1:2] * d); out_a.append(S[:, 2:3] * d)
    return Trajectory(np.concatenate(out_q), np.concatenate(out_v), np.concatenate(out_a))


def slow_down(traj: Trajectory, s: float) -> Trajectory:
    """Play traj s >= 1 times slower: q2(t) = q(t / s), derivatives scaled by 1/s and 1/s^2."""
    if s <= 1.0:
        return traj
    n = len(traj.q); t = np.arange(n) * DT
    ts = np.arange(0, t[-1] * s + 1e-9, DT) / s
    sp = CubicSpline(t, traj.q, axis=0)
    q = sp(ts)
    qd = (np.stack([np.interp(ts, t, traj.qd[:, j]) for j in range(q.shape[1])], 1) / s) if traj.qd is not None else None
    qdd = (np.stack([np.interp(ts, t, traj.qdd[:, j]) for j in range(q.shape[1])], 1) / s ** 2) if traj.qdd is not None else None
    return Trajectory(q, qd, qdd)
