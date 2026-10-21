"""Trajectories sampled at exactly 1 kHz, and the two ways a planner's output becomes one.

  ruckig_through(path)   a geometric path (waypoints) timed with Ruckig, rest to rest at each waypoint, phase-synchronized
                         so each segment stays on the straight joint-space line the planner checked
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
    t = np.asarray(t, float); q = np.asarray(q, float)
    sp = CubicSpline(t - t[0], q, axis=0, bc_type="clamped")
    ts = np.arange(0, t[-1] - t[0] + 1e-9, DT)
    return Trajectory(sp(ts), sp(ts, 1), sp(ts, 2))


def ruckig_through(path, vmax, amax, jmax):
    from ruckig import InputParameter, Result, Ruckig, Synchronization, Trajectory as RT
    q = np.asarray(path, float)
    keep = [0] + [k for k in range(1, len(q)) if np.abs(q[k] - q[k - 1]).max() > 1e-9]
    q = q[keep]; dof = q.shape[1]
    if len(q) == 1:
        return Trajectory(q.copy(), np.zeros_like(q), np.zeros_like(q))
    otg = Ruckig(dof); out_q, out_v, out_a = [], [], []
    for k in range(len(q) - 1):
        inp = InputParameter(dof)
        inp.current_position, inp.target_position = q[k].tolist(), q[k + 1].tolist()
        inp.current_velocity = inp.current_acceleration = inp.target_velocity = inp.target_acceleration = [0.0] * dof
        inp.max_velocity, inp.max_acceleration, inp.max_jerk = list(vmax), list(amax), list(jmax)
        inp.synchronization = Synchronization.Phase
        tr = RT(dof)
        if otg.calculate(inp, tr) not in (Result.Working, Result.Finished):
            raise RuntimeError(f"Ruckig failed on segment {k}")
        ts = np.arange(0, tr.duration, DT) if k < len(q) - 2 else np.arange(0, tr.duration + 1e-9, DT)
        if k == len(q) - 2 and ts[-1] < tr.duration - 1e-9:
            ts = np.append(ts, tr.duration)
        for t in ts:
            p, v, a = tr.at_time(min(t, tr.duration))
            out_q.append(p); out_v.append(v); out_a.append(a)
    return Trajectory(np.array(out_q), np.array(out_v), np.array(out_a))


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
