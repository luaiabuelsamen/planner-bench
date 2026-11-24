"""Controller in the loop: can a UR controller realise the plan?

A subsample of UR5e trajectories is sent to Universal Robots' controller simulator (URSim) the way a user's program
streams a trajectory: one joint target per controller cycle to `servoj`, over RTDE. The controller's own commanded
joint stream (RTDE `target_q`, one sample per 2 ms controller cycle) is recorded and compared with the plan.

**URSim runs the real controller software against a simulated arm with no real physics: no payload, no friction, no
torque saturation. This track measures what the controller commands, not how accurately a robot would move.**

Time is the controller's own (RTDE `timestamp`). The client sends the plan sample for the next cycle each time it
receives a controller cycle, so a simulator that runs slower than wall time does not distort the comparison.

  start latency     controller time from the first target sent until the commanded stream first leaves the start
                    (by ONSET_RAD), minus the same for the plan itself
  deviation         largest joint difference between the commanded stream and the plan at the same time: maximum and
                    RMS over the plan's duration
  lag               the constant delay that best explains the difference (least RMS), and the deviation left after
                    shifting the plan by it: what is delay and what is a change of shape
  added duration    controller time until the commanded stream stays within SETTLE_RAD of the plan's end, minus the
                    time at which the plan itself does
  stop / rejection  the controller's safety status left NORMAL, its program stopped by itself, or it would not start
"""
from __future__ import annotations

import numpy as np

from ..traj import DT

ONSET_RAD = 1e-4
SETTLE_RAD = 1e-3
CYCLE_S = 0.002                 # the e-Series controller cycle


def plan_at(q, t):
    """The 1 kHz plan q (n, dof) at times t (s), held at its ends."""
    n = len(q); x = np.clip(np.asarray(t, float) / DT, 0, n - 1)
    i = np.minimum(x.astype(int), n - 2) if n > 1 else np.zeros(len(x), int)
    f = (x - i)[:, None]
    return q[i] * (1 - f) + q[np.minimum(i + 1, n - 1)] * f


def onset(t, q, tol=ONSET_RAD):
    """First time the stream has left its first sample by more than tol on any joint (None: never)."""
    m = np.abs(q - q[0]).max(axis=1) > tol
    return float(t[np.argmax(m)]) if m.any() else None


def settle_time(t, q, end, tol=SETTLE_RAD):
    """The time from which the stream stays within tol of `end` on every joint (None: it does not, by the last sample)."""
    far = np.abs(q - end).max(axis=1) > tol
    if not far.any():
        return float(t[0])
    if far[-1]:
        return None
    return float(t[len(far) - np.argmax(far[::-1])])


def compare(plan_q, t, stream_q, lags=np.arange(0.0, 0.2001, 0.001)):
    """plan_q: (n, dof) at 1 kHz. t, stream_q: the controller's commanded joint stream, t in controller seconds from the
    cycle in which the first target was sent."""
    plan_q = np.asarray(plan_q, float); t = np.asarray(t, float); stream_q = np.asarray(stream_q, float)
    T = (len(plan_q) - 1) * DT
    during = (t >= 0) & (t <= T)
    err = np.abs(stream_q - plan_at(plan_q, t)).max(axis=1)
    out = {"plan_duration_s": T, "samples": int(len(t)), "cycle_s": float(np.median(np.diff(t))) if len(t) > 1 else None,
           "dev_max_rad": float(err[during].max()), "dev_rms_rad": float(np.sqrt(np.mean(err[during] ** 2)))}
    a, b = onset(t, stream_q), onset(np.arange(len(plan_q)) * DT, plan_q)
    out["start_latency_s"] = None if a is None or b is None else a - b
    best = (np.inf, 0.0, None)
    for lag in lags:                                           # the plan, delayed by lag, against the stream
        m = (t >= lag) & (t <= T + lag)
        if m.sum() < 2:
            continue
        e = np.abs(stream_q[m] - plan_at(plan_q, t[m] - lag)).max(axis=1); r = float(np.sqrt(np.mean(e ** 2)))
        if r < best[0]:
            best = (r, float(lag), float(e.max()))
    out.update(lag_s=best[1], dev_rms_lag_removed_rad=best[0], dev_max_lag_removed_rad=best[2])
    settle = settle_time(t, stream_q, plan_q[-1])
    plan_settle = settle_time(np.arange(len(plan_q)) * DT, plan_q, plan_q[-1])
    out["settle_s"] = settle; out["added_duration_s"] = None if settle is None else settle - plan_settle
    out["end_error_rad"] = float(np.abs(stream_q[-1] - plan_q[-1]).max())
    return out
