"""Industrial baselines: what a robot controller does when told to move, with no planning around obstacles.

  ptp   point-to-point: every joint moves at once along the straight joint-space line, on one trapezoidal velocity
        profile (accelerate at a constant rate, cruise, decelerate), synchronised so all joints start and stop
        together. The rates are the largest that keep every joint within the shared velocity and acceleration limits.
  lin   linear: the tool origin moves on a straight Cartesian line to the goal's tool pose, turning at a constant rate
        about one axis, on a trapezoidal profile in path distance. Joint positions follow by differential inverse
        kinematics from the start (damped least squares on the shared model's Jacobian), and the profile is slowed
        until every joint is within its velocity and acceleration limits.

Neither checks collisions, so both are expected to fail in clutter; the gate reports how. Two more things the table
shows about them, by construction:
  - A trapezoid's acceleration jumps, so its jerk is unbounded. As returned, both fail the gate's jerk limit; the
    gate's uniform slow-down is what makes them pass where the path is free.
  - lin reaches the goal's tool pose, not necessarily the goal's joint values: when the straight line ends in another
    joint configuration of the same pose, the gate reports "goal". A line through a singularity or out of reach
    returns no trajectory.
"""
import time

import numpy as np

from ..traj import DT, Trajectory
from . import Planner


def trapezoid(length, v, a):
    """s(t), s'(t), s''(t) at 1 kHz for a rest-to-rest trapezoidal velocity profile over `length`, cruise speed at most
    v and acceleration a (a triangle when the cruise speed is not reached)."""
    if length <= 0:
        z = np.zeros(1)
        return z, z.copy(), z.copy()
    vp = min(v, np.sqrt(length * a))
    ta = vp / a; tc = (length - vp * ta) / vp; T = 2 * ta + tc
    t = np.arange(0, T + DT, DT); t[-1] = min(t[-1], T) if t[-1] > T else t[-1]
    t = np.minimum(t, T)
    s = np.where(t < ta, 0.5 * a * t ** 2, np.where(t < ta + tc, 0.5 * a * ta ** 2 + vp * (t - ta), length - 0.5 * a * (T - t) ** 2))
    sd = np.where(t < ta, a * t, np.where(t < ta + tc, vp, a * (T - t)))
    sdd = np.where(t < ta, a, np.where(t < ta + tc, 0.0, -a))
    sdd[-1] = 0.0
    return s, sd, sdd


class PTP(Planner):
    label = "PTP (trapezoidal)"

    def plan(self, query):
        L = self.setup.limits
        d = query.goal - query.start; n = np.abs(d)
        if n.max() < 1e-12:
            q = query.start[None].copy()
            return Trajectory(q, np.zeros_like(q), np.zeros_like(q)), {"t_plan_s": 0.0}
        move = n > 1e-12
        v = float((L["velocity"][move] / n[move]).min()); a = float((L["acceleration"][move] / n[move]).min())
        s, sd, sdd = trapezoid(1.0, v, a)                    # s in [0, 1] along the line
        return Trajectory(query.start + s[:, None] * d, sd[:, None] * d, sdd[:, None] * d), {"t_plan_s": 0.0}


def _rotvec(R):
    """Rotation matrix -> axis * angle."""
    c = np.clip((np.trace(R) - 1) / 2, -1, 1); ang = np.arccos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if ang < 1e-9:
        return 0.5 * w
    if np.pi - ang < 1e-6:                                   # half turn: the axis from the diagonal
        ax = np.sqrt(np.maximum((np.diag(R) + 1) / 2, 0)); k = int(np.argmax(ax))
        ax = np.array([np.sign(R[k, i] + R[i, k]) if i != k else 1.0 for i in range(3)]) * ax
        return ang * ax / np.linalg.norm(ax)
    return ang * w / (2 * np.sin(ang))


def _rot(w):
    ang = np.linalg.norm(w)
    if ang < 1e-12:
        return np.eye(3)
    k = w / ang; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


class LIN(Planner):
    label = "LIN (trapezoidal)"
    STEP_M, STEP_RAD = 5e-3, 1e-2          # the line is followed in steps no longer than these
    DAMPING, POS_TOL, ROT_TOL = 1e-4, 1e-5, 1e-5

    def __init__(self, setup, options):
        super().__init__(setup, options)
        self.link = setup.robot_cfg.get("end_effector") or setup.robot.joints[-1].child

    def _pose(self, q):
        return self.setup.robot.link_pose(q[None], self.link)[0]

    def _jacobian(self, q, T0, h=1e-6):
        """6 x dof: [linear; angular] velocity of the tool per unit joint velocity, by central differences."""
        n = len(q); Q = np.repeat(q[None], 2 * n, axis=0)
        for i in range(n):
            Q[2 * i, i] += h; Q[2 * i + 1, i] -= h
        T = self.setup.robot.link_pose(Q, self.link)
        J = np.empty((6, n))
        for i in range(n):
            J[:3, i] = (T[2 * i, :3, 3] - T[2 * i + 1, :3, 3]) / (2 * h)
            J[3:, i] = _rotvec(T[2 * i, :3, :3] @ T[2 * i + 1, :3, :3].T) / (2 * h)
        return J

    def joint_path(self, query):
        """Joint positions along the straight tool line, and the reason it stopped (None: it reached the goal pose)."""
        rob = self.setup.robot
        A, B = self._pose(query.start), self._pose(query.goal)
        dp = B[:3, 3] - A[:3, 3]; w = _rotvec(B[:3, :3] @ A[:3, :3].T)
        steps = int(max(np.ceil(np.linalg.norm(dp) / self.STEP_M), np.ceil(np.linalg.norm(w) / self.STEP_RAD), 1))
        q = query.start.copy(); out = [q.copy()]
        for k in range(1, steps + 1):
            u = k / steps
            p_t = A[:3, 3] + u * dp; R_t = _rot(u * w) @ A[:3, :3]
            for _ in range(20):
                T = self._pose(q)
                e = np.concatenate([p_t - T[:3, 3], _rotvec(R_t @ T[:3, :3].T)])
                if np.linalg.norm(e[:3]) < self.POS_TOL and np.linalg.norm(e[3:]) < self.ROT_TOL:
                    break
                J = self._jacobian(q, T)
                dq = J.T @ np.linalg.solve(J @ J.T + self.DAMPING ** 2 * np.eye(6), e)
                if np.abs(dq).max() > 0.2:                   # a large joint step for a millimetre of tool motion
                    return np.array(out), "singularity on the line"
                q = q + dq
            else:
                return np.array(out), "inverse kinematics did not converge (out of reach or singular)"
            if np.any(q < rob.lower) or np.any(q > rob.upper):
                return np.array(out), "joint limit on the line"
            out.append(q.copy())
        return np.array(out), None

    def plan(self, query):
        t0 = time.perf_counter()
        P, why = self.joint_path(query)
        if why:
            return None, {"status": why, "line_followed": float((len(P) - 1)), "t_plan_s": time.perf_counter() - t0}
        L = self.setup.limits
        u = np.linspace(0, 1, len(P))
        if len(P) < 3 or np.abs(P[-1] - P[0]).max() < 1e-12:
            return Trajectory(P[:1].copy(), np.zeros((1, P.shape[1])), np.zeros((1, P.shape[1]))), {"t_plan_s": time.perf_counter() - t0}
        d1 = np.gradient(P, u, axis=0); d2 = np.gradient(d1, u, axis=0)   # dq/du, d2q/du2
        # largest path speed and acceleration that keep the joints within limits, ignoring the curvature term first
        v = float((L["velocity"] / np.maximum(np.abs(d1).max(axis=0), 1e-12)).min())
        a = float((L["acceleration"] / np.maximum(np.abs(d1).max(axis=0), 1e-12)).min())
        for _ in range(30):                                  # then slow the profile until the full joint motion complies
            s, sd, sdd = trapezoid(1.0, v, a)
            q = np.stack([np.interp(s, u, P[:, j]) for j in range(P.shape[1])], 1)
            g1 = np.stack([np.interp(s, u, d1[:, j]) for j in range(P.shape[1])], 1)
            g2 = np.stack([np.interp(s, u, d2[:, j]) for j in range(P.shape[1])], 1)
            qd = g1 * sd[:, None]; qdd = g2 * sd[:, None] ** 2 + g1 * sdd[:, None]
            rv = float((np.abs(qd) / L["velocity"]).max()); ra = float((np.abs(qdd) / L["acceleration"]).max())
            if rv <= 1.0 and ra <= 1.0:
                break
            k = max(rv, np.sqrt(ra)) * 1.02
            v /= k; a /= k ** 2
        goal_err = float(np.abs(P[-1] - query.goal).max())
        info = {"t_plan_s": time.perf_counter() - t0, "line_steps": int(len(P) - 1), "goal_joint_error_rad": goal_err,
                "same_configuration_as_goal": bool(goal_err < 1e-3)}
        return Trajectory(q, qd, qdd), info
