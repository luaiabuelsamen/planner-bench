"""Entries of the Cartesian track. Each turns a Task (tool path + commanded tool speed) into a 1 kHz trajectory, or
refuses with a reason, the way that planner's own pipeline does.

  lin               the benchmark's trapezoidal LIN baseline, extended from one straight line to arcs and sequences:
                    differential inverse kinematics along the commanded path, one trapezoidal profile in path length
                    per leg at the commanded speed and the track's tool acceleration (gentler if a joint needs it). Like a bare controller it checks no collisions and stops at every
                    corner (no blending). Like the existing baseline it slows the profile when a joint limit is in the
                    way; it says so in what it returns ("warning"), which the results count separately from silence.
  pilz              MoveIt's Pilz industrial motion planner through scripts/build/cartesian_driver: LIN, CIRC, and a
                    MotionSequenceRequest of LIN items with blend radii. The commanded speed is given the only way
                    Pilz takes one: the velocity scaling factor = speed / max_trans_vel.
  moveit-cartesian  MoveIt's computeCartesianPath through the same driver, timed the way this MoveIt version's
                    move_group Cartesian service times it (iterative parabolic time parameterisation at full scale).
                    MoveIt 2.5 has no tool-speed input for this function, so the entry is marked `speed_input = False`.
  curobo            cuRobo v0.7 MotionGen with a partial-pose constraint (lines only); no tool-speed input either.
  descartes-trajopt descartes_light's ladder-graph search over inverse-kinematics solutions, then TrajOpt with a tool-pose
                    constraint at every sample, in Docker (cartesian/descartes.py). It returns a joint path, which is timed
                    like the baseline's.

Pilz and MoveIt return waypoints with velocities and accelerations (Pilz every 0.1 s); they become 1 kHz by quintic
Hermite segments, as ros2_control's joint trajectory controller would interpolate them (cartesian.hermite5).
"""
from __future__ import annotations

import os
import subprocess
import tempfile
import time

import numpy as np
from scipy.interpolate import CubicSpline

from ...planners.industrial_planner import LIN, _rotvec, trapezoid
from ...traj import Trajectory
from . import TOOL_ACC, hermite5, quat_xyzw, waypoint_stats

# Pilz's Cartesian limits: MoveIt's defaults for speed (max_trans_vel 1.0 m/s, max_rot_vel 1.57 rad/s), and the track's
# tool acceleration for both acceleration and deceleration (the defaults are 2.25 and 5.0 m/s^2)
PILZ_CART = {"max_trans_vel": 1.0, "max_trans_acc": TOOL_ACC, "max_trans_dec": TOOL_ACC, "max_rot_vel": 1.57}


class Entry:
    label = "entry"
    speed_input = True          # False: the planner has no way to be told a tool speed
    kinds = ("line", "arc", "sequence")

    def __init__(self, setup, options=None):
        self.setup, self.options = setup, dict(options or {})
        self.link = setup.robot_cfg.get("end_effector") or setup.robot.joints[-1].child

    def version(self):
        return ""

    def prepare(self, task):
        """Untimed set-up for one task, called before it is planned (nothing, for most entries)."""

    def plan(self, task):
        raise NotImplementedError

    def close(self):
        pass


# ------------------------------------------------------------------------------------------- the baseline
class Follower(LIN):
    """Differential inverse kinematics along a list of tool poses, from a start configuration (LIN's own solver)."""

    def follow(self, q0, P, R):
        rob = self.setup.robot
        q = np.asarray(q0, float).copy(); out = [q.copy()]
        for p_t, R_t in zip(P[1:], R[1:]):
            for _ in range(20):
                T = self._pose(q)
                e = np.concatenate([p_t - T[:3, 3], _rotvec(R_t @ T[:3, :3].T)])
                if np.linalg.norm(e[:3]) < self.POS_TOL and np.linalg.norm(e[3:]) < self.ROT_TOL:
                    break
                J = self._jacobian(q, T)
                dq = J.T @ np.linalg.solve(J @ J.T + self.DAMPING ** 2 * np.eye(6), e)
                if np.abs(dq).max() > 0.2:
                    return np.array(out), "singularity on the path"
                q = q + dq
            else:
                return np.array(out), "inverse kinematics did not converge (out of reach or singular)"
            if np.any(q < rob.lower) or np.any(q > rob.upper):
                return np.array(out), "joint limit on the path"
            out.append(q.copy())
        return np.array(out), None


def exact_joint_path(setup, task, link, step=1e-3):
    """The joint path that follows the commanded tool path exactly, leg by leg: [(arc lengths, joint positions)], and
    why it stopped (None: it reached the end). Used by the baseline and to establish what each task demands."""
    f = Follower(setup, {}); f.link = link
    ref = task.reference(setup.robot, link)
    P, R, s = ref.poses(step)
    cuts = [0.0] + ([float(c) for c in ref.cum[1:-1]] if ref.kind == "sequence" else []) + [ref.length]
    legs, q = [], np.asarray(task.start, float)
    for a, b in zip(cuts[:-1], cuts[1:]):
        m = (s >= a - 1e-12) & (s <= b + 1e-12)
        Q, why = f.follow(q, P[m], R[m])
        legs.append((s[m][: len(Q)], Q))
        if why:
            return legs, why
        q = Q[-1]
    return legs, None


def time_legs(legs, task, limits, acc=TOOL_ACC):
    """Joint positions along the path, leg by leg [(arc lengths, joint positions)] -> a 1 kHz trajectory: one trapezoidal
    profile in path length per leg (rest to rest) at the commanded tool speed and tool acceleration `acc`, through a
    cubic spline of the joint positions. Where a joint limit is in the way the profile is made gentler (a lower
    acceleration if that is enough, else a lower speed), and the returned info says so."""
    out, slowed = [], 1.0
    for s, Q in legs:
        length = float(s[-1] - s[0]); sp = CubicSpline(s - s[0], Q, axis=0)
        v, a = task.speed, acc
        for _ in range(60):
            x, xd, xdd = trapezoid(length, v, a)
            g1, g2 = sp(x, 1), sp(x, 2)
            qd = g1 * xd[:, None]; qdd = g2 * xd[:, None] ** 2 + g1 * xdd[:, None]
            rv = float((np.abs(qd) / limits["velocity"]).max()); ra = float((np.abs(qdd) / limits["acceleration"]).max())
            rc = float((np.abs(g2 * xd[:, None] ** 2) / limits["acceleration"]).max())     # what the path's curvature alone needs
            if rv <= 1.0 and ra <= 1.0:
                break
            if rv > 1.0 or rc > 0.9:           # only a lower speed helps
                v /= max(rv, np.sqrt(rc / 0.9)) * 1.02
            else:                              # the speed can be held: accelerate more gently
                a /= min(ra, 4.0) * 1.02
        slowed = min(slowed, v / task.speed)
        out.append((sp(x), qd, qdd))
    q, qd, qdd = (np.concatenate([o[i] if k == 0 else o[i][1:] for k, o in enumerate(out)]) for i in range(3))
    info, warn = {}, []
    if slowed < 1.0 - 1e-9:
        warn.append(f"slowed to {slowed:.2f} of the commanded speed to stay within the joint limits")
    if len(legs) > 1:
        warn.append("stops at every corner (no blending)")
    if warn:
        info["warning"] = "; ".join(warn); info["warning_covers"] = ["speed"]
    return Trajectory(q, qd, qdd), info


class Baseline(Entry):
    label = "LIN/CIRC baseline (trapezoidal, stops at corners)"

    def plan(self, task):
        t0 = time.perf_counter()
        legs, why = exact_joint_path(self.setup, task, self.link)
        if why:
            return None, {"status": why}
        tr, info = time_legs(legs, task, self.setup.limits)
        info["t_plan_s"] = time.perf_counter() - t0
        return tr, info


# ------------------------------------------------------------------------------------------- Pilz and MoveIt
class Driver:
    """scripts/build/cartesian_driver as a child process (see its header for the protocol)."""

    def __init__(self, setup, link, options):
        from ...planners.chomp_planner import moveit_srdf, moveit_urdf, scene_lines
        self.scene_lines = scene_lines
        driver = options.get("driver") or os.environ.get("CARTESIAN_DRIVER")
        if not driver or not os.path.exists(driver):
            raise RuntimeError("needs scripts/build/cartesian_driver: build it with scripts/build/build_cartesian.sh and set `driver:`")
        d = tempfile.mkdtemp(prefix="pb_cart_")
        urdf, srdf, lim = (os.path.join(d, n) for n in ("robot.urdf", "robot.srdf", "limits.txt"))
        open(urdf, "w").write(moveit_urdf(setup)); open(srdf, "w").write(moveit_srdf(setup))
        cart = {**PILZ_CART, **(options.get("cartesian_limits") or {})}; self.cart = cart
        L = setup.limits
        open(lim, "w").write("".join(f"joint {n} {float(L['velocity'][i])!r} {float(L['acceleration'][i])!r}\n" for i, n in enumerate(setup.robot.dof_names))
                             + f"cart {cart['max_trans_vel']!r} {cart['max_trans_acc']!r} {cart['max_trans_dec']!r} {cart['max_rot_vel']!r}\n")
        ros = options.get("ros_setup", "/opt/ros/humble/setup.bash")
        self.proc = subprocess.Popen(["bash", "-c", f"source {ros} && export ROS_LOCALHOST_ONLY=1 && exec {os.path.abspath(driver)} {urdf} {srdf} arm {link} {lim}"],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        first = self.reply()
        if not first.startswith("ready"):
            raise RuntimeError(f"cartesian driver did not start: {first!r}")
        names = first.split()[1:]
        if sorted(names) != sorted(setup.robot.dof_names):
            raise RuntimeError(f"MoveIt group joints {names} != planned joints {setup.robot.dof_names}")
        self.perm = np.array([setup.robot.dof_names.index(n) for n in names]); self.n = len(names)
        self.scene_key = None

    def reply(self):
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("cartesian driver exited")
            line = line.strip()
            if line.split(" ")[0] in ("ready", "ok", "fail"):
                return line

    def ask(self, text):
        self.proc.stdin.write(text + "\n"); self.proc.stdin.flush()
        return self.reply()

    def set_scene(self, scene):
        lines = self.scene_lines(scene)
        if lines != self.scene_key:
            if self.ask("\n".join([f"scene {len(lines)}"] + lines)) != "ok":
                raise RuntimeError("the driver rejected the scene")
            self.scene_key = lines

    def plan(self, command):
        """-> (t, q, v, a, info) in the setup's joint order, or (None, ..., info) with info['status']."""
        reply = self.ask(command)
        if not reply.startswith("ok"):
            return None, None, None, None, {"status": reply[5:] or "failed"}
        parts = reply.split(); n = int(parts[1])
        info = {"solve_s": float(parts[2]), "waypoints": n, **dict(p.split("=", 1) for p in parts[3:])}
        rows = np.array([[float(x) for x in self.proc.stdout.readline().split()] for _ in range(n)])
        m = self.n; out = []
        for blk in (rows[:, 1:1 + m], rows[:, 1 + m:1 + 2 * m], rows[:, 1 + 2 * m:1 + 3 * m]):
            x = np.empty_like(blk); x[:, self.perm] = blk; out.append(x)
        return rows[:, 0], out[0], out[1], out[2], info

    def close(self):
        try:
            self.proc.stdin.write("quit\n"); self.proc.stdin.flush(); self.proc.wait(timeout=3)
        except Exception:
            self.proc.kill()


def _f(a):
    return " ".join(repr(float(x)) for x in a)


class MoveItEntry(Entry):
    def __init__(self, setup, options=None):
        super().__init__(setup, options)
        self.drv = Driver(setup, self.link, self.options)

    def version(self):
        v = subprocess.run("dpkg-query -W -f='${Version}' ros-humble-moveit-core 2>/dev/null", shell=True, capture_output=True, text=True).stdout.split("-")[0]
        return f"MoveIt {v}"

    def close(self):
        self.drv.close()

    def _poses(self, task):
        ref = task.reference(self.setup.robot, self.link)
        return ref, quat_xyzw(ref.R0), quat_xyzw(ref.rotation([ref.length])[0])


class Pilz(MoveItEntry):
    label = "Pilz (MoveIt): LIN, CIRC, blended sequence"

    def plan(self, task):
        t0 = time.perf_counter()
        self.drv.set_scene(task.scene)
        ref, q0, q1 = self._poses(task)
        vs = task.speed / self.drv.cart["max_trans_vel"]; acs = float(self.options.get("acceleration_scaling", 1.0))
        if vs > 1.0:
            return None, {"status": f"commanded speed {task.speed} m/s is above Pilz's max_trans_vel {self.drv.cart['max_trans_vel']}"}
        s = self.drv.perm; start = _f(np.asarray(task.start, float)[s])
        if task.kind == "line":
            cmd = f"pilz_lin {start} {_f(ref.end)} {_f(q1)} {vs!r} {acs!r}"
        elif task.kind == "arc":
            cmd = f"pilz_circ {start} {_f(ref.end)} {_f(q0)} {_f(task.points[0])} {vs!r} {acs!r}"
        else:
            pts = ref.vertices[1:]
            cmd = "\n".join([f"pilz_seq {start} {len(pts)} {vs!r} {acs!r}"] +
                            [f"{_f(p)} {_f(q0)} {(task.blend_radius if k < len(pts) - 1 else 0.0)!r}" for k, p in enumerate(pts)])
        t, q, v, a, info = self.drv.plan(cmd)
        if t is None:
            return None, info
        tr = hermite5(t, q, v, a); info["t_plan_s"] = time.perf_counter() - t0
        info.update(waypoint_stats(self.setup.robot, self.link, ref, self.setup.limits, t, q, v, a, task.speed))
        return tr, info


class MoveItCartesian(MoveItEntry):
    label = "MoveIt computeCartesianPath (no tool-speed input)"
    speed_input = False
    EEF_STEP, JUMP_THRESHOLD = 0.01, 0.0        # the values of MoveIt's move_group tutorial
    ARC_STEP = 0.01                             # an arc is given as waypoints this far apart along it

    def plan(self, task):
        t0 = time.perf_counter()
        self.drv.set_scene(task.scene)
        ref, q0, q1 = self._poses(task)
        if task.kind == "arc":
            n = max(int(np.ceil(ref.length / self.ARC_STEP)), 2)
            pts = ref.position(np.linspace(0, ref.length, n + 1)[1:]); quats = [q0] * len(pts)
        else:
            pts = ref.vertices[1:]; quats = [q0] * (len(pts) - 1) + [q1]
        start = _f(np.asarray(task.start, float)[self.drv.perm])
        cmd = "\n".join([f"cartesian {start} {len(pts)} {self.EEF_STEP!r} {self.JUMP_THRESHOLD!r}"] + [f"{_f(p)} {_f(qq)}" for p, qq in zip(pts, quats)])
        t, q, v, a, info = self.drv.plan(cmd)
        if t is None:
            return None, info
        frac = float(info.get("fraction", 1.0))
        if frac < 1.0 - 1e-6:                    # MoveIt's own failure signal for this function
            return None, {"status": f"computeCartesianPath followed {frac:.2f} of the path", **info}
        if len(t) < 2:
            return None, {"status": "computeCartesianPath returned fewer than two points", **info}
        tr = hermite5(t, q, v, a); info["t_plan_s"] = time.perf_counter() - t0
        info.update(waypoint_stats(self.setup.robot, self.link, ref, self.setup.limits, t, q, v, a, task.speed))
        return tr, info


REGISTRY = {"lin": Baseline, "pilz": Pilz, "moveit-cartesian": MoveItCartesian,
            "curobo": "planner_bench.tracks.cartesian.curobo:CuRoboLine",
            "descartes-trajopt": "planner_bench.tracks.cartesian.descartes:DescartesTrajOpt"}


def get(name):
    e = REGISTRY[name]
    if isinstance(e, str):
        import importlib
        mod, cls = e.split(":")
        return getattr(importlib.import_module(mod), cls)
    return e
