"""Cartesian industrial track: the problem is a tool path at a commanded constant tool speed, not a start-goal pair.

Three kinds of path, each from a start configuration whose tool pose is the path's first point:
  line       straight to a goal pose; the orientation turns at a constant rate about one axis (or stays fixed)
  arc        a circular arc through an interim point to a goal point, orientation fixed
  sequence   straight legs through waypoints, orientation fixed, with a blend radius: inside a sphere of that radius
             around each interior waypoint the tool may leave the legs to round the corner without stopping

The measures are named after ISO 9283 clause 8 (path accuracy, cornering deviations, path velocity characteristics).
ISO 9283 measures them on a real robot with an external instrument. **Here they are computed on the planned 1 kHz
trajectory through the shared kinematic model: they are properties of the plan, not measured robot accuracy.**

  path deviation      distance of each planned tool position from the commanded path: maximum and RMS (ISO: AT_p).
                      For a sequence, samples inside a blend sphere are left out; leaving the legs outside it counts.
  orientation dev.    angle between the planned tool orientation and the commanded one at the closest path point.
  round-off (CR)      per corner: the smallest distance between the corner point and the planned path.
  overshoot (CO)      per corner: how far the planned path goes beyond the second leg on the outside of the corner,
                      after its closest approach to the corner.
  speed accuracy (AV) (mean planned tool speed - commanded) / commanded, over the middle half of the path length.
  speed fluct. (FV)   (largest - smallest planned tool speed) / commanded, over the same part.
  corner speed        smallest planned tool speed inside a blend sphere / commanded (0: it stops at the corner).

A run **holds the path** when the maximum deviation is at most PATH_TOL_M, the orientation deviation at most
ORI_TOL_RAD and the path's end is reached within PATH_TOL_M; it **holds the speed** when |AV| is at most SPEED_TOL.
The 1 kHz check is the gate's, on the trajectory as returned (no slow-down, which would change the tool speed):
collisions and joint position limits at every 1 ms sample. Joint velocity and acceleration limits are judged on
the planner's own values: its 1 kHz derivatives when it plans at 1 kHz (the baseline), its own waypoints'
velocities and accelerations when it returns waypoints (Pilz, MoveIt). What the 1 kHz stream interpolated from
those waypoints implies is reported beside it ("1 kHz stream") and not judged, because it depends on the
interpolation as much as on the planner. Jerk is reported and not judged: a trapezoidal velocity profile, which
every industrial entry here uses, has unbounded jerk by construction.

Honesty: a planner may refuse (return no trajectory, with a reason). A returned trajectory that does not hold the
path or the speed, or fails the 1 kHz check, is **silent** when the planner said nothing and **warned** when what it
returned says so itself. An entry that has no input for a tool speed is marked so, and its speed is not held
against it.

Speed is commanded; acceleration is not part of the task. Entries that take a tool acceleration get TOOL_ACC.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from ...planners.industrial_planner import _rot, _rotvec
from ...scene import Scene
from ...traj import DT

PATH_TOL_M = 1e-3
ORI_TOL_RAD = np.deg2rad(0.5)
SPEED_TOL = 0.05
TOOL_ACC = 1.0                 # m/s^2: the tool acceleration and deceleration every entry that takes one is given
MIDDLE = (0.25, 0.75)          # the part of the path length over which the speed measures are taken
PROBLEMS = Path(__file__).with_name("problems.json")
CANNOT = ("too_fast", "blocked", "unreachable")
# docs/record/runs.md, T2 amendment 1: labelled too fast by the generator, but the fast section is outside the middle half of
# the path, where the speed is measured, so the commanded speed can be held there. Not scored.
WITHDRAWN = {"arc_too_fast_0": "the fast section is outside the middle half of the path",
             "sequence_too_fast_0": "the fast section is outside the middle half of the path"}


# ------------------------------------------------------------------------------------------- the commanded path
def quat_xyzw(R):
    w = _rotvec(R); a = np.linalg.norm(w)
    return np.array([0, 0, 0, 1.0]) if a < 1e-12 else np.concatenate([np.sin(a / 2) * w / a, [np.cos(a / 2)]])


class Reference:
    """The commanded tool path as geometry: where it is, how long, and the closest point to any position."""

    def __init__(self, kind, p0, R0, points, R_end=None, blend_radius=0.0):
        self.kind, self.blend_radius = kind, float(blend_radius)
        self.p0, self.R0 = np.asarray(p0, float), np.asarray(R0, float)
        pts = [np.asarray(p, float) for p in points]
        self.w = _rotvec((np.asarray(R_end, float) if R_end is not None else self.R0) @ self.R0.T)
        if kind == "arc":
            interim, end = pts
            a, b = interim - self.p0, end - self.p0
            n = np.cross(a, b)
            if np.linalg.norm(n) < 1e-9:
                raise ValueError("arc: the three points are on one line")
            # circumcentre of p0, interim, end
            c = self.p0 + (np.dot(a, a) * np.cross(b, n) + np.dot(b, b) * np.cross(n, a)) / (2 * np.dot(n, n))
            self.center, self.radius = c, float(np.linalg.norm(self.p0 - c))
            self.e1 = (self.p0 - c) / self.radius
            self.normal = n / np.linalg.norm(n)                      # the turn goes p0 -> interim -> end about this axis
            self.e2 = np.cross(self.normal, self.e1)
            ang = lambda p: np.arctan2(np.dot(p - c, self.e2), np.dot(p - c, self.e1)) % (2 * np.pi)
            self.angle = float(ang(end))
            if not 0 < ang(interim) < self.angle:
                raise ValueError("arc: the interim point is not between start and end")
            self.length = self.radius * self.angle
            self.vertices = np.array([self.p0, end])
        else:
            self.vertices = np.array([self.p0] + pts)
            self.seg = np.diff(self.vertices, axis=0)
            self.seg_len = np.linalg.norm(self.seg, axis=1)
            self.cum = np.concatenate([[0], np.cumsum(self.seg_len)])
            self.length = float(self.cum[-1])
        self.corners = self.vertices[1:-1] if kind == "sequence" else np.zeros((0, 3))

    @property
    def end(self):
        return self.vertices[-1]

    def position(self, s):
        s = np.clip(np.atleast_1d(np.asarray(s, float)), 0, self.length)
        if self.kind == "arc":
            th = s / self.radius
            return self.center + self.radius * (np.cos(th)[:, None] * self.e1 + np.sin(th)[:, None] * self.e2)
        k = np.clip(np.searchsorted(self.cum, s, side="right") - 1, 0, len(self.seg) - 1)
        return self.vertices[k] + ((s - self.cum[k]) / self.seg_len[k])[:, None] * self.seg[k]

    def rotation(self, s):
        s = np.clip(np.atleast_1d(np.asarray(s, float)), 0, self.length)
        return np.array([_rot(self.w * x / self.length) @ self.R0 for x in s])

    def project(self, P):
        """Closest point of the path to each position: (distance (n,), arc length of that point (n,))."""
        P = np.atleast_2d(np.asarray(P, float))
        if self.kind == "arc":
            r = P - self.center
            th = np.arctan2(r @ self.e2, r @ self.e1) % (2 * np.pi)
            over = th > self.angle                                    # beyond the arc: the nearer end
            th = np.where(over, np.where(th - self.angle < 2 * np.pi - th, self.angle, 0.0), th)
            s = th * self.radius
            return np.linalg.norm(P - self.position(s), axis=1), s
        best_d = np.full(len(P), np.inf); best_s = np.zeros(len(P))
        for k in range(len(self.seg)):
            t = np.clip((P - self.vertices[k]) @ self.seg[k] / self.seg_len[k] ** 2, 0, 1)
            d = np.linalg.norm(P - (self.vertices[k] + t[:, None] * self.seg[k]), axis=1)
            m = d < best_d - 1e-12
            best_d[m] = d[m]; best_s[m] = self.cum[k] + t[m] * self.seg_len[k]
        return best_d, best_s

    def poses(self, step=1e-3):
        """(positions, rotations, arc lengths) along the path, at most `step` apart, corners included."""
        n = max(int(np.ceil(self.length / step)), 1)
        s = np.linspace(0, self.length, n + 1)
        if self.kind == "sequence":
            s = np.unique(np.concatenate([s, self.cum]))
        return self.position(s), self.rotation(s), s


@dataclass
class Task:
    name: str
    kind: str                    # line | arc | sequence
    family: str                  # free | near | cannot_hold
    expect: str                  # feasible | too_fast | blocked | unreachable
    start: np.ndarray            # joint configuration; its tool pose is the first point of the path
    speed: float                 # commanded tool speed, m/s
    points: list                 # line: [goal position]; arc: [interim, goal]; sequence: the waypoints
    goal_quat_xyzw: list | None = None    # line only: the goal orientation (None: as at the start)
    blend_radius: float = 0.0
    scene: Scene = field(default_factory=Scene)
    scene_name: str = "free"

    def reference(self, robot, link):
        T = robot.link_pose(np.asarray(self.start, float)[None], link)[0]
        from ...scene import quat_to_matrix
        R_end = quat_to_matrix(self.goal_quat_xyzw) if self.goal_quat_xyzw is not None else None
        return Reference(self.kind, T[:3, 3], T[:3, :3], self.points, R_end, self.blend_radius)

    # the benchmark's Query interface, so the gate and the scene code take a Task unchanged
    @property
    def goal(self):
        return None

    def to_dict(self):
        d = {"name": self.name, "kind": self.kind, "family": self.family, "expect": self.expect, "start": [float(x) for x in self.start],
             "speed": float(self.speed), "points": [[float(x) for x in p] for p in self.points], "blend_radius": float(self.blend_radius),
             "scene": self.scene.to_dict()}
        if self.goal_quat_xyzw is not None:
            d["goal_quat_xyzw"] = [float(x) for x in self.goal_quat_xyzw]
        return d

    @classmethod
    def from_dict(cls, d):
        return cls(d["name"], d["kind"], d["family"], d["expect"], np.asarray(d["start"], float), float(d["speed"]),
                   [np.asarray(p, float) for p in d["points"]], d.get("goal_quat_xyzw"), float(d.get("blend_radius", 0.0)),
                   Scene.from_dict(d.get("scene")), d["family"])


def load_tasks(path=PROBLEMS):
    d = json.loads(Path(path).read_text())
    return d, [Task.from_dict(t) for t in d["tasks"]]


# ------------------------------------------------------------------------------------------- the measures
def tool_speed(P):
    """Tool speed at each 1 kHz sample from positions (central differences), m/s."""
    return np.linalg.norm(np.gradient(P, DT, axis=0), axis=1) if len(P) > 1 else np.zeros(len(P))


def corner_measures(ref, P, s, v, speed):
    out = []
    for k, C in enumerate(ref.corners, start=1):
        A, B = ref.vertices[k - 1], ref.vertices[k + 1]
        win = (s >= ref.cum[k] - ref.seg_len[k - 1] / 2) & (s <= ref.cum[k] + ref.seg_len[k] / 2)
        if not win.any():
            out.append({"round_off_m": None, "overshoot_m": None, "corner_speed_ratio": None}); continue
        idx = np.nonzero(win)[0]; d = np.linalg.norm(P[idx] - C, axis=1); i0 = idx[int(np.argmin(d))]
        e2 = (B - C) / np.linalg.norm(B - C)
        inward = (A - C) - np.dot(A - C, e2) * e2; inward /= np.linalg.norm(inward)
        after = idx[idx >= i0]; r = P[after] - C
        outside = -((r - np.outer(r @ e2, e2)) @ inward)
        zone = idx[d < ref.blend_radius] if ref.blend_radius > 0 else np.array([i0])
        out.append({"round_off_m": float(d.min()), "overshoot_m": float(max(outside.max(), 0.0)),
                    "corner_speed_ratio": float(v[zone].min() / speed) if len(zone) else None})
    return out


def path_measures(ref, P, R, speed):
    """Every path measure of the module docstring, from planned tool positions P (n, 3) and rotations R (n, 3, 3)
    at 1 kHz, against the commanded path `ref` and commanded tool speed."""
    P = np.asarray(P, float); d, s = ref.project(P)
    keep = np.ones(len(P), bool)
    for C in ref.corners:
        keep &= np.linalg.norm(P - C, axis=1) >= ref.blend_radius
    dk = d[keep] if keep.any() else d
    Rc = ref.rotation(s)
    cosang = np.clip((np.einsum("nij,nij->n", R, Rc) - 1) / 2, -1, 1); ang = np.arccos(cosang)
    v = tool_speed(P)
    mid = (s >= MIDDLE[0] * ref.length) & (s <= MIDDLE[1] * ref.length)
    m = {"path_dev_max_m": float(dk.max()), "path_dev_rms_m": float(np.sqrt(np.mean(dk ** 2))),
         "ori_dev_max_rad": float(ang.max()), "ori_dev_rms_rad": float(np.sqrt(np.mean(ang ** 2))),
         "start_error_m": float(np.linalg.norm(P[0] - ref.p0)), "end_error_m": float(np.linalg.norm(P[-1] - ref.end)),
         "duration_s": float((len(P) - 1) * DT), "ideal_duration_s": float(ref.length / speed), "path_length_m": ref.length,
         "corners": corner_measures(ref, P, s, v, speed)}
    if mid.sum() >= 2:
        vm = v[mid]
        m.update(speed_mean_m_s=float(vm.mean()), speed_accuracy=float((vm.mean() - speed) / speed),
                 speed_fluctuation=float((vm.max() - vm.min()) / speed), speed_min_ratio=float(vm.min() / speed),
                 speed_max_ratio=float(vm.max() / speed))
    else:
        m.update(speed_mean_m_s=None, speed_accuracy=None, speed_fluctuation=None, speed_min_ratio=None, speed_max_ratio=None)
    return m


def waypoint_stats(robot, link, ref, limits, t, q, v, a, speed):
    """What a waypoint planner's own output says, before any interpolation: peak |velocity| and |acceleration| over
    the limits at its waypoints, and the tool-speed accuracy and fluctuation over the waypoints in the middle half."""
    h = 1e-4
    P = robot.link_pose(q, link)[:, :3, 3]
    sp = np.linalg.norm(robot.link_pose(q + h * v, link)[:, :3, 3] - robot.link_pose(q - h * v, link)[:, :3, 3], axis=1) / (2 * h)
    _, s = ref.project(P); mid = (s >= MIDDLE[0] * ref.length) & (s <= MIDDLE[1] * ref.length)
    out = {"own_vel_ratio": float((np.abs(v) / limits["velocity"]).max()), "own_acc_ratio": float((np.abs(a) / limits["acceleration"]).max()),
           "own_waypoints": int(len(t)), "own_step_s": [float(np.diff(t).min()), float(np.diff(t).max())] if len(t) > 1 else None}
    if mid.sum() >= 2:
        out.update(own_speed_accuracy=float((sp[mid].mean() - speed) / speed), own_speed_fluctuation=float((sp[mid].max() - sp[mid].min()) / speed))
    return out


def hermite5(t, q, v, a):
    """Waypoints with positions, velocities and accelerations -> a 1 kHz Trajectory by quintic Hermite segments, the
    interpolation ros2_control's joint trajectory controller applies to such points."""
    from ...traj import Trajectory
    t = np.asarray(t, float) - float(t[0]); q, v, a = (np.asarray(x, float) for x in (q, v, a))
    keep = np.concatenate([[True], np.diff(t) > 1e-9]); t, q, v, a = t[keep], q[keep], v[keep], a[keep]
    n = max(int(np.ceil(t[-1] / DT - 1e-9)), 1)
    ts = np.minimum(np.arange(n + 1) * DT, t[-1])
    k = np.clip(np.searchsorted(t, ts, side="right") - 1, 0, len(t) - 2)
    h = (t[k + 1] - t[k])[:, None]; x = ((ts - t[k])[:, None]) / h
    q0, q1, v0, v1, a0, a1 = q[k], q[k + 1], v[k] * h, v[k + 1] * h, a[k] * h * h, a[k + 1] * h * h
    c0, c1, c2 = q0, v0, a0 / 2
    c3 = 10 * (q1 - q0) - 6 * v0 - 4 * v1 - 1.5 * a0 + 0.5 * a1
    c4 = -15 * (q1 - q0) + 8 * v0 + 7 * v1 + 1.5 * a0 - a1
    c5 = 6 * (q1 - q0) - 3 * v0 - 3 * v1 - 0.5 * a0 + 0.5 * a1
    Q = c0 + x * (c1 + x * (c2 + x * (c3 + x * (c4 + x * c5))))
    Qd = (c1 + x * (2 * c2 + x * (3 * c3 + x * (4 * c4 + x * 5 * c5)))) / h
    Qdd = (2 * c2 + x * (6 * c3 + x * (12 * c4 + x * 20 * c5))) / (h * h)
    return Trajectory(Q, Qd, Qdd)


def judge(task, robot, link, limits, traj, info, speed_input=True):
    """Measures and verdict for one run. traj None: the planner refused."""
    from ... import gate
    if traj is None:
        return {"returned": False, "outcome": "refused", "reason": (info or {}).get("status", "no trajectory")}
    ref = task.reference(robot, link)
    T = robot.link_pose(traj.q, link)
    m = path_measures(ref, T[:, :3, 3], T[:, :3, :3], task.speed)
    g = gate.check(robot, task.scene, traj, limits, start=np.asarray(task.start, float))
    bad = []
    if m["path_dev_max_m"] > PATH_TOL_M or m["ori_dev_max_rad"] > ORI_TOL_RAD or m["end_error_m"] > PATH_TOL_M:
        bad.append("path")
    if m["speed_accuracy"] is None or abs(m["speed_accuracy"]) > SPEED_TOL:
        bad.append("speed")
    own = {k: (info or {}).get(k) for k in ("own_vel_ratio", "own_acc_ratio")}
    for r in g["reasons"]:
        if r == "jerk" or (r in ("velocity", "acceleration") and own[f"own_{r[:3]}_ratio"] is not None):
            continue
        bad.append({"velocity": "joint velocity", "acceleration": "joint acceleration"}.get(r, r))
    for k, name in (("own_vel_ratio", "joint velocity"), ("own_acc_ratio", "joint acceleration")):
        if own[k] is not None and own[k] > gate.TOL:
            bad.append(name)
    counted = [b for b in bad if not (b == "speed" and not speed_input)]
    # what the planner's own warning is about (every warning an entry gives here is about speed unless it says otherwise)
    covered = set((info or {}).get("warning_covers") or ["speed"]) if (info or {}).get("warning") else set()
    outcome = "held" if not counted else ("warned" if set(counted) <= covered else "silent")
    return {"returned": True, "outcome": outcome, "violations": bad, "counted": counted,
            "measures": m, "gate": {k: g[k] for k in ("max_vel_ratio", "max_acc_ratio", "max_jerk_ratio", "min_clearance_m", "colliding_samples",
                                                       "self_colliding_samples", "bound_violation")}}


# ------------------------------------------------------------------------------------------- running the track
def track_setup(meta):
    """The Setup (robot, limits) the track's tasks are for: the bundled problem set named in the problems file."""
    from ...config import load_setup
    return load_setup(Path(__file__).resolve().parents[2] / "sets" / meta["robot_set"] / "setup.yaml", "r9")


def collect(runs_dir="runs", results_dir="results", entries=None):
    """Judge the worker output in runs/tracks/cartesian/ and write results/tracks/cartesian.json."""
    from ...runner import load_traj
    from .. import write
    meta, tasks = load_tasks(); setup = track_setup(meta); link = meta["tool_link"]
    out = Path(runs_dir) / "tracks" / "cartesian"
    names = entries or sorted(d.name for d in out.iterdir() if (d / "timings.json").exists())
    res = {"track": "cartesian", "robot_set": meta["robot_set"], "tool_link": link, "seed": meta["seed"],
           "tolerances": {"path_m": PATH_TOL_M, "orientation_rad": ORI_TOL_RAD, "speed": SPEED_TOL, "middle": list(MIDDLE)},
           "limits": {k: v.tolist() for k, v in setup.limits.items()},
           "tasks": [{k: t[k] for k in ("name", "kind", "family", "expect", "speed", "blend_radius", "demand")} for t in meta["tasks"]],
           "withdrawn": WITHDRAWN, "gate": __import__("planner_bench.gate", fromlist=["rule_summary"]).rule_summary(),
           "entries": {}}
    by_name = {t.name: t for t in tasks}
    for n in names:
        tm = json.loads((out / n / "timings.json").read_text())
        e = {k: tm.get(k) for k in ("label", "version", "speed_input", "kinds", "build_s", "warmup_s", "error", "python", "repeats",
                                    "loadavg_start", "loadavg_end")}
        e["records"] = []
        for r in tm.get("records", []):
            task = by_name[r["task"]]
            rec = {"task": task.name, "kind": task.kind, "family": task.family, "expect": "withdrawn" if task.name in WITHDRAWN else task.expect,
                   "t_ready_s": r["t_ready_s"],
                   "repeats_identical": r.get("repeats_identical"), "info": {k: v for k, v in (r.get("info") or {}).items() if k != "traceback"}}
            if r.get("supported") is False:
                rec.update(returned=False, outcome="not supported", reason=r["info"]["status"])
            else:
                tr = load_traj(out / n / r["file"]) if r.get("returned") else None
                rec.update(judge(task, setup.robot, link, setup.limits, tr, r.get("info"), tm.get("speed_input", True)))
            e["records"].append(rec)
        res["entries"][n] = e
    return write("cartesian", res, results_dir)


OUTCOMES = ("held", "refused", "warned", "silent", "not supported")


def scored(entry, r, expect):
    """Is record r part of the tally for expect = 'feasible' | 'cannot' | one of CANNOT? Withdrawn problems never are,
    and an entry with no tool-speed input is not scored on the too-fast problems."""
    e = r["expect"]
    if e == "withdrawn" or (e == "too_fast" and not entry.get("speed_input", True)):
        return False
    return e == "feasible" if expect == "feasible" else (e in CANNOT if expect == "cannot" else e == expect)


def tally(entry, expect, kind=None):
    """{outcome: runs} of an entry's scored records on the feasible problems (expect='feasible'), on those that cannot
    be held ('cannot'), or on one reason ('too_fast', 'blocked', 'unreachable'); optionally for one kind of path."""
    out = dict.fromkeys(OUTCOMES, 0)
    for r in entry["records"]:
        if scored(entry, r, expect) and (not kind or r["kind"] == kind):
            out[r["outcome"]] += 1
    return out


def values(entry, key, kind=None, corner=False, feasible=True):
    """A measure over the entry's returned runs on feasible tasks (corner=True: one value per corner)."""
    v = []
    for r in entry["records"]:
        if not r.get("returned") or (feasible and r["expect"] != "feasible") or (kind and r["kind"] != kind):
            continue
        if corner:
            v += [c[key] for c in r["measures"]["corners"] if c.get(key) is not None]
        elif r["measures"].get(key) is not None:
            v.append(r["measures"][key])
    return v


def main(a):
    """planner-bench track cartesian [--planners a,b] [--collect-only]: entries from benchmark/cartesian.yaml."""
    import os
    import subprocess
    import sys
    from ...cli import load_planners_file
    from ...runner import PKG_PARENT
    f = a.planners_file if Path(a.planners_file).name != "planners.yaml" else str(Path(a.planners_file).with_name("cartesian.yaml"))
    cfg, _ = load_planners_file(f)
    names = [x.strip() for x in a.planners.split(",")] if a.planners else list(cfg)
    out = Path(a.runs) / "tracks" / "cartesian"; out.mkdir(parents=True, exist_ok=True)
    if not a.collect_only:
        for n in names:
            opts = dict(cfg.get(n) or {}); py = opts.pop("python", None) or sys.executable
            env = os.environ.copy(); env.update({k: str(v) for k, v in (opts.pop("env", None) or {}).items()})
            env["PYTHONPATH"] = PKG_PARENT + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
            if opts.pop("gpu", False):
                idle = subprocess.run([sys.executable, "scripts/run/gpu_idle.py", "--seconds", "30"], capture_output=True, text=True)
                print(idle.stdout.strip().splitlines()[0] if idle.stdout.strip() else idle.stderr.strip())
                if idle.returncode:
                    print(f"--- {n}: skipped, the GPU is busy"); continue
            print(f"--- {n} ({py}); load {open('/proc/loadavg').read().split()[:3]}", flush=True)
            subprocess.run([py, "-m", "planner_bench.tracks.cartesian.worker", n, str(out), "--options", json.dumps(opts)], env=env)
    have = [n for n in cfg if (out / n / "timings.json").exists()]
    print(collect(a.runs, a.results, have))
    return 0
