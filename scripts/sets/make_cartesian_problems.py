"""Write the Cartesian track's problems (src/planner_bench/tracks/cartesian/problems.json), from a fixed seed.

    python scripts/sets/make_cartesian_problems.py            (about a minute; the output is committed)

Robot: the UR5e of the `ur5e_pillars` set, tool frame tool0. Every candidate path is followed exactly by differential
inverse kinematics (1 mm steps) to establish what it demands, and kept only if it fits its family:

  free         no obstacle; the exact path needs at most HALF the joint velocity and acceleration limits at the commanded speed,
               and at most half the acceleration limits while the tool speeds up at the track's tool acceleration
  near         the same, plus one box whose distance to the robot along the exact path is between 8 and 30 mm at the closest
               (for a sequence the box is also at least blend radius + 20 mm from every corner)
  every task   the commanded speed is reached within the first quarter of the path at the track's tool acceleration (1 m/s^2)
  cannot_hold  the right answer is to refuse:
                 too_fast     the exact path needs at least 1.5 times a joint's velocity limit at the commanded speed (the path
                              passes close to the robot's base axis, where the shoulder joint must turn fast)
                 blocked      a box sits on the path (the robot is at least 10 mm inside it somewhere)
                 unreachable  the path leaves the workspace (the exact path cannot be followed to its end)
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from planner_bench.config import load_setup                                   # noqa: E402
from planner_bench.planners.industrial_planner import _rot                           # noqa: E402
from planner_bench.scene import Box, Scene                                    # noqa: E402
from planner_bench.tracks.cartesian import PROBLEMS, TOOL_ACC, Task, quat_xyzw          # noqa: E402
from planner_bench.tracks.cartesian.planners import Follower, exact_joint_path  # noqa: E402

SEED = 20261124
HOME = np.array([0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])
SPEEDS = [0.05, 0.1, 0.25, 0.5]
PLAN = [("line", "free", 6), ("line", "near", 4), ("arc", "free", 6), ("arc", "near", 4), ("sequence", "free", 6), ("sequence", "near", 4),
        ("line", "too_fast", 2), ("arc", "too_fast", 1), ("sequence", "too_fast", 1),
        ("line", "blocked", 2), ("arc", "blocked", 1), ("sequence", "blocked", 1),
        ("line", "unreachable", 2), ("arc", "unreachable", 1), ("sequence", "unreachable", 1)]

setup = load_setup(ROOT / "src/planner_bench/sets/ur5e_pillars/setup.yaml", "r9")
rob, LINK = setup.robot, "tool0"
fol = Follower(setup, {}); fol.link = LINK
rng = np.random.default_rng(SEED)


def unit(v):
    return v / np.linalg.norm(v)


def rand_unit(max_z=1.0):
    while True:
        v = unit(rng.normal(size=3))
        if abs(v[2]) <= max_z:
            return v


def start_config(far=False):
    """A configuration with the tool pointing roughly down, reached from HOME by a straight tool move."""
    T0 = rob.link_pose(HOME[None], LINK)[0]
    while True:
        r = rng.uniform(0.55, 0.75) if far else rng.uniform(0.30, 0.60); th = rng.uniform(-0.9, 0.9)
        p = np.array([r * np.cos(th), r * np.sin(th), rng.uniform(0.15, 0.50)])
        R = _rot(rng.uniform(-np.pi, np.pi) * np.array([0, 0, 1.0])) @ _rot(np.deg2rad(rng.uniform(0, 20)) * unit(np.append(rng.normal(size=2), 0.0))) @ T0[:3, :3]
        from planner_bench.planners.industrial_planner import _rotvec
        w = _rotvec(R @ T0[:3, :3].T); n = 60
        P = [T0[:3, 3] + k / n * (p - T0[:3, 3]) for k in range(n + 1)]; Rs = [_rot(k / n * w) @ T0[:3, :3] for k in range(n + 1)]
        Q, why = fol.follow(HOME, P, Rs)
        if why is None and rob.self_distance(Q[-1][None])[0] > 0.02:
            return Q[-1]


def geometry(kind, q0, reach_out=False, through=False):
    T = rob.link_pose(q0[None], LINK)[0]; p0, R0 = T[:3, 3], T[:3, :3]
    if through:        # towards a point near the base axis, at the tool's height, and a little beyond it
        target = np.array([rng.uniform(-0.2, 0.2), rng.uniform(-0.2, 0.2), p0[2] + rng.uniform(-0.05, 0.05)])
        d = unit(target - p0); L = float(np.linalg.norm(target - p0)) + rng.uniform(0.03, 0.15)
        if kind == "line":
            return dict(points=[p0 + L * d], goal_quat_xyzw=None)
        if kind == "arc":
            side = unit(np.cross(d, [0, 0, 1.0]))
            return dict(points=[p0 + 0.5 * L * d + 0.15 * L * side, p0 + L * d])
        d2 = unit(np.cross(d, [0, 0, 1.0])) * rng.choice([-1, 1])
        return dict(points=[p0 + L * d, p0 + L * d + 0.15 * d2], blend_radius=0.03)
    if kind == "line":
        d = unit(np.array([p0[0], p0[1], 0.0])) if reach_out else rand_unit(0.5)
        L = rng.uniform(0.5, 0.7) if reach_out else rng.uniform(0.25, 0.45)
        quat = None
        if rng.random() < 0.5 and not reach_out:
            quat = quat_xyzw(_rot(np.deg2rad(rng.uniform(15, 35)) * rand_unit()) @ R0)
        return dict(points=[p0 + L * d], goal_quat_xyzw=None if quat is None else quat.tolist())
    if kind == "arc":
        r = rng.uniform(0.5, 0.7) if reach_out else rng.uniform(0.08, 0.18); sweep = np.deg2rad(rng.uniform(90, 200))
        n = unit(np.array([0, 0, 1.0]) + 0.5 * rng.uniform(-1, 1, 3))
        e1 = unit(np.cross(n, rand_unit()))
        if reach_out:
            e1 = -unit(np.array([p0[0], p0[1], 0.0]) - np.dot(np.array([p0[0], p0[1], 0.0]), n) * n)
        c = p0 - r * e1; e2 = np.cross(n, e1)
        at = lambda a: c + r * (np.cos(a) * e1 + np.sin(a) * e2)
        return dict(points=[at(sweep / 2), at(sweep)])
    k = int(rng.integers(3, 5)); pts = [p0]; d = unit(np.array([p0[0], p0[1], 0.0])) if reach_out else rand_unit(0.4)
    legs = []
    for i in range(k):
        L = rng.uniform(0.3, 0.4) if reach_out else rng.uniform(0.12, 0.25); legs.append(L)
        pts.append(pts[-1] + L * d)
        turn = np.deg2rad(rng.uniform(50, 120)); ax = unit(np.cross(d, rand_unit()))
        if not reach_out:
            d = _rot(turn * ax) @ d
            d = unit(d * np.array([1, 1, 0.5]))
    return dict(points=pts[1:], blend_radius=float(min(rng.uniform(0.02, 0.04), 0.4 * min(legs))))


def demand(task, step=5e-3):
    """What following the path exactly needs: (why it cannot be followed | None, joint velocity per unit tool speed over the
    limit, joint acceleration per unit tool speed squared over the limit, closest self approach, the legs)."""
    legs, why = exact_joint_path(setup, task, LINK, step)
    gv = ga = gs = 0.0; selfd = np.inf
    for s, Q in legs:
        if len(Q) > 3:
            g1 = np.gradient(Q, s, axis=0); g2 = np.gradient(g1, s, axis=0)
            gv = max(gv, float((np.abs(g1) / setup.limits["velocity"]).max()))
            ga = max(ga, float((np.abs(g2) / setup.limits["acceleration"]).max()))
            gs = max(gs, float((np.abs(g1) / setup.limits["acceleration"]).max()))     # per unit tool acceleration
        selfd = min(selfd, float(rob.self_distance(Q).min()))
    return why, gv, ga, gs, selfd, legs


def reachable(ref, v):
    """The commanded speed is reached before the middle half of the path (of every leg, for the baseline's sake) at the
    track's tool acceleration: speeding up takes v^2 / (2 a), which must fit in a quarter of the length."""
    shortest = float(ref.seg_len.min()) if ref.kind == "sequence" else ref.length
    return v * v / (2 * TOOL_ACC) <= 0.25 * min(ref.length, 2 * shortest)


def box_at(p, half=0.04):
    return Box(np.asarray(p, float), np.full(3, half), name="box")


def make(kind, family, idx):
    cannot = family in ("too_fast", "blocked", "unreachable")
    for attempt in range(4000):
        q0 = start_config(far=family == "unreachable")
        g = geometry(kind, q0, reach_out=family == "unreachable", through=family == "too_fast")
        t = Task(f"{kind}_{family}_{idx}", kind, "cannot_hold" if cannot else family, family if cannot else "feasible", q0, 0.1,
                 g["points"], g.get("goal_quat_xyzw"), g.get("blend_radius", 0.0))
        try:
            ref = t.reference(rob, LINK)
        except ValueError:
            continue
        why, gv, ga, gs, selfd, legs = demand(t)
        if family == "unreachable":
            if why is None:
                continue
            speeds = [v for v in SPEEDS if reachable(ref, v)]
        elif why is not None or selfd < 0.02 or np.any(ref.vertices[:, 2] < 0.05):
            continue
        elif family == "too_fast":            # a commanded speed at which the exact path needs 1.5 to 6 times a joint's velocity limit
            speeds = [v for v in SPEEDS if 1.5 <= gv * v <= 6.0 and reachable(ref, v)]
        else:                                 # commanded speeds the exact path can hold with half the joint limits
            speeds = [v for v in SPEEDS if gv * v <= 0.5 and ga * v * v <= 0.5 and reachable(ref, v)] if gs * TOOL_ACC <= 0.5 else []
        if not speeds:
            continue
        t.speed = float(rng.choice(speeds))
        why, gv, ga, gs, selfd, legs = demand(t, 1e-3)          # the kept task is established at 1 mm steps
        rv, ra = gv * t.speed, ga * t.speed ** 2
        if (family == "unreachable") != (why is not None) or (family == "too_fast" and rv < 1.5) or (not cannot and (rv > 0.5 or ra > 0.5 or gs * TOOL_ACC > 0.5)):
            continue
        clear = np.inf
        if family in ("near", "blocked"):
            Qall = np.concatenate([Q for _, Q in legs]); C = rob.spheres(Qall); ok = False
            for _ in range(300):
                s = rng.uniform(0.3, 0.7) * ref.length; pm = ref.position([s])[0]
                if family == "blocked":
                    c = pm + rng.uniform(-0.01, 0.01, 3)
                else:
                    c = pm + rng.uniform(0.07, 0.16) * rand_unit()
                    if any(np.linalg.norm(c - k) < ref.blend_radius + 0.02 + 0.07 for k in ref.corners):
                        continue
                b = box_at(c); d = float((b.distance(C) - rob.sphere_radius).min())
                if (family == "blocked" and d < -0.01) or (family == "near" and 0.008 <= d <= 0.03):
                    if family == "blocked" and float((b.distance(C[:1]) - rob.sphere_radius).min()) < 0.03:
                        continue                                  # the start itself must be free
                    t.scene = Scene(boxes=[b]); clear = d; ok = True; break
            if not ok:
                continue
        note = {"needs_joint_velocity_ratio": round(rv, 3), "needs_joint_acceleration_ratio": round(ra, 3),
                "needs_joint_acceleration_ratio_speeding_up": round(gs * TOOL_ACC, 3),
                "closest_approach_m": None if not np.isfinite(clear) else round(clear, 4), "exact_path": why or "can be followed",
                "length_m": round(ref.length, 4)}
        return t, note
    raise RuntimeError(f"no {kind} {family} task found")


tasks = []
for kind, family, n in PLAN:
    for i in range(n):
        t, note = make(kind, family, i)
        d = t.to_dict(); d["demand"] = note; tasks.append(d)
        print(t.name, t.speed, note, flush=True)
out = {"robot_set": "ur5e_pillars", "tool_link": LINK, "seed": SEED, "generator": "scripts/sets/make_cartesian_problems.py", "tasks": tasks}
PROBLEMS.write_text(json.dumps(out, indent=1))
print("wrote", PROBLEMS, len(tasks))
