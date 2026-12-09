"""Cartesian track: known answers for every measure, on synthetic tool paths, and the baseline on real tasks."""
import numpy as np
import pytest

from planner_bench.tracks import cartesian as C
from planner_bench.traj import DT

I3 = np.eye(3)


def line_ref(L=0.4):
    return C.Reference("line", [0, 0, 0], I3, [[L, 0, 0]])


def at_speed(ref, v, n_extra=0):
    """Tool positions moving along ref at constant speed v, at 1 kHz."""
    s = np.arange(0, ref.length + 1e-12, v * DT)
    return ref.position(s), s


def rots(n, R=I3):
    return np.broadcast_to(R, (n, 3, 3))


def test_on_the_line_at_the_commanded_speed_every_deviation_is_zero():
    ref = line_ref(); P, _ = at_speed(ref, 0.1)
    m = C.path_measures(ref, P, rots(len(P)), 0.1)
    assert m["path_dev_max_m"] < 1e-12 and m["ori_dev_max_rad"] < 1e-7
    assert abs(m["speed_accuracy"]) < 1e-9 and m["speed_fluctuation"] < 1e-9 and m["corners"] == []


def test_a_two_millimetre_sine_off_the_line_reads_two_millimetres():
    ref = line_ref(); P, s = at_speed(ref, 0.1); P = P.copy()
    P[:, 1] = 2e-3 * np.sin(2 * np.pi * s / 0.1)                 # four whole periods
    m = C.path_measures(ref, P, rots(len(P)), 0.1)
    assert abs(m["path_dev_max_m"] - 2e-3) < 1e-6 and abs(m["path_dev_rms_m"] - 2e-3 / np.sqrt(2)) < 2e-5


def test_orientation_deviation_is_the_angle_to_the_commanded_orientation():
    from planner_bench.planners.industrial_planner import _rot
    R_end = _rot(np.deg2rad(30) * np.array([0, 0, 1.0]))
    ref = C.Reference("line", [0, 0, 0], I3, [[0.4, 0, 0]], R_end)
    P, s = at_speed(ref, 0.1)
    exact = ref.rotation(s)
    assert C.path_measures(ref, P, exact, 0.1)["ori_dev_max_rad"] < 1e-7
    tilted = np.array([_rot(np.deg2rad(1.0) * np.array([1.0, 0, 0])) @ R for R in exact])
    m = C.path_measures(ref, P, tilted, 0.1)
    assert abs(np.rad2deg(m["ori_dev_max_rad"]) - 1.0) < 1e-6 and abs(np.rad2deg(m["ori_dev_rms_rad"]) - 1.0) < 1e-6


def test_speed_accuracy_and_fluctuation():
    ref = line_ref()
    P, _ = at_speed(ref, 0.09)                                   # 10% slow everywhere
    m = C.path_measures(ref, P, rots(len(P)), 0.1)
    assert abs(m["speed_accuracy"] + 0.10) < 1e-6 and m["speed_fluctuation"] < 1e-6
    # speed 0.1 * (1 + 0.05 sin): fluctuation 10% of the commanded speed, mean on target
    t = np.arange(0, 4.0, DT); s = 0.1 * (t - 0.05 / (2 * np.pi * 5) * (np.cos(2 * np.pi * 5 * t) - 1))
    P = ref.position(s); m = C.path_measures(ref, P, rots(len(P)), 0.1)
    assert abs(m["speed_fluctuation"] - 0.10) < 2e-3 and abs(m["speed_accuracy"]) < 2e-3


def test_points_one_millimetre_outside_an_arc_read_one_millimetre():
    ref = C.Reference("arc", [0.1, 0, 0], I3, [[0, 0.1, 0], [-0.1, 0, 0]])     # half circle about the origin, radius 0.1
    assert abs(ref.radius - 0.1) < 1e-12 and abs(ref.length - np.pi * 0.1) < 1e-12 and np.allclose(ref.center, 0)
    th = np.linspace(0, np.pi, 2000); P = 0.101 * np.stack([np.cos(th), np.sin(th), 0 * th], 1)
    d, s = ref.project(P)
    assert np.allclose(d, 1e-3, atol=1e-9) and np.allclose(s, 0.1 * th, atol=1e-9)
    d, s = ref.project(np.array([[0.1, -0.02, 0.0], [-0.1, -0.02, 0.0]]))       # beyond either end: the nearer end
    assert np.allclose(d, 0.02, atol=1e-4) and np.allclose(s, [0, ref.length], atol=1e-9)


def fillet(theta, d, r, v=0.1, leg=0.2):
    """A sequence with one corner of interior angle theta at the origin and a commanded blend radius r, and a planned
    path that rounds it with a circular fillet tangent to both legs at distance d from the corner."""
    A = np.array([-leg, 0, 0.0]); Cn = np.zeros(3); B = leg * np.array([-np.cos(theta), np.sin(theta), 0.0])
    ref = C.Reference("sequence", A, I3, [Cn, B], blend_radius=r)
    rho = d * np.tan(theta / 2)
    e1 = np.array([1.0, 0, 0]); e2 = (B - Cn) / leg
    bis = (-e1 + e2) / np.linalg.norm(-e1 + e2); centre = bis * rho / np.sin(theta / 2)
    t1, t2 = -d * e1, d * e2
    a1 = np.arctan2(*(t1 - centre)[[1, 0]]); a2 = np.arctan2(*(t2 - centre)[[1, 0]])
    da = (a2 - a1 + np.pi) % (2 * np.pi) - np.pi
    arc = centre + rho * np.stack([np.cos(a1 + np.linspace(0, da, 4000)), np.sin(a1 + np.linspace(0, da, 4000)), np.zeros(4000)], 1)
    P = np.concatenate([np.linspace(A, t1, 4000), arc, np.linspace(t2, B, 4000)])
    return ref, P, rho


@pytest.mark.parametrize("deg", [60, 90, 120])
def test_round_off_of_a_circular_fillet(deg):
    theta = np.deg2rad(deg); ref, P, rho = fillet(theta, d=0.02, r=0.03)
    m = C.path_measures(ref, P, rots(len(P)), 0.1)
    c = m["corners"][0]
    assert abs(c["round_off_m"] - rho * (1 / np.sin(theta / 2) - 1)) < 1e-5      # centre to corner minus the radius
    assert c["overshoot_m"] < 1e-9
    assert m["path_dev_max_m"] < 1e-9, "inside the blend sphere leaving the legs is allowed"


def test_a_fillet_wider_than_the_blend_radius_counts_as_path_deviation():
    ref, P, _ = fillet(np.deg2rad(90), d=0.05, r=0.03)          # leaves the leg 50 mm before the corner, 30 mm allowed
    assert C.path_measures(ref, P, rots(len(P)), 0.1)["path_dev_max_m"] > 1e-3


def test_overshoot_past_a_right_angle_corner():
    """Along +x to the corner, 3 mm further, back to the corner, then along +y: 3 mm beyond the second leg."""
    A, Cn, B = np.array([-0.2, 0, 0.0]), np.zeros(3), np.array([0, 0.2, 0.0])
    ref = C.Reference("sequence", A, I3, [Cn, B], blend_radius=0.01)
    P = np.concatenate([np.linspace(A, [0.003, 0, 0], 3000), np.linspace([0.003, 0, 0], [0.003, 0.05, 0], 800), np.linspace([0.003, 0.05, 0], [0, 0.06, 0], 200),
                        np.linspace([0, 0.06, 0], B, 2000)])
    c = C.path_measures(ref, P, rots(len(P)), 0.1)["corners"][0]
    assert abs(c["overshoot_m"] - 3e-3) < 1e-6 and c["round_off_m"] < 1e-4


def test_stopping_at_a_corner_shows_as_corner_speed_zero_and_fluctuation():
    A, Cn, B = np.array([-0.2, 0, 0.0]), np.zeros(3), np.array([0, 0.2, 0.0])
    ref = C.Reference("sequence", A, I3, [Cn, B], blend_radius=0.02)
    from planner_bench.planners.industrial_planner import trapezoid
    s, _, _ = trapezoid(0.2, 0.1, 1.0)
    P = np.concatenate([A + np.outer(s, [1, 0, 0]), Cn + np.outer(s, [0, 1, 0])])
    m = C.path_measures(ref, P, rots(len(P)), 0.1)
    assert m["corners"][0]["corner_speed_ratio"] < 0.02 and m["corners"][0]["round_off_m"] < 1e-9
    assert m["speed_fluctuation"] > 0.95 and m["path_dev_max_m"] < 1e-12


def test_quintic_hermite_reproduces_a_quintic():
    c = np.array([0.3, -0.2, 0.5, 0.1, -0.4, 0.25]); t = np.array([0.0, 0.1, 0.25, 0.4])
    f = lambda x, k=0: np.polynomial.polynomial.polyval(x, np.polynomial.polynomial.polyder(c, k) if k else c)
    tr = C.hermite5(t, f(t)[:, None], f(t, 1)[:, None], f(t, 2)[:, None])
    ts = np.arange(len(tr.q)) * DT
    assert np.allclose(tr.q[:, 0], f(ts), atol=1e-12) and np.allclose(tr.qd[:, 0], f(ts, 1), atol=1e-10) and np.allclose(tr.qdd[:, 0], f(ts, 2), atol=1e-8)


# ---- the problems file and the baseline on it
@pytest.fixture(scope="module")
def track():
    meta, tasks = C.load_tasks()
    return meta, tasks, C.track_setup(meta)


def test_problems_file_has_the_registered_mix(track):
    meta, tasks, _ = track
    count = lambda **kw: sum(all(getattr(t, k) == v for k, v in kw.items()) for t in tasks)
    for kind in ("line", "arc", "sequence"):
        assert count(kind=kind, family="free") == 6 and count(kind=kind, family="near") == 4
    assert count(expect="too_fast") == count(expect="blocked") == count(expect="unreachable") == 4
    for t, d in zip(tasks, meta["tasks"]):
        if t.expect == "feasible":
            assert d["demand"]["needs_joint_velocity_ratio"] <= 0.5 and d["demand"]["needs_joint_acceleration_ratio"] <= 0.5
            assert d["demand"]["needs_joint_acceleration_ratio_speeding_up"] <= 0.5
            assert (t.family == "near") == bool(t.scene.shapes)
        if t.expect == "too_fast":
            assert d["demand"]["needs_joint_velocity_ratio"] >= 1.5
        if t.kind == "sequence":
            assert t.blend_radius > 0


def test_baseline_holds_a_free_line_and_warns_when_it_slows(track):
    from planner_bench.tracks.cartesian.planners import Baseline
    meta, tasks, setup = track; B = Baseline(setup)
    t = next(t for t in tasks if t.kind == "line" and t.family == "free")
    tr, info = B.plan(t); j = C.judge(t, setup.robot, meta["tool_link"], setup.limits, tr, info)
    assert j["measures"]["path_dev_max_m"] < 1e-4 and abs(j["measures"]["speed_accuracy"]) < 0.01
    # G3 (CHANGELOG 0.7.0): path and speed are held, but its trapezoid stops with more than a quarter of the UR5e's
    # acceleration limit left (and starts with as much), which the rest condition fails on a robot without a judged
    # jerk limit. Up to v0.6: "held".
    assert j["violations"] == ["start acceleration", "end acceleration"] and j["outcome"] == "silent"
    t = next(t for t in tasks if t.expect == "too_fast" and t.kind == "line")
    tr, info = B.plan(t)
    assert tr is not None and "slowed" in info["warning"]
    j = C.judge(t, setup.robot, meta["tool_link"], setup.limits, tr, info)
    assert "speed" in j["violations"] and j["measures"]["path_dev_max_m"] < 1e-4
    # G3 (CHANGELOG 0.7.0): its trapezoid in path length stops with the acceleration it braked at, which the rest
    # condition now fails, so its warning (about speed) no longer covers everything wrong with it. Up to v0.6: "warned".
    assert {"start acceleration", "end acceleration"} <= set(j["violations"]) and j["outcome"] == "silent"


def test_baseline_refuses_an_unreachable_path_and_runs_into_a_blocking_box(track):
    from planner_bench.tracks.cartesian.planners import Baseline
    meta, tasks, setup = track; B = Baseline(setup)
    t = next(t for t in tasks if t.expect == "unreachable")
    tr, info = B.plan(t)
    assert tr is None and C.judge(t, setup.robot, meta["tool_link"], setup.limits, tr, info)["outcome"] == "refused"
    t = next(t for t in tasks if t.expect == "blocked" and t.kind == "line")
    tr, info = B.plan(t)
    assert "collision" in C.judge(t, setup.robot, meta["tool_link"], setup.limits, tr, info)["violations"]


def test_a_warning_only_excuses_the_fault_it_names(track):
    from planner_bench.tracks.cartesian.planners import Baseline
    meta, tasks, setup = track; B = Baseline(setup)
    t = next(t for t in tasks if t.name == "sequence_blocked_0")
    tr, info = B.plan(t); j = C.judge(t, setup.robot, meta["tool_link"], setup.limits, tr, info)
    assert info["warning_covers"] == ["speed"] and "collision" in j["counted"] and j["outcome"] == "silent"


def test_the_withdrawn_problems_are_the_too_fast_ones_whose_fast_section_is_outside_the_middle_half(track):
    from scipy.interpolate import CubicSpline
    from planner_bench.tracks.cartesian.planners import exact_joint_path
    meta, tasks, setup = track
    for t in tasks:
        if t.expect != "too_fast":
            continue
        legs, why = exact_joint_path(setup, t, meta["tool_link"]); ref = t.reference(setup.robot, meta["tool_link"])
        s = np.concatenate([l[0] for l in legs]); Q = np.concatenate([l[1] for l in legs]); s, i = np.unique(s, return_index=True)
        g1 = CubicSpline(s, Q[i], axis=0)(s, 1); mid = (s >= C.MIDDLE[0] * ref.length) & (s <= C.MIDDLE[1] * ref.length)
        needs = float((np.abs(g1[mid]) * t.speed / setup.limits["velocity"]).max())
        assert (needs < 1.0) == (t.name in C.WITHDRAWN), (t.name, needs)


def test_tally_leaves_out_withdrawn_problems_and_speed_problems_for_entries_without_a_speed_input():
    recs = [{"expect": "feasible", "kind": "line", "outcome": "held"}, {"expect": "withdrawn", "kind": "arc", "outcome": "held"},
            {"expect": "too_fast", "kind": "line", "outcome": "held"}, {"expect": "blocked", "kind": "line", "outcome": "refused"}]
    assert C.tally({"speed_input": True, "records": recs}, "cannot") == {"held": 1, "refused": 1, "warned": 0, "silent": 0, "not supported": 0}
    assert C.tally({"speed_input": False, "records": recs}, "cannot")["held"] == 0
    assert C.tally({"speed_input": False, "records": recs}, "feasible")["held"] == 1
