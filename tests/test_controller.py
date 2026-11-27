"""Controller track: known answers for the comparison of a commanded stream with a plan."""
import numpy as np

from planner_bench.tracks import controller as K
from planner_bench.traj import DT


def plan(T=2.0, dof=6, amp=0.5):
    """Rest to rest: q = amp * (1 - cos(pi t / T)) / 2 on every joint, scaled per joint."""
    t = np.arange(0, T + 1e-9, DT)
    return np.outer((1 - np.cos(np.pi * t / T)) / 2, amp * np.linspace(1.0, 0.5, dof))


def stream(q, delay=0.0, offset=0.0, tail=0.5, cycle=K.CYCLE_S):
    T = (len(q) - 1) * DT
    t = np.arange(0, T + delay + tail, cycle)
    return t, K.plan_at(q, t - delay) + offset


def test_a_stream_that_is_the_plan_has_no_deviation_latency_or_added_duration():
    q = plan(); t, s = stream(q)
    r = K.compare(q, t, s)
    assert r["dev_max_rad"] < 1e-12 and r["lag_s"] == 0 and abs(r["start_latency_s"]) <= K.CYCLE_S
    assert abs(r["added_duration_s"]) <= K.CYCLE_S and abs(r["cycle_s"] - 0.002) < 1e-12
    # the plan itself comes within SETTLE_RAD of its end (T / pi) * sqrt(4 * SETTLE_RAD / amp) = 0.0569 s before the end
    assert abs(r["settle_s"] - (2.0 - 2.0 / np.pi * np.sqrt(4 * K.SETTLE_RAD / 0.5))) <= K.CYCLE_S


def test_a_thirty_millisecond_delay_is_found_as_lag_latency_and_added_duration():
    q = plan(); t, s = stream(q, delay=0.03)
    r = K.compare(q, t, s); base = K.compare(q, *stream(q))
    assert abs(r["lag_s"] - 0.03) < 1e-9 and r["dev_max_lag_removed_rad"] < 1e-9
    assert abs(r["start_latency_s"] - base["start_latency_s"] - 0.03) <= K.CYCLE_S
    assert abs(r["added_duration_s"] - 0.03) <= K.CYCLE_S
    # the deviation of a pure delay is the plan's speed times the delay: peak speed amp * pi / (2 T)
    assert abs(r["dev_max_rad"] - 0.5 * np.pi / (2 * 2.0) * 0.03) < 1e-4


def test_a_constant_offset_is_a_deviation_not_a_lag():
    q = plan(); t, s = stream(q, offset=2e-3)
    r = K.compare(q, t, s)
    assert abs(r["dev_max_rad"] - 2e-3) < 1e-12 and abs(r["dev_rms_rad"] - 2e-3) < 1e-12 and r["lag_s"] <= 0.004
    assert r["added_duration_s"] is None, "it never comes within the settle tolerance of the plan's end"


def test_a_stream_that_stops_half_way_never_settles():
    q = plan(); t, s = stream(q)
    s = s.copy(); half = len(s) // 3; s[half:] = s[half]            # a protective stop: the commanded stream freezes
    r = K.compare(q, t, s)
    assert r["added_duration_s"] is None and r["end_error_rad"] > 0.1 and r["dev_max_rad"] > 0.1


def test_plan_at_holds_the_ends_and_interpolates():
    q = np.array([[0.0], [1.0], [3.0]])
    assert np.allclose(K.plan_at(q, [-1, 0, 0.0005, 0.001, 0.0015, 0.002, 5])[:, 0], [0, 0, 0.5, 1, 2, 3, 3])


def test_tool_deviation_of_a_one_joint_arm_is_radius_times_angle():
    """A 0.5 m arm turning about z: a 2 mrad joint offset is 1 mm at the tool (chord 2 r sin(a/2))."""
    tool = lambda q: 0.5 * np.stack([np.cos(q[:, 0]), np.sin(q[:, 0]), 0 * q[:, 0]], 1)
    q = plan(dof=1); t, s = stream(q, offset=2e-3)
    r = K.compare(q, t, s, tool=tool)
    assert abs(r["tool_dev_max_m"] - 2 * 0.5 * np.sin(1e-3)) < 1e-9


def test_the_subsample_is_the_registered_one():
    import pathlib
    root = pathlib.Path(__file__).resolve().parents[1]
    # the track rests on R9's UR5e trajectories (run T3); since run S2 (2026-11-26) deleted them, as registered, with
    # the model they were planned on, the subsample can no longer be rebuilt here: then this test cannot run
    stored = any(next((root / "runs" / K.P2P_SET / p).glob("*.npz"), None) is not None for p in K.P2P_PLANNERS)
    if not stored or not (root / "results" / "tracks" / "cartesian.json").exists():
        import pytest
        pytest.skip("the stored trajectories are not on this machine")
    items = K.subsample(root / "results", root / "runs")
    from collections import Counter
    c = Counter((t, p) for t, p, *_ in items)
    assert all(c[("point to point", p)] == K.P2P_EACH for p in K.P2P_PLANNERS)
    assert c[("tool path", "pilz")] == 6 and c[("tool path", "curobo")] == 2 and len(items) == 40 + 6 * 4 + 2


def test_a_delayed_stream_is_late_but_on_the_path():
    """The same path 30 ms late: a large deviation at the same time, none from the path as a curve."""
    q = plan(); t, s = stream(q, delay=0.03)
    r = K.compare(q, t, s)
    assert r["dev_max_rad"] > 0.01 and r["path_dev_max_rad"] < 1e-9


def test_polyline_distance_known_answers():
    V = np.array([[0.0, 0], [1, 0], [1, 1]])
    d = K.polyline_distance(np.array([[0.5, 0.2], [1.3, 0.5], [2.0, 2.0], [-1.0, 0.0], [0.9, 0.1]]), V)
    assert np.allclose(d, [0.2, 0.3, np.sqrt(2), 1.0, 0.1])


def test_torque_warnings_are_read_from_the_controllers_log():
    log = ("2026-11-24_18:18:20:66186 00:03:03:038 WARNING - Target torque level exceeds limit (Joint: 0) while executing program line -1 "
           "(script line 7). Target=188.907942 N*m. Limit=150.000000 N*m\n2026-11-24_18:18:21:1 00:03:03:250 INFO - something else\n"
           "2026-11-24_18:19:03:86508 00:03:21:982 WARNING - Target torque level exceeds limit (Joint: 1) while executing program line -1 "
           "(script line 7). Target=-191.200942 N*m. Limit=150.000000 N*m\n")
    w = K.torque_warnings(log)
    assert [(x[1], x[2], x[3]) for x in w] == [(0, 188.907942, 150.0), (1, -191.200942, 150.0)]
    assert abs((w[1][0] - w[0][0]) - (43 + 0.86508 - 0.66186)) < 1e-6
    import time
    assert time.gmtime(w[0][0])[:6] == (2026, 11, 24, 18, 18, 20)
