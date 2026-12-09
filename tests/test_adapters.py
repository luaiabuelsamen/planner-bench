"""The adapters added in v0.2, end to end on the two-link test robot (no GPU, no compiled robot module)."""
import os

import numpy as np
import pytest

from conftest import DATA
from planner_bench import gate
from planner_bench.config import load_setup
from planner_bench.planners import REGISTRY, get
from planner_bench.planners.industrial_planner import LIN, PTP, trapezoid
from planner_bench.scene import Scene
from planner_bench.traj import DT


@pytest.fixture
def setup():
    return load_setup(DATA / "setup.yaml")      # limits: velocity 2, acceleration 10, jerk 200


def test_every_registered_adapter_imports_its_class_lazily():
    assert {"straight-line", "ptp", "lin", "vamp", "ompl", "chomp", "pyroki", "curobo"} <= set(REGISTRY)
    for name in ("straight-line", "ptp", "lin"):
        assert get(name).label


def test_trapezoid_profile_known_answer():
    # 1 rad at 2 rad/s and 10 rad/s^2: 0.2 s up, 0.3 s cruise, 0.2 s down
    s, sd, sdd = trapezoid(1.0, 2.0, 10.0)
    assert (len(s) - 1) * DT == pytest.approx(0.7, abs=1.5 * DT)
    assert s[0] == 0 and s[-1] == pytest.approx(1.0, abs=1e-9) and sd.max() == pytest.approx(2.0) and np.abs(sdd).max() == pytest.approx(10.0)
    assert s[200] == pytest.approx(0.2) and s[500] == pytest.approx(0.8)
    # too short to reach the cruise speed: a triangle peaking at sqrt(length * a)
    s, sd, _ = trapezoid(0.1, 2.0, 10.0)
    assert sd.max() == pytest.approx(1.0, abs=0.01) and s[-1] == pytest.approx(0.1, abs=1e-9)


def test_ptp_is_synchronised_and_within_velocity_and_acceleration(setup):
    q = setup.queries[0]                         # free: [0, 0] -> [-1, 0.5]
    tr, _ = PTP(setup, {}).plan(q)
    r = gate.check(setup.robot, Scene(), tr, setup.limits, q.start, q.goal)
    qd, qdd, _ = gate.derivatives(tr)             # the profile's own velocity and acceleration
    v, a = np.asarray(setup.limits["velocity"]), np.asarray(setup.limits["acceleration"])
    assert (np.abs(qd) / v).max() <= 1 + 1e-9 and (np.abs(qdd) / a).max() <= 1 + 1e-9
    assert r["max_vel_ratio"] <= 1 + 1e-9 and r["max_acc_ratio"] <= 1 + 1e-9      # differenced positions: no higher
    # a trapezoid's acceleration jumps: the jerk limit is what it breaks, and (G3) it starts and stops with acceleration
    assert "jerk" in r["reasons"] and set(r["reasons"]) <= {"jerk", "start acceleration", "end acceleration"}
    moving = np.abs(tr.qd[:, 0]) > 1e-9
    np.testing.assert_allclose(tr.qd[moving, 1] / tr.qd[moving, 0], -0.5, atol=1e-9)   # both joints on one profile
    assert tr.duration == pytest.approx(1.0 / 2.0 + 2.0 / 10.0, abs=2 * DT)            # the 1 rad joint decides: d/v + v/a
    # Until decision 2 (2026-11-26) the gate took jerk from the profile's own acceleration, and one uniform slow-down
    # fixed it. Judged on positions, an acceleration jump's jerk falls only as 1/s^2 when the trajectory is played s
    # times slower, while the slow-down factor assumes 1/s^3 (cube root): one slow-down lowers it but does not pass.
    s = gate.slow_down_factor(r)
    from planner_bench.traj import slow_down
    r2 = gate.check(setup.robot, Scene(), slow_down(tr, s), setup.limits, q.start, q.goal)
    assert "jerk" in r2["reasons"] and 1 < r2["max_jerk_ratio"] < r["max_jerk_ratio"] / s ** 1.5
    # G3 (third review item 2): the gate searches for the smallest slow-down that passes instead, and finds one
    _, r3, _, _ = gate.judge(setup.robot, Scene(), tr, setup.limits, q.start, q.goal)
    assert r3["valid"] and r3["scale"] > s


def test_ptp_goes_through_the_wall(setup):
    q = setup.queries[1]
    tr, _ = PTP(setup, {}).plan(q)
    assert "collision" in gate.check(setup.robot, q.scene, tr, setup.limits, q.start, q.goal)["reasons"]


def test_lin_moves_the_tool_on_a_straight_line(tmp_path):
    import yaml
    d = yaml.safe_load((DATA / "setup.yaml").read_text())
    for k in ("urdf", "srdf"):
        d["robot"][k] = str((DATA / d["robot"][k]).resolve())
    d["robot"]["end_effector"] = "tool"
    d["queries"] = [{"name": "line", "start": [0.3, 1.2], "goal": [0.9, 0.9]}]
    (tmp_path / "s.yaml").write_text(yaml.safe_dump(d))
    s = load_setup(tmp_path / "s.yaml"); q = s.queries[0]
    P = LIN(s, {})
    # a planar two-joint arm cannot hold the tool's orientation on a line: LIN must say so, not return a bent path
    tr, info = P.plan(q)
    if tr is None:
        assert "singular" in info["status"] or "converge" in info["status"] or "limit" in info["status"]
        return
    x = s.robot.link_pose(tr.q, "tool")[:, :3, 3]
    a, b = x[0], x[-1]; u = (b - a) / np.linalg.norm(b - a)
    off = (x - a) - ((x - a) @ u)[:, None] * u
    assert np.linalg.norm(off, axis=1).max() < 1e-3


def test_lin_on_the_ur5e_follows_the_line_or_says_why():
    from planner_bench.cli import EXAMPLES
    s = load_setup(EXAMPLES["ur5e_cell"]); P = LIN(s, {})
    q = s.queries[0]
    tr, info = P.plan(q)
    assert tr is not None, info
    x = s.robot.link_pose(tr.q[::20], "tool0")[:, :3, 3]
    a, b = s.robot.link_pose(q.start[None], "tool0")[0, :3, 3], s.robot.link_pose(q.goal[None], "tool0")[0, :3, 3]
    u = (b - a) / np.linalg.norm(b - a)
    off = (x - a) - ((x - a) @ u)[:, None] * u
    assert np.linalg.norm(off, axis=1).max() < 1e-4             # the tool origin stays on the straight line
    np.testing.assert_allclose(x[-1], b, atol=1e-4)             # and reaches the goal's tool position
    qd, qdd, _ = gate.derivatives(tr)             # LIN's own profile is within the limits ...
    assert (np.abs(qd) / np.asarray(s.limits["velocity"])).max() <= 1.001 and (np.abs(qdd) / np.asarray(s.limits["acceleration"])).max() <= 1.01
    # ... but the gate judges its positions (decision 2), which differential IK leaves with a kink: more acceleration
    r = gate.check(s.robot, Scene(), tr, s.limits)
    assert r["max_vel_ratio"] <= 1.001 and r["max_acc_ratio"] >= (np.abs(qdd) / np.asarray(s.limits["acceleration"])).max()
    assert isinstance(info["same_configuration_as_goal"], bool)


def test_ompl_plans_around_the_wall_with_the_shared_numpy_model(tmp_path):
    pytest.importorskip("ompl")
    import yaml
    d = yaml.safe_load((DATA / "setup.yaml").read_text())
    for k in ("urdf", "srdf"):
        d["robot"][k] = str((DATA / d["robot"][k]).resolve())
    # the straight joint line from 0.8 to 2.4 rad sweeps the arm through the wall; the way round is the other way
    d["queries"] = [{"name": "around", "scene": "wall", "start": [0.8, 0.0], "goal": [2.4, 0.0]}]
    (tmp_path / "s.yaml").write_text(yaml.safe_dump(d))
    s = load_setup(tmp_path / "s.yaml"); q = s.queries[0]
    line, _ = get("straight-line")(s, {}).plan(q)
    assert "collision" in gate.check(s.robot, q.scene, line, s.limits, q.start, q.goal)["reasons"]
    P = get("ompl")(s, {"algorithm": "rrtconnect", "time_limit": 20, "checker": "numpy"})
    assert P.checker == "numpy" and P.seeded and not P.anytime
    tr, info = P.plan(q)
    assert tr is not None, info
    r = gate.check(s.robot, q.scene, tr, s.limits, q.start, q.goal)
    assert r["valid"], r
    assert info["checks"] > 0 and info["waypoints"] >= 3


def test_ompl_improving_planner_reports_cost_against_time(setup):
    pytest.importorskip("ompl")
    P = get("ompl")(setup, {"algorithm": "bitstar", "time_limit": 0.5, "checker": "numpy"})
    assert P.anytime
    tr, info = P.plan(setup.queries[0])
    assert tr is not None and info["cost_trace"]
    t, c = zip(*info["cost_trace"])
    assert list(t) == sorted(t) and min(c) >= np.hypot(1.0, 0.5) - 1e-6     # no path is shorter than the straight line
    assert all(b <= a + 1e-9 for a, b in zip(c, c[1:]))                      # the best cost never gets worse


def test_chomp_srdf_disables_exactly_the_unchecked_pairs(setup):
    from planner_bench.planners.chomp_planner import moveit_srdf, scene_lines, spline_timed
    srdf = moveit_srdf(setup)
    assert '<joint name="j1"/>' in srdf and '<joint name="j2"/>' in srdf
    assert 'link1="base" link2="l1"' in srdf and 'link1="l2" link2="tool"' in srdf
    assert 'link1="base" link2="l2"' not in srdf and 'link1="base" link2="tool"' not in srdf   # the two checked pairs
    assert scene_lines(setup.queries[1].scene) == ["box 0.0 1.5 0.1 0.0 0.0 0.0 1.0 0.6 0.1 0.6"]
    tr = spline_timed(np.linspace([0.0, 0.0], [-1.0, 0.5], 30), setup.limits)
    r = gate.check(setup.robot, Scene(), tr, setup.limits, np.zeros(2), np.array([-1.0, 0.5]))
    assert r["valid"], r


def test_chomp_plans_when_its_driver_is_built(setup):
    driver = os.environ.get("CHOMP_DRIVER")
    if not driver or not os.path.exists(driver):
        pytest.skip("CHOMP driver not built (scripts/build/build_chomp.sh)")
    P = get("chomp")(setup, {"driver": driver, "params": {"use_stochastic_descent": 0}})
    q = setup.queries[0]
    tr, info = P.plan(q)
    assert tr is not None, info
    assert gate.check(setup.robot, q.scene, tr, setup.limits, q.start, q.goal)["valid"]


def test_vamp_other_planners_when_vamp_is_installed():
    vamp = pytest.importorskip("vamp")
    from planner_bench.cli import EXAMPLES
    s = load_setup(EXAMPLES["panda_6"]); q = s.queries[2]
    for alg, improving in (("prm", False), ("fcit", True), ("aorrtc", True), ("grrtstar", True)):
        P = get("vamp")(s, {"algorithm": alg, "max_iterations": 2000})
        assert P.anytime == improving and P.label.startswith("VAMP ")
        P.reseed(0)
        tr, info = P.plan(q)
        assert tr is not None, (alg, info)
        assert np.abs(tr.q[0] - q.start).max() < 1e-6 and np.abs(tr.q[-1] - q.goal).max() < 1e-6
        if improving:
            trace = P.trace(q)
            assert trace and all(t > 0 and c > 0 for t, c in trace)


def test_spline_through_ends_on_the_last_knot_at_rest():
    """Whatever the duration, the last 1 kHz sample is the goal with zero velocity (it used to fall up to 1 ms short)."""
    import numpy as np
    from planner_bench.traj import spline_through
    q = np.array([[0.0, 0.0], [0.4, -0.2], [1.0, 0.5]])
    for T in (0.5, 0.50049, 0.5009, 1.23456):
        tr = spline_through(np.linspace(0, T, len(q)), q)
        assert np.allclose(tr.q[0], q[0]) and np.allclose(tr.q[-1], q[-1], atol=1e-12)
        assert np.abs(tr.qd[-1]).max() < 1e-9 and np.abs(tr.qd[0]).max() < 1e-9
        assert abs((len(tr.q) - 1) * 1e-3 - T) < 1e-3 and (len(tr.q) - 1) * 1e-3 >= T - 1e-9
