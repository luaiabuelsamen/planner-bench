"""Known-answer cases for every measure in metrics.py, on the two-link test robot (tool 2 m from the first axis)."""
import numpy as np
import pytest

from planner_bench import metrics as M
from planner_bench.power import parse
from planner_bench.scene import Box, Scene
from planner_bench.traj import DT, Trajectory, ruckig_through, spline_through

LIM = {"velocity": np.array([2.0, 2.0]), "acceleration": np.array([10.0, 10.0]), "jerk": np.array([200.0, 200.0])}
WALL = Scene(boxes=[Box(np.array([2.6, 0.0, 0.1]), np.array([0.1, 3.0, 1.0]))])   # its face is the plane x = 2.5


def quintic_line(a, b, T):
    t = np.arange(0, T + 1e-9, DT); tau = t / T
    u, u1, u2, _ = M._quintic(tau)
    d = (np.asarray(b, float) - a)[None]
    return Trajectory(a + u[:, None] * d, u1[:, None] * d / T, u2[:, None] * d / T ** 2)


def test_path_lengths_of_a_one_radian_turn(two_link):
    q = np.linspace([0.0, 0.0], [1.0, 0.0], 500)
    r = M.path_lengths(two_link, q, "tool")
    assert r["joint_length_rad"] == pytest.approx(1.0) and r["straight_rad"] == pytest.approx(1.0)
    assert r["cartesian_length_m"] == pytest.approx(2.0, rel=1e-4)             # an arc of radius 2 m over 1 rad
    assert r["cartesian_straight_m"] == pytest.approx(4 * np.sin(0.5), rel=1e-9)  # its chord


def test_waiting_at_a_waypoint_adds_no_length(two_link):
    q = np.linspace([0.0, 0.0], [1.0, 0.0], 100)
    held = np.concatenate([q[:50], np.repeat(q[49:50], 200, axis=0), q[50:]])
    assert M.path_lengths(two_link, held)["joint_length_rad"] == pytest.approx(1.0)
    assert len(M.polyline(held)) == 100


def test_a_detour_is_longer_than_the_straight_line(two_link):
    q = np.concatenate([np.linspace([0.0, 0.0], [1.0, 1.0], 50), np.linspace([1.0, 1.0], [2.0, 0.0], 50)])
    r = M.path_lengths(two_link, q)
    assert r["joint_length_rad"] == pytest.approx(2 * np.sqrt(2)) and r["straight_rad"] == pytest.approx(2.0)


def test_clearance_at_a_standstill_and_over_a_quarter_turn(two_link):
    still = M.clearance(two_link, WALL, np.zeros((3, 2)))
    assert still["clearance_min_m"] == pytest.approx(0.48) and still["clearance_mean_m"] == pytest.approx(0.48)  # tool sphere, r 0.02, at x = 2
    q = np.linspace([0.0, 0.0], [np.pi / 2, 0.0], 2000)
    r = M.clearance(two_link, WALL, q)
    th = np.linspace(0, np.pi / 2, 200001); c = np.cos(th)
    expected = np.minimum.reduce([2.48 - 2 * c, 2.4 - 1.5 * c, 2.4 - 0.5 * c]).mean()   # tool, l2 and l1 spheres
    assert r["clearance_min_m"] == pytest.approx(0.48, abs=1e-6)
    assert r["clearance_mean_m"] == pytest.approx(expected, abs=2e-4)


def test_clearance_ignores_spheres_no_joint_moves(two_link):
    assert M.moving_spheres(two_link).tolist() == [False, True, True, True]
    near_base = Scene(boxes=[Box(np.array([0.0, -0.2, 0.0]), np.array([0.05, 0.109, 0.05]))])   # 1 mm from the base sphere
    r = M.clearance(two_link, near_base, np.linspace([0.0, 0.0], [1.0, 0.0], 100))
    assert r["clearance_min_m"] > 0.05
    assert M.clearance(two_link, Scene(), np.zeros((2, 2)))["clearance_min_m"] is None


def test_common_time_law_on_a_straight_line_is_minimum_jerk():
    d = np.array([-1.0, 0.5]); q = np.linspace([0.0, 0.0], d, 300)
    r = M.common_timing(q, LIM)
    assert r["jerk_dimensionless"] == pytest.approx(720.0, rel=1e-3)
    # quintic peaks: velocity 1.875 d/T, acceleration 5.7735 d/T^2, jerk 60 d/T^3; here the first joint decides
    T = max(1.875 / 2.0, np.sqrt(5.7735 / 10.0), np.cbrt(60 / 200.0))
    assert r["common_duration_s"] == pytest.approx(T, rel=1e-3)
    assert r["common_jerk_peak"] == pytest.approx(60 / T ** 3, rel=1e-3)
    assert r["common_jerk_int_sq"] == pytest.approx(720 * (d @ d) / T ** 5, rel=1e-3)


def test_common_time_law_does_not_depend_on_the_planners_own_timing():
    a, b = np.array([0.0, 0.0]), np.array([-1.0, 0.5])
    fast, slow = ruckig_through([a, b], *LIM.values()), quintic_line(a, b, 5.0)
    r1, r2 = M.common_timing(fast.q, LIM), M.common_timing(slow.q, LIM)
    for k in r1:
        assert r1[k] == pytest.approx(r2[k], rel=1e-3)


def test_a_corner_raises_the_dimensionless_jerk():
    line = np.linspace([0.0, 0.0], [2.0, 0.0], 400)
    corner = np.concatenate([np.linspace([0.0, 0.0], [1.0, 1.0], 200), np.linspace([1.0, 1.0], [2.0, 0.0], 200)])
    assert M.common_timing(corner, LIM)["jerk_dimensionless"] > 2 * M.common_timing(line, LIM)["jerk_dimensionless"]
    assert M.common_timing(corner, LIM)["common_duration_s"] > M.common_timing(line, LIM)["common_duration_s"]


def test_executed_jerk_of_a_quintic_line():
    d = np.array([-1.0, 0.5]); T = 2.0
    r = M.executed_jerk(quintic_line(np.zeros(2), d, T))
    assert r["jerk_int_sq"] == pytest.approx(720 * (d @ d) / T ** 5, rel=5e-3)
    assert r["jerk_peak"] == pytest.approx(60 / T ** 3, rel=5e-3)


def test_recheck_passes_a_valid_trajectory(two_link):
    tr = ruckig_through([np.zeros(2), np.array([-1.0, 0.5])], *LIM.values())
    r = M.recheck(two_link, Scene(), tr, LIM)
    assert r["violations"] == [] and r["upsample"] == 2      # 2 rad/s at 1 kHz moves 2 mrad per sample: one point between
    assert r["checked_configurations"] == 2 * (len(tr.q) - 1) + 1
    assert r["max_vel_ratio"] <= 1.0 + 1e-6 and r["max_jerk_ratio"] <= 1.0 + 1e-6


def test_recheck_counts_violations_by_type(two_link, tmp_path):
    wall = Scene(boxes=[Box(np.array([0.0, 1.5, 0.1]), np.array([0.3, 0.05, 0.3]))])
    through = M.recheck(two_link, wall, ruckig_through([np.zeros(2), np.array([3.0, 0.0])], *LIM.values()), LIM)
    assert through["violations"] == ["collision"] and through["collision"] > 100 and through["max_penetration_m"] > 0.05
    fast = M.recheck(two_link, Scene(), spline_through(np.linspace(0, 0.3, 7), np.linspace([0.0, 0.0], [-1.0, 0.5], 7)), LIM)
    assert {"velocity", "acceleration", "jerk"} <= set(fast["violations"]) and "collision" not in fast["violations"]
    out = M.recheck(two_link, Scene(), ruckig_through([np.zeros(2), np.array([3.5, 0.0])], *LIM.values()), LIM)
    assert out["violations"] == ["joint_limit"]
    from conftest import DATA
    from planner_bench.robot import load_robot
    (tmp_path / "wide.urdf").write_text((DATA / "two_link.urdf").read_text().replace('upper="3"', 'upper="3.2"'))
    wide = load_robot(tmp_path / "wide.urdf", DATA / "two_link.srdf")
    folded = M.recheck(wide, Scene(), ruckig_through([np.zeros(2), np.array([0.0, np.pi])], *LIM.values()), LIM)
    assert folded["violations"] == ["self_collision"]       # folded flat, the tool sits 0.1 m above the base: spheres 0.09 + 0.02


def test_recheck_uses_positions_only(two_link):
    """Derivatives a planner reports are not trusted: a trajectory that claims zero velocity is still caught."""
    tr = spline_through(np.linspace(0, 0.3, 7), np.linspace([0.0, 0.0], [-1.0, 0.5], 7))
    lying = Trajectory(tr.q, np.zeros_like(tr.q), np.zeros_like(tr.q))
    assert "velocity" in M.recheck(two_link, Scene(), lying, LIM)["violations"]


def test_recheck_tolerates_single_precision_positions(two_link):
    tr = ruckig_through([np.zeros(2), np.array([-1.0, 0.5])], *LIM.values())
    r = M.recheck(two_link, Scene(), Trajectory(tr.q.astype(np.float32).astype(float)), LIM)
    assert r["violations"] == []


def test_success_against_budget():
    r = {x["budget_s"]: x["solved_share"] for x in M.success_vs_budget([0.005, 0.5, 20.0], 4)}
    assert r[0.003] == 0.0 and r[0.01] == 0.25 and r[1.0] == 0.5 and r[30.0] == 0.75


def test_repeatability():
    a = np.linspace([0.0, 0.0], [1.0, 0.0], 50); b = a + np.array([0.0, 0.1])
    same = M.repeatability([1.0, 1.0, 1.0], [1.0, 1.0, 1.0], [a, a, a])
    assert same["path_dispersion_rad"] == 0.0 and same["time_s"]["cv"] == 0.0 and same["length_rad"]["iqr"] == 0.0
    two = M.repeatability([1.0, 3.0], [1.0, 1.0], [a, b])
    assert two["path_dispersion_rad"] == pytest.approx(0.1) and two["path_dispersion_rel"] == pytest.approx(0.1)
    assert two["time_s"]["cv"] == pytest.approx(np.sqrt(2) / 2) and two["time_s"]["median"] == 2.0
    assert M.repeatability([1.0], [1.0], [a])["path_dispersion_rad"] is None
    assert M.path_distance(a, a[::7]) == pytest.approx(0.0, abs=1e-12)   # sampling density does not matter


def test_cost_at():
    trace = [(0.1, 5.0), (0.4, 4.0), (0.9, 3.5)]
    assert M.cost_at(trace, 0.05) is None and M.cost_at(trace, 0.1) == 5.0 and M.cost_at(trace, 0.5) == 4.0 and M.cost_at(trace, 9) == 3.5


def test_energy_per_plan_and_when_it_is_not_trusted():
    idle = [(t, 10.0) for t in np.arange(0, 3, 0.1)]
    busy = [(t, 15.0) for t in np.arange(5.05, 9, 0.1)]
    e = M.energy(idle + busy, [(5.0, 9.0)], 10.0, 0.1, 8)
    assert e["reliable"] and e["power_samples"] == 40
    assert e["gross_j_per_plan"] == pytest.approx(15 * 4 / 8) and e["net_j_per_plan"] == pytest.approx(5 * 4 / 8)
    few = M.energy(idle + busy, [(5.0, 5.3)], 10.0, 0.1, 8)
    assert not few["reliable"] and "power samples" in few["why_not"]
    noisy = M.energy(idle + busy, [(5.0, 9.0)], 10.0, 2.0, 8)
    assert not noisy["reliable"] and "idle" in noisy["why_not"]
    assert M.energy([], [(0, 1)], None, None, 3)["gross_j_per_plan"] is None


def test_tegrastats_line():
    line = ("11-23-2026 13:54:51 RAM 5180/15656MB (lfb 68x4MB) SWAP 1148/7828MB (cached 0MB) CPU [0%@1190,1%@1190] "
            "GR3D_FREQ 37% cv0@47.625C VDD_IN 5362mW/5362mW VDD_CPU_GPU_CV 766mW/766mW VDD_SOC 1532mW/1532mW")
    assert parse(line) == (5.362, 5180, 37) and parse("nothing") == (None, None, None)


def test_results_carry_the_measures_and_the_best_known_length(tmp_path):
    from conftest import DATA
    from planner_bench import runner
    res = runner.run(DATA / "setup.yaml", ["straight-line"], tmp_path, quiet=True, seeds=2)
    p = res["planners"]["straight-line"]
    assert len(p["records"]) == 4 and [r["seed"] for r in p["records"]] == [0, 1, 0, 1]
    free = [r for r in p["records"] if r["query"] == "free"]
    m = free[0]["metrics"]
    assert m["joint_length_rad"] == pytest.approx(np.hypot(1.0, 0.5)) and m["length_ratio_best"] == pytest.approx(1.0)
    assert m["jerk_dimensionless"] == pytest.approx(720, rel=1e-3) and m["recheck"]["violations"] == []
    assert res["best_known"]["free"]["planner"] == "straight-line" and "through_wall" not in res["best_known"]
    wall = next(r for r in p["records"] if r["query"] == "through_wall")
    assert "collision" in wall["metrics"]["recheck"]["violations"] and wall["metrics"]["clearance_min_m"] < 0
    assert p["repeat"]["free"]["runs"] == 2 and p["repeat"]["free"]["path_dispersion_rad"] == pytest.approx(0.0, abs=1e-9)
    assert p["board"]["peak_rss_mb"] > 10 and "reliable" in p["board"]["energy"]
    assert res["scenes"]["wall"]["obstacles"] == 1


def test_recheck_windows_see_a_velocity_step_shrink_with_the_window():
    """Positions that are linear between knots 50 ms apart: a velocity step of 0.1 rad/s at a knot is 0.1 / (w/2) of
    acceleration over a w ms window, whatever the true motion was."""
    from planner_bench.metrics import recheck_windows
    t = np.arange(0, 0.2 + 1e-9, 1e-3); v = np.where(t < 0.1, 0.5, 0.6)
    q = (np.concatenate([[0], np.cumsum(v[:-1]) * 1e-3]))[:, None]
    w = recheck_windows(q, {"acceleration": np.array([1.0])})
    for ms in (2, 4, 10, 20, 50, 100):
        assert abs(w[str(ms)] - 0.1 / (ms / 2 * 1e-3)) < 1e-6, ms
    assert recheck_windows(q[:30], {"acceleration": np.array([1.0])})["100"] is None
