import pytest
import numpy as np

from planner_bench import gate
from planner_bench.scene import Box, Scene
from planner_bench.traj import DT, Trajectory, ruckig_through, slow_down, spline_through

LIM = {"velocity": np.array([2.0, 2.0]), "acceleration": np.array([10.0, 10.0]), "jerk": np.array([200.0, 200.0])}
S, G = np.array([0.0, 0.0]), np.array([-1.0, 0.5])


def test_ruckig_line_passes(two_link):
    tr = ruckig_through([S, G], *LIM.values())
    r = gate.check(two_link, Scene(), tr, LIM, S, G)
    assert r["valid"], r
    assert r["max_jerk_ratio"] <= 1.0 + 1e-6 and r["n_samples"] == len(tr.q)


def test_too_fast_fails_on_limits_and_slow_down_fixes_it(two_link):
    t = np.linspace(0, 0.3, 7); q = np.linspace(S, G, 7)
    tr = spline_through(t, q)
    r1 = gate.check(two_link, Scene(), tr, LIM, S, G)
    assert not r1["valid"] and set(r1["reasons"]) <= gate.LIMIT_REASONS | gate.END_ACC_REASONS   # G3: a too-fast stop reads as accelerating
    s, _ = gate.slow_down_search(tr, LIM); assert s > 1                 # G3: a bisection, not the one-shot factor
    r2 = gate.check(two_link, Scene(), slow_down(tr, s), LIM, S, G)
    assert r2["valid"], r2
    assert abs(slow_down(tr, s).duration - s * tr.duration) < 2 * DT
    _, j2, ex, _ = gate.judge(two_link, Scene(), tr, LIM, S, G)
    assert j2["valid"] and j2["scale"] == s and len(ex.q) == len(slow_down(tr, s).q)


def test_collision_is_not_fixed_by_slowing_down(two_link):
    wall = Scene(boxes=[Box(np.array([0.0, 1.5, 0.1]), np.array([0.3, 0.05, 0.3]))])
    goal = np.array([3.0, 0.0])
    r = gate.check(two_link, wall, ruckig_through([S, goal], *LIM.values()), LIM, S, goal)
    assert "collision" in r["reasons"] and gate.slow_down_factor(r) is None


def test_wrong_end_and_bounds(two_link):
    tr = ruckig_through([S, G], *LIM.values())
    r = gate.check(two_link, Scene(), tr, LIM, S, G + 0.01)
    assert "goal" in r["reasons"]
    out = ruckig_through([S, np.array([3.5, 0.0])], *LIM.values())
    assert "joint limits" in gate.check(two_link, Scene(), out, LIM)["reasons"]


def test_not_at_rest(two_link):
    t = np.arange(0, 1.0, DT)[:, None]
    tr = Trajectory(np.hstack([0.5 * t, 0 * t]))
    assert "not at rest" in gate.check(two_link, Scene(), tr, LIM)["reasons"]


def test_slow_down_scales_derivatives():
    t = np.arange(0, 1.0 + 1e-9, DT); q = np.sin(t)[:, None]
    tr = Trajectory(q, np.cos(t)[:, None], -np.sin(t)[:, None])
    tr2 = slow_down(tr, 2.0)
    t2 = np.arange(len(tr2.q)) * DT
    np.testing.assert_allclose(tr2.q[:, 0], np.sin(t2 / 2), atol=1e-6)
    np.testing.assert_allclose(tr2.qd[:, 0], np.cos(t2 / 2) / 2, atol=1e-6)


def test_ruckig_segments_stay_on_the_straight_line_when_joints_have_different_limits():
    """Regression: with Ruckig's own phase synchronisation, the Panda's unequal limits bent segments by up to 0.06 rad."""
    v = np.array([2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61])
    a = np.array([15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0]); j = np.array([7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0])
    rng = np.random.default_rng(0)
    for _ in range(20):
        P = rng.uniform(-2.5, 2.5, (4, 7))
        tr = ruckig_through(P, v, a, j)
        k = 0
        for x in tr.q:                                   # every sample lies on the current or the next segment
            def off(i):
                d = P[i + 1] - P[i]; u = d / np.linalg.norm(d); w = x - P[i]
                s = w @ u
                return np.linalg.norm(w - s * u) if -1e-9 <= s <= np.linalg.norm(d) + 1e-9 else np.inf
            if off(k) > 1e-9 and k < 2:
                k += 1
            assert off(k) < 1e-9
        assert np.abs(tr.q[0] - P[0]).max() < 1e-12 and np.abs(tr.q[-1] - P[-1]).max() < 1e-9
        assert (np.abs(tr.qd) <= v * (1 + 1e-9)).all() and (np.abs(tr.qdd) <= a * (1 + 1e-9)).all()
        assert np.abs(np.diff(tr.qdd, axis=0) / DT).max(axis=0).max() <= (j * (1 + 1e-6)).max()
        assert (np.abs(np.diff(tr.qdd, axis=0) / DT) <= j * (1 + 1e-6)).all()


def _resting(two_link, depth):
    """The robot at rest at S, and a small sphere that its outermost sphere enters by `depth` metres."""
    from planner_bench.scene import Sphere
    q = np.repeat(S[None], 50, axis=0); tr = Trajectory(q, np.zeros_like(q), np.zeros_like(q))   # 5 samples up to v0.6: too short since item 7a
    c = two_link.spheres(S[None])[0]; r = two_link.sphere_radius; i = int(np.argmax(c[:, 0] + r))
    return tr, Scene(spheres=[Sphere(c[i] + np.array([r[i] + 0.01 - depth, 0.0, 0.0]), 0.01)])


def test_a_graze_is_reported_with_its_depth_and_judged_at_both_tolerances(two_link):
    for depth, passes_at_tolerance in ((0.5e-4, True), (2e-4, False)):
        tr, scene = _resting(two_link, depth)
        r = gate.check(two_link, scene, tr, LIM, S, S)
        assert not r["valid"] and r["reasons"] == ["collision"], "zero tolerance rejects any penetration"
        assert abs(r["penetration_m"] - depth) < 1e-9
        assert r["valid_tol"] is passes_at_tolerance
        assert r["reasons_tol"] == ([] if passes_at_tolerance else ["collision"])


def test_the_tolerance_is_only_about_penetration(two_link):
    tr, scene = _resting(two_link, -0.01)                    # clear of the obstacle by 1 cm
    r = gate.check(two_link, scene, tr, LIM, S, S + 0.01)    # ...but it does not end at the goal
    assert r["penetration_m"] == 0.0 and r["reasons"] == r["reasons_tol"] == ["goal"] and not r["valid_tol"]


def test_a_graze_that_is_also_too_fast_is_slowed_down_only_under_the_tolerance(two_link):
    t = np.linspace(0, 0.3, 7); tr = spline_through(t, np.linspace(S, G, 7))
    c = two_link.spheres(tr.q); rad = two_link.sphere_radius
    from planner_bench.scene import Sphere
    k, i = np.unravel_index(np.argmax(c[:, :, 0] + rad), c.shape[:2])     # the sample and sphere that reach furthest along x
    scene = Scene(spheres=[Sphere(c[k, i] + np.array([rad[i] + 0.01 - 0.5e-4, 0.0, 0.0]), 0.01)])
    r = gate.check(two_link, scene, tr, LIM, S, G)
    assert "collision" in r["reasons"] and 0 < r["penetration_m"] <= gate.PEN_TOL
    assert gate.slow_down_factor(r) is None and gate.slow_down_factor(r, tol=True) > 1


# Decision 2 (docs/decisions.md): the gate judges positions only, differenced at 2 ms, never a planner's derivatives.
def test_reported_derivatives_are_ignored(two_link):
    t = np.linspace(0, 0.3, 7); q = np.linspace(S, G, 7)
    fast = spline_through(t, q)                                    # far over the limits
    lie = Trajectory(fast.q, np.zeros_like(fast.q), np.zeros_like(fast.q))   # claims to stand still
    a, b = gate.check(two_link, Scene(), fast, LIM, S, G), gate.check(two_link, Scene(), lie, LIM, S, G)
    assert {k: a[k] for k in ("max_vel_ratio", "max_acc_ratio", "max_jerk_ratio")} == {k: b[k] for k in ("max_vel_ratio", "max_acc_ratio", "max_jerk_ratio")}
    assert "velocity" in b["reasons"] and "acceleration" in b["reasons"]


def test_a_trajectory_exactly_at_its_limits_passes(two_link):
    tr = ruckig_through([S, G], *LIM.values())                     # time-optimal: reaches the limits exactly
    v, a, j = gate.position_derivatives(tr.q)
    assert np.abs(tr.qdd).max() / max(LIM["acceleration"]) > 0.99 # the profile does reach the limit ...
    r = gate.check(two_link, Scene(), tr, LIM, S, G)
    assert r["valid"] and r["max_acc_ratio"] <= 1 + 1e-9          # ... and a difference over 4 ms never exceeds it


# G3 (docs/runs.md), third review item 1: rest to rest is one rule for every planner. Up to v0.6 the test below
# accepted a clamped stop (zero velocity, nonzero acceleration at the last sample): that was the finding. Changed openly
# (CHANGELOG 0.7.0): a clamped stop now fails, and an end still moving fails as before.
def _clamped(T=2.0):
    from scipy.interpolate import CubicSpline
    t = np.linspace(0, T, 7); sp = CubicSpline(t, np.linspace(S, G, 7), axis=0, bc_type="clamped")
    return Trajectory(sp(np.arange(int(round(T / DT)) + 1) * DT)), sp


def test_a_clamped_spline_with_end_acceleration_fails_rest(two_link):
    tr, sp = _clamped()
    assert np.abs(sp(2.0, 1)).max() < 1e-12 and np.abs(sp(2.0, 2)).max() > 5    # v = 0 at the end, a about 5 rad/s^2
    r = gate.check(two_link, Scene(), tr, LIM, S, G)
    assert "end acceleration" in r["reasons"] and "start acceleration" in r["reasons"] and not r["valid"]
    assert "not at rest" not in r["reasons"]                                  # its velocity there is zero


def test_an_end_still_moving_is_not_at_rest(two_link):
    tr = spline_through(np.linspace(0, 3.0, 7), np.linspace(S, G, 7))
    cut = Trajectory(tr.q[: len(tr.q) - 40])                       # stops 40 ms early, still moving
    assert gate.end_velocity(cut.q) > gate.REST_TOL
    assert "not at rest" in gate.check(two_link, Scene(), cut, LIM, S, None)["reasons"]


def test_a_trajectory_starting_in_motion_fails(two_link):
    tr = spline_through(np.linspace(0, 3.0, 7), np.linspace(S, G, 7))
    late = Trajectory(tr.q[300:])                                  # starts 0.3 s in, already moving
    r = gate.check(two_link, Scene(), late, LIM, late.q[0], G)
    assert "start not at rest" in r["reasons"] and "not at rest" not in r["reasons"]


def test_padding_sees_a_velocity_step_at_either_end(two_link):
    """Held positions before and after: a trajectory that starts or ends at speed steps to rest where the padding
    begins, and the acceleration difference there exceeds the limit, though inside the trajectory nothing does."""
    t = np.arange(0, 0.5 + 1e-9, DT)[:, None]; q = np.hstack([1.0 * t, 0 * t])    # 1 rad/s throughout
    v, a, j = gate.position_derivatives(q)
    assert np.abs(a).max() < 1e-9
    r = gate.check(two_link, Scene(), Trajectory(q), LIM)
    assert "acceleration" in r["reasons"] and r["max_acc_ratio"] > 10
    assert "start not at rest" in r["reasons"] and "not at rest" in r["reasons"]
    assert gate.slow_down_factor(r) is None                                   # a moving end is never slowed away


def test_the_harness_spline_starts_and_ends_at_rest(two_link):
    tr = spline_through(np.linspace(0, 3.0, 7), np.linspace(S, G, 7))
    assert np.abs(tr.qd[[0, -1]]).max() < 1e-9 and np.abs(tr.qdd[[0, -1]]).max() < 1e-9
    r = gate.check(two_link, Scene(), tr, LIM, S, G)
    assert r["valid"], r
    assert r["start_at_rest"] and r["end_at_rest"]
    np.testing.assert_allclose(tr.knots_q, np.linspace(S, G, 7))             # the planner's knots travel with it


def test_ruckig_stops_pass_rest_at_the_pandas_jerk_limits(two_link):
    """At high jerk limits a jerk-limited stop changes acceleration within one gate step: the rest tolerance for
    acceleration then allows what the jerk limit allows over the difference's span (G2 amendment 1 for velocity)."""
    lim = {"velocity": np.array([2.0, 2.0]), "acceleration": np.array([20.0, 20.0]), "jerk": np.array([10000.0, 10000.0])}
    tr = ruckig_through([S, G], *lim.values())
    r = gate.check(two_link, Scene(), tr, lim, S, G)
    assert r["valid"], r


# G3, third review item 2: the slow-down is the smallest factor that passes, found by search; jerk is pass/fail only
# where a published jerk limit exists.
UR = dict(LIM, jerk_judged=np.bool_(False))


def _trapezoid():
    from planner_bench.planners.industrial import trapezoid
    s, sd, sdd = trapezoid(1.0, 1.5, 10.0)                  # one joint profile reaching 10 rad/s^2: acceleration jumps
    d = G - S
    return Trajectory(S + s[:, None] * d, sd[:, None] * d, sdd[:, None] * d)


def test_a_trapezoid_passes_with_enough_slow_down(two_link):
    tr = _trapezoid()
    r1 = gate.check(two_link, Scene(), tr, LIM, S, G)
    assert "jerk" in r1["reasons"] and gate.slowable(r1)      # its acceleration steps: jerk far beyond 200 rad/s^3
    old = gate.slow_down_factor(r1)                          # v0.6: one factor assuming jerk falls as 1/s^3 ...
    assert not gate.check(two_link, Scene(), slow_down(tr, old), LIM, S, G)["valid"]   # ... which is too small
    _, r2, ex, _ = gate.judge(two_link, Scene(), tr, LIM, S, G)
    assert r2["valid"], r2                                   # the search finds one that passes
    assert old < r2["scale"] <= gate.SLOW_CAP and r2["trials"] > 1
    s_less = r2["scale"] / (1 + 2 * gate.SLOW_REL_TOL)       # and nothing much smaller passes the limits
    assert gate.limit_failures(gate.limit_ratios(slow_down(tr, s_less).q, LIM), LIM)


def test_a_run_that_needs_more_than_the_cap_fails_with_its_reason(two_link):
    t = np.arange(0, 0.4 + 1e-9, DT); n = len(t)
    q = np.linspace(S, G, n); q[: n // 2] = q[0]; q[n // 2:] = q[-1]       # one jump: no slow-down within 10 fixes it
    q[n // 2 - 3: n // 2 + 3] = np.linspace(S, G, 6)
    r1, r2, _, _ = gate.judge(two_link, Scene(), Trajectory(q), LIM, S, G)
    assert gate.slowable(r1) and r2["scale"] is None and "slow-down cap" in r2["reasons"] and not r2["valid"]


def test_jerk_is_not_pass_fail_where_no_published_limit_exists(two_link):
    tr = _trapezoid()
    j, u = gate.check(two_link, Scene(), tr, LIM, S, G), gate.check(two_link, Scene(), tr, UR, S, G)
    assert j["max_jerk_ratio"] == u["max_jerk_ratio"] > 1.05  # reported the same way ...
    assert "jerk" in j["reasons"] and "jerk" not in u["reasons"] and u["jerk_judged"] is False   # ... judged only on the first


def test_the_ur_setups_do_not_judge_jerk_and_the_panda_setups_do():
    from pathlib import Path
    from planner_bench.config import load_setup
    root = Path(gate.__file__).parent
    for st, judged in (("mbm_panda", True), ("mbm_ur5", False), ("ur5e_pillars", False), ("rail_pillars", False), ("rail_free", False)):
        lim = load_setup(root / "sets" / st / "setup.yaml").limits
        assert gate.jerk_judged(lim) is judged, st


def test_a_clamped_spline_fails_rest_on_a_robot_without_a_jerk_limit(two_link):
    """Without a judged jerk limit nothing else sees the stop's acceleration step; the rest condition does, and since
    the trajectory is within its limits it is not slowed down."""
    tr, _ = _clamped()
    r1, r2, _, _ = gate.judge(two_link, Scene(), tr, UR, S, G)
    assert {"start acceleration", "end acceleration"} <= set(r1["reasons"]) and not set(r1["reasons"]) & gate.LIMIT_REASONS
    assert r2 is None and not r1["valid"]


# Third review, item 7a: a trajectory too short to difference is rejected, not judged as if at rest.
def test_a_trajectory_shorter_than_the_differencing_span_is_rejected(two_link):
    for n in (1, 2, gate.MIN_SAMPLES - 1):
        q = np.linspace(S, S + 0.001, n)
        r = gate.check(two_link, Scene(), Trajectory(q), LIM, S, None)
        assert not r["valid"] and r["reasons"] == ["too short"]
    q = np.repeat(S[None], gate.MIN_SAMPLES, axis=0)
    assert gate.check(two_link, Scene(), Trajectory(q), LIM, S, S)["valid"]       # at rest and long enough: passes
    with pytest.raises(ValueError):
        gate.position_derivatives(np.zeros((4 * gate.H_STEP, 2)))


def test_padding_makes_short_but_valid_trajectories_differencable(two_link):
    """Padding lengthens every trajectory by 40 ms, so a trajectory of MIN_SAMPLES samples is differenced in full."""
    v, a, j = gate.position_derivatives(gate.padded(np.zeros((gate.MIN_SAMPLES, 2))))
    assert len(v) == gate.MIN_SAMPLES + 2 * gate.PAD - 2 * gate.H_STEP and np.abs(j).max() == 0
