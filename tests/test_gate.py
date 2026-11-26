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
    assert not r1["valid"] and set(r1["reasons"]) <= gate.LIMIT_REASONS
    s = gate.slow_down_factor(r1); assert s > 1
    r2 = gate.check(two_link, Scene(), slow_down(tr, s), LIM, S, G)
    assert r2["valid"], r2
    assert abs(slow_down(tr, s).duration - s * tr.duration) < 2 * DT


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
    q = np.repeat(S[None], 5, axis=0); tr = Trajectory(q, np.zeros_like(q), np.zeros_like(q))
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


def test_an_end_still_moving_is_not_at_rest_but_a_clamped_stop_is(two_link):
    tr = spline_through(np.linspace(0, 3.0, 7), np.linspace(S, G, 7))   # clamped: v = 0 at the end, a != 0
    assert "not at rest" not in gate.check(two_link, Scene(), tr, LIM, S, G)["reasons"]
    cut = Trajectory(tr.q[: len(tr.q) - 40])                       # stops 40 ms early, still moving
    assert gate.end_velocity(cut.q) > gate.REST_TOL
    assert "not at rest" in gate.check(two_link, Scene(), cut, LIM, S, None)["reasons"]
