"""STOMP in its Docker image (scripts/build/build_stomp.sh): skipped when the image is absent."""
import numpy as np
import pytest

from conftest import DATA
from planner_bench.cli import EXAMPLES
from planner_bench.config import load_setup
from planner_bench.planners import get
from planner_bench.planners.stomp_planner import DEFAULT_PARAMS, image_present, model_lines

IMAGE = "planner-bench/stomp:latest"
pytestmark = pytest.mark.skipif(not image_present(IMAGE), reason=f"Docker image {IMAGE} not built (scripts/build/build_stomp.sh)")


def shared_verdict(setup, scene, Q):
    rob = setup.robot
    d_scene = (scene.distance(rob.spheres(Q)) - rob.sphere_radius).min(axis=1)
    d_self = rob.self_distance(Q)
    return (d_scene >= 0) & (d_self >= 0), d_scene, d_self          # the gate's rule: a hit is a distance below zero


def test_model_description_lists_the_whole_shared_model():
    s = load_setup(DATA / "setup.yaml")
    kinds = [l.split()[0] for l in model_lines(s)]
    rob = s.robot
    assert kinds.count("joint") == len(rob.joints) and kinds.count("sphere") == len(rob.sphere_radius)
    assert kinds.count("pair") == len(rob.self_pairs) and kinds.count("limit") == rob.dof


@pytest.mark.parametrize("example", ["panda_mbm", "ur5e_cell"])
def test_driver_collision_verdicts_match_the_shared_model(example):
    s = load_setup(EXAMPLES[example])
    P = get("stomp")(s, {})
    try:
        rng = np.random.default_rng(1)
        lo, hi = np.clip(s.robot.lower, -2 * np.pi, 2 * np.pi), np.clip(s.robot.upper, -2 * np.pi, 2 * np.pi)
        scenes = {}
        for q in s.queries:
            scenes.setdefault(q.scene_name, q.scene)
        for name, scene in scenes.items():
            Q = rng.uniform(lo, hi, size=(200, s.robot.dof))
            ok, d_scene, d_self = shared_verdict(s, scene, Q)
            v, a, b = P.check(scene, Q)
            assert 0 < ok.sum() < len(Q), name                      # the sample has both valid and colliding states
            np.testing.assert_array_equal(v, ok, err_msg=name)
            np.testing.assert_allclose(a, d_scene, atol=1e-12, err_msg=name)
            np.testing.assert_allclose(b, d_self, atol=1e-12, err_msg=name)
    finally:
        P.close()


def test_plans_an_easy_query_from_start_to_goal():
    s = load_setup(DATA / "setup.yaml")
    q = s.queries[0]                                                # free space: [0, 0] -> [-1, 0.5]
    P = get("stomp")(s, {})
    try:
        assert P.seeded and P.label == "STOMP" and "d6d2ed8" in P.version()
        P.reseed(0)
        tr, info = P.plan(q)
        assert tr is not None, info
        np.testing.assert_allclose(tr.q[0], q.start, atol=1e-9)
        np.testing.assert_allclose(tr.q[-1], q.goal, atol=1e-3)     # the last 1 kHz sample is within 1 ms of the end
        assert info["valid_by_driver"] and info["waypoints"] == DEFAULT_PARAMS["num_timesteps"]
        assert info["iterations"] >= 1 and info["stomp_solve_s"] <= info["t_plan_s"]
        ok, _, _ = shared_verdict(s, q.scene, tr.q[::20])
        assert ok.all()
    finally:
        P.close()
    assert P.proc.poll() is not None                                # the container is gone with the adapter


def test_a_seed_is_reproducible_and_seeds_differ():
    s = load_setup(EXAMPLES["ur5e_cell"])
    q = s.queries[0]                                                # the straight line collides: STOMP has to iterate
    P = get("stomp")(s, {})
    try:
        out = []
        for seed in (0, 1, 0):
            P.reseed(seed)
            tr, info = P.plan(q)
            assert tr is not None, info
            out.append(tr.q)
        assert out[0].shape == out[2].shape and np.array_equal(out[0], out[2])
        assert out[0].shape != out[1].shape or not np.array_equal(out[0], out[1])
    finally:
        P.close()
