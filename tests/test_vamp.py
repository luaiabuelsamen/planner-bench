"""Agreement with VAMP's own collision checker (skipped when VAMP is not installed)."""
import numpy as np
import pytest

vamp = pytest.importorskip("vamp")

from planner_bench.cli import EXAMPLE
from planner_bench.config import load_setup
from planner_bench.planners.vamp_planner import Vamp, to_vamp_env


def test_vamp_module_is_the_shared_model():
    s = load_setup(EXAMPLE)
    assert Vamp(s, {"module": "panda"}).model_check()["same_model"]


def test_scene_conversion_and_collision_agreement():
    s = load_setup(EXAMPLE); r = s.robot
    rng = np.random.default_rng(1); disagree = total = 0
    for q in s.queries:
        env = to_vamp_env(vamp, q.scene)
        Q = rng.uniform(r.lower, r.upper, (300, r.dof))
        ours = ((q.scene.distance(r.spheres(Q)) - r.sphere_radius).min(1) >= 0) & (r.self_distance(Q) >= 0)
        theirs = np.array([vamp.panda.validate(x.astype(np.float32).tolist(), env) for x in Q])
        # VAMP checks cylinders as capsules, so it may only be stricter: never free where we see a collision
        assert not np.any(theirs & ~ours)
        disagree += int((ours != theirs).sum()); total += len(Q)
    assert disagree / total < 0.01
