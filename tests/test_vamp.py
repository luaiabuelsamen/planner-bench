"""Agreement with VAMP's own collision checker (skipped when VAMP, or the robot's VAMP module, is not installed)."""
import numpy as np
import pytest

vamp = pytest.importorskip("vamp")

from planner_bench.cli import EXAMPLE
from planner_bench.config import load_setup
from planner_bench.planners.vamp_planner import Vamp, to_vamp_env

UR5E = EXAMPLE.parents[1] / "ur5e_cell/setup.yaml"
CASES = [pytest.param(EXAMPLE, "panda", id="panda"),
         pytest.param(UR5E, "ur5e", id="ur5e", marks=pytest.mark.skipif(not hasattr(vamp, "ur5e"),
                                                                        reason="VAMP built without ur5e (scripts/build/build_vamp.sh)"))]


@pytest.mark.parametrize("setup,module", CASES)
def test_vamp_module_is_the_shared_model(setup, module):
    s = load_setup(setup)
    assert Vamp(s, {"module": module}).model_check()["same_model"]


@pytest.mark.parametrize("setup,module", CASES)
def test_scene_conversion_and_collision_agreement(setup, module):
    s = load_setup(setup); r = s.robot; vm = getattr(vamp, module)
    rng = np.random.default_rng(1); disagree = total = 0
    for q in s.queries:
        env = to_vamp_env(vamp, q.scene)
        Q = rng.uniform(r.lower, r.upper, (300, r.dof))
        ours = ((q.scene.distance(r.spheres(Q)) - r.sphere_radius).min(1) >= 0) & (r.self_distance(Q) >= 0)
        theirs = np.array([vm.validate(x.astype(np.float32).tolist(), env) for x in Q])
        # VAMP checks cylinders as capsules, so it may only be stricter: never free where we see a collision
        assert not np.any(theirs & ~ours)
        disagree += int((ours != theirs).sum()); total += len(Q)
    assert disagree / total < 0.01
