"""TrajOpt through its Docker image (skipped when planner-bench/trajopt:latest is not built: scripts/build/build_trajopt.sh)."""
import numpy as np
import pytest

from planner_bench.cli import EXAMPLE
from planner_bench.config import load_setup
from planner_bench.planners import get
from planner_bench.planners.trajopt_planner import IMAGE, image_present
from planner_bench.scene import Scene

pytestmark = pytest.mark.skipif(not image_present(), reason=f"Docker image {IMAGE} not built (scripts/build/build_trajopt.sh)")


@pytest.fixture(scope="module")
def planner():
    p = get("trajopt")(load_setup(EXAMPLE), {})
    yield p
    p.close()


def test_plans_an_easy_query_from_start_to_goal(planner):
    s = planner.setup
    q = s.queries[0]
    mid = 0.5 * (s.robot.lower + s.robot.upper)
    easy = type(q)("easy", mid, mid + 0.2, Scene(), "empty")       # a short move in free space
    assert s.robot.self_distance(np.linspace(easy.start, easy.goal, 50)).min() > 0
    tr, info = planner.plan(easy)
    assert tr is not None, info
    assert info["optimizer_status"] == "OPT_CONVERGED" and info["waypoints"] == 11
    assert info["own_collision_check_passed"] and info["trajopt_solve_s"] > 0
    np.testing.assert_allclose(tr.q[0], easy.start, atol=1e-6)
    np.testing.assert_allclose(tr.q[-1], easy.goal, atol=1e-6)
    assert np.all(tr.q >= s.robot.lower - 1e-9) and np.all(tr.q <= s.robot.upper + 1e-9)


def test_tesseract_sees_the_shared_collision_model(planner):
    """Zero-margin verdicts of tesseract's contact test against the shared spheres, 300 random configurations."""
    m = planner.model_check()
    assert m["collision_samples"] == 300 and m["max_bound_mismatch"] < 1e-6 and m["tesseract_default_margin_m"] == 0
    assert 0 < m["in_collision_shared"] < 300                       # the sample has both verdicts
    assert m["collision_agree"] >= 297, m                           # disagreements, if any, are at touching distance
    for d in m.get("disagreements", []):
        assert abs(d["shared_distance_m"]) < 1e-3, d


def test_container_ends_with_the_adapter():
    import subprocess
    p = get("trajopt")(load_setup(EXAMPLE), {})
    proc = p.proc
    p.close()
    assert proc.poll() is not None
    assert subprocess.run(["docker", "ps", "-q", "--filter", f"ancestor={IMAGE}"], capture_output=True, text=True).stdout.count("\n") <= 1
