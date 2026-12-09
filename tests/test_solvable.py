"""Every bundled query has a solution: VAMP RRT-Connect, long budget, several sampler offsets (docs/record/runs.md, R4).

A query that no planner can solve says nothing about the planners. Skipped when VAMP, or the robot's module, is missing.
Slow only when a query is hard: a solvable query is usually found in milliseconds.
"""
import numpy as np
import pytest

vamp = pytest.importorskip("vamp")

from planner_bench.cli import EXAMPLES
from planner_bench.config import load_setup
from planner_bench.planners.vamp_planner import to_vamp_env

ITERATIONS, OFFSETS = 2_000_000, 4
CASES = [(ex, q.name) for ex, path in EXAMPLES.items() for q in load_setup(path).queries]


def solvable(module, q):
    vm, plan, ps, _ = vamp.configure_robot_and_planner_with_kwargs(module, "rrtc", max_iterations=ITERATIONS, max_samples=ITERATIONS)
    env = to_vamp_env(vamp, q.scene)
    for k in range(OFFSETS):
        rng = vm.halton(); rng.reset(); rng.skip(k * 100_003)
        if plan(q.start.tolist(), [q.goal.tolist()], env, ps, rng).solved:
            return True
    return False


@pytest.mark.parametrize("example,query", CASES, ids=[f"{e}:{q}" for e, q in CASES])
def test_query_is_solvable(example, query):
    s = load_setup(EXAMPLES[example]); q = next(x for x in s.queries if x.name == query)
    module = (s.planners.get("vamp") or {}).get("module") or s.robot_cfg.get("vamp_module")
    if not hasattr(vamp, module):
        pytest.skip(f"VAMP built without {module} (scripts/build/build_vamp.sh)")
    assert solvable(module, q), f"{example}:{query}: no path found in {OFFSETS} x {ITERATIONS} RRT-Connect iterations"


def test_ur5e_goals_on_the_start_side_of_the_mount_band():
    """UR5e: for shoulder lift in a band, the upper arm hits the mount at any pan angle; no path can cross it."""
    s = load_setup(EXAMPLES["ur5e_cell"]); r = s.robot
    ua = np.array([r.links[i] == "upper_arm_link" for i in r.sphere_link])
    mount = next(b for b in s.queries[0].scene.boxes if b.name == "mount")
    lifts = np.arange(-2 * np.pi, 2 * np.pi, 0.002)
    Q = np.zeros((len(lifts), r.dof)); Q[:, 1] = lifts  # upper-arm spheres depend on pan and lift only; pan does not matter
    hit = (mount.distance(r.spheres(Q)[:, ua]) - r.sphere_radius[ua]).min(1) < 0
    for q in s.queries:
        lo, hi = sorted((q.start[1], q.goal[1]))
        between = (lifts > lo) & (lifts < hi)
        assert not hit[between].any(), f"{q.name}: the shoulder lift must cross a band where the upper arm hits the mount"
