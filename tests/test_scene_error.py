"""Scene-error track: the generated problems are what they claim, and the check against the true scene has known answers."""
import json

import numpy as np
import pytest

from planner_bench.config import Query, load_setup
from planner_bench.scene import Box, Scene
from planner_bench.tracks import scene_error
from planner_bench.traj import Trajectory


@pytest.mark.parametrize("st", scene_error.SETS)
def test_every_obstacle_is_shifted_by_the_error_along_one_direction(st):
    raw = json.loads((scene_error.HERE / st / "problems.json").read_text())["queries"]
    by_base = {}
    for r in raw:
        by_base.setdefault(r["base"], {})[r["error_mm"]] = r
    assert all(sorted(v) == list(scene_error.ERRORS_MM) for v in by_base.values())
    for v in list(by_base.values())[:5]:
        dirs = {}
        for mm, r in v.items():
            for kind in ("box", "sphere", "cylinder"):
                for i, (o, t) in enumerate(zip(r["scene"].get(kind, []), r["true_scene"].get(kind, []))):
                    d = np.asarray(o["position"]) - np.asarray(t["position"])
                    assert abs(np.linalg.norm(d) - 1e-3 * mm) < 1e-9
                    assert {k: o[k] for k in o if k != "position"} == {k: t[k] for k in t if k != "position"}
                    dirs.setdefault((kind, i), []).append(d / np.linalg.norm(d))
        assert all(np.allclose(u, us[0], atol=1e-6) for us in dirs.values() for u in us), "the same direction at every size"


def test_a_plan_that_clears_the_given_scene_can_collide_with_the_true_one():
    """The robot stands still. The planner was told a box is 5 mm away; it is really 10 mm closer: 5 mm inside."""
    setup = load_setup(scene_error.setup_path("ur5e_pillars")); rob = setup.robot
    q = setup.queries[0].start
    C = rob.spheres(q[None])[0]; i = int(np.argmax(C[:, 0] + rob.sphere_radius))        # the sphere reaching furthest in +x
    face = C[i, 0] + rob.sphere_radius[i]
    box = lambda gap: Scene(boxes=[Box(np.array([face + gap + 0.05, C[i, 1], C[i, 2]]), np.array([0.05, 0.05, 0.05]))])
    query = Query("still", q, q, box(0.005), "test")
    tr = Trajectory(np.repeat(q[None], 50, axis=0), np.zeros((50, len(q))), np.zeros((50, len(q))))
    r = scene_error.against_truth(setup, query, box(-0.005), tr, 0.01)
    assert r["solved"] and r["collides"] and abs(r["clearance_given_scene_m"] - 0.005) < 1e-9 and abs(r["clearance_true_scene_m"] + 0.005) < 1e-9
    r = scene_error.against_truth(setup, query, box(0.002), tr, 0.01)
    assert r["solved"] and not r["collides"] and abs(r["clearance_true_scene_m"] - 0.002) < 1e-9
    assert not scene_error.against_truth(setup, Query("still", q, q, box(-0.005), "test"), box(0.005), tr, 0.01)["solved"]


def test_scene_error_summary_counts_collisions_among_solved_runs_only():
    res = {"errors_mm": [2, 20], "sets": {"a": {"planners": {"p": {
        "records": [{"error_mm": 2, "solved": True, "collides": False, "clearance_true_scene_m": 0.001},
                    {"error_mm": 2, "solved": False},
                    {"error_mm": 20, "solved": True, "collides": True, "clearance_true_scene_m": -0.012},
                    {"error_mm": 20, "solved": True, "collides": False, "clearance_true_scene_m": 0.03}],
        "no_error": [{"clearance_m": 0.001}, {"clearance_m": 0.05}, {"clearance_m": None}]}}}}}
    s = scene_error.summarize(res, "p")
    assert s["by_error"][2] == {"runs": 2, "solved": 1, "collide": 0, "deepest_m": 0.0, "closer_than_error_no_error": 1, "no_error_runs": 2}
    assert s["by_error"][20]["collide"] == 1 and abs(s["by_error"][20]["deepest_m"] - 0.012) < 1e-12 and s["by_error"][20]["closer_than_error_no_error"] == 1
