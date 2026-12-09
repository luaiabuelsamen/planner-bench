"""Cycle track: the generated cycles are what they claim, and the measures have known answers."""
import json

import numpy as np
import pytest

from planner_bench.config import load_setup
from planner_bench.tracks import cycle


@pytest.mark.parametrize("st", cycle.SETS)
def test_cycles_are_closed_loops_of_five_legs_with_free_endpoints(st):
    doc = json.loads((cycle.HERE / st / "problems.json").read_text()); raw = doc["queries"]
    setup = load_setup(cycle.setup_path(st))
    # Generated 5 mm clear on the robot model of the time; legs less clear on the UR5e model of 2026-11-26 are listed
    # (below_clearance_on_model). The list must be exact; every other leg is still 5 mm clear.
    low = (doc.get("below_clearance_on_model") or {}).get("queries", {})
    assert len(setup.queries) == 30
    for k in range(6):
        legs = setup.queries[5 * k: 5 * k + 5]
        assert [r["leg"] for r in raw[5 * k: 5 * k + 5]] == ["approach", "pick", "transfer", "place", "return"]
        for a, b in zip(legs, legs[1:] + legs[:1]):
            assert np.array_equal(a.goal, b.start), "each leg starts where the one before ended, and the last returns home"
        for q in legs:
            assert q.scene.to_dict() == legs[0].scene.to_dict()
            clear = min((q.scene.distance(setup.robot.spheres(c[None])) - setup.robot.sphere_radius).min() for c in (q.start, q.goal))
            assert (clear < 0.005) == (q.name in low), q.name
        # the pick and place legs are existing queries of the bundled set, as they were when the cycles were made: where
        # item 7d of the third review recomputed a query's start or goal by IK, the bundled set keeps the original beside it
        src = raw[5 * k]["from"]; bdir = setup.path.parents[4] / "sets" / st
        orig = {r["name"]: r for r in json.loads((bdir / "problems.json").read_text())["queries"]}
        base = {q.name: q for q in load_setup(bdir / "setup.yaml").queries}
        end = lambda n, e: np.asarray(orig[n].get(f"original_{e}", getattr(base[n], e)), float)
        assert np.array_equal(legs[1].start, end(src["scene_and_pick"], "start")) and np.array_equal(legs[1].goal, end(src["scene_and_pick"], "goal"))
        assert np.array_equal(legs[3].start, end(src["place"], "start")) and np.array_equal(legs[3].goal, end(src["place"], "goal"))


def test_cycle_summary_known_answer():
    leg = lambda solved, plan, move: {"solved": solved, "t_answer_s": plan, "t_ready_s": plan, "t_exec_s": move}
    det = lambda same, d=0.0: {"both_returned": True, "identical": same, "path_difference_rad": d, "duration_difference_s": 0.0}
    recs = [{"cycle": 0, "passes": [leg(True, 0.1, 2.0), leg(True, 0.3, 2.0)], "determinism": det(True)} for _ in range(5)]
    recs += [{"cycle": 1, "passes": [leg(i != 2, 1.0, 1.0), leg(True, 1.0, 1.0)], "determinism": det(False, 0.2)} for i in range(5)]
    s = cycle.summarize({"sets": {"a": {"planners": {"p": {"records": recs}}}}}, "p")
    assert (s["legs"], s["legs_solved"], s["cycles"], s["cycles_completed"]) == (10, 9, 2, 1)
    assert np.allclose(s["cycle_time_s"], [5 * 2.1]) and np.allclose(s["planning_share"], [0.5 / 10.5])
    assert s["answers"] == 20 and abs(s["t_p50_s"] - 0.65) < 1e-9 and s["t_max_s"] == 1.0
    assert (s["pairs"], s["identical"], s["same_within_tolerance"], s["outcome_differs"]) == (10, 5, 5, 1)


def test_a_leg_that_is_no_motion_leaves_the_cycle():
    """T8 amendment 1: a leg whose start equals its goal is not part of its cycle, for every entry alike."""
    leg = lambda solved: {"solved": solved, "t_answer_s": 0.1, "t_ready_s": 0.1, "t_exec_s": 1.0, "why": None if solved else "too short"}
    det = {"both_returned": True, "identical": True, "path_difference_rad": 0.0, "duration_difference_s": 0.0}
    recs = [{"query": "c0_1_approach", "cycle": 0, "passes": [leg(False), leg(False)], "determinism": det}]
    recs += [{"query": f"c0_{i}_x", "cycle": 0, "passes": [leg(True), leg(True)], "determinism": det} for i in range(2, 6)]
    res = {"sets": {"a": {"planners": {"p": {"records": recs}}}}}
    assert cycle.summarize(res, "p")["cycles_completed"] == 0
    res["sets"]["a"]["legs_no_motion"] = ["c0_1_approach"]
    s = cycle.summarize(res, "p")
    assert (s["legs"], s["cycles_completed"]) == (4, 1) and np.allclose(s["cycle_time_s"], [4 * 1.1])


def test_a_zero_length_leg_the_planner_failed_with_its_own_error_counts_as_failed():
    """T8 amendment 1, revised after the fifth review: a no-motion leg is passed only if the planner answered it."""
    ok = {"solved": True, "returned": True, "t_answer_s": 0.1, "t_ready_s": 0.1, "t_exec_s": 1.0, "why": None}
    one_sample = {"solved": False, "returned": True, "t_answer_s": 0.1, "t_ready_s": 0.1, "t_exec_s": None, "why": "too short"}
    error = {"solved": False, "returned": False, "t_answer_s": 0.8, "why": "CHOMP did not find a collision-free trajectory (error code -2)"}
    det = {"both_returned": True, "identical": True, "path_difference_rad": 0.0, "duration_difference_s": 0.0}
    rest = lambda c: [{"query": f"c{c}_{i}_x", "cycle": c, "passes": [ok, ok], "determinism": det} for i in range(2, 6)]
    recs = [{"query": "c0_1_approach", "cycle": 0, "passes": [error, error], "determinism": {"both_returned": False, "same_outcome": True}}] + rest(0)
    recs += [{"query": "c1_1_approach", "cycle": 1, "passes": [one_sample, one_sample], "determinism": det}] + rest(1)
    res = {"sets": {"a": {"legs_no_motion": ["c0_1_approach", "c1_1_approach"], "planners": {"p": {"records": recs}}}}}
    s = cycle.summarize(res, "p")
    assert (s["cycles"], s["cycles_completed"]) == (2, 1) and np.allclose(s["cycle_time_s"], [4 * 1.1])
    assert not cycle.no_motion_failed(one_sample) and cycle.no_motion_failed(error)


def test_the_panda_cycle_approach_legs_are_the_only_legs_without_motion():
    assert cycle.no_motion_legs("panda_mbm") == [f"c{i}_1_approach" for i in range(6)]
    assert cycle.no_motion_legs("ur5e_pillars") == [] and cycle.no_motion_legs("ur5e_rail_pillars") == []


def test_path_difference_of_a_shifted_path():
    a = np.linspace([0.0, 0.0], [1.0, 2.0], 500)
    assert cycle.path_difference(a, a) == 0 and abs(cycle.path_difference(a, a + [0.0, 0.03]) - 0.03) < 1e-12
