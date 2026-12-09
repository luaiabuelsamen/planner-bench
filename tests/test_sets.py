"""The five full problem sets (src/planner_bench/sets/, built by scripts/sets/import_vamp_bench_sets.py)."""
import json

import numpy as np
import pytest

from planner_bench.cli import EXAMPLES, SETS
from planner_bench.config import load_setup, load_subsets

COUNTS = {"panda_mbm": 699, "ur5_mbm": 689, "ur5e_rail_pillars": 103, "ur5e_rail_free": 103, "ur5e_pillars": 103}


def test_the_five_sets_are_there_and_the_examples_are_unchanged():
    assert set(SETS) == set(COUNTS)
    assert set(EXAMPLES) == {"panda_6", "ur5e_cell"}
    assert len(load_setup(EXAMPLES["panda_6"]).queries) == 6 and len(load_setup(EXAMPLES["ur5e_cell"]).queries) == 6


@pytest.mark.parametrize("name", sorted(COUNTS))
def test_set_loads_whole_with_no_start_or_goal_in_collision(name):
    s = load_setup(SETS[name]); r = s.robot
    assert len(s.queries) == s.queries_in_set == COUNTS[name]
    assert len({q.name for q in s.queries}) == COUNTS[name]
    fam = {q.scene_name for q in s.queries}
    assert fam == ({"exact", "random"} if name in ("ur5e_rail_pillars", "ur5e_rail_free", "ur5e_pillars") else
                   {"bookshelf_small", "bookshelf_tall", "bookshelf_thin", "box", "cage", "table_pick", "table_under_pick"})
    # Since the UR5e model of 2026-11-26 (docs/record/decisions.md, 1), the UR5e sets list the problems whose start or goal
    # collides on it (problems.json, collide_on_model). The list must be exact: every listed problem collides, every
    # other start and goal is free, as every start and goal had to be before.
    ruled_out = json.loads((SETS[name].parent / "problems.json").read_text()).get("collide_on_model", {}).get("queries", {})
    if name.startswith("mbm"):
        assert not ruled_out
    for q in s.queries:
        hit = False
        for c in (q.start, q.goal):
            assert np.all(c >= r.lower - 1e-6) and np.all(c <= r.upper + 1e-6), q.name
            free = (not q.scene.shapes or (q.scene.distance(r.spheres(c[None])) - r.sphere_radius).min() >= 0) and r.self_distance(c[None])[0] >= 0
            hit |= not free
        assert hit == (q.name in ruled_out), q.name


def test_mbm_box_scene_has_the_cylinder_as_its_bounding_box():
    s = load_setup(SETS["panda_mbm"])
    assert all(not q.scene.cylinders for q in s.queries if q.scene_name == "box")
    assert any(q.scene.cylinders for q in s.queries if q.scene_name != "box")


@pytest.mark.parametrize("name", sorted(COUNTS))
def test_subsamples_name_real_queries_and_cover_every_family(name):
    subs = load_subsets(SETS[name])
    whole = load_setup(SETS[name])
    for sub, d in subs.items():
        s = load_setup(SETS[name], sub)
        assert len(s.queries) == len(d["queries"]) == len(set(d["queries"])) and s.queries_in_set == COUNTS[name]
        assert {q.scene_name for q in s.queries} == {q.scene_name for q in whole.queries}


def test_unknown_subsample_is_an_error():
    with pytest.raises(ValueError):
        load_setup(SETS["ur5e_rail_free"], "no-such-subsample")
