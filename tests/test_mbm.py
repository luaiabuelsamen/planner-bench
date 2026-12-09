"""Importing MotionBenchMaker problem sets in VAMP's form."""
import json
import pickle
from pathlib import Path

import numpy as np
import pytest

from planner_bench import mbm
from planner_bench.config import load_setup

SETS = Path(mbm.__file__).parent / "sets"


def vamp_like(tmp_path):
    q = "0 0 0 1".split()
    prob = lambda problem, valid=True, goals=1: {"problem": problem, "valid": valid, "start": [0.0] * 7, "goals": [[0.1 * (g + 1)] * 7 for g in range(goals)],
                                                 "box": [{"name": "b", "position": [0.5, 0, 0.2], "half_extents": [0.1, 0.2, 0.3], "orientation_quat_xyzw": q}],
                                                 "sphere": [{"name": "s", "position": [0, 1, 0], "radius": 0.05}],
                                                 "cylinder": [{"name": "c", "position": [0.4, 0.1, 0.3], "radius": 0.02, "length": 0.2, "orientation_quat_xyzw": q}]}
    f = tmp_path / "problems.pkl"
    pickle.dump({"problems": {"table_pick": [prob("table_pick"), prob("table_pick", valid=False), prob("table_pick", goals=2)], "box": [prob("box")]}}, open(f, "wb"))
    return f


def test_valid_problems_become_queries_with_their_own_scenes(tmp_path):
    queries, left_out = mbm.queries_from_vamp(vamp_like(tmp_path))
    assert left_out == 1 and [q["name"] for q in queries] == ["table_pick_0", "table_pick_2_g0", "table_pick_2_g1", "box_0"]
    a, box = queries[0], queries[3]
    assert a["family"] == "table_pick" and len(a["scene"]["cylinder"]) == 1 and len(a["scene"]["box"]) == 1 and a["scene"]["sphere"][0]["radius"] == 0.05
    # in the `box` scene the cylinder becomes its bounding box, as VAMP does
    assert "cylinder" not in box["scene"] and box["scene"]["box"][1]["half_extents"] == [0.02, 0.02, 0.1]
    assert queries[2]["goal"] == [0.2] * 7


def test_written_set_loads_as_a_setup(tmp_path):
    panda = SETS / "panda_mbm"
    f, n, left = mbm.write_set(vamp_like(tmp_path), panda / "panda_spherized.urdf", tmp_path / "out", {"velocity": 2.0, "acceleration": 10.0, "jerk": 1000.0},
                               panda / "panda.srdf", {"end_effector": "panda_hand"})
    s = load_setup(f)
    assert (n, left) == (4, 1) and len(s.queries) == 4 and s.robot.dof == 7 and s.queries[3].scene_name == "box" and len(s.queries[3].scene.boxes) == 2


def test_import_reproduces_the_bundled_panda_set_when_vamps_file_is_here():
    pkl = Path.home() / "projects/vamp-bench/third_party/vamp/resources/panda/problems.pkl"
    if not pkl.exists():
        pytest.skip("VAMP's problems.pkl is not on this machine")
    queries, left = mbm.queries_from_vamp(pkl)
    bundled = json.loads((SETS / "panda_mbm" / "problems.json").read_text())
    assert left == bundled["left_out_invalid_upstream"] and [q["name"] for q in queries] == [q["name"] for q in bundled["queries"]]
    for a, b in zip(queries[::37], bundled["queries"][::37]):
        assert np.allclose(a["start"], b["start"]) and np.allclose(a["goal"], b["goal"]) and a["scene"] == b["scene"]
