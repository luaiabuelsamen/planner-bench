"""The UR5e robot files (scripts/sets/make_ur5e_spheres.py; docs/record/decisions.md, decision 1): made from Universal Robots'
own files only, covering UR's collision meshes, with UR's own self-collision pairs, and self-collision-free in the
joint configurations Universal Robots' own files name."""
import json
import re
from pathlib import Path

import numpy as np
import pytest

from planner_bench.robot import load_robot

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "src/planner_bench"
FIXED = [PKG / "sets/ur5e_pillars/ur5e_spherized.urdf", PKG / "examples/ur5e_cell/ur5e_spherized.urdf"]
RAIL = [PKG / "sets/ur5e_rail_pillars/ur5e_rail_spherized.urdf", PKG / "sets/ur5e_rail_free/ur5e_rail_spherized.urdf"]
ARM = ["shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"]

# Joint configurations (shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3; rad) named in Universal Robots'
# own files: the group states of ur_moveit_config 2.7.0 srdf/ur_macro.srdf.xacro (home, up, test_configuration) and
# the goals of ur_robot_driver 2.7.0 config/test_goal_publishers_config.yaml (pos1 to pos4), plus the all-zero
# configuration of the description (the arm stretched out horizontally).
UR_CONFIGS = {
    "zero": [0, 0, 0, 0, 0, 0],
    "home": [0, -1.5707, 0, 0, 0, 0],
    "up": [0, -1.5707, 0, -1.5707, 0, 0],
    "test_configuration": [1.54, -1.62, 1.4, -1.2, -1.6, -0.11],
    "pos1": [0.785, -1.57, 0.785, 0.785, 0.785, 0.785],
    "pos2": [0.0, -1.57, 0.0, 0.0, 0.0, 0.0],
    "pos3": [0.0, -1.57, 0.0, 0.0, -0.785, 0.0],
    "pos4": [0.0, -1.57, 0.0, 0.0, 0.0, 0.0],
}
# ur_moveit_config 2.7.0 srdf/ur_macro.srdf.xacro, with an empty prefix
UR_SRDF_PAIRS = {frozenset(p) for p in [
    ("base_link", "base_link_inertia"), ("base_link_inertia", "shoulder_link"), ("tool0", "wrist_1_link"),
    ("tool0", "wrist_2_link"), ("tool0", "wrist_3_link"), ("forearm_link", "upper_arm_link"), ("forearm_link", "wrist_1_link"),
    ("shoulder_link", "upper_arm_link"), ("wrist_1_link", "wrist_2_link"), ("wrist_1_link", "wrist_3_link"), ("wrist_2_link", "wrist_3_link")]}


def srdf_of(urdf):
    return urdf.with_name("ur5e_rail.srdf" if "rail" in urdf.name else "ur5e.srdf")


def pairs(srdf):
    return {frozenset(m) for m in re.findall(r'<disable_collisions link1="([^"]+)" link2="([^"]+)"', srdf.read_text())}


@pytest.mark.parametrize("urdf", FIXED + RAIL, ids=lambda p: p.parent.name)
@pytest.mark.parametrize("name", sorted(UR_CONFIGS))
def test_ur_named_configurations_are_free_of_self_collision(urdf, name):
    r = load_robot(urdf, srdf_of(urdf))
    q = np.array(UR_CONFIGS[name], float)
    if r.dof == 7:                                   # on the rail: the carriage at its middle
        q = np.r_[0.0, q]
    assert r.self_distance(q[None])[0] > 0, name


@pytest.mark.parametrize("urdf", FIXED + RAIL, ids=lambda p: p.parent.name)
def test_skipped_pairs_are_urs_own_or_proven_never_in_contact(urdf):
    got = pairs(srdf_of(urdf))
    never = json.loads((ROOT / "results/diagnostics/ur5e_never_pairs.json").read_text())["pairs"]
    proven = {frozenset(n["pair"]) for n in never if n["never"] and n["lower_bound_m"] > 0}
    # Third review, item 7c (docs/record/runs.md, S3; changed openly, CHANGELOG 0.7.0): since the base carries spheres, the base
    # against the upper arm is not checked either, because their meshes come within 0.02 mm at the shoulder, so any
    # covering spheres overlap there in every configuration. Exactly that pair, and only with that measurement.
    base = json.loads((ROOT / "results/diagnostics/ur5e_base_upper_arm_pair.json").read_text())["pairs"][0]
    assert sorted(base["pair"]) == ["base_link_inertia", "upper_arm_link"] and base["min_sampled_m"] < 1e-3
    assert UR_SRDF_PAIRS <= got
    assert got - UR_SRDF_PAIRS <= proven | {frozenset(base["pair"])}, sorted(map(sorted, got - UR_SRDF_PAIRS))
    # and nothing taken from the cuRobo-derived file this replaced, which skipped these too
    assert frozenset(("forearm_link", "wrist_3_link")) not in got


def test_all_four_files_carry_the_same_arm_and_the_fit_report_matches():
    rep = json.loads((ROOT / "results/diagnostics/ur5e_spheres_foam.json").read_text())
    base = json.loads((ROOT / "results/diagnostics/ur5e_base_spheres.json").read_text())
    ref = load_robot(FIXED[0])
    for u in FIXED + RAIL:
        r = load_robot(u)
        # up to v0.6 the base carried no spheres (the finding of third review item 7c); the rail still carries none
        assert sorted({r.links[i] for i in r.sphere_link}) == sorted(ARM + ["base_link_inertia"])
        assert np.allclose(np.sort(r.sphere_radius), np.sort(ref.sphere_radius))
    for link in ARM:
        assert int((np.array([ref.links[i] for i in ref.sphere_link]) == link).sum()) == rep["links"][link]["spheres"]
    assert int((np.array([ref.links[i] for i in ref.sphere_link]) == "base_link_inertia").sum()) == base["spheres"]
    assert rep["uncovered_max_m"] <= rep["tolerance_m"] and base["uncovered_max_above_m"] <= base["tolerance_m"]
    assert len(ref.sphere_radius) == rep["spheres"] + base["spheres"]


def test_the_base_spheres_stay_above_the_mounting_plane():
    """The UR5e example's base stands on a support 2 mm below its mounting plane: no base sphere may reach below it."""
    for u in FIXED + RAIL:
        r = load_robot(u); i = r.links.index("base_link_inertia"); m = r.sphere_link == i
        T = r.link_pose(np.zeros((1, r.dof)), "base_link_inertia")[0]
        z = (r.sphere_center[m] @ T[:3, :3].T + T[:3, 3])[:, 2] - r.sphere_radius[m]
        assert z.min() >= -1e-9


def test_ur5e_files_say_where_they_come_from():
    for u in FIXED + RAIL:
        head = u.read_text()[:600]
        assert "Universal_Robots_ROS2_Description" in head and "BSD-3-Clause" in head and "foam" in head
        assert "cuRobo" not in head and "NVIDIA" not in head
