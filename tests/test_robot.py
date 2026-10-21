import numpy as np

from conftest import DATA
from planner_bench.robot import load_robot, strip_mimic


def test_fk_matches_planar_kinematics(two_link):
    q = np.array([[0.3, -0.7], [1.2, 0.4]])
    C = two_link.spheres(q)                      # spheres: base, l1, l2, tool
    for k, (a, b) in enumerate(q):
        l1 = np.array([0.5 * np.cos(a), 0.5 * np.sin(a), 0.1])
        elbow = np.array([np.cos(a), np.sin(a), 0.1])
        l2 = elbow + 0.5 * np.array([np.cos(a + b), np.sin(a + b), 0])
        tool = elbow + np.array([np.cos(a + b), np.sin(a + b), 0])
        np.testing.assert_allclose(C[k], [[0, 0, 0], l1, l2, tool], atol=1e-12)


def test_limits_and_order(two_link):
    assert two_link.dof_names == ["j1", "j2"]
    np.testing.assert_allclose(two_link.lower, [-3, -3]); np.testing.assert_allclose(two_link.urdf_velocity, [2, 2])


def test_self_pairs_follow_srdf_and_rigid_bodies(two_link):
    links = [two_link.links[two_link.sphere_link[i]] for i in range(len(two_link.sphere_radius))]
    pairs = {frozenset((links[a], links[b])) for a, b in two_link.self_pairs}
    # base-l1 and l1-l2 disabled in the SRDF; tool is fixed to l2, so tool-l1 is disabled with l1-l2, and l2-tool is one body
    assert pairs == {frozenset(("base", "l2")), frozenset(("base", "tool"))}


def test_self_collision_detected(two_link):
    # folded back, the tool sphere (r 0.02) ends 0.1 m above the base sphere (r 0.09): they overlap
    assert two_link.self_distance(np.array([[0.0, np.pi * 0.999]]))[0] < 0
    assert two_link.self_distance(np.array([[0.0, 0.0]]))[0] > 0


def test_planned_joint_subset():
    r = load_robot(DATA / "two_link.urdf", joints=["j2"], fixed_values={"j1": np.pi / 2})
    C = r.spheres(np.array([[0.0]]))
    np.testing.assert_allclose(C[0, 1], [0, 0.5, 0.1], atol=1e-12)


def test_strip_mimic():
    t = '<joint name="a"><mimic joint="b"></mimic></joint><joint name="c"><mimic joint="d" multiplier="1"/></joint>'
    assert "mimic" not in strip_mimic(t)
