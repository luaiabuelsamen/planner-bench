"""Torque track: known answers for the inverse dynamics, and the model checks it relies on."""
from pathlib import Path

import numpy as np
import pytest

pin = pytest.importorskip("pinocchio")

from planner_bench.config import load_setup
from planner_bench.tracks import torque

SETS = Path(torque.__file__).resolve().parents[1] / "sets"
G = 9.81


@pytest.fixture(scope="module")
def ur5e():
    s = load_setup(SETS / "ur5e_pillars" / "setup.yaml", "r9")
    return s, torque.build(s.robot, s.robot_cfg)


def test_ur5e_model_carries_the_manufacturers_masses(ur5e):
    _, d = ur5e
    # ur_description config/ur5e/physical_parameters.yaml: shoulder, upper arm, forearm, wrists 1 to 3
    assert [round(i.mass, 3) for i in d.model.inertias[1:]] == [3.761, 8.058, 2.846, 1.37, 1.3, 0.365]
    assert d.limit.tolist() == [150, 150, 150, 28, 28, 28] and d.gripper_kg == 0


def test_static_torque_of_the_outstretched_ur5e_is_the_sum_of_moments(ur5e):
    """Arm horizontal along -x of the base (all joints zero): the shoulder-lift torque is g times the sum of
    mass times horizontal distance, with the distances read off the description file by hand."""
    _, d = ur5e
    z = np.zeros(6)
    # horizontal distance of each centre of mass from the shoulder axis: upper arm 0.2125; forearm 0.425 + 0.2422;
    # the three wrists and the tool flange all sit at 0.425 + 0.3922 (their offsets are along the joint axes, y or z)
    moment = 8.058 * 0.2125 + 2.846 * (0.425 + 0.2422) + (1.37 + 1.3 + 0.365) * 0.8172
    tau = d.torques(z, z, z)[0]
    assert abs(abs(tau[1]) - G * moment) < 0.005 * G * moment
    tau5 = d.torques(z, z, z, 5.0)[0]
    assert abs(abs(tau5[1]) - G * (moment + 5.0 * 0.8172)) < 0.005 * G * (moment + 5 * 0.8172)
    assert np.all(np.abs(tau5) < d.limit), "the rated payload held still at full reach must be within the limits"


def test_point_mass_pendulum_known_answer():
    """One revolute joint about y, a 2 kg point mass 0.5 m out along x: tau = m L^2 qdd - m g L cos(q)
    (a positive turn about y takes +x towards -z, so gravity helps and the holding torque is negative)."""
    urdf = """<robot name="p"><link name="base"/><link name="arm"><inertial><origin xyz="0.5 0 0"/><mass value="2"/>
      <inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0"/></inertial></link>
      <joint name="j" type="revolute"><parent link="base"/><child link="arm"/><axis xyz="0 1 0"/>
      <limit lower="-3" upper="3" effort="10" velocity="1"/></joint></robot>"""
    m = pin.buildModelFromXML(urdf); data = m.createData()
    for q, qdd in ((0.0, 0.0), (0.7, 0.0), (0.0, 3.0), (-0.4, -2.0)):
        tau = pin.rnea(m, data, np.array([q]), np.zeros(1), np.array([qdd]))[0]
        assert abs(tau - (2 * 0.25 * qdd - 2 * G * 0.5 * np.cos(q))) < 1e-9


def test_torque_is_affine_in_the_payload(ur5e):
    s, d = ur5e
    rng = np.random.default_rng(1); q, v, a = rng.uniform(-1, 1, (3, 5, 6))
    five = d.model.copy(); ee = d.model.frames[d.model.getFrameId("tool0")]
    five.inertias[ee.parentJoint] = five.inertias[ee.parentJoint] + pin.Inertia(5.0, ee.placement.translation, np.zeros((3, 3)))
    data = five.createData()
    direct = np.array([pin.rnea(five, data, q[i], v[i], a[i]) for i in range(5)])
    assert np.allclose(d.torques(q, v, a, 5.0)[:, d.cols], direct, atol=1e-9)
    pk = d.peak_ratios(q, v, a)
    assert abs(pk[3][0] - (np.abs(d.torques(q, v, a, 5.0)) / d.limit).max()) < 1e-9


@pytest.mark.parametrize("st", ["ur5e_pillars", "ur5e_rail_pillars", "ur5_mbm", "panda_mbm"])
def test_dynamics_model_is_the_benchmarks_mechanism(st):
    """The Pinocchio model's tool frame is where the shared model's forward kinematics puts it."""
    s = load_setup(SETS / st / "setup.yaml", "r9"); d = torque.build(s.robot, s.robot_cfg)
    ee = s.robot_cfg["end_effector"]; data = d.model.createData(); rng = np.random.default_rng(0)
    for _ in range(5):
        q = rng.uniform(-1, 1, s.robot.dof)
        pin.framesForwardKinematics(d.model, data, q[d.cols])
        assert np.allclose(data.oMf[d.model.getFrameId(ee)].homogeneous, s.robot.link_pose(q[None], ee)[0], atol=1e-6)


def test_a_different_mechanism_is_refused():
    s = load_setup(SETS / "ur5e_pillars" / "setup.yaml", "r9")
    with pytest.raises(ValueError, match="differ"):
        torque.build(s.robot, s.robot_cfg, model_name="ur5")      # the UR5's links are other lengths


def test_rating_counts_the_gripper():
    s = load_setup(SETS / "panda_mbm" / "setup.yaml", "r9"); d = torque.build(s.robot, s.robot_cfg)
    assert abs(d.gripper_kg - 0.76) < 1e-9 and d.rated(1.0) and not d.rated(3.0)   # Franka: 3 kg including the hand
    s = load_setup(SETS / "ur5e_rail_pillars" / "setup.yaml", "r9"); d = torque.build(s.robot, s.robot_cfg)
    assert np.isnan(d.limit[0]) and d.rated(5.0)                 # the rail has no manufacturer's limit: not judged


def test_summary_counts_only_rated_payloads():
    res = {"payloads_kg": [0.0, 3.0], "sets": {"a": {"payload_within_rating": [True, False], "planners": {"p": {"records": [{"peak_ratio": [0.5, 2.0]}]}}},
                                               "b": {"payload_within_rating": [True, True], "planners": {"p": {"records": [{"peak_ratio": [1.2, 0.9]}]}}}}}
    s = torque.summarize(res, "p")
    assert (s[0]["runs"], s[0]["within"], s[0]["max_ratio"]) == (2, 1, 1.2) and (s[1]["runs"], s[1]["within"]) == (1, 1)


def test_static_torques_agree_with_universal_robots_own_controller(ur5e):
    """At rest at this configuration, with no payload, the UR controller simulator (URControl 10.x, robot type UR5e)
    reported these target joint torques over RTDE (`target_moment`); recorded 2026-11-24, docs/record/runs.md, T3 amendment 2.
    The configuration is the controller's reading rounded to a milliradian, hence the tolerance."""
    _, d = ur5e
    q = np.array([-1.679, -2.706, -0.546, 1.26, -1.992, -0.561])
    controller = np.array([0.0, 53.97, 16.47, -1.88, -0.21, 0.0])
    assert np.abs(d.torques(q, 0 * q, 0 * q)[0] - controller).max() < 0.15
