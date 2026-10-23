import xml.etree.ElementTree as ET

from conftest import DATA
from planner_bench.config import load_setup
from planner_bench.planners.curobo_planner import robot_cfg, world_cfg
from planner_bench.planners.pyroki_planner import shared_urdf_text


def test_shared_urdf_carries_the_shared_velocity_limits():
    s = load_setup(DATA / "setup.yaml")
    root = ET.fromstring(shared_urdf_text(s))
    vel = {j.get("name"): float(j.find("limit").get("velocity")) for j in root.findall("joint") if j.find("limit") is not None}
    assert vel == {"j1": 2.0, "j2": 2.0}


def test_curobo_config_uses_the_shared_spheres_and_pairs():
    s = load_setup(DATA / "setup.yaml")
    k = robot_cfg(s, "/tmp/x.urdf")["kinematics"]
    assert sum(len(v) for v in k["collision_spheres"].values()) == len(s.robot.sphere_radius)
    assert k["collision_sphere_buffer"] == 0.0 and k["cspace"]["joint_names"] == ["j1", "j2"]
    # checked pairs: base-l2 and base-tool; every other pair ignored
    assert "l2" not in k["self_collision_ignore"]["base"] and "tool" not in k["self_collision_ignore"]["base"]
    assert "l1" in k["self_collision_ignore"]["base"]
    w = world_cfg(s.queries[1].scene)
    assert list(w["cuboid"]) == ["box0"] and w["cuboid"]["box0"]["dims"] == [0.6, 0.1, 0.6]


def test_curobo_world_has_only_cuboids():
    """cuRobo's PRIMITIVE checker loads cuboids only: every obstacle must reach it as one."""
    from planner_bench.planners.curobo_planner import world_cfg
    from planner_bench.scene import Scene
    sc = Scene.from_dict({"box": [{"position": [0.5, 0, 0], "half_extents": [0.1, 0.1, 0.1], "orientation_quat_xyzw": [0, 0, 0, 1]}],
                          "sphere": [{"position": [0, -0.5, 0.5], "radius": 0.1}],
                          "cylinder": [{"position": [0.4, 0.4, 0.6], "radius": 0.06, "length": 1.2, "orientation_quat_xyzw": [0, 0, 0, 1]}]})
    w = world_cfg(sc)
    assert set(w) == {"cuboid"} and len(w["cuboid"]) == 3
    s = w["cuboid"]["sphere0"]
    assert s["dims"] == [0.2, 0.2, 0.2] and s["pose"][:3] == [0.0, -0.5, 0.5]
