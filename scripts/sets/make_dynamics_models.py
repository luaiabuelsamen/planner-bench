"""Write the rigid-body models the torque track uses (src/planner_bench/dynamics_models/), from the manufacturers'
description files. Run once; the outputs are committed.

    source /opt/ros/humble/setup.bash && python scripts/sets/make_dynamics_models.py FRANKA_INERTIAL_YAML FRANKA_JOINT_LIMITS_YAML

  ur5e.urdf, ur5.urdf   Universal Robots' ur_description (the ROS package installed here, version printed into the
                        file), expanded with xacro; visuals, collisions and controller tags removed. Masses and centres
                        of mass are UR's (config/<type>/physical_parameters.yaml); the inertia tensors are the cylinder
                        approximations that package computes from them. Effort limits: config/<type>/joint_limits.yaml.
  panda.urdf            the kinematic tree of the benchmark's Panda model (VAMP's panda URDF, which is Franka's), with
                        every <inertial> replaced by franka_description's robots/common/inertial.yaml and the effort
                        limits by its robots/panda/joint_limits.yaml (frankaemika/franka_ros, branch develop). That file
                        says its values are not official: they are the identification of Gaz et al., RA-L 2019.
"""
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "src" / "planner_bench" / "dynamics_models"
DROP = ("visual", "collision")


def strip(root):
    for link in root.findall("link"):
        for tag in DROP:
            for el in link.findall(tag):
                link.remove(el)
    for el in list(root):
        if el.tag not in ("link", "joint"):
            root.remove(el)
    return root


def write(root, path, note):
    ET.indent(root)
    path.write_text(f"<!-- {note} Written by scripts/sets/make_dynamics_models.py. -->\n" + ET.tostring(root, encoding="unicode") + "\n")


def ur(kind):
    ver = subprocess.run("dpkg-query -W -f='${Version}' ros-humble-ur-description", shell=True, capture_output=True, text=True).stdout.split("-")[0]
    xml = subprocess.run(["xacro", "/opt/ros/humble/share/ur_description/urdf/ur.urdf.xacro", f"ur_type:={kind}", f"name:={kind}"],
                         capture_output=True, text=True, check=True).stdout
    write(strip(ET.fromstring(xml)), OUT / f"{kind}.urdf",
          f"Universal Robots ur_description {ver} (BSD-3-Clause), ur_type {kind}: joints, inertials and effort limits only.")


def panda(inertial_yaml, limits_yaml):
    I = yaml.safe_load(Path(inertial_yaml).read_text()); L = yaml.safe_load(Path(limits_yaml).read_text())
    root = strip(ET.fromstring((ROOT / "src/planner_bench/sets/mbm_panda/panda_spherized.urdf").read_text()))
    for link in root.findall("link"):
        for el in link.findall("inertial"):
            link.remove(el)
        key = link.get("name").replace("panda_", "")
        if key in I:
            d = I[key]; i = d["inertia"]
            el = ET.SubElement(link, "inertial")
            ET.SubElement(el, "origin", xyz=str(d["origin"]["xyz"]), rpy=str(d["origin"]["rpy"]))
            ET.SubElement(el, "mass", value=repr(float(d["mass"])))
            ET.SubElement(el, "inertia", ixx=repr(float(i["xx"])), ixy=repr(float(i["xy"])), ixz=repr(float(i["xz"])),
                          iyy=repr(float(i["yy"])), iyz=repr(float(i["yz"])), izz=repr(float(i["zz"])))
    for j in root.findall("joint"):
        key = j.get("name").replace("panda_", "")
        if key in L and j.find("limit") is not None:
            j.find("limit").set("effort", repr(float(L[key]["limit"]["effort"])))
    write(root, OUT / "panda.urdf",
          "Kinematic tree of the benchmark's Panda model; inertials from franka_description robots/common/inertial.yaml and effort limits "
          "from robots/panda/joint_limits.yaml (frankaemika/franka_ros, develop, Apache-2.0). Those inertials are not official Franka "
          "values: they are the identification of Gaz et al., RA-L 2019.")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    ur("ur5e"); ur("ur5"); panda(sys.argv[1], sys.argv[2])
    print("wrote", sorted(p.name for p in OUT.glob("*.urdf")))
