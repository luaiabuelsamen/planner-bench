"""Sphere models of the UR5e for the three UR5e problem sets, fitted to Universal Robots' own collision meshes.

    source /opt/ros/humble/setup.bash        # for xacro and the ur_description package (BSD-3-Clause)
    python scripts/sets/make_ur5e_set_spheres.py [--margin 0.03] [--out src/planner_bench/sets]

Why: the sphere models these sets were imported with derive from cuRobo's robot configs, which are under NVIDIA's
non-commercial licence. This script makes replacements from material that is BSD-3-Clause, the way the UR5e example's
model was made:
  1. Universal Robots' ur_description is expanded with xacro to a URDF whose links carry UR's collision meshes.
  2. scripts/sets/spherize_urdf.py fits spheres to the mesh of each moving link (shoulder, upper arm, forearm, three wrist
     links): every point of the mesh surface is inside a sphere, and no sphere reaches further past the mesh than about
     `--margin`. The base is left without spheres, as in the models being replaced: the scenes of these sets put the
     table and the floor at the mounting plane.
  3. The spheres are written into copies of the sets' robot files (same joints, same limits, same link names), as
     <set>/ur5e_spherized_ur.urdf and <set>/ur5e_rail_spherized_ur.urdf, and the self-collision pairs are taken from the
     UR5e example's SRDF (pairs joined by a joint, and pairs whose meshes never touch in 200,000 random configurations:
     scripts/sets/make_ur5e_example.py), as <set>/ur5e_ur.srdf and <set>/ur5e_rail_ur.srdf.
Prints and writes the fit error per link: how far the spheres reach past the mesh (median and largest), and the largest
part of the mesh left uncovered (0 by construction). Needs trimesh and rtree.
"""
import argparse
import json
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
from spherize_urdf import fit, link_mesh  # noqa: E402

LINKS = ["shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"]
SETS = {"ur5e_pillars": ("ur5e_spherized.urdf", "ur5e_spherized_ur.urdf", "ur5e_ur.srdf"),
        "ur5e_rail_pillars": ("ur5e_rail_spherized.urdf", "ur5e_rail_spherized_ur.urdf", "ur5e_rail_ur.srdf"),
        "ur5e_rail_free": ("ur5e_rail_spherized.urdf", "ur5e_rail_spherized_ur.urdf", "ur5e_rail_ur.srdf")}
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--margin", type=float, default=0.03); ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--description", default="/opt/ros/humble/share/ur_description"); ap.add_argument("--out", default="src/planner_bench/sets")
ap.add_argument("--example-srdf", default="src/planner_bench/examples/ur5e_cell/ur5e.srdf")
ap.add_argument("--report", default="results/diagnostics/ur5e_spheres_fit.json")
a = ap.parse_args()

ver = subprocess.run("dpkg-query -W -f='${Version}' ros-humble-ur-description", shell=True, capture_output=True, text=True).stdout.split("-")[0]
xml = subprocess.run(["xacro", f"{a.description}/urdf/ur.urdf.xacro", "ur_type:=ur5e", "name:=ur5e"], capture_output=True, text=True, check=True).stdout
mesh_urdf = ET.fromstring(xml); rng = np.random.default_rng(a.seed)
spheres, report = {}, {"source": f"Universal Robots ur_description {ver} (BSD-3-Clause), UR5e collision meshes", "margin_m": a.margin, "seed": a.seed,
                       "method": "scripts/sets/spherize_urdf.py: greedy cover of the mesh surface by spheres centred inside the mesh", "links": {}}
for link in mesh_urdf.findall("link"):
    if link.get("name") not in LINKS:
        continue
    meshes = [link_mesh(c, a.description) for c in link.findall("collision") if c.find("geometry/mesh") is not None]
    C, R, info = fit(trimesh.util.concatenate(meshes), a.margin, rng)
    spheres[link.get("name")] = (C, R); report["links"][link.get("name")] = info
    print(f"{link.get('name'):16s} {info['spheres']:3d} spheres; reach past the mesh: median {info['reach_past_mesh_median_m'] * 1e3:.1f} mm, "
          f"largest {info['reach_past_mesh_max_m'] * 1e3:.1f} mm; uncovered {info['uncovered_max_m'] * 1e3:.2f} mm")
assert sorted(spheres) == sorted(LINKS), sorted(spheres)
report["spheres"] = int(sum(len(R) for _, R in spheres.values()))
report["reach_past_mesh_max_m"] = max(v["reach_past_mesh_max_m"] for v in report["links"].values())
report["reach_past_mesh_median_m"] = float(np.median([v["reach_past_mesh_median_m"] for v in report["links"].values()]))
report["uncovered_max_m"] = max(v["uncovered_max_m"] for v in report["links"].values())

note = (f"Collision spheres fitted to the UR5e collision meshes of Universal Robots' ur_description {ver} (BSD-3-Clause) by\n"
        f"     scripts/sets/make_ur5e_set_spheres.py (margin {a.margin:g} m, seed {a.seed}); joints and limits as in the file it replaces.")
ex = ET.parse(a.example_srdf).getroot()
for st, (src, dst, srdf) in SETS.items():
    d = Path(a.out) / st; tree = ET.parse(d / src); root = tree.getroot()
    for link in root.findall("link"):
        for c in link.findall("collision"):
            link.remove(c)
        if link.get("name") in spheres:
            for c, r in zip(*spheres[link.get("name")]):
                cl = ET.SubElement(link, "collision")
                ET.SubElement(cl, "origin", xyz=" ".join(f"{v:.5f}" for v in c), rpy="0 0 0")
                ET.SubElement(ET.SubElement(cl, "geometry"), "sphere", radius=f"{r:.5f}")
    ET.indent(tree, space="  ")
    (d / dst).write_text(f"<?xml version=\"1.0\"?>\n<!-- {note} -->\n" + ET.tostring(root, encoding="unicode") + "\n")
    names = {l.get("name") for l in root.findall("link")}
    out = ET.Element("robot", name=root.get("name"))
    for dc in ex.findall("disable_collisions"):               # the example's pairs, for the links this robot has
        if dc.get("link1") in names and dc.get("link2") in names:
            ET.SubElement(out, "disable_collisions", link1=dc.get("link1"), link2=dc.get("link2"), reason=dc.get("reason", "Never"))
    ET.indent(out, space="  ")
    (d / srdf).write_text("<?xml version=\"1.0\"?>\n<!-- Self-collision pairs from the UR5e example's SRDF (scripts/sets/make_ur5e_example.py: tested on Universal Robots' meshes). -->\n"
                          + ET.tostring(out, encoding="unicode") + "\n")
    print("wrote", d / dst, "and", d / srdf)
Path(a.report).parent.mkdir(parents=True, exist_ok=True); Path(a.report).write_text(json.dumps(report, indent=1))
print(f"{report['spheres']} spheres; reach past the mesh: largest {report['reach_past_mesh_max_m'] * 1e3:.1f} mm; fit report in {a.report}")
