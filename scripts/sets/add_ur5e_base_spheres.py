"""Collision spheres for the UR5e's base (third review, item 7c), added to the UR5e model files.

    python scripts/sets/add_ur5e_base_spheres.py [--description ~/src/Universal_Robots_ROS2_Description] [--repo .] [--out DIR]
    (a Python with trimesh and xacro on PATH, as scripts/sets/make_ur5e_spheres.py; foam is not needed)

Up to v0.6 the base (`base_link_inertia`) carried no spheres, so the arm against its own base was never checked. foam's
cover of the base mesh reaches 28 to 41 mm below the mounting plane (tried with 2 to 6 spheres), and in the UR5e example
the base stands on a support 2 mm below the plane, so a full cover would collide with the support in every query.

Method. The base mesh is a cylinder of radius 75.5 mm and height 99 mm on the mounting plane (z = 0 of its link frame).
Its lowest ZMIN (20 mm, the mounting flange) is left out; the rest is covered by K spheres on a ring (radial distance
RHO, centre height ZC) and one sphere on the axis (centre height Z0), each with its lowest point on the mounting plane
(radius = centre height), so no sphere reaches below the plane. K, RHO, ZC and Z0 are the smallest cover (fewest
spheres, then least volume) on a grid that leaves no mesh point above ZMIN more than TOL outside (checked on FIT
points of the surface and every vertex; independent check on CHECK points). Reported: the cover's largest gap above
ZMIN, the largest gap of the flange (which is not covered), how far the spheres reach past the mesh.

The rail of the rail variants has no geometry in any source model (Universal Robots' description has none, and the rail
model the files follow has none); its carriage is the base's mounting plate, so the base spheres, which ride on the
rail joint, are what the "rail mount" gets. Nothing is added for the fixed rail below the mounting plane.

The base against the upper arm cannot be checked with covering spheres: their meshes come within 0.02 mm at the
shoulder (results/diagnostics/ur5e_base_upper_arm_pair.json), so the two covers overlap in every configuration. That
pair is written into the four SRDFs as not checked (docs/record/runs.md, S3).

Writes the base spheres into the four UR5e URDFs (sets/ur5e_pillars, sets/ur5e_rail_pillars, sets/ur5e_rail_free,
examples/ur5e_cell) under DIR (default: the repository's src/planner_bench), leaving every other sphere as it is, and the
report results/diagnostics/ur5e_base_spheres.json (under --repo, or DIR's parent with --out).
"""
import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from make_ur5e_spheres import expand_xacro, gaps, git_rev  # noqa: E402
from spherize_urdf import link_mesh  # noqa: E402

ZMIN, TOL, FIT, CHECK, SEED = 0.020, 1e-3, 60_000, 200_000, 0
SRDFS = ["sets/ur5e_pillars/ur5e.srdf", "sets/ur5e_rail_pillars/ur5e_rail.srdf", "sets/ur5e_rail_free/ur5e_rail.srdf", "examples/ur5e_cell/ur5e.srdf"]
PAIR = ('  <disable_collisions link1="base_link_inertia" link2="upper_arm_link" reason="Base spheres (third review, item 7c): '
        "UR's meshes come within 0.02 mm at the shoulder (dense sampling, scripts/sets/ur5e_never_pairs.py --sample-only), so covering "
        'spheres overlap in every configuration; not checked, as before the base had spheres" />\n')
FILES = ["sets/ur5e_pillars/ur5e_spherized.urdf", "sets/ur5e_rail_pillars/ur5e_rail_spherized.urdf",
         "sets/ur5e_rail_free/ur5e_rail_spherized.urdf", "examples/ur5e_cell/ur5e_spherized.urdf"]


def ring(k, rho, zc, z0):
    a = np.arange(k) * 2 * np.pi / k
    C = np.vstack([np.c_[rho * np.cos(a), rho * np.sin(a), np.full(k, zc)], [0.0, 0.0, z0]])
    return C, np.append(np.full(k, zc), z0)


def fit(mesh):
    P = np.vstack([trimesh.sample.sample_surface_even(mesh, FIT, seed=SEED)[0], mesh.vertices]); P = P[P[:, 2] >= ZMIN]
    best = None
    for k in (4, 5, 6, 7, 8, 10, 12):
        for rho in np.arange(0.030, 0.0651, 0.005):
            for zc in np.arange(0.035, 0.0701, 0.0025):
                for z0 in np.arange(0.040, 0.0901, 0.005):
                    C, R = ring(k, rho, zc, z0)
                    if gaps(P, C, R).max() <= TOL:
                        vol = float((4 / 3 * np.pi * R ** 3).sum())
                        if best is None or (k, vol) < best[:2]:
                            best = (k, vol, float(rho), float(zc), float(z0))
        if best is not None:
            break
    k, vol, rho, zc, z0 = best
    C, R = ring(k, rho, zc, z0)
    chk = trimesh.sample.sample_surface_even(mesh, CHECK, seed=SEED + 1)[0]
    above, flange = chk[chk[:, 2] >= ZMIN], chk[chk[:, 2] < ZMIN]
    rng = np.random.default_rng(SEED); u = rng.normal(size=(800, 3)); u /= np.linalg.norm(u, axis=1, keepdims=True)
    B = (C[:, None] + R[:, None, None] * u[None]).reshape(-1, 3); B = B[gaps(B, C, R) > -1e-6]
    past = np.maximum(-trimesh.proximity.signed_distance(mesh, B), 0.0)
    info = {"spheres": int(len(R)), "ring": {"k": k, "rho_m": rho, "centre_z_m": zc}, "axis_centre_z_m": z0,
            "covered_above_m": ZMIN, "tolerance_m": TOL, "uncovered_max_above_m": float(max(0.0, gaps(above, C, R).max())),
            "flange_uncovered_max_m": float(max(0.0, gaps(flange, C, R).max())) if len(flange) else 0.0,
            "lowest_point_z_m": float((C[:, 2] - R).min()), "reach_past_mesh_mean_m": float(past.mean()),
            "reach_past_mesh_max_m": float(past.max()), "centres_m": C.tolist(), "radii_m": R.tolist()}
    return C, R, info


def add(urdf_path, C, R, note):
    txt = Path(urdf_path).read_text()
    root = ET.fromstring(txt)
    link = next(l for l in root.findall("link") if l.get("name") == "base_link_inertia")
    for e in link.findall("collision"):
        link.remove(e)
    for c, r in zip(C, R):
        cl = ET.SubElement(link, "collision")
        ET.SubElement(cl, "origin", xyz=" ".join(f"{v:.6f}" for v in c), rpy="0 0 0")
        ET.SubElement(ET.SubElement(cl, "geometry"), "sphere", radius=f"{r:.6f}")
    ET.indent(root, space="  ")
    head = txt[:txt.index("<robot")]
    if "base spheres" not in head:
        head = head.replace("-->", f"\n     {note} -->", 1)
    Path(urdf_path).write_text(head + ET.tostring(root, encoding="unicode") + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--description", default=str(Path.home() / "src/Universal_Robots_ROS2_Description"))
    ap.add_argument("--repo", default=str(HERE.parent)); ap.add_argument("--out", default=None)
    a = ap.parse_args()
    pkg = Path(a.out) if a.out else Path(a.repo) / "src/planner_bench"
    links = {l.get("name"): l for l in ET.fromstring(expand_xacro(a.description)).findall("link")}
    mesh = trimesh.util.concatenate([link_mesh(c, a.description) for c in links["base_link_inertia"].findall("collision")])
    C, R, info = fit(mesh)
    info["description"] = f"Universal_Robots_ROS2_Description {git_rev(a.description)[:7]}, meshes/ur5e/collision/base.stl"
    note = (f"Base spheres (third review, item 7c): {info['spheres']} spheres covering the base mesh above its lowest "
            f"{ZMIN * 1e3:.0f} mm (the mounting flange), none below the mounting plane, by scripts/sets/add_ur5e_base_spheres.py.")
    for f in FILES:
        add(pkg / f, C, R, note)
    for f in SRDFS:                       # the base against the upper arm is not checked (docs/record/runs.md, S3)
        t = (pkg / f).read_text()
        if 'link1="base_link_inertia" link2="upper_arm_link"' not in t:
            (pkg / f).write_text(t.replace("</robot>", PAIR + "</robot>"))
    rep = (Path(a.out).parent if a.out else Path(a.repo)) / "results/diagnostics/ur5e_base_spheres.json"
    rep.parent.mkdir(parents=True, exist_ok=True); rep.write_text(json.dumps(info, indent=1))
    print(json.dumps({k: v for k, v in info.items() if k not in ("centres_m", "radii_m")}, indent=1))


if __name__ == "__main__":
    main()
