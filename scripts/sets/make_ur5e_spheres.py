"""The UR5e robot files of the benchmark, made only from Universal Robots' own description files and the foam tool.

    python scripts/sets/make_ur5e_spheres.py --description ~/src/Universal_Robots_ROS2_Description --foam ~/src/foam
    (run it with a Python that has trimesh, rtree, xmltodict and fire: foam's own requirements; needs `xacro` from ROS)

Inputs
  - Universal Robots' Universal_Robots_ROS2_Description (BSD-3-Clause), a git checkout: `urdf/ur.urdf.xacro` expanded
    with ur_type:=ur5e gives the joints, limits, inertials and the UR5e collision meshes (meshes/ur5e/collision/*.stl).
  - Universal Robots' ur_moveit_config SRDF (`srdf/ur_macro.srdf.xacro`, Apache-2.0 by its package.xml, from
    Universal_Robots_ROS2_Driver; the copy installed with ROS 2 Humble): its <disable_collisions> pairs are skipped in
    self-collision checking, and so is every pair that results/diagnostics/ur5e_never_pairs.json found never in contact on
    UR's meshes by dense sampling over the whole range of the joints between them (scripts/sets/ur5e_never_pairs.py; MoveIt's
    "Never" criterion, which is itself a sampling criterion; not a proof).
    Nothing else is skipped.
  - foam (github.com/CoMMALab/foam, MIT), a git checkout with SphereTree's programs built (makeTreeMedial; and
    Manifold and the mesh simplifier, which foam calls when SphereTree rejects a mesh). foam is used as a tool only:
    nothing of it, or of SphereTree (whose licence allows educational, research and non-profit use), is copied into
    this repository. The spheres it outputs are data computed from Universal Robots' meshes.

Method, per moving link (shoulder, upper arm, forearm, three wrist links)
  1. foam's `spherize_mesh` with SphereTree's medial-axis method and foam's default parameters (FOAM_PARAMS below),
     depth 1, `branch` = the number of spheres asked for (BRANCH below; 30 in all, the old model had 27).
  2. Coverage: every point of a dense sample of the mesh surface (FIT_SAMPLES points plus every vertex) that is
     outside all spheres is assigned to the sphere it is nearest to leaving, and that sphere's radius grows just enough
     to contain it. foam's spheres cover SphereTree's own sample of the surface (5,000 points); this closes the gaps
     between those points, by the amount reported as `grown_max_m`.
  3. Check, on an independent sample (CHECK_SAMPLES points, another seed): no mesh point may be outside the spheres by
     more than --tolerance (default 1 mm); the script stops otherwise. Reported: the largest gap found.
  4. Over-approximation, reported per link: how far the spheres reach past the mesh, measured on points of the
     spheres' union boundary (mean, median, largest; distance to the mesh surface, 0 inside), and the union's volume
     over the mesh's volume (Monte Carlo).
  The base (base_link_inertia) gets no spheres, as in the model replaced: in every scene that uses these files it
  stands on a table, floor or mounting box that is itself an obstacle 2 mm to 100 mm below it, so a cover of the base
  would touch the support. The linear rail of the rail variants is not modelled either: it is fixed, below the
  mounting plane, and in `ur5e_rail_pillars` under the floor obstacle (docs/record/decisions.md).

Outputs (in the repository)
  sets/ur5e_pillars/ur5e_spherized.urdf, ur5e.srdf; sets/ur5e_rail_pillars and sets/ur5e_rail_free: ur5e_rail_spherized.urdf,
  ur5e_rail.srdf (the same arm on a prismatic joint `base_x` along x, -1 m to 1 m, as before);
  examples/ur5e_cell/ur5e_spherized.urdf, ur5e.srdf; scripts/build/vamp_modules/*.json (Cricket configs, built by
  scripts/build/build_vamp.sh); results/diagnostics/ur5e_spheres_foam.json (the fit report).
"""
import argparse
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from spherize_urdf import link_mesh  # noqa: E402

BRANCH = {"shoulder_link": 4, "upper_arm_link": 8, "forearm_link": 8, "wrist_1_link": 4, "wrist_2_link": 4, "wrist_3_link": 2}
# foam's defaults (scripts/generate_spheres.py of foam 116928f), written out so that the run does not depend on them
FOAM_PARAMS = dict(depth=1, method="medial", testerLevels=2, numCover=5000, minCover=5, initSpheres=1000, minSpheres=200,
                   erFact=2, expand=True, merge=True, burst=False, optimise=True, maxOptLevel=1, balExcess=0.05, verify=True,
                   num_samples=500, min_samples=1)
FOAM_PROCESS = dict(manifold_leaves=1000, ratio=0.2)
FIT_SAMPLES, CHECK_SAMPLES = 100_000, 200_000
RAIL = {"lower": -1.0, "upper": 1.0, "velocity": 1.0, "effort": 1000.0}   # as in the files replaced (vamp-bench's rail)


def git_rev(d):
    return subprocess.run(["git", "-C", str(d), "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()


def expand_xacro(description):
    """xacro on the checkout itself (not an installed ur_description): a throwaway ament prefix points at it."""
    with tempfile.TemporaryDirectory() as tmp:
        idx = Path(tmp, "share/ament_index/resource_index/packages"); idx.mkdir(parents=True)
        (idx / "ur_description").touch(); os.symlink(Path(description).resolve(), Path(tmp, "share/ur_description"))
        env = dict(os.environ, AMENT_PREFIX_PATH=tmp + os.pathsep + os.environ.get("AMENT_PREFIX_PATH", ""))
        return subprocess.run(["xacro", str(Path(description, "urdf/ur.urdf.xacro")), "ur_type:=ur5e", "name:=ur5e"],
                              capture_output=True, text=True, check=True, env=env).stdout


def gaps(P, C, R):
    """Signed distance of each point to the union of spheres (positive: outside every sphere)."""
    out = np.empty(len(P))
    for i in range(0, len(P), 20000):
        out[i:i + 20000] = (np.linalg.norm(P[i:i + 20000, None] - C[None], axis=-1) - R[None]).min(1)
    return out


def foam_spheres(name, mesh, branch, foam_dir):
    sys.path.insert(0, str(foam_dir))
    import foam                                                      # noqa: E402
    with contextlib.redirect_stdout(io.StringIO()):
        levels = foam.spherize_mesh(name, mesh, spherization_kwargs=dict(FOAM_PARAMS, branch=branch), process_kwargs=FOAM_PROCESS)
    lv = levels[-1]
    return np.array([s.origin for s in lv.spheres], float), np.array([s.radius for s in lv.spheres], float)


def fit_link(name, mesh, branch, foam_dir, tol, seed):
    C, R = foam_spheres(name, mesh, branch, foam_dir)
    fitP = np.vstack([trimesh.sample.sample_surface_even(mesh, FIT_SAMPLES, seed=seed)[0], mesh.vertices])
    g0 = gaps(fitP, C, R)
    R0 = R.copy()
    out = g0 > 0
    if out.any():                                                    # grow the sphere each uncovered point is nearest to
        P = fitP[out]
        k = np.argmin(np.linalg.norm(P[:, None] - C[None], axis=-1) - R[None], axis=1)
        for i in np.unique(k):
            R[i] = max(R[i], float(np.linalg.norm(P[k == i] - C[i], axis=-1).max()) + 1e-6)
    chk = trimesh.sample.sample_surface_even(mesh, CHECK_SAMPLES, seed=seed + 1)[0]
    unc = float(max(0.0, gaps(chk, C, R).max()))
    if unc > tol:
        raise SystemExit(f"{name}: a mesh point is {unc * 1e3:.2f} mm outside the spheres (tolerance {tol * 1e3:.1f} mm)")
    rng = np.random.default_rng(seed)
    u = rng.normal(size=(800, 3)); u /= np.linalg.norm(u, axis=1, keepdims=True)
    B = (C[:, None] + R[:, None, None] * u[None]).reshape(-1, 3)
    B = B[gaps(B, C, R) > -1e-6]                                     # points on the union's boundary only
    past = np.maximum(-trimesh.proximity.signed_distance(mesh, B), 0.0)
    lo, hi = (C - R[:, None]).min(0), (C + R[:, None]).max(0)
    X = rng.uniform(lo, hi, size=(200_000, 3))
    v_union = float(np.prod(hi - lo) * (gaps(X, C, R) <= 0).mean())
    return C, R, {"spheres": int(len(R)), "foam_branch": branch, "foam_uncovered_max_m": float(max(0.0, g0.max())),
                  "grown_max_m": float((R - R0).max()), "uncovered_max_m": unc,
                  "reach_past_mesh_mean_m": float(past.mean()), "reach_past_mesh_median_m": float(np.median(past)),
                  "reach_past_mesh_max_m": float(past.max()), "volume_ratio": v_union / float(mesh.volume)}


def measure_model(urdf, meshes, seed):
    """The same coverage and over-approximation measures for an existing sphere model (e.g. the one replaced)."""
    sys.path.insert(0, str(HERE.parent / "src"))
    from planner_bench.robot import load_robot
    r = load_robot(urdf); out = {}
    for name, mesh in meshes.items():
        i = [k for k, l in enumerate(r.links) if l == name]
        if not i:
            continue
        C, R = r.sphere_center[r.sphere_link == i[0]], r.sphere_radius[r.sphere_link == i[0]]
        chk = trimesh.sample.sample_surface_even(mesh, CHECK_SAMPLES, seed=seed + 1)[0]
        rng = np.random.default_rng(seed); u = rng.normal(size=(800, 3)); u /= np.linalg.norm(u, axis=1, keepdims=True)
        B = (C[:, None] + R[:, None, None] * u[None]).reshape(-1, 3); B = B[gaps(B, C, R) > -1e-6]
        past = np.maximum(-trimesh.proximity.signed_distance(mesh, B), 0.0)
        out[name] = {"spheres": int(len(R)), "uncovered_max_m": float(max(0.0, gaps(chk, C, R).max())),
                     "reach_past_mesh_mean_m": float(past.mean()), "reach_past_mesh_max_m": float(past.max())}
    return out


def robot_xml(mesh_urdf, spheres, note, rail):
    """UR's URDF without visuals or mesh collisions, rooted at base_link (fixed arm) or on a rail joint, with spheres."""
    root = ET.fromstring(mesh_urdf)
    for link in root.findall("link"):
        for tag in ("visual", "collision"):
            for e in link.findall(tag):
                link.remove(e)
        for c, r in zip(*spheres.get(link.get("name"), ([], []))):
            cl = ET.SubElement(link, "collision")
            ET.SubElement(cl, "origin", xyz=" ".join(f"{v:.6f}" for v in c), rpy="0 0 0")
            ET.SubElement(ET.SubElement(cl, "geometry"), "sphere", radius=f"{r:.6f}")
    j = next(j for j in root.findall("joint") if j.find("parent").get("link") == "world")
    if rail:
        j.set("name", "base_x"); j.set("type", "prismatic")
        ET.SubElement(j, "axis", xyz="1 0 0")
        ET.SubElement(j, "limit", lower=str(RAIL["lower"]), upper=str(RAIL["upper"]), velocity=str(RAIL["velocity"]), effort=str(RAIL["effort"]))
    else:
        root.remove(j); root.remove(next(l for l in root.findall("link") if l.get("name") == "world"))
    ET.indent(root, space="  ")
    return f'<?xml version="1.0"?>\n<!-- {note} -->\n' + ET.tostring(root, encoding="unicode") + "\n"


def srdf_xml(srdf_xacro, note, extra=()):
    txt = Path(srdf_xacro).read_text().replace("${prefix}", "").replace("${name}", "ur5e")
    pairs = re.findall(r'<disable_collisions\s+link1="([^"]+)"\s+link2="([^"]+)"\s+reason="([^"]+)"', txt) + list(extra)
    out = ET.Element("robot", name="ur5e")
    for a, b, why in pairs:
        ET.SubElement(out, "disable_collisions", link1=a, link2=b, reason=why)
    ET.indent(out, space="  ")
    return f'<?xml version="1.0"?>\n<!-- {note} -->\n' + ET.tostring(out, encoding="unicode") + "\n", pairs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--description", default=str(Path.home() / "src/Universal_Robots_ROS2_Description"))
    ap.add_argument("--foam", default=str(Path.home() / "src/foam"))
    ap.add_argument("--srdf", default="/opt/ros/humble/share/ur_moveit_config/srdf/ur_macro.srdf.xacro")
    ap.add_argument("--never", default=str(HERE.parent / "results/diagnostics/ur5e_never_pairs.json"))
    ap.add_argument("--tolerance", type=float, default=1e-3, help="largest distance a mesh point may be outside the spheres (m)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--compare", metavar="LABEL=URDF", help="also measure another sphere model of the same arm (the one replaced) against the meshes")
    ap.add_argument("--repo", default=str(HERE.parent))
    a = ap.parse_args()
    repo = Path(a.repo); pkg = repo / "src/planner_bench"
    desc_rev, foam_rev = git_rev(a.description), git_rev(a.foam)
    moveit_ver = subprocess.run(["dpkg-query", "-W", "-f=${Version}", "ros-humble-ur-moveit-config"], capture_output=True, text=True).stdout.split("-")[0]
    mesh_urdf = expand_xacro(a.description)
    links = {l.get("name"): l for l in ET.fromstring(mesh_urdf).findall("link")}
    spheres, report = {}, {"description": f"Universal_Robots_ROS2_Description {desc_rev[:7]} (BSD-3-Clause), UR5e collision meshes",
                           "tool": f"foam {foam_rev[:7]} (MIT) with SphereTree's makeTreeMedial; used as a tool, not vendored",
                           "self_collision_pairs": f"ur_moveit_config {moveit_ver} srdf/ur_macro.srdf.xacro (Apache-2.0), plus pairs never in contact on UR's meshes (results/diagnostics/ur5e_never_pairs.json)",
                           "foam_params": FOAM_PARAMS, "foam_process": FOAM_PROCESS, "tolerance_m": a.tolerance, "seed": a.seed,
                           "fit_samples": FIT_SAMPLES, "check_samples": CHECK_SAMPLES, "links": {}}
    meshes = {}
    for name, branch in BRANCH.items():
        mesh = meshes[name] = trimesh.util.concatenate([link_mesh(c, a.description) for c in links[name].findall("collision")])
        C, R, info = fit_link(name, mesh, branch, a.foam, a.tolerance, a.seed)
        spheres[name] = (C, R); report["links"][name] = info
        print(f"{name:15s} {info['spheres']:2d} spheres; foam left {info['foam_uncovered_max_m'] * 1e3:4.1f} mm uncovered, grown by "
              f"<= {info['grown_max_m'] * 1e3:4.1f} mm; uncovered after {info['uncovered_max_m'] * 1e3:4.2f} mm; reach past mesh mean "
              f"{info['reach_past_mesh_mean_m'] * 1e3:4.1f} mm, max {info['reach_past_mesh_max_m'] * 1e3:4.1f} mm; volume x{info['volume_ratio']:.2f}", flush=True)
    if a.compare:
        lbl, f = a.compare.split("=", 1)
        report["compared"] = {"model": lbl, "links": measure_model(f, meshes, a.seed)}
        for k, v in report["compared"]["links"].items():
            print(f"  {lbl}: {k:15s} {v['spheres']:2d} spheres; uncovered {v['uncovered_max_m'] * 1e3:5.1f} mm; reach past mesh mean {v['reach_past_mesh_mean_m'] * 1e3:4.1f} mm")
    L = report["links"].values()
    report.update(spheres=int(sum(v["spheres"] for v in L)), uncovered_max_m=max(v["uncovered_max_m"] for v in L),
                  reach_past_mesh_mean_m=float(np.mean([v["reach_past_mesh_mean_m"] for v in L])))
    note = (f"Universal Robots' UR5e (Universal_Robots_ROS2_Description {desc_rev[:7]}, BSD-3-Clause: joints, limits, inertials).\n"
            f"     Collision spheres fitted to its UR5e collision meshes with foam {foam_rev[:7]} (MIT) by scripts/sets/make_ur5e_spheres.py;\n"
            f"     no mesh point is more than {a.tolerance * 1e3:g} mm outside them (results/diagnostics/ur5e_spheres_foam.json).")
    never = json.loads(Path(a.never).read_text())["pairs"] if Path(a.never).exists() else []
    never = [(n["pair"][0], n["pair"][1], f"Never, by dense sampling (not proven): closest approach found on UR's meshes "
                                          f"{n['min_sampled_m'] * 1e3:.1f} mm, over a {n.get('grid_deg', 2):g} and {n.get('fine_deg', 0.25):g} degree grid of "
                                          f"{' and '.join(n['joints'])} (scripts/sets/ur5e_never_pairs.py)")
             for n in never if n["never"] and n["lower_bound_m"] > 0]
    snote = (f"Self-collision pairs that are not checked: Universal Robots' ur_moveit_config {moveit_ver} (srdf/ur_macro.srdf.xacro,\n"
             f"     Apache-2.0), unchanged, then pairs found never in contact on UR's meshes by dense sampling (scripts/sets/ur5e_never_pairs.py).\n"
             f"     Written by scripts/sets/make_ur5e_spheres.py.")
    srdf, pairs = srdf_xml(a.srdf, snote, never); report["disabled_pairs"] = [list(p) for p in pairs]
    fixed, rail = robot_xml(mesh_urdf, spheres, note, False), robot_xml(mesh_urdf, spheres, note, True)
    for d, fn, txt in [("sets/ur5e_pillars", "ur5e_spherized.urdf", fixed), ("examples/ur5e_cell", "ur5e_spherized.urdf", fixed),
                       ("sets/ur5e_rail_pillars", "ur5e_rail_spherized.urdf", rail), ("sets/ur5e_rail_free", "ur5e_rail_spherized.urdf", rail)]:
        (pkg / d / fn).write_text(txt)
        (pkg / d / ("ur5e_rail.srdf" if "rail" in fn else "ur5e.srdf")).write_text(srdf)
    out = repo / "results/diagnostics/ur5e_spheres_foam.json"; out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=1))
    print(f"{report['spheres']} spheres; largest uncovered {report['uncovered_max_m'] * 1e3:.2f} mm; report {out.relative_to(repo)}")


if __name__ == "__main__":
    main()
