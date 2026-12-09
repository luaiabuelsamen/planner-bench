"""Which UR5e link pairs were never found in contact over the whole range of their joints, on Universal Robots' own
collision meshes, by dense sampling. This is evidence, not a proof (third review, item 7b): the meshes are represented
by surface samples, and the bound below rests on a sampled estimate of their spacing.

    python scripts/sets/ur5e_never_pairs.py [--description ~/src/Universal_Robots_ROS2_Description] [--pairs forearm_link:wrist_2_link]

MoveIt's setup assistant disables a link pair that never collides in a sample of random configurations ("Never").
This does the same for named pairs, on a dense grid instead of random samples, for pairs whose relative pose depends on
only the joints between them: every combination of those joints over their whole range on a grid, refined where the
distance is small. The meshes are
represented by dense surface samples. For a grid cell of half-diagonal hd around joint values v,
  true distance anywhere in the cell >= d(v) - lever x hd - spacing_a - spacing_b,
where d(v) is the distance between the samples at v, spacing is the largest distance from any point of a mesh to its
nearest sample (measured on 200,000 points), and lever bounds how far a point of the second link moves per radian of
the joints between them. Every cell of a 2 degree grid is bounded so; a cell whose bound is not above zero is split
into 0.25 degree cells and bounded again with denser samples. The pair is reported "never" if every such estimate is
above zero; the smallest estimate is reported, and the smallest sampled distance found. For forearm against wrist 2
the smallest estimate was 1 µm above zero and the closest approach found 8.2 mm: the second number is what was shown. Writes results/diagnostics/ur5e_never_pairs.json, which scripts/sets/make_ur5e_spheres.py
reads. Needs trimesh, rtree, scipy and xacro (ROS 2).
"""
import argparse
import itertools
import json
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "src"))
from make_ur5e_spheres import expand_xacro, git_rev  # noqa: E402
from planner_bench.robot import load_robot  # noqa: E402
from spherize_urdf import link_mesh  # noqa: E402

STEP, FINE = np.deg2rad(2.0), np.deg2rad(0.25)
CHAIN = ["base_link_inertia", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"]
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]   # between consecutive links


def cloud(m, n, seed):
    P = np.vstack([trimesh.sample.sample_surface_even(m, n, seed=seed)[0], m.vertices])
    chk = trimesh.sample.sample_surface_even(m, 200_000, seed=seed + 1)[0]
    return P, float(cKDTree(P).query(chk)[0].max())


S = {}            # the state of one search, shared with the worker processes (fork)


def _dist(v, P):
    q = np.zeros((1, S["rob"].dof)); q[0, S["idx"]] = v; T = S["rob"].link_transforms(q)
    X = np.linalg.inv(T[S["a"]][0]) @ T[S["b"]][0]
    return float(S["tree"].query(P @ X[:3, :3].T + X[:3, 3], distance_upper_bound=0.3)[0].min())


def _coarse(v):
    return _dist(v, S["Pbs"])


def _fine(v):
    """(smallest distance, where, smallest lower bound) over the fine cells of one coarse cell."""
    best, arg, lb = np.inf, None, np.inf
    for dv in itertools.product(np.arange(-STEP / 2 + FINE / 2, STEP / 2, FINE), repeat=len(v)):
        x = _dist(np.array(v) + dv, S["Pb"]); lb = min(lb, x - S["lever"] * S["hdf"] - S["da"] - S["db"])
        if x < best:
            best, arg = x, np.array(v) + dv
    return best, arg, lb


def bound_pair(rob, mesh, a, b, jobs, sample_only=False):
    from multiprocessing import get_context
    js = JOINTS[CHAIN.index(a):CHAIN.index(b)]; idx = [rob.dof_names.index(j) for j in js]
    Pa, da = cloud(mesh[a], 40_000, 3); Pb, db = cloud(mesh[b], 20_000, 5)
    Pbs = Pb[::4]; dbs = float(cKDTree(Pbs).query(trimesh.sample.sample_surface_even(mesh[b], 100_000, seed=7)[0])[0].max())
    T0 = rob.link_transforms(np.zeros((1, rob.dof)))
    # joint origins in b's frame (fixed relative to each other between consecutive joints); a point of b is at most
    # R_b from the last joint's origin, so at most R_b + (the chain's lengths) from any earlier joint's origin, at any angle
    o = [(np.linalg.inv(T0[b][0]) @ T0[rob.joint(j).child][0])[:3, 3] for j in js]
    R_b = float(np.linalg.norm(Pb - o[-1], axis=1).max())
    lever = sum(R_b + sum(float(np.linalg.norm(o[m] - o[m + 1])) for m in range(i, len(o) - 1)) for i in range(len(o)))
    hd, hdf = STEP / 2 * np.sqrt(len(js)), FINE / 2 * np.sqrt(len(js))
    S.update(rob=rob, idx=idx, a=a, b=b, tree=cKDTree(Pa), Pb=Pb, Pbs=Pbs, lever=lever, hdf=hdf, da=da, db=db)
    grid = np.arange(-np.pi, np.pi, STEP); t0 = time.time()
    cells = list(itertools.product(grid, repeat=len(js)))
    with get_context("fork").Pool(jobs) as pool:
        coarse = np.array(pool.map(_coarse, cells, chunksize=256))
        lb_coarse = coarse - lever * hd - da - dbs
        uncertain = [cells[i] for i in np.nonzero(lb_coarse <= 0)[0]]
        if sample_only:            # dense sampling only (no bound): refine around the 50 closest cells of the grid
            uncertain = [cells[i] for i in np.argsort(coarse)[:50]]
        print(f"  {len(cells)} cells of {np.rad2deg(STEP):g} deg in {time.time() - t0:.0f} s; {len(uncertain)} need {np.rad2deg(FINE):g} deg "
              f"(lever {lever:.3f} m, sample spacing {da * 1e3:.2f}/{dbs * 1e3:.2f} mm)", flush=True)
        best, arg = float(coarse.min()), np.array(cells[int(coarse.argmin())])
        lbs = [float(lb_coarse[lb_coarse > 0].min())] if (lb_coarse > 0).any() else []
        for k, (x, w, lb) in enumerate(pool.imap_unordered(_fine, uncertain, chunksize=2)):
            lbs.append(lb)
            if x < best:
                best, arg = x, w
            if (k + 1) % 200 == 0:
                print(f"  {k + 1} of {len(uncertain)} refined; closest so far {best * 1e3:.2f} mm, lowest bound {min(lbs) * 1e3:.2f} mm", flush=True)
    lb = None if sample_only else min(lbs)
    return {"pair": [a, b], "joints": js, "min_sampled_m": best, "at_deg": np.rad2deg(arg).round(2).tolist(), "lower_bound_m": lb,
            "never": bool(best > 0) if sample_only else bool(lb > 0),
            "method": "sampled only: 2 degree grid, 0.25 degree around the 50 closest cells" if sample_only else "grid with bound", "lever_m": lever, "sample_spacing_m": [da, db], "cells": len(cells), "cells_refined": len(uncertain),
            "seconds": round(time.time() - t0)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--description", default=str(Path.home() / "src/Universal_Robots_ROS2_Description"))
    ap.add_argument("--pairs", default="forearm_link:wrist_2_link"); ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--out", default=str(HERE.parent / "results/diagnostics/ur5e_never_pairs.json"))
    ap.add_argument("--sample-only", action="store_true", help="dense sampling without the bound (for a pair whose bound cannot be closed in useful time)")
    a = ap.parse_args()
    xml = expand_xacro(a.description); root = ET.fromstring(xml)
    mesh = {l.get("name"): trimesh.util.concatenate([link_mesh(c, a.description) for c in l.findall("collision")])
            for l in root.findall("link") if l.find("collision") is not None}
    with tempfile.NamedTemporaryFile("w", suffix=".urdf") as f:      # kinematics only: a dummy sphere makes it loadable
        f.write(xml.replace('<link name="wrist_3_link">', '<link name="wrist_3_link"><collision><geometry><sphere radius="0.01"/></geometry></collision>', 1)); f.flush()
        rob = load_robot(f.name)
    out = {"description": f"Universal_Robots_ROS2_Description {git_rev(a.description)[:7]}, UR5e collision meshes",
           "grid_deg": float(np.rad2deg(STEP)), "fine_deg": float(np.rad2deg(FINE)), "pairs": []}
    for p in a.pairs.split(","):
        r = bound_pair(rob, mesh, *p.split(":"), a.jobs, a.sample_only); out["pairs"].append(r)
        print(f"{r['pair'][0]}-{r['pair'][1]} over {r['joints']}: closest {r['min_sampled_m'] * 1e3:.2f} mm at {r['at_deg']} deg; "
              f"lower bound {(r['lower_bound_m'] or float('nan')) * 1e3:.2f} mm -> {'never in contact' if r['never'] else 'can touch'} ({r['seconds']} s)", flush=True)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True); Path(a.out).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
