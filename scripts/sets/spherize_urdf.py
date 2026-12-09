"""Fit a sphere set to each link's collision mesh and write a spherized URDF (the format planner-bench reads).

    python scripts/sets/spherize_urdf.py robot.urdf --mesh-root DIR --out robot_spherized.urdf [--margin 0.015]

Per link, the spheres cover the mesh surface:
1. Candidate centres are inside the mesh, on a 5 mm grid.
2. A candidate at depth d below the surface gets radius d + margin, so it reaches at most about `margin` past the mesh.
3. A greedy set cover over surface samples picks spheres until every sample is covered; spheres that the others
   make redundant are then dropped.
4. Each sphere then shrinks to the furthest sample it is the best cover for.
5. Every radius grows by the largest gap found on a separate, denser sample, so no sample of the mesh is outside the
   spheres. With --flat-bottom, radii are then clamped at the bottom face and spheres are added where that reopens a gap.

Prints, per link, the sphere count and how far the spheres reach past the mesh.
Needs trimesh and rtree (not planner-bench dependencies). `package://NAME/` mesh paths resolve to --mesh-root.
"""
import argparse
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh



def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def link_mesh(coll, mesh_root):
    o = coll.find("origin")
    xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()])
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    fn = coll.find("geometry/mesh").get("filename")
    fn = re.sub(r"^package://[^/]+/", "", fn).replace("file://", "")
    m = trimesh.load(Path(mesh_root) / fn if not Path(fn).is_absolute() else fn, force="mesh")
    T = np.eye(4); T[:3, :3] = rpy_matrix(*rpy); T[:3, 3] = xyz
    m.apply_transform(T)
    return m


def fit(m, margin, rng, flat_bottom=False, n_fit=4000, n_check=60000, pitch=0.005, max_cand=6000):
    """flat_bottom: the link stands on its lowest face (a base on its mounting surface). No sphere reaches below that
    face, and the mesh within 1 cm of it need not be covered (it sits on the mounting surface)."""
    z0 = m.bounds[0, 2]
    surf = trimesh.sample.sample_surface_even(m, n_fit, seed=int(rng.integers(1 << 31)))[0]
    if flat_bottom:
        surf = surf[surf[:, 2] >= z0 + 0.01]
    lo, hi = m.bounds
    g = np.stack(np.meshgrid(*[np.arange(a + pitch / 2, b, pitch) for a, b in zip(lo, hi)], indexing="ij"), -1).reshape(-1, 3)
    g = g[m.contains(g)]
    if len(g) > max_cand:
        g = g[rng.choice(len(g), max_cand, replace=False)]
    depth = trimesh.proximity.signed_distance(m, g)  # positive inside
    keep = depth > 0
    c, r = g[keep], depth[keep] + margin
    if flat_bottom:
        r = np.minimum(r, c[:, 2] - z0)
    D = np.linalg.norm(surf[:, None] - c[None], axis=-1)
    cov = D <= r[None]
    left = np.ones(len(surf), bool); pick = []
    while left.any():
        j = int(np.argmax(cov[left].sum(0)))
        if not cov[left, j].any():
            raise RuntimeError("a surface sample cannot be covered; raise --margin")
        pick.append(j); left &= ~cov[:, j]
    # drop spheres whose samples the others still cover, the least useful first
    while True:
        k = cov[:, pick].sum(1)
        unique = [(cov[:, j] & (k == 1)).sum() for j in pick]
        i = int(np.argmin(unique))
        if unique[i] or len(pick) == 1:
            break
        pick.pop(i)
    C, R = c[pick], r[pick]
    gap = np.linalg.norm(surf[:, None] - C[None], axis=-1) - R[None]
    best = np.argmin(gap, 1)
    R = np.array([np.linalg.norm(surf[best == i] - C[i], axis=-1).max() if (best == i).any() else 0.0 for i in range(len(C))])
    C, R = C[R > 0], R[R > 0]
    chk = trimesh.sample.sample_surface_even(m, n_check, seed=int(rng.integers(1 << 31)))[0]
    if flat_bottom:
        chk = chk[chk[:, 2] >= z0 + 0.01]
    out = (np.linalg.norm(chk[:, None] - C[None], axis=-1) - R[None]).min(1).max()
    R = R + max(out, 0.0) + 1e-4
    if flat_bottom:
        R = np.minimum(R, C[:, 2] - z0)
        # the clamp can reopen gaps near the bottom face: cover what is left with more (clamped) candidates
        for _ in range(10):
            bad = chk[(np.linalg.norm(chk[:, None] - C[None], axis=-1) - R[None]).min(1) > 1e-4]
            if not len(bad):
                break
            cov2 = np.linalg.norm(bad[:, None] - c[None], axis=-1) <= r[None]
            left = cov2.any(1)
            if not left.any():
                break
            while left.any():
                j = int(np.argmax(cov2[left].sum(0)))
                C, R = np.vstack([C, c[j]]), np.append(R, r[j]); left &= ~cov2[:, j]
    uncovered = max(0.0, float((np.linalg.norm(chk[:, None] - C[None], axis=-1) - R[None]).min(1).max()))
    # how far past the mesh the spheres reach: points on each sphere's surface, outside distance to the mesh
    u = rng.normal(size=(400, 3)); u /= np.linalg.norm(u, axis=1, keepdims=True)
    P = (C[:, None] + R[:, None, None] * u[None]).reshape(-1, 3)
    inside_other = (np.linalg.norm(P[:, None] - C[None], axis=-1) < R[None] - 1e-6).any(1)
    P = P[~inside_other]  # points on the union's boundary only
    past = -trimesh.proximity.signed_distance(m, P)
    return C, R, {"spheres": len(C), "gap_fixed_m": float(max(out, 0.0)), "reach_past_mesh_max_m": float(past.max()),
                  "reach_past_mesh_median_m": float(np.median(past)), "uncovered_max_m": uncovered,
                  "lowest_above_bottom_m": float((C[:, 2] - R).min() - z0)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("urdf"); ap.add_argument("--mesh-root", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--margin", type=float, default=0.015); ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--flat-bottom", action="append", default=[], metavar="LINK", help="a link standing on its lowest face (see fit)")
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    tree = ET.parse(a.urdf); root = tree.getroot()
    for link in root.findall("link"):
        for vis in link.findall("visual"):
            link.remove(vis)
        colls = link.findall("collision")
        meshes = [link_mesh(cl, a.mesh_root) for cl in colls if cl.find("geometry/mesh") is not None]
        for cl in colls:
            link.remove(cl)
        if not meshes:
            continue
        C, R, info = fit(trimesh.util.concatenate(meshes), a.margin, rng, link.get("name") in a.flat_bottom)
        print(f"{link.get('name'):18s} {info['spheres']:3d} spheres; reach past the mesh: median {info['reach_past_mesh_median_m'] * 1000:.1f} mm, "
              f"max {info['reach_past_mesh_max_m'] * 1000:.1f} mm; coverage gap closed {info['gap_fixed_m'] * 1000:.2f} mm"
              + f"; uncovered {info['uncovered_max_m'] * 1000:.2f} mm"
              + (f"; lowest point {info['lowest_above_bottom_m'] * 1000:.1f} mm above the bottom face" if link.get("name") in a.flat_bottom else ""))
        for c, r in zip(C, R):
            cl = ET.SubElement(link, "collision")
            ET.SubElement(cl, "origin", xyz=" ".join(f"{v:.5f}" for v in c), rpy="0 0 0")
            ET.SubElement(ET.SubElement(cl, "geometry"), "sphere", radius=f"{r:.5f}")
    ET.indent(tree)
    tree.write(a.out, xml_declaration=True, encoding="utf-8")


if __name__ == "__main__":
    main()
