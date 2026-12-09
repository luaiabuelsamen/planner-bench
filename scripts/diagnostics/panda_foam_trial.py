"""Could the Panda's spheres be replaced the way the UR5e's were? (docs/LICENSES.md, "Open"; docs/record/decisions.md, 1)

    python scripts/diagnostics/panda_foam_trial.py VAMP_RESOURCES_PANDA [--foam ~/src/foam]   -> results/diagnostics/panda_foam_trial.json

Fits foam spheres to the Panda's collision meshes as VAMP ships them (resources/panda/meshes/collision, Apache-2.0)
with scripts/sets/make_ur5e_spheres.py's method (fit_link: foam's medial method, then grown to cover a dense surface sample),
puts them in place of the set's spheres (same links, the set's SRDF), and counts the Panda problems whose start or
goal then collides. A trial only: nothing in the repository's models changes.
"""
import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent; ROOT = HERE.parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(ROOT / "src"))
import make_ur5e_spheres as M  # noqa: E402
from planner_bench.config import load_setup  # noqa: E402
from spherize_urdf import link_mesh  # noqa: E402

BRANCH = {"panda_link0": 4, "panda_link1": 4, "panda_link2": 4, "panda_link3": 4, "panda_link4": 4, "panda_link5": 8,
          "panda_link6": 4, "panda_link7": 4, "panda_hand": 8, "panda_leftfinger": 2, "panda_rightfinger": 2}
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("vamp_panda"); ap.add_argument("--foam", default=str(Path.home() / "src/foam"))
ap.add_argument("--out", default=str(ROOT / "results/diagnostics/panda_foam_trial.json"))
a = ap.parse_args()
R = ET.parse(Path(a.vamp_panda) / "panda.urdf").getroot(); fits, links = {}, {}
for l in R.findall("link"):
    n = l.get("name")
    if n in BRANCH:
        m = trimesh.util.concatenate([link_mesh(c, Path(a.vamp_panda) / "meshes") for c in l.findall("collision")])
        C, Rr, info = M.fit_link(n, m, BRANCH[n], a.foam, 1e-3, 0)
        fits[n] = (C, Rr); links[n] = dict(info, mesh_closed=bool(m.is_watertight))
st = load_setup(ROOT / "src/planner_bench/sets/panda_mbm/setup.yaml"); rob = st.robot
for n, (C, Rr) in fits.items():
    li = rob.links.index(n); keep = rob.sphere_link != li
    rob.sphere_center = np.vstack([rob.sphere_center[keep], C]); rob.sphere_radius = np.concatenate([rob.sphere_radius[keep], Rr])
    rob.sphere_link = np.concatenate([rob.sphere_link[keep], np.full(len(Rr), li)])
skip = {frozenset((d.get("link1"), d.get("link2"))) for d in ET.parse(st.path.parent / "panda.srdf").getroot().findall("disable_collisions")}
k = len(rob.sphere_radius)
rob.self_pairs = np.array([(x, y) for x in range(k) for y in range(x + 1, k) if rob.sphere_link[x] != rob.sphere_link[y]
                           and frozenset((rob.links[rob.sphere_link[x]], rob.links[rob.sphere_link[y]])) not in skip]).reshape(-1, 2)
sub = set(json.loads((st.path.parent / "subsets.json").read_text())["r9"]["queries"])
bad = {"any": 0, "self": 0, "obstacle": 0, "any_r9": 0}
for q in st.queries:
    X = np.array([q.start, q.goal]); o = ((q.scene.distance(rob.spheres(X)) - rob.sphere_radius).min(1) < -1e-4).any()
    s = (rob.self_distance(X) < -1e-4).any()
    bad["any"] += bool(o or s); bad["self"] += bool(s); bad["obstacle"] += bool(o); bad["any_r9"] += bool((o or s) and q.name in sub)
out = {"spheres": int(sum(len(v[1]) for v in fits.values())), "links": links, "problems": len(st.queries), "r9": len(sub),
       "start_or_goal_collides": bad}
Path(a.out).write_text(json.dumps(out, indent=1, default=float)); print(json.dumps(bad))
