"""Build src/planner_bench/examples/ur5e_cell/: a UR5e, with spheres fitted to Universal Robots' own meshes, in three cells.

    # 1. UR's description (BSD-3-Clause), rendered to a plain URDF with xacro
    git clone https://github.com/UniversalRobots/Universal_Robots_ROS2_Description ur_description   # 81f7c9f
    xacro ur_description/urdf/ur.urdf.xacro ur_type:=ur5e name:=ur5e > ur5e.urdf   # with $(find ur_description) -> ./ur_description
    # 2. spheres fitted to the collision meshes, at most about 3 cm past them
    python scripts/sets/spherize_urdf.py ur5e.urdf --mesh-root ur_description --out ur5e_spheres.urdf --margin 0.03 \
        --flat-bottom base_link_inertia
    # 3. this script: the robot files, the SRDF, the scenes and the queries
    python scripts/sets/make_ur5e_example.py ur5e_spheres.urdf --mesh-urdf ur5e.urdf --mesh-root ur_description

SRDF: pairs of bodies joined by a joint ("Adjacent"), and pairs whose meshes never intersect in 200,000 random
configurations ("Never", the rule MoveIt's setup assistant uses; tested on UR's meshes, not on the spheres, which reach
up to 3 cm past them). Also disabled ("BelowMount"): a body against the base, if in every mesh contact found the body
was at least 5 cm below the mounting plane; every scene here has its mounting surface as an obstacle, which catches
those configurations first. Needs trimesh and python-fcl. Queries: start and goal configurations sampled (fixed seed) with the
tool in a named region, each goal joint shifted by whole turns to the value nearest the start's (v0.2), the moving links at least 1 cm from every obstacle and from self-collision, and chosen so that the straight
joint-space line between them collides.
Limits: velocity 180 deg/s on every joint (UR5e datasheet), 5 rad/s^2 (Universal Robots' ur_moveit_config), 500 rad/s^3
(no published source): docs/record/decisions.md, 3. (Up to v0.5: 12 rad/s^2, cuRobo's value.)

Since 2026-11-26 the example's robot files (ur5e_spherized.urdf, ur5e.srdf) are written by scripts/sets/make_ur5e_spheres.py,
the same files as the UR5e sets'; steps 1 and 2 above, and this script's robot output, are how v0.1 and v0.2 were made.
To rebuild the scenes and queries only, keep the robot files: --queries-only.
"""
import argparse
import sys
import xml.etree.ElementTree as ET
from itertools import combinations
from pathlib import Path

import numpy as np
import yaml

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / "src"), str(Path(__file__).resolve().parent)]
from planner_bench.robot import load_robot  # noqa: E402
from planner_bench.scene import Scene  # noqa: E402

MOUNT_DEPTH = 0.05  # m
EXAMPLE_VERSION = "0.2"
DST = Path(__file__).resolve().parents[2] / "src/planner_bench/examples/ur5e_cell"
HDR = ("<!-- UR5e from Universal Robots' Universal_Robots_ROS2_Description (81f7c9f, BSD-3-Clause, see NOTICE),\n"
       "     with collision spheres fitted to its collision meshes by scripts/sets/spherize_urdf.py (margin 0.03 m).\n"
       "     Written by scripts/sets/make_ur5e_example.py. -->\n")


def write_urdf(src, dst):
    root = ET.fromstring(Path(src).read_text())
    for tag in ("ros2_control", "gazebo", "transmission"):
        for el in root.findall(tag):
            root.remove(el)
    for j in root.findall("joint"):  # mount the arm at base_link: drop the world link
        if j.find("parent").get("link") == "world":
            root.remove(j)
    for l in root.findall("link"):
        if l.get("name") == "world":
            root.remove(l)
        for el in l.findall("inertial"):
            l.remove(el)
    ET.indent(root)
    dst.write_text('<?xml version="1.0"?>\n' + HDR + ET.tostring(root, encoding="unicode") + "\n")


def write_srdf(urdf, mesh_urdf, mesh_root, dst, n=200_000, seed=0):
    """Adjacent bodies, and bodies whose collision meshes never intersect in n random configurations (exact
    mesh-mesh tests with FCL, on UR's meshes, not the spheres)."""
    import fcl
    from spherize_urdf import link_mesh
    rob = load_robot(urdf)
    body = {}
    for j in rob.joints:
        if j.type == "fixed":
            body[j.child] = body.get(j.parent, j.parent)
    B = lambda l: body.get(l, l)
    meshes, M = {}, {}
    for l in ET.fromstring(Path(mesh_urdf).read_text()).findall("link"):
        cs = [c for c in l.findall("collision") if c.find("geometry/mesh") is not None]
        if cs:
            m = link_mesh(cs[0], mesh_root)
            bvh = fcl.BVHModel(); bvh.beginModel(len(m.vertices), len(m.faces)); bvh.addSubModel(m.vertices, m.faces); bvh.endModel()
            meshes[l.get("name")] = bvh; M[l.get("name")] = m
    bodies = sorted({B(l) for l in meshes})
    adjacent = {frozenset((B(j.parent), B(j.child))) for j in rob.joints if j.type != "fixed"}
    pairs = [frozenset(p) for p in combinations(bodies, 2) if frozenset(p) not in adjacent]
    links_of = {b: [l for l in meshes if B(l) == b] for b in bodies}
    touched = set()
    root = B(rob.root)
    mount_ok = {p for p in pairs if root in p}
    rng = np.random.default_rng(seed)
    req = fcl.CollisionRequest()
    for _ in range(n // 1000):
        q = rng.uniform(rob.lower, rob.upper, (1000, rob.dof))
        T = rob.link_transforms(q)
        for i in range(len(q)):
            obj = {l: fcl.CollisionObject(meshes[l], fcl.Transform(T[l][i, :3, :3], T[l][i, :3, 3])) for l in meshes}
            for p in pairs:
                if p in touched:
                    continue
                a, b = tuple(p)
                if any(fcl.collide(obj[x], obj[y], req, fcl.CollisionResult()) for x in links_of[a] for y in links_of[b]):
                    touched.add(p)
                    # a contact with the base that needs the other body below the mounting plane: the floor catches it
                    if root in p:
                        other = next(iter(p - {root}))
                        z = min((M[l].vertices @ T[l][i, :3, :3].T + T[l][i, :3, 3])[:, 2].min() for l in links_of[other])
                        if z > -MOUNT_DEPTH:
                            mount_ok.discard(p)
    never = [p for p in pairs if p not in touched]
    below = [p for p in pairs if p in touched and p in mount_ok]
    lines = ['<?xml version="1.0"?>', "<!-- Written by scripts/sets/make_ur5e_example.py: bodies joined by a joint (Adjacent), and bodies whose "
             f"collision meshes never intersected in {n} random configurations (seed {seed}, FCL). -->", '<robot name="ur5e">']
    lines.append(f"<!-- BelowMount: every contact with the base found had the other body at least {MOUNT_DEPTH * 100:g} cm below the "
                 "mounting plane, where every scene has its mounting surface as an obstacle. -->")
    # name the links that carry the geometry (a body's root link may have none, e.g. base_link)
    rows = [(p, "Adjacent") for p in adjacent] + [(p, "Never") for p in never] + [(p, "BelowMount") for p in below]
    rows = sorted((tuple(sorted((x, y))), why) for p, why in rows for x in links_of[sorted(p)[0]] for y in links_of[sorted(p)[1]])
    for p, why in rows:
        lines.append(f'  <disable_collisions link1="{p[0]}" link2="{p[1]}" reason="{why}"/>')
    lines.append("</robot>")
    dst.write_text("\n".join(lines) + "\n")
    return {"Adjacent": len(adjacent), "Never": len(never), "BelowMount": len(below), "checked": len(pairs) - len(never) - len(below)}


FLOOR = {"name": "mount", "position": [0.0, 0.0, -0.052], "half_extents": [1.2, 1.2, 0.05], "orientation_quat_xyzw": [0, 0, 0, 1]}


def box(name, center, half, yaw=0.0):
    return {"name": name, "position": [float(v) for v in center], "half_extents": [float(v) for v in half],
            "orientation_quat_xyzw": [0.0, 0.0, float(np.sin(yaw / 2)), float(np.cos(yaw / 2))]}


def scenes():
    """Three cells around the arm. Every scene has the mounting surface (top 2 mm below the base; see the SRDF)."""
    shelf = [FLOOR,
             box("board_low", [0.64, 0, 0.0], [0.13, 0.4, 0.012]), box("board_mid", [0.64, 0, 0.38], [0.13, 0.4, 0.012]),
             box("board_top", [0.64, 0, 0.76], [0.13, 0.4, 0.012]), box("back", [0.78, 0, 0.38], [0.012, 0.4, 0.39]),
             box("side_left", [0.64, 0.41, 0.38], [0.13, 0.012, 0.39]), box("side_right", [0.64, -0.41, 0.38], [0.13, 0.012, 0.39])]
    pillars = {"box": [FLOOR, box("beam", [0.0, 0.0, 0.95], [0.08, 0.9, 0.06])],
               "cylinder": [{"name": f"pillar_{i}", "position": [x, y, 0.6], "radius": 0.06, "length": 1.2,
                             "orientation_quat_xyzw": [0, 0, 0, 1]} for i, (x, y) in enumerate([(0.42, 0.42), (0.42, -0.42), (-0.42, 0.42), (-0.42, -0.42)])],
               "sphere": [{"name": "lamp", "position": [0.0, -0.5, 0.55], "radius": 0.1}]}
    bin_ = [FLOOR, box("table", [0.55, 0.0, 0.12], [0.25, 0.6, 0.12]),
            box("bin_front", [0.42, 0.25, 0.32], [0.008, 0.15, 0.08]), box("bin_back", [0.72, 0.25, 0.32], [0.008, 0.15, 0.08]),
            box("bin_left", [0.57, 0.4, 0.32], [0.15, 0.008, 0.08]), box("bin_right", [0.57, 0.1, 0.32], [0.15, 0.008, 0.08]),
            box("camera_mount", [0.57, 0.25, 0.85], [0.1, 0.25, 0.04])]
    return {"shelf": {"box": shelf}, "pillars": pillars, "bin_on_table": {"box": bin_}}


# (name, scene, start region, goal region); a region is the tool0 position box [lo, hi] and the direction the tool's
# z axis must be within 45 degrees of
DOWN, FWD = (0, 0, -1), (1, 0, 0)
QUERIES = [
    ("shelf_low_to_mid", "shelf", ([0.5, -0.25, 0.1], [0.6, 0.25, 0.28], FWD), ([0.5, -0.25, 0.48], [0.6, 0.25, 0.66], FWD)),
    ("shelf_mid_to_side", "shelf", ([0.5, -0.25, 0.48], [0.6, 0.25, 0.66], FWD), ([-0.1, -0.7, 0.2], [0.2, -0.5, 0.5], DOWN)),
    ("pillars_front_to_back", "pillars", ([0.4, -0.15, 0.2], [0.6, 0.15, 0.5], DOWN), ([-0.6, -0.15, 0.2], [-0.4, 0.15, 0.5], DOWN)),
    ("pillars_left_to_right", "pillars", ([-0.15, 0.4, 0.15], [0.15, 0.6, 0.45], DOWN), ([0.25, -0.6, 0.15], [0.45, -0.4, 0.45], DOWN)),
    ("bin_pick_to_place", "bin_on_table", ([0.48, 0.17, 0.3], [0.66, 0.33, 0.38], DOWN), ([0.4, -0.45, 0.3], [0.7, -0.2, 0.45], DOWN)),
    ("bin_approach", "bin_on_table", ([-0.3, -0.5, 0.3], [0.1, -0.3, 0.6], DOWN), ([0.48, 0.17, 0.3], [0.66, 0.33, 0.38], DOWN)),
]
CLEARANCE = 0.01


def sample_region(rob, scene, region, rng, n_want=40, batch=50_000, tries=200):
    lo, hi, axis = np.array(region[0]), np.array(region[1]), np.array(region[2], float)
    fixed = {rob.root} | {j.child for j in rob.joints if j.type == "fixed" and j.parent == rob.root}
    moving = np.array([rob.links[i] not in fixed for i in rob.sphere_link])  # the base sits 2 mm above the mount
    out = []
    for _ in range(tries):
        q = rng.uniform(-np.pi, np.pi, (batch, rob.dof))
        T = rob.link_pose(q, "tool0")
        ok = np.all((T[:, :3, 3] >= lo) & (T[:, :3, 3] <= hi), 1) & (T[:, :3, 2] @ axis > np.cos(np.pi / 4))
        q = q[ok]
        if len(q):
            d = scene.distance(rob.spheres(q)) - rob.sphere_radius
            free = (d[:, moving].min(1) >= CLEARANCE) & (d.min(1) > 0) & (rob.self_distance(q) >= 0.01)
            out += list(q[free])
        if len(out) >= n_want:
            break
    if not out:
        raise RuntimeError(f"no free configuration with the tool in {region}")
    return np.array(out[:n_want])


def line_collides(rob, scene, a, b, step=0.005):
    n = int(np.ceil(np.abs(b - a).max() / step)) + 1
    q = a + np.linspace(0, 1, n)[:, None] * (b - a)
    return ((scene.distance(rob.spheres(q)) - rob.sphere_radius).min() < 0) or (rob.self_distance(q).min() < 0)


def nearest_equivalent(rob, start, goal):
    """The same goal pose with each revolute joint shifted by whole turns to the value nearest the start's, within the
    joint limits. A joint whose range spans more than 2π can reach one pose at several values that no continuous path
    may connect (example v0.1's shelf_mid_to_side: shoulder lift 3.08 rad against a start at -1.67, with the upper
    arm hitting the mount for every lift in [0.17, 2.96]); the value nearest the start avoids that."""
    g = goal.copy()
    for j, n in enumerate(rob.dof_names):
        if rob.joint(n).type not in ("revolute", "continuous"):
            continue
        k = np.arange(-3, 4)
        c = goal[j] + 2 * np.pi * k
        c = c[(c >= rob.lower[j]) & (c <= rob.upper[j])]
        g[j] = c[np.argmin(np.abs(c - start[j]))]
    return g


def build(dst, seed=0, skip=None):
    """skip: {query name: n} takes the (n+1)-th valid start/goal pair instead of the first (docs/record/runs.md, R4)."""
    skip = skip or {}
    rob = load_robot(dst / "ur5e_spherized.urdf", dst / "ur5e.srdf")
    sc = scenes(); rng = np.random.default_rng(seed); queries = []
    for name, sn, A, Bq in QUERIES:
        scene = Scene.from_dict(sc[sn])
        S, G = sample_region(rob, scene, A, rng), sample_region(rob, scene, Bq, rng)
        # select the pair as v0.1 did (its unshifted line collides), then shift the goal; keep it if the shifted line
        # still collides, so v0.2 has v0.1's start and goal poses (docs/record/runs.md, R4 amendment 1)
        pairs = ((s, nearest_equivalent(rob, s, g)) for s in S for g in G if line_collides(rob, scene, s, g))
        valid = (p for p in pairs if line_collides(rob, scene, *p))
        pick = next((p for i, p in enumerate(valid) if i >= skip.get(name, 0)), None)
        if pick is None:
            raise RuntimeError(f"{name}: every straight line is free; make the query harder")
        queries.append({"name": name, "scene": sn, "start": [round(float(x), 6) for x in pick[0]], "goal": [round(float(x), 6) for x in pick[1]]})
        print(f"{name}: start {queries[-1]['start']}, goal {queries[-1]['goal']}")
    setup = {"version": EXAMPLE_VERSION, "robot": {"urdf": "ur5e_spherized.urdf", "srdf": "ur5e.srdf", "end_effector": "tool0", "vamp_module": "ur5e"},
             "limits": {"velocity": 3.14159265, "acceleration": 5.0, "jerk": 500.0}, "budget_s": 30,
             "scenes": sc, "queries": queries,
             "planners": {"straight-line": {}, "vamp": {"module": "ur5e"}, "pyroki": {}, "curobo": {}}}
    hdr = (f"# UR5e example v{EXAMPLE_VERSION}: three cells (a shelf, pillars under a beam, a bin on a table), six queries.\n"
           "# v0.2: goals are the 2π-equivalent nearest the start (v0.1's shelf_mid_to_side had no solution).\n"
           "# Robot: Universal Robots' UR5e description (BSD-3-Clause), with foam spheres fitted to its collision meshes and Universal\n"
           "# Robots' self-collision pairs (scripts/sets/make_ur5e_spheres.py; the same files as the UR5e sets).\n"
           "# Limits (docs/record/decisions.md, 3): 180 deg/s on every joint (UR5e datasheet; Universal Robots' ur_description joint_limits.yaml);\n"
           "# 5 rad/s^2, Universal Robots' ur_moveit_config joint_limits.yaml (chosen conservatively; UR publishes no acceleration limit);\n"
           "# 500 rad/s^3: no published source, one value for every planner.\n"
           "# VAMP needs a build with the ur5e module: scripts/build/build_vamp.sh. Written by scripts/sets/make_ur5e_example.py.\n")
    return hdr + yaml.safe_dump(setup, sort_keys=False, default_flow_style=None, width=140)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("spherized_urdf", nargs="?"); ap.add_argument("--mesh-urdf", help="the URDF with UR's meshes (step 1)")
    ap.add_argument("--mesh-root"); ap.add_argument("--model-only", action="store_true")
    ap.add_argument("--queries-only", action="store_true", help="keep the robot files, regenerate setup.yaml")
    ap.add_argument("--skip", action="append", default=[], metavar="QUERY=N", help="take the (N+1)-th valid pair (R4 rule)")
    a = ap.parse_args()
    DST.mkdir(parents=True, exist_ok=True)
    if not a.queries_only:
        write_urdf(a.spherized_urdf, DST / "ur5e_spherized.urdf")
        print("SRDF pairs:", write_srdf(DST / "ur5e_spherized.urdf", a.mesh_urdf, a.mesh_root, DST / "ur5e.srdf"))
    if a.model_only:
        return
    setup = build(DST, skip={k: int(v) for k, v in (x.split("=") for x in a.skip)})
    (DST / "setup.yaml").write_text(setup)
    print("wrote", DST)


if __name__ == "__main__":
    main()
