"""Build the five full problem sets in src/planner_bench/sets/ from the files vamp-bench ran.

    python scripts/sets/import_vamp_bench_sets.py /path/to/vamp-bench

  set            robot                   problems                                     from (in vamp-bench)
  panda_mbm      Panda, 7 joints         699 MotionBenchMaker problems, 7 scenes      third_party/vamp/resources/panda/problems.pkl
  ur5_mbm        UR5 + gripper, 6        689 MotionBenchMaker problems, 7 scenes      third_party/vamp/resources/ur5/problems.pkl
  ur5e_rail_pillars   UR5e on a rail, 7       103: floor and two pillars                   problems/gantry_pillars.pkl
  ur5e_rail_free      UR5e on a rail, 7       103: no obstacles                            problems/gantry_free.pkl
  ur5e_pillars   UR5e, 6                 103: table and two pillars                   problems/ur5e_pillars.pkl

Every valid problem is kept, unchanged: start, the one goal, and the obstacles. Each problem carries its own obstacle
poses (MotionBenchMaker perturbs them per problem), so each query has its own scene; `family` names the scene family
(MotionBenchMaker's scene, or `exact`/`random` for the three sets from the cuRobo-for-Vention paper, arXiv 2508.04146:
its own three queries and 100 randomised pick-to-place transfers). Problems marked invalid upstream are left out.

One change to geometry, the one VAMP itself makes (vamp.problem_dict_to_vamp): in MotionBenchMaker's `box` scene the
cylinder is replaced by its bounding box, because a capsule over-approximation would block the top-down grasp. Here
the box is what every planner and the gate get. (The six-query Panda example keeps that cylinder.)

Robot models: the Panda and UR5 are VAMP's (Apache 2.0). The UR5e and UR5e-on-a-rail models are not imported: they
are written by scripts/sets/make_ur5e_spheres.py from Universal Robots' description files (the models vamp-bench ran came
from cuRobo's configs and were removed: docs/LICENSES.md).
Limits: Panda as the example. UR5 and UR5e: 180 deg/s on every arm joint (datasheets; VAMP's UR5 URDF says 0.5 rad/s,
which no planner here uses), 12 rad/s^2 and 500 rad/s^3 (cuRobo's UR5e values; UR publishes none). Rail: 1 m/s,
12 m/s^2, 500 m/s^3 (vamp-bench configs/v2_limits.yaml).
"""
import json
import pickle
import shutil
import sys
from pathlib import Path

import yaml

VB = Path(sys.argv[1]).expanduser().resolve()
REPO = Path(__file__).resolve().parents[2]
DST = REPO / "src/planner_bench/sets"
PI = 3.14159265
PANDA = REPO / "src/planner_bench/examples/panda_6"

ARM_NOTE = ("(docs/record/decisions.md, 3): 180 deg/s on every joint (UR5e datasheet; Universal Robots' ur_description joint_limits.yaml);\n"
            "# 5 rad/s^2, Universal Robots' ur_moveit_config joint_limits.yaml (chosen conservatively; UR publishes no acceleration limit);\n"
            "# 500 rad/s^3: no published source, one value for every planner")
RAIL_NOTE = ("(docs/record/decisions.md, 3): arm 180 deg/s, 5 rad/s^2 (Universal Robots' ur_moveit_config), 500 rad/s^3 (no published\n"
             "# source); rail 1 m/s (VentionMotionPlanner's rail model), 5 m/s^2 and 500 m/s^3 as the arm (no published source)")
SETS = {
    "panda_mbm": dict(
        title="Panda, MotionBenchMaker (699 problems in 7 scenes; from VAMP's resources, Apache 2.0)",
        pkl="third_party/vamp/resources/panda/problems.pkl", urdf=PANDA / "panda_spherized.urdf", srdf=PANDA / "panda.srdf",
        robot={"end_effector": "panda_hand", "vamp_module": "panda"},
        limits={"velocity": [2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61], "acceleration": [15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0],
                "jerk": [7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0]},
        limits_note="libfranka rate_limiting.h (kMaxJointVelocity/Acceleration/Jerk, without the safety margins)"),
    "ur5_mbm": dict(
        title="UR5 with a Robotiq gripper, MotionBenchMaker (689 problems in 7 scenes; from VAMP's resources, Apache 2.0)",
        pkl="third_party/vamp/resources/ur5/problems.pkl", urdf=VB / "third_party/vamp/resources/ur5/ur5_spherized.urdf",
        srdf=VB / "third_party/vamp/resources/ur5/ur5.srdf", robot={"end_effector": "tool0", "vamp_module": "ur5"},
        limits={"velocity": PI, "acceleration": 12.0, "jerk": 500.0},
        limits_note="180 deg/s (UR5 datasheet; the URDF's 0.5 rad/s is not used), 12 rad/s^2 and 500 rad/s^3 (no Universal Robots source: UR publishes none; the values came from cuRobo; kept, docs/record/decisions.md, 3)"),
    "ur5e_rail_pillars": dict(
        title="UR5e on a linear rail, floor and two pillars (103 problems; the paper scene `gantry_pillars` of vamp-bench)",
        pkl="problems/gantry_pillars.pkl", urdf="ur5e_rail_spherized.urdf", srdf="ur5e_rail.srdf",
        robot={"end_effector": "tool0", "vamp_module": "ur5e_rail"},
        limits={"velocity": [1.0] + [PI] * 6, "acceleration": 5.0, "jerk": 500.0},
        limits_note=RAIL_NOTE),
    "ur5e_rail_free": dict(
        title="UR5e on a linear rail, no obstacles (103 problems; the paper scene `gantry_free` of vamp-bench)",
        pkl="problems/gantry_free.pkl", urdf="ur5e_rail_spherized.urdf", srdf="ur5e_rail.srdf",
        robot={"end_effector": "tool0", "vamp_module": "ur5e_rail"},
        limits={"velocity": [1.0] + [PI] * 6, "acceleration": 5.0, "jerk": 500.0},
        limits_note=RAIL_NOTE),
    "ur5e_pillars": dict(
        title="UR5e, table and two pillars (103 problems; the paper scene `ur5e_pillars` of vamp-bench)",
        pkl="problems/ur5e_pillars.pkl", urdf="ur5e_spherized.urdf", srdf="ur5e.srdf",
        robot={"end_effector": "tool0", "vamp_module": "ur5e_paper"},
        limits={"velocity": PI, "acceleration": 5.0, "jerk": 500.0},
        limits_note=ARM_NOTE),
}
L = lambda a: [float(x) for x in a]


def scene_of(p):
    box = [{"name": o["name"], "position": L(o["position"]), "half_extents": L(o["half_extents"]),
            "orientation_quat_xyzw": L(o["orientation_quat_xyzw"])} for o in p["box"]]
    cyl = []
    for o in p["cylinder"]:
        if p["problem"] == "box":      # as vamp.problem_dict_to_vamp: the cylinder's bounding box
            box.append({"name": o["name"], "position": L(o["position"]), "half_extents": [float(o["radius"]), float(o["radius"]), float(o["length"]) / 2],
                        "orientation_quat_xyzw": L(o["orientation_quat_xyzw"])})
        else:
            cyl.append({"name": o["name"], "position": L(o["position"]), "radius": float(o["radius"]), "length": float(o["length"]),
                        "orientation_quat_xyzw": L(o["orientation_quat_xyzw"])})
    sph = [{"name": o["name"], "position": L(o["position"]), "radius": float(o["radius"])} for o in p["sphere"]]
    return {k: v for k, v in (("box", box), ("sphere", sph), ("cylinder", cyl)) if v}


for name, S in SETS.items():
    d = DST / name; d.mkdir(parents=True, exist_ok=True)
    data = pickle.load(open(VB / S["pkl"], "rb"))
    queries, left_out = [], 0
    for fam, probs in data["problems"].items():
        for i, p in enumerate(probs):
            if not p["valid"]:
                left_out += 1; continue
            assert len(p["goals"]) == 1
            family = p.get("kind", fam)
            queries.append({"name": f"{family}_{p.get('index', i)}", "family": family, "start": L(p["start"]), "goal": L(p["goals"][0]),
                            "scene": scene_of(p)})
    assert len({q["name"] for q in queries}) == len(queries)
    for kind, src in (("urdf", S["urdf"]), ("srdf", S["srdf"])):
        if isinstance(src, Path):              # the UR5e sets' robot files are a bare name: scripts/sets/make_ur5e_spheres.py writes them
            (d / src.name).write_text(src.read_text())
    (d / "problems.json").write_text(json.dumps({"source": "vamp-bench " + S["pkl"], "left_out_invalid_upstream": left_out, "queries": queries}))
    setup = {"robot": {"urdf": Path(S["urdf"]).name, "srdf": Path(S["srdf"]).name, **S["robot"]}, "limits": S["limits"], "budget_s": 30,
             "problems": "problems.json"}
    hdr = (f"# {S['title']}.\n# Limits{'' if S['limits_note'].startswith('(') else ':'} {S['limits_note']}{'' if S['limits_note'].startswith('(') else '.'}\n"
           "# The queries and their scenes are in problems.json; pre-registered subsamples, if any, in subsets.json.\n"
           "# Written by scripts/sets/import_vamp_bench_sets.py.\n")
    (d / "setup.yaml").write_text(hdr + yaml.safe_dump(setup, sort_keys=False, default_flow_style=None, width=140))
    fams = {}
    for q in queries:
        fams[q["family"]] = fams.get(q["family"], 0) + 1
    print(f"{name}: {len(queries)} problems ({left_out} invalid upstream left out) {fams}")
