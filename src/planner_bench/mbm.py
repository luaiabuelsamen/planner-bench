"""MotionBenchMaker problem sets in the form VAMP ships them (resources/<robot>/problems.pkl) -> a planner-bench setup.

    planner-bench import-mbm problems.pkl --urdf robot_spherized.urdf [--srdf robot.srdf] --out my_set \\
        --velocity 3.14 --acceleration 12 --jerk 500 [--end-effector tool0] [--vamp-module ur5]

VAMP's file is a pickle of {"problems": {scene: [problem, ...]}}; each problem has `start`, `goals`, `valid`, and its
own obstacles under `box`, `sphere` and `cylinder` (MotionBenchMaker perturbs the scene per problem). Every valid
problem becomes one query with its own scene and `family` = its scene; a problem with several goals becomes one query
per goal. A pickle runs code when it is loaded: only import files you trust.

One change to geometry, the one VAMP itself makes when it loads these files (vamp.problem_dict_to_vamp): in the scene
called `box` each cylinder is replaced by its bounding box, because VAMP checks cylinders as capsules and a capsule
would block that scene's grasp. Pass cylinder_as_box=() to keep the cylinders.
"""
from __future__ import annotations

import json
import pickle
import shutil
from pathlib import Path

import yaml

_L = lambda a: [float(x) for x in a]


def scene_of(p, as_box=False):
    box = [{"name": o.get("name", ""), "position": _L(o["position"]), "half_extents": _L(o["half_extents"]),
            "orientation_quat_xyzw": _L(o["orientation_quat_xyzw"])} for o in p.get("box", [])]
    cyl = []
    for o in p.get("cylinder", []):
        if as_box:
            box.append({"name": o.get("name", ""), "position": _L(o["position"]),
                        "half_extents": [float(o["radius"]), float(o["radius"]), float(o["length"]) / 2], "orientation_quat_xyzw": _L(o["orientation_quat_xyzw"])})
        else:
            cyl.append({"name": o.get("name", ""), "position": _L(o["position"]), "radius": float(o["radius"]), "length": float(o["length"]),
                        "orientation_quat_xyzw": _L(o["orientation_quat_xyzw"])})
    sph = [{"name": o.get("name", ""), "position": _L(o["position"]), "radius": float(o["radius"])} for o in p.get("sphere", [])]
    return {k: v for k, v in (("box", box), ("sphere", sph), ("cylinder", cyl)) if v}


def queries_from_vamp(pkl, cylinder_as_box=("box",)):
    """(queries, problems left out because VAMP marks them invalid) from a VAMP problems.pkl."""
    data = pickle.load(open(pkl, "rb"))
    queries, left_out = [], 0
    for fam, probs in data["problems"].items():
        for i, p in enumerate(probs):
            if not p.get("valid", True):
                left_out += 1; continue
            family = p.get("kind", fam); idx = p.get("index", i)
            for g, goal in enumerate(p["goals"]):
                queries.append({"name": f"{family}_{idx}" + (f"_g{g}" if len(p["goals"]) > 1 else ""), "family": family, "start": _L(p["start"]),
                                "goal": _L(goal), "scene": scene_of(p, p.get("problem", fam) in cylinder_as_box)})
    if len({q["name"] for q in queries}) != len(queries):
        raise ValueError(f"{pkl}: problem names are not unique")
    return queries, left_out


def write_set(pkl, urdf, out, limits, srdf=None, robot=None, budget_s=30, title=None):
    """A setup directory (setup.yaml, problems.json, the robot files) that `planner-bench run` and `check` take."""
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    queries, left_out = queries_from_vamp(pkl)
    rc = {"urdf": Path(urdf).name}
    shutil.copyfile(urdf, out / Path(urdf).name)
    if srdf:
        rc["srdf"] = Path(srdf).name; shutil.copyfile(srdf, out / Path(srdf).name)
    rc.update(robot or {})
    (out / "problems.json").write_text(json.dumps({"source": str(pkl), "left_out_invalid_upstream": left_out, "queries": queries}))
    (out / "setup.yaml").write_text(f"# {title or 'MotionBenchMaker problems imported from ' + Path(pkl).name} ({len(queries)} queries).\n"
                                    "# Written by `planner-bench import-mbm`.\n" +
                                    yaml.safe_dump({"robot": rc, "limits": limits, "budget_s": budget_s, "problems": "problems.json"},
                                                   sort_keys=False, default_flow_style=None, width=140))
    return out / "setup.yaml", len(queries), left_out
