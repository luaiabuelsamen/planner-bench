"""Build src/planner_bench/examples/panda_mbm/ from VAMP's Panda resources (Apache 2.0).

    python scripts/sets/make_panda_example.py /path/to/vamp/resources/panda

One valid problem from each of six MotionBenchMaker families (the first valid one, problem index order).
Limits: libfranka's rate-limiting constants (include/franka/rate_limiting.h, without the safety margins).
"""
import pickle
import shutil
import sys
from pathlib import Path

import yaml

src = Path(sys.argv[1]); dst = Path(__file__).resolve().parents[2] / "src/planner_bench/examples/panda_mbm"
dst.mkdir(parents=True, exist_ok=True)
shutil.copy(src / "panda_spherized.urdf", dst); shutil.copy(src / "panda.srdf", dst)
probs = pickle.load(open(src / "problems.pkl", "rb"))["problems"]
FAM = ["table_pick", "table_under_pick", "bookshelf_small", "bookshelf_tall", "cage", "box"]
scenes, queries = {}, []
for fam in FAM:
    p = next(x for x in probs[fam] if x["valid"])
    keep = lambda o, ks: {k: (list(map(float, o[k])) if isinstance(o[k], (list, tuple)) else (float(o[k]) if k != "name" else o[k])) for k in ks}
    scenes[fam] = {"box": [keep(o, ("name", "position", "half_extents", "orientation_quat_xyzw")) for o in p["box"]],
                   "sphere": [keep(o, ("name", "position", "radius")) for o in p["sphere"]],
                   "cylinder": [keep(o, ("name", "position", "radius", "length", "orientation_quat_xyzw")) for o in p["cylinder"]]}
    queries.append({"name": f"{fam}_{p['index']}", "scene": fam, "start": [float(x) for x in p["start"]], "goal": [float(x) for x in p["goals"][0]]})
setup = {
    "robot": {"urdf": "panda_spherized.urdf", "srdf": "panda.srdf", "end_effector": "panda_hand", "vamp_module": "panda"},
    "limits": {"velocity": [2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61],
               "acceleration": [15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0],
               "jerk": [7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0]},
    "budget_s": 30,
    "scenes": scenes, "queries": queries,
    "planners": {"straight-line": {}, "vamp": {"module": "panda"}, "pyroki": {}, "curobo": {}},
}
hdr = ("# Panda in six MotionBenchMaker scenes (from VAMP's resources, Apache 2.0).\n"
       "# Limits: libfranka rate_limiting.h (kMaxJointVelocity/Acceleration/Jerk, without the safety margins).\n"
       "# Written by scripts/sets/make_panda_example.py.\n")
(dst / "setup.yaml").write_text(hdr + yaml.safe_dump(setup, sort_keys=False, default_flow_style=None, width=140))
print("wrote", dst, len(queries), "queries")
