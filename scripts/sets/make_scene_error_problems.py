"""Write the problems of the scene-error track (src/planner_bench/tracks/scene_error/<set>/), from a fixed seed.

    python scripts/sets/make_scene_error_problems.py

For each chosen query of a bundled set and each error size, the planner is given a scene in which every obstacle is
moved by that distance along a direction drawn once per obstacle (the same direction at every size, so the error
grows along a line). The true scene is kept beside it for the check. Queries: from each set's R9 subsample, the first
PER_FAMILY of each scene family in the subsample's order (so the 0 mm case is the R9 run itself).
"""
import json
import sys
import zlib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from planner_bench.config import load_setup, load_subsets          # noqa: E402
from planner_bench.scene import Scene                              # noqa: E402
from planner_bench.tracks.common import write_derived_set          # noqa: E402

SEED = 20261124
ERRORS_MM = (2, 5, 10, 20)
PER_FAMILY = {"panda_mbm": 2, "ur5_mbm": 2, "ur5e_pillars": 4}


def direction(name, k):
    v = np.random.default_rng([SEED, zlib.crc32(name.encode()), k]).normal(size=3)
    return v / np.linalg.norm(v)


def shifted(scene, name, mm):
    out = json.loads(json.dumps(scene)); k = 0
    for kind in ("box", "sphere", "cylinder"):
        for o in out.get(kind, []):
            o["position"] = [float(x) for x in (np.asarray(o["position"], float) + 1e-3 * mm * direction(name, k))]; k += 1
    return out


for st, per in PER_FAMILY.items():
    path = ROOT / "src/planner_bench/sets" / st / "setup.yaml"
    setup = load_setup(path, "r9"); raw = {r["name"]: r for r in json.loads((path.parent / "problems.json").read_text())["queries"]}
    seen, chosen = {}, []
    for name in load_subsets(path)["r9"]["queries"]:
        f = raw[name]["family"]
        if seen.get(f, 0) < per:
            seen[f] = seen.get(f, 0) + 1; chosen.append(name)
    queries = []; blocked = 0
    for name in chosen:
        r = raw[name]
        for mm in ERRORS_MM:
            sc = shifted(r["scene"], name, mm); S = Scene.from_dict(sc)
            ends = [float((S.distance(setup.robot.spheres(np.asarray(r[k], float)[None])) - setup.robot.sphere_radius).min()) for k in ("start", "goal")]
            blocked += min(ends) < 0
            queries.append({"name": f"{name}@{mm}mm", "family": r["family"], "start": r["start"], "goal": r["goal"], "scene": sc, "true_scene": r["scene"],
                            "base": name, "error_mm": mm, "ends_clear_of_shifted_scene_m": min(ends)})
    print(st, len(chosen), "queries x", len(ERRORS_MM), "sizes;", blocked, "with a start or goal inside a shifted obstacle")
    print("wrote", write_derived_set("scene_error", st, queries, f"Queries of `{st}` with every obstacle shifted by a calibration error (scripts/sets/make_scene_error_problems.py, seed {SEED})."))
