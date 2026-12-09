"""Write the pick-and-place cycles of the cycle track (src/planner_bench/tracks/cycle/<set>/), from a fixed seed.

    python scripts/sets/make_cycle_problems.py

A cycle is five point-to-point legs in one scene, built from existing queries of a bundled problem set:

    approach   home      -> pre-pick      home      = the start of existing query C
    pick       pre-pick  -> pick          = existing query A, as it is
    transfer   pick      -> pre-place
    place      pre-place -> place         = existing query B, as it is
    return     place     -> home

The scene is A's. B and C are drawn from the queries whose configurations are free of A's scene by at least CLEAR_M
(in the two UR5e sets every query has the same scene; in the Panda set each query has its own variation of its scene
family, so B and C come from A's family and are checked against A's scene). A is drawn from the set's R9 subsample.
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from planner_bench.config import load_setup, load_subsets          # noqa: E402
from planner_bench.tracks.common import write_derived_set          # noqa: E402

SEED = 20261124
SETS = ("panda_mbm", "ur5e_pillars", "ur5e_rail_pillars")
CYCLES = 6
CLEAR_M = 0.005
LEGS = ("approach", "pick", "transfer", "place", "return")


def free(robot, scene, q):
    return float((scene.distance(robot.spheres(q[None])) - robot.sphere_radius).min()) >= CLEAR_M and float(robot.self_distance(q[None])[0]) >= 0.0


for st in SETS:
    path = ROOT / "src/planner_bench/sets" / st / "setup.yaml"
    setup = load_setup(path); raw = json.loads((path.parent / "problems.json").read_text())["queries"]
    by_name = {q.name: q for q in setup.queries}; fam = {r["name"]: r["family"] for r in raw}; scene_of = {r["name"]: r["scene"] for r in raw}
    r9 = load_subsets(path)["r9"]["queries"]
    rng = np.random.default_rng([SEED, SETS.index(st)])
    queries, used = [], set()
    for a_name in rng.permutation(r9):
        if len(queries) == CYCLES * 5:
            break
        A = by_name[a_name]
        if not (free(setup.robot, A.scene, A.start) and free(setup.robot, A.scene, A.goal)):
            continue
        pool = [q for q in setup.queries if fam[q.name] == fam[a_name] and q.name != a_name and q.name not in used
                and free(setup.robot, A.scene, q.start) and free(setup.robot, A.scene, q.goal)]
        if len(pool) < 2:
            continue
        B, C = (pool[i] for i in rng.choice(len(pool), 2, replace=False))
        used |= {a_name, B.name, C.name}
        H, P = C.start, [A.start, A.goal, B.start, B.goal]
        pts = [H, *P, H]; k = len(queries) // 5
        for i, leg in enumerate(LEGS):
            queries.append({"name": f"c{k}_{i + 1}_{leg}", "family": fam[a_name], "start": [float(x) for x in pts[i]], "goal": [float(x) for x in pts[i + 1]],
                            "scene": scene_of[a_name], "cycle": k, "leg": leg, "from": {"scene_and_pick": a_name, "place": B.name, "home": C.name}})
        print(st, f"cycle {k}: scene and pick from {a_name}, place from {B.name}, home from {C.name}")
    if len(queries) != CYCLES * 5:
        raise SystemExit(f"{st}: only {len(queries) // 5} cycles found")
    print("wrote", write_derived_set("cycle", st, queries, f"Pick-and-place cycles built from existing queries of `{st}` (scripts/sets/make_cycle_problems.py, seed {SEED})."))
