"""Draw a named, stratified subsample of every full problem set and write it to the set's subsets.json.

    python scripts/sets/make_subsample.py NAME --per-scene K --random R [--seed S]

Strata are the scene families. MotionBenchMaker sets: K problems from each of the 7 scenes. The three paper sets: all
3 `exact` queries and R of the 100 `random` ones. Within a stratum the draw is uniform without replacement from
numpy's default_rng([S, index of the set, index of the family]), over the problems in file order. Nothing about any
planner enters the draw. An existing subsample of the same name is not overwritten: a pre-registered sample is fixed.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from planner_bench.cli import SETS  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--per-scene", type=int, required=True); ap.add_argument("--random", type=int, required=True)
ap.add_argument("--seed", type=int, default=20261123)
a = ap.parse_args()
for si, (st, setup) in enumerate(SETS.items()):
    d = setup.parent
    qs = json.loads((d / "problems.json").read_text())["queries"]
    fams = list(dict.fromkeys(q["family"] for q in qs))
    f = d / "subsets.json"; subs = json.loads(f.read_text()) if f.exists() else {}
    if a.name in subs:
        raise SystemExit(f"{st}: subsample {a.name!r} exists; choose another name")
    chosen = []
    for fi, fam in enumerate(fams):
        names = [q["name"] for q in qs if q["family"] == fam]
        k = len(names) if fam == "exact" else a.random if fam == "random" else a.per_scene
        pick = set(np.random.default_rng([a.seed, si, fi]).choice(len(names), size=min(k, len(names)), replace=False).tolist())
        chosen += [n for i, n in enumerate(names) if i in pick]
    subs[a.name] = {"rule": f"stratified by scene family: {a.per_scene} per MotionBenchMaker scene; every exact and {a.random} random paper queries",
                    "seed": a.seed, "of": len(qs), "queries": chosen}
    f.write_text(json.dumps(subs, indent=1))
    print(f"{st}: {len(chosen)} of {len(qs)}")
