"""Subsample r12 of the three UR5e sets (docs/runs.md, R12): R9's pre-registered `r9`, in its order, without the problems
whose start or goal still collides on the current model (problems.json, collide_on_model) after the IK recovery of item
7d (scripts/sets/recover_rail_pillars_ik.py --write). Nothing is drawn anew.

    python scripts/history/make_r12_subset.py
"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench.config import load_setup  # noqa: E402

for st in ("rail_pillars", "rail_free", "ur5e_pillars"):
    d = ROOT / "src/planner_bench/sets" / st
    subs = json.loads((d / "subsets.json").read_text())
    c = json.loads((d / "problems.json").read_text()).get("collide_on_model", {}).get("queries", {})
    bad = set(c) if isinstance(c, dict) else {k for k, _ in c}
    rec = set(json.loads((d / "problems.json").read_text()).get("collide_on_model", {}).get("recovered_by_ik", []))
    keep = [q for q in subs["r9"]["queries"] if q not in bad]
    subs["r12"] = {"rule": "r9 in its order, without the problems whose start or goal collides on the UR5e model of the third review "
                           "(problems.json collide_on_model, after the IK recovery of item 7d; docs/runs.md, R12)", "queries": keep,
                   "recovered_by_ik": [q for q in keep if q in rec]}
    (d / "subsets.json").write_text(json.dumps(subs, indent=1))
    load_setup(d / "setup.yaml", "r12")
    print(st, "r12:", len(keep), "of r9's", len(subs["r9"]["queries"]), "; recovered by IK in it:", len(subs["r12"]["recovered_by_ik"]))
