"""Run G2 (docs/runs.md): the Panda and UR5 results files after the position rule.

    python scripts/history/merge_g2.py [--g2 runs/g2/results] [--results results]

For mbm_panda and mbm_ur5: the entries planned again in G2 (their trajectories carried velocity and acceleration of
their own) replace R10's rows; every other entry keeps R10's records, marked `gate_rule` with the rule they were judged
under. Best known lengths are computed again over the merged file (runner.best_known). The file's `gate` block says
which rule applies to which entries.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import gate, runner  # noqa: E402

REPLANNED = ("ptp", "lin", "curobo", "curobo-default", "curobo-patched", "curobo-v2")
CARRIED = "R10: judged on the planner's or the harness's own velocity and acceleration, before decision 2 (docs/runs.md, G2)"

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--g2", default=str(ROOT / "runs/g2/results")); ap.add_argument("--results", default=str(ROOT / "results"))
a = ap.parse_args()
for st in ("mbm_panda", "mbm_ur5"):
    f = Path(a.results) / f"{st}.json"; old = json.loads(f.read_text()); new = json.loads((Path(a.g2) / f"{st}.json").read_text())
    planners = {}
    for k, p in old["planners"].items():                      # the file's order, with the new row in place of the old
        if k in REPLANNED:
            if k in new["planners"]:
                planners[k] = new["planners"][k]
        else:
            p = dict(p); p["gate_rule"] = CARRIED; planners[k] = p
    for k in REPLANNED:                                      # entries R10 did not have (curobo-default)
        if k not in planners and k in new["planners"]:
            planners[k] = new["planners"][k]
    old["planners"] = planners
    old["gate"] = dict(new["gate"], rule=f"positions only, central differences at {gate.H_STEP} ms (decision 2) for the entries planned again in G2 "
                                         f"({', '.join(k for k in REPLANNED if k in planners)}); the others carry R10's verdicts (gate_rule)")
    old.pop("best_known", None)
    runner.best_known(old)
    old["note"] = (old.get("note") or "") + "; merged by scripts/history/merge_g2.py (G2)"
    f.write_text(json.dumps(old, indent=1, default=float))
    print(st, "replanned:", [k for k in REPLANNED if k in planners], "carried:", len([k for k in planners if k not in REPLANNED]))
