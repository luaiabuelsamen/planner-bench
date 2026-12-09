"""T7's torque track (docs/runs.md, third review item 4): every row under G3.

    python scripts/history/torque_t7.py --r12 runs/r12 --r9 runs/t7_r9 --results results

- UR5e sets: R12's runs (torque records computed before R12 deleted its trajectories), every entry.
- Panda and UR5 sets: the entries R12 planned again, from R12's runs; every other entry from R9's stored trajectories
  judged under G3 (runs/t7_r9/results, made by `bench --collect-only`; nothing planned), every run G3 passes.
Every record is marked gate_rule G3 and every planner says which run it rests on. Writes results/tracks/torque.json.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import gate  # noqa: E402
from planner_bench.tracks import torque  # noqa: E402

UR5E, MBM = ("rail_pillars", "rail_free", "ur5e_pillars"), ("mbm_panda", "mbm_ur5")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--r12", default=str(ROOT / "runs/r12")); ap.add_argument("--r9", default=str(ROOT / "runs/t7_r9"))
    ap.add_argument("--results", default=str(ROOT / "results")); ap.add_argument("--jobs", type=int, default=6); a = ap.parse_args()
    # R12's runs hold torque.json for every entry R12 planned (computed before its trajectories were deleted)
    r12 = json.loads(Path(torque.run(a.results, a.r12, sets=list(UR5E + MBM), jobs=a.jobs, label="R12 (G3)")).read_text())
    r9 = json.loads(Path(torque.run(str(Path(a.r9) / "results"), a.r9, sets=list(MBM), jobs=a.jobs,
                                    label="R9's stored trajectories judged under G3")).read_text())
    out = r12
    for st in MBM:
        merged = {}
        res = json.loads((Path(a.results) / f"{st}.json").read_text())
        for k, p in res["planners"].items():
            src = r12["sets"].get(st, {}).get("planners", {}).get(k) if p.get("gate_rule") == gate.RULE else r9["sets"].get(st, {}).get("planners", {}).get(k)
            if src is not None:
                src = dict(src, rests_on="R12" if p.get("gate_rule") == gate.RULE else "R9's stored trajectories, judged under G3")
                merged[k] = src
        out["sets"][st] = dict(r12["sets"].get(st) or r9["sets"][st], planners=merged, rests_on="R12 and R9 (per planner: rests_on)")
    for st, s in out["sets"].items():
        for p in s["planners"].values():
            for r in p.get("records") or []:
                r["gate_rule"] = gate.RULE
    out["gate"] = gate.rule_summary()
    (Path(a.results) / "tracks" / "torque.json").write_text(json.dumps(out, indent=1, default=float))
    print("torque: written", {st: len(s["planners"]) for st, s in out["sets"].items()})


if __name__ == "__main__":
    main()
