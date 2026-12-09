"""R12 (docs/runs.md, third review): put R12's rows into the results files, carry the others with their rule marked.

    python scripts/history/merge_r12.py [--r12 runs/planning/2026-12-02/results] [--results results]

For every set R12 ran on: an entry R12 planned replaces the file's row; every other entry keeps its records, marked
`gate_rule` = "carried: <the rule it was judged under>; G3 changes no verdict of this entry's stored trajectories (G3
re-judge)". A set R12 planned in full (every entry) is R12's file as it is. Best known lengths are computed again over
the merged file (runner.best_known). The file's `gate` block is G3's (gate.rule_summary), with the carried entries
listed beside it.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import gate, runner  # noqa: E402


def carried_note(p, old_gate):
    was = p.get("gate_rule") or (old_gate or {}).get("rule") or "decision 2"
    if was.startswith("carried"):
        return was
    return f"carried: {was.split(':')[0]}; G3 changes no verdict of this entry's stored trajectories (G3 re-judge)"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--r12", default=str(ROOT / "runs/planning/2026-12-02/results")); ap.add_argument("--results", default=str(ROOT / "results"))
    a = ap.parse_args()
    for f12 in sorted(Path(a.r12).glob("*.json")):
        new = json.loads(f12.read_text()); f = Path(a.results) / f12.name
        old = json.loads(f.read_text()) if f.exists() else {"planners": {}}
        planners, carried = {}, []
        order = list(old["planners"]) + [k for k in new["planners"] if k not in old["planners"]]
        for k in order:
            if k in new["planners"]:
                p = dict(new["planners"][k]); p["gate_rule"] = gate.RULE; planners[k] = p
            else:
                p = dict(old["planners"][k]); p["gate_rule"] = carried_note(p, old.get("gate")); planners[k] = p; carried.append(k)
        out = dict(new); out["planners"] = planners
        out["gate"] = dict(new["gate"], carried=carried, carried_rule="records judged under an earlier rule, carried because G3 changes no verdict "
                                                                       "of the entry's stored trajectories (docs/runs.md, G3 re-judge)")
        out.pop("best_known", None); runner.best_known(out)
        out["note"] = "R12 (docs/runs.md, third review)" + (f"; carried from the earlier file: {', '.join(carried)}" if carried else "")
        f.write_text(json.dumps(out, indent=1, default=float))
        print(f12.stem, "R12:", [k for k in planners if k not in carried], "carried:", carried)


if __name__ == "__main__":
    main()
