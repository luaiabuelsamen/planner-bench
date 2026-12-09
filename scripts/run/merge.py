"""R13 (docs/record/runs.md, "Fourth review"): put R13's rows into the results files and mark every other row with how G4 treats it.

    python scripts/run/merge.py [--r13 runs/planning/2026-12-06/results] [--results results]

For every results file (the five sets and the two examples):
  - an entry R13 planned replaces the file's row, gate_rule G4;
  - on a UR robot (jerk not judged) every other row keeps its records, marked "G3, identical under G4: ..." when it is
    a G3 row (G4 differs from G3 there only for knot-timed runs that failed on joint limits, which R13 planned again),
    or "carried: ..." as before when it was already carried (its earlier rule is kept in the text);
  - on the Panda every other row is carried: "carried: <earlier rule>; G4 changes no verdict of this entry's stored
    trajectories (G4 re-judge)".
A set R13 planned in full (ur5e_rail_free) is R13's file as it is. Best known lengths are computed again over the merged
file. The file's `gate` block is G4's (gate.rule_summary), with the carried and identical rows listed.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import gate, runner  # noqa: E402
from planner_bench.paths import results_file  # noqa: E402

FILES = ("panda_mbm", "ur5_mbm", "ur5e_rail_pillars", "ur5e_rail_free", "ur5e_pillars", "panda_6", "ur5e_cell")
PANDA = {"panda_mbm", "panda_6"}
IDENT = ("G3, identical under G4: a UR robot, where G4 differs from G3 only for knot-timed runs that failed on joint limits, "
         "and this entry has none on this set or was not knot-timed (docs/record/runs.md, fourth review)")


def note(p, st):
    was = p.get("gate_rule") or "G3"
    if st in PANDA:
        base = was.split(";")[0].replace("carried: ", "")
        return f"carried: {base}; G4 changes no verdict of this entry's stored trajectories (G4 re-judge)"
    if was.startswith("carried"):
        return was + "; identical under G4 (UR robot, not knot-timed)"
    return IDENT


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--r13", default=str(ROOT / "runs/planning/2026-12-06/results")); ap.add_argument("--results", default=str(ROOT / "results"))
    a = ap.parse_args()
    for st in FILES:
        f = results_file(a.results, st); old = json.loads(f.read_text())
        f13 = results_file(a.r13, st); new = json.loads(f13.read_text()) if f13.exists() else None
        planners, carried, ident = {}, [], []
        src = new if new is not None else old
        order = list(old["planners"]) + [k for k in (new or {}).get("planners", {}) if k not in old["planners"]]
        for k in order:
            if new is not None and k in new["planners"]:
                p = dict(new["planners"][k]); p["gate_rule"] = gate.RULE
            elif k in old["planners"] and not (st == "ur5e_rail_free"):
                p = dict(old["planners"][k]); p["gate_rule"] = note(p, st)
                (ident if p["gate_rule"].startswith("G3, identical") or "identical under G4" in p["gate_rule"] else carried).append(k)
            else:
                continue
            planners[k] = p
        out = dict(src); out["planners"] = planners
        out["gate"] = dict(gate.rule_summary(), jerk_judged=(old.get("gate") or {}).get("jerk_judged"), carried=carried, identical_under_g4=ident,
                           carried_rule="records judged under an earlier rule, carried because G4 changes no verdict of the entry's stored "
                                        "trajectories (docs/record/runs.md, G4 re-judge)",
                           identical_rule=IDENT)
        if new is not None:
            out["gate"]["jerk_judged"] = (new.get("gate") or {}).get("jerk_judged", out["gate"]["jerk_judged"])
        out.pop("best_known", None); runner.best_known(out)
        out["note"] = "R13 (docs/record/runs.md, fourth review)" + (f"; planned again: {', '.join(k for k in planners if k not in carried + ident)}" if new else "; nothing planned again")
        f.write_text(json.dumps(out, indent=1, default=float))
        print(st, "R13:", [k for k in planners if k not in carried + ident], "carried:", carried, "identical:", len(ident))


if __name__ == "__main__":
    main()
