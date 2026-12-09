"""T8's torque track (docs/record/runs.md, "Fourth review"): every row under G4, or a G3 row G4 judges identically or carries.

    python scripts/run/torque_from_runs.py [--r13 runs/planning/2026-12-06] [--r12 runs/planning/2026-12-02] [--r9 runs/tracks/torque] [--results results]

Per set and entry, the run its records rest on:
  - R13's runs where R13 planned the entry on the set (torque records computed before R13 deleted its trajectories): G4;
  - otherwise R12's runs where R12 planned it: on a UR robot "G3, identical under G4" (docs/record/runs.md, fourth review), on
    the Panda "carried: G3; G4 changes no verdict of this entry's stored trajectories (G4 re-judge)";
  - otherwise (the Panda and UR5 entries carried from R10) R9's stored trajectories judged under G4 (runs/tracks/torque/results,
    `bench --collect-only` after the cache version changed; nothing planned): G4.
Writes results/tracks/torque.json.
"""
import argparse
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import gate  # noqa: E402
from planner_bench.tracks import torque  # noqa: E402

UR5E, MBM = ("ur5e_rail_pillars", "ur5e_rail_free", "ur5e_pillars"), ("panda_mbm", "ur5_mbm")
IDENT = "G3, identical under G4: a UR robot, where G4 differs from G3 only for a knot-timed run that failed on joint limits (docs/record/runs.md, fourth review)"


def compute(results_dir, runs_dir, sets, label, jobs):
    """torque.run writes into results_dir/tracks; run it on a scratch copy of the results it needs."""
    with tempfile.TemporaryDirectory() as tmp:
        for st in sets:
            f = Path(results_dir) / f"{st}.json"
            if f.exists():
                (Path(tmp) / f.name).write_text(f.read_text())
        (Path(tmp) / "tracks").mkdir()
        return json.loads(Path(torque.run(tmp, runs_dir, sets=list(sets), jobs=jobs, label=label)).read_text())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--r13", default=str(ROOT / "runs/planning/2026-12-06")); ap.add_argument("--r12", default=str(ROOT / "runs/planning/2026-12-02"))
    ap.add_argument("--r9", default=str(ROOT / "runs/tracks/torque")); ap.add_argument("--results", default=str(ROOT / "results"))
    ap.add_argument("--jobs", type=int, default=6); a = ap.parse_args()
    sets = UR5E + MBM
    r13sets = [st for st in sets if (Path(a.r13) / "results" / f"{st}.json").exists()]
    T13 = compute(Path(a.r13) / "results", a.r13, r13sets, "R13 (G4)", a.jobs)
    T12 = compute(Path(a.r12) / "results", a.r12, [st for st in sets if st != "ur5e_rail_free"], "R12 (G3)", a.jobs)
    T9 = compute(Path(a.r9) / "results", a.r9, MBM, "R9's stored trajectories, judged under G4", a.jobs)
    out = dict(T12, gate=gate.rule_summary(), sets={})
    for st in sets:
        res = json.loads((Path(a.results) / f"{st}.json").read_text())
        base = T13["sets"].get(st) or T12["sets"].get(st) or T9["sets"].get(st)
        merged = {}
        for k in res["planners"]:
            for src, T, rule in (("R13", T13, gate.RULE),
                                 ("R12", T12, IDENT if st != "panda_mbm" else "carried: G3; G4 changes no verdict of this entry's stored trajectories (G4 re-judge)"),
                                 ("R9's stored trajectories, judged under G4", T9, gate.RULE)):
                p = (T["sets"].get(st) or {}).get("planners", {}).get(k)
                if p is None or (src == "R12" and st == "ur5e_rail_free"):
                    continue
                p = dict(p, rests_on=src)
                for r in p.get("records") or []:
                    r["gate_rule"] = rule
                merged[k] = p
                break
        out["sets"][st] = dict(base, planners=merged, rests_on="R13, R12 and R9 (per planner: rests_on)")
    (Path(a.results) / "tracks" / "torque.json").write_text(json.dumps(out, indent=1, default=float))
    print("torque: written", {st: {k: p["rests_on"][:3] for k, p in s["planners"].items()} for st, s in out["sets"].items()})


if __name__ == "__main__":
    main()
