"""G3 re-judge (docs/runs.md, "Third review"): every stored trajectory, as recorded and under rule G3. No planning.

    python scripts/history/regate_g3.py [--jobs 6] [--out results/diagnostics/g3_rejudge.json]

For each stored run directory (an entry's worker output with its cached verdicts, gated.json) and every trajectory
file still on disk: the verdict recorded there (solved_r2 at the stated tolerance, under the rule of its time: the
cache version says which) and the verdict under G3 (gate.judge with penetrations up to PEN_TOL accepted, within the
budget after the slow-down search), on the model and limits of the set's setup file as it is now (same model; the only
change since the recorded verdicts is the rule). Counted per source, set and entry: files, passes as recorded and
under G3, changes in each direction with the G3 reasons, slow-down factors under each rule, and trajectories shorter
than gate.MIN_SAMPLES (7 samples).

Sources: R10's kept tenth (Panda, UR5), R11's and R11s's kept tenths (UR5e sets, UR5e example), G2's kept tenth, R9's
trajectories of the Panda and UR5 sets, the Panda example, D3's Panda and UR5 trajectories, and the Cartesian track's
(judged without a goal, as that track does; reported separately). D3's UR5e trajectories were planned and judged on the
UR5e model replaced in decision 1 and are left out.
"""
import argparse
import json
import sys
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
import numpy as np  # noqa: E402

from planner_bench import gate  # noqa: E402
from planner_bench.config import load_setup  # noqa: E402
from planner_bench.runner import load_traj  # noqa: E402

SETS = ROOT / "src/planner_bench/sets"; EX = ROOT / "src/planner_bench/examples"
CACHE_RULE = {"2": "v0.5 (the generator's own derivatives where supplied)", "3": "decision 2 (positions at 2 ms, no padding)"}
SOURCES = [  # (label, runs directory, set, setup file, subset)
    *[("R10 kept tenth", ROOT / "runs/r10" / s, s, SETS / s / "setup.yaml", "r9") for s in ("mbm_panda", "mbm_ur5")],
    *[("R11 kept tenth", ROOT / "runs/r11" / s, s, SETS / s / "setup.yaml", "r11") for s in ("rail_pillars", "rail_free", "ur5e_pillars")],
    ("R11 UR5e example", ROOT / "runs/r11/ur5e_cell", "ur5e_cell", EX / "ur5e_cell/setup.yaml", None),
    *[("R11s kept tenth", ROOT / "runs/r11s" / s, s, SETS / s / "setup_acc12.yaml", "r11") for s in ("rail_pillars", "rail_free", "ur5e_pillars")],
    ("R11s UR5e example", ROOT / "runs/r11s/ur5e_cell", "ur5e_cell", EX / "ur5e_cell/setup_acc12.yaml", None),
    *[("G2 kept tenth", ROOT / "runs/g2" / s, s, SETS / s / "setup.yaml", "r9") for s in ("mbm_panda", "mbm_ur5")],
    *[("R9", ROOT / "runs" / s, s, SETS / s / "setup.yaml", "r9") for s in ("mbm_panda", "mbm_ur5")],
    ("Panda example", ROOT / "runs/panda_mbm", "panda_mbm", EX / "panda_mbm/setup.yaml", None),
    *[("D3", ROOT / "runs/d3" / s, s, SETS / s / "setup.yaml", "r9") for s in ("mbm_panda", "mbm_ur5")],
]
_S = {}


def _setup(path, subset):
    k = (str(path), subset)
    if k not in _S:
        _S[k] = load_setup(path, subset)
    return _S[k]


def job(args):
    label, pdir, st, setup_path, subset = args
    pdir = Path(pdir); setup = _setup(setup_path, subset); qs = {q.name: q for q in setup.queries}
    meta = json.loads((pdir / "timings.json").read_text())
    files = {(r["query"], r.get("seed", 0)): r for r in meta.get("records", []) if r.get("returned")}
    g = json.loads((pdir / "gated.json").read_text())
    old_rule = CACHE_RULE.get(str(g["key"][0]), f"cache {g['key'][0]}")
    out = {"source": label, "set": st, "entry": pdir.name, "recorded_rule": old_rule, "files": 0, "pass_recorded": 0, "pass_g3": 0,
           "pass_to_fail": 0, "fail_to_pass": 0, "short": 0, "g3_reasons_of_changes": Counter(), "g3_reasons_failed": Counter(),
           "scale_recorded": [], "scale_g3": [], "cap_reached": 0, "changes": []}
    for rec in g["out"]["records"]:
        w = files.get((rec["query"], rec.get("seed", 0)))
        if w is None or not (pdir / w["file"]).exists() or rec["query"] not in qs:
            continue
        q = qs[rec["query"]]; tr = load_traj(pdir / w["file"]); out["files"] += 1
        out["short"] += int(len(tr.q) < 7)
        r1, r2, _, t_scale = gate.judge(setup.robot, q.scene, tr, setup.limits, q.start, q.goal, tol=True)
        fin = r2 or r1
        new = bool(fin["valid_tol"] and (w["t_ready_s"] or 0) + t_scale <= setup.budget_s)
        old = bool(rec["solved_r2"])
        out["pass_recorded"] += old; out["pass_g3"] += new
        if "R2" in rec and rec["R2"].get("scale"):
            out["scale_recorded"].append(float(rec["R2"]["scale"]))
        if r2 is not None and r2.get("scale"):
            out["scale_g3"].append(float(r2["scale"]))
        out["cap_reached"] += int(r2 is not None and r2.get("scale") is None)
        why = (fin["reasons_tol"] or ["over budget"]) if not new else ["passes" + (f" after slow-down x{r2['scale']:.2f}" if r2 is not None and r2.get("scale") else "")]
        if not new:
            out["g3_reasons_failed"].update(why)
        if old != new:
            out["pass_to_fail" if old else "fail_to_pass"] += 1
            out["g3_reasons_of_changes"].update(why if old else ["passes after slow-down" if r2 is not None else "passes as returned"])
            out["changes"].append({"query": rec["query"], "seed": rec.get("seed", 0), "recorded": old, "g3": new,
                                   "g3_reasons": fin["reasons_tol"], "recorded_why": rec.get("why")})
    for k in ("scale_recorded", "scale_g3"):
        v = out.pop(k); out[k] = {"n": len(v), "median": float(np.median(v)) if v else None, "max": max(v) if v else None}
    out["g3_reasons_of_changes"] = dict(out["g3_reasons_of_changes"]); out["g3_reasons_failed"] = dict(out["g3_reasons_failed"])
    return out


def cartesian_rejudge():
    """The Cartesian track's stored trajectories judged again by the track's own judge (which uses the gate) under G3,
    into a scratch directory, against the outcomes recorded in results/tracks/cartesian.json."""
    import tempfile
    from planner_bench.tracks import cartesian as C
    old = json.loads((ROOT / "results/tracks/cartesian.json").read_text())["entries"]
    with tempfile.TemporaryDirectory() as tmp:
        C.collect(str(ROOT / "runs"), tmp)
        new = json.loads((Path(tmp) / "tracks" / "cartesian.json").read_text())["entries"]
    out = []
    for n, e in new.items():
        o = {r["task"]: r for r in old.get(n, {}).get("records", [])}
        row = {"entry": n, "outcome_recorded": Counter(), "outcome_g3": Counter(), "changes": []}
        for r in e["records"]:
            ro = o.get(r["task"], {}).get("outcome"); row["outcome_recorded"][str(ro)] += 1; row["outcome_g3"][r["outcome"]] += 1
            if ro != r["outcome"]:
                row["changes"].append({"task": r["task"], "recorded": ro, "g3": r["outcome"], "g3_violations": r.get("violations")})
        row["outcome_recorded"] = dict(row["outcome_recorded"]); row["outcome_g3"] = dict(row["outcome_g3"]); out.append(row)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--jobs", type=int, default=6); ap.add_argument("--out", default=str(ROOT / "results/diagnostics/g3_rejudge.json"))
    a = ap.parse_args()
    jobs = []
    for label, d, st, sp, sub in SOURCES:
        for p in sorted(d.glob("*/gated.json")):
            if any(p.parent.glob("*.npz")):
                jobs.append((label, str(p.parent), st, str(sp), sub))
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(job, jobs))
    cart = cartesian_rejudge()
    tot = defaultdict(lambda: Counter())
    for r in rows:
        t = tot[(r["source"], r["set"])]
        for k in ("files", "pass_recorded", "pass_g3", "pass_to_fail", "fail_to_pass", "short"):
            t[k] += r[k]
    res = {"rule": gate.rule_summary(), "rows": rows, "totals": [{"source": k[0], "set": k[1], **v} for k, v in tot.items()],
           "cartesian": cart}
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    for r in rows:
        if r["pass_to_fail"] or r["fail_to_pass"]:
            print(f"{r['source']:18s} {r['set']:12s} {r['entry']:22s} files {r['files']:4d} pass {r['pass_recorded']:4d} -> {r['pass_g3']:4d} "
                  f"(-{r['pass_to_fail']} +{r['fail_to_pass']}) {r['g3_reasons_of_changes']}")
    print("short trajectories:", sum(r["short"] for r in rows), "of", sum(r["files"] for r in rows))
    for c in cart:
        print("cartesian", c["entry"], c["outcome_recorded"], "->", c["outcome_g3"])


if __name__ == "__main__":
    main()
