"""Diagnostic D3 (docs/record/runs.md): what cuRobo v0.7's 1 ms positions imply, per output interpolation and per differencing window.

    python scripts/diagnostics/curobo_interpolation.py [--runs runs/diagnostics/curobo_interpolation] [--out results/diagnostics/curobo_interpolation.json]

Reads what `planner-bench bench --planners-file benchmark/diagnostics/curobo_interpolation.yaml --runs runs/diagnostics/curobo_interpolation
--results runs/diagnostics/curobo_interpolation/results` wrote: the gate's verdicts from the per-set results, and the trajectories exactly as cuRobo
returned them (not slowed down) for what their positions imply."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import metrics  # noqa: E402

SETS = ("panda_mbm", "ur5_mbm", "ur5e_rail_pillars", "ur5e_rail_free", "ur5e_pillars")
ap = argparse.ArgumentParser(); ap.add_argument("--runs", default="runs/diagnostics/curobo_interpolation"); ap.add_argument("--out", default="results/diagnostics/curobo_interpolation.json")
a = ap.parse_args()
out = {"diagnostic": "D3", "what": "stock cuRobo v0.7.7, one run per query of the r9 subsample, once per output interpolation",
       "recheck_window_ms": {"velocity": 2, "acceleration": 4, "jerk": 8}, "windows_ms": list(metrics.RECHECK_WINDOWS_MS),
       "not_available": {"quintic": "listed in cuRobo's InterpolateType, but its interpolation function raises 'Unknown interpolation type' for it in v0.7.7",
                         "kunz_stilman_optimal": "needs the trajectory_smoothing package, which is not in cuRobo's environment on this board"},
       "options": {}}
for st in SETS:
    f = Path(a.runs) / "results" / f"{st}.json"
    if not f.exists():
        continue
    res = json.loads(f.read_text()); limits = {k: np.asarray(v, float) for k, v in res["limits"].items()}
    for name, p in res["planners"].items():
        o = out["options"].setdefault(name.replace("curobo-", ""), {"label": p.get("label"), "version": p.get("version"), "error": p.get("error"), "runs": 0, "records": []})
        files = {(r["query"], r.get("seed", 0)): r.get("file") for r in json.loads((Path(a.runs) / st / name / "timings.json").read_text()).get("records", [])}
        for r in p.get("records") or []:
            o["runs"] += 1
            if "R1" not in r:
                continue
            q = np.load(Path(a.runs) / st / name / files[(r["query"], r.get("seed", 0))])["q"]       # as returned, never slowed down
            lim = metrics.recheck_limits(q, limits); info = r.get("info") or {}
            o["records"].append({"set": st, "query": r["query"], "solved": bool(r["solved_r2"]), "solved_as_returned": bool(r["solved_r1"]),
                                 "solved_zero": bool(r["solved_r2_zero"]), "why": r.get("why"), "slow_down": (r.get("R2") or {}).get("scale"),
                                 "supplies_derivatives": info.get("supplies_derivatives"),
                                 "reported_acc_ratio": r["R1"]["max_acc_ratio"] if info.get("supplies_derivatives") else None,
                                 "implied_acc_ratio": metrics.recheck_windows(q, limits),
                                 "fails": [k for k in ("velocity", "acceleration", "jerk") if lim[k]],
                                 "knot_dt_s": info.get("optimized_dt_s"), "knots": info.get("knots"),
                                 "t_ready_s": r["t_ready_s"], "duration_s": r["R1"]["duration_s"]})
for name, o in out["options"].items():
    R = o["records"]
    o["returned"] = len(R); o["solved"] = sum(r["solved"] for r in R); o["solved_as_returned"] = sum(r["solved_as_returned"] for r in R)
    o["solved_zero"] = sum(r["solved_zero"] for r in R)
    o["supplies_derivatives"] = sum(bool(r["supplies_derivatives"]) for r in R)
    why = {}
    for r in R:
        if not r["solved"]:
            for w in (r["why"] or "").split(", "):
                why[w] = why.get(w, 0) + 1
    o["rejected_by_the_gate_for"] = dict(sorted(why.items(), key=lambda kv: -kv[1]))     # reasons, runs (a run can have several)
    sd = [r["slow_down"] for r in R if r["solved"] and r["slow_down"]]
    o["slow_down_median"] = float(np.median(sd)) if sd else None; o["slowed_down"] = len(sd)
    for k in ("velocity", "acceleration", "jerk"):
        o[f"fail_recheck_{k}"] = sum(k in r["fails"] for r in R)
    o["fail_recheck"] = sum(bool(r["fails"]) for r in R)
    o["implied_acc_ratio"] = {str(w): ({"median": float(np.median(v)), "max": float(np.max(v)), "over_limit": int(sum(x > metrics.RECHECK_TOL_FD for x in v)), "n": len(v)}
                                       if (v := [r["implied_acc_ratio"][str(w)] for r in R if r["implied_acc_ratio"].get(str(w)) is not None]) else None)
                              for w in out["windows_ms"]}
    rep = [r["reported_acc_ratio"] for r in R if r["reported_acc_ratio"] is not None]
    o["reported_acc_ratio_max"] = max(rep) if rep else None
    kd = [r["knot_dt_s"] for r in R if r["knot_dt_s"]]
    o["knot_dt_ms"] = {"median": 1e3 * float(np.median(kd)), "min": 1e3 * float(np.min(kd)), "max": 1e3 * float(np.max(kd))} if kd else None
Path(a.out).parent.mkdir(parents=True, exist_ok=True)
Path(a.out).write_text(json.dumps(out, indent=1))
for name, o in out["options"].items():
    print(name, {k: v for k, v in o.items() if k not in ("records", "implied_acc_ratio", "label", "version")},
          {w: (round(v["median"], 2), round(v["max"], 2)) for w, v in o["implied_acc_ratio"].items() if v})
