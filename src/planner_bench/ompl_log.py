"""Export results as OMPL benchmark logs, the format OMPL's `ompl_benchmark_statistics.py` turns into the SQLite
database that Planner Arena (plannerarena.org) loads.

    planner-bench export-ompl [--results results] [--out results/ompl]      one <set>.log per problem set
    ompl_benchmark_statistics.py results/ompl/*.log -d benchmark.db          (OMPL's script; then upload benchmark.db)

One OMPL "experiment" per problem set, one OMPL "planner" per entry, one OMPL "run" per run (query x seed).
What an OMPL user should know before comparing with OMPL's own logs:
  - `time` is the time to an executable 1 kHz trajectory (planning, simplification and timing), not the solve time
    of a geometric planner. `solved` means it passed this benchmark's 1 kHz gate within the budget.
  - `status` uses OMPL's own values: Exact solution for solved, Timeout for a valid trajectory that came after the
    budget, Unknown status otherwise. `outcome` says more (rejected by the gate, no trajectory).
  - Runs of one planner cover many different queries (the `query` column is the query's index in the set), where an
    OMPL benchmark repeats one query. Plots over runs therefore mix queries.
"""
from __future__ import annotations

import time
from pathlib import Path

STATUS = ["Unknown status", "Invalid start", "Invalid goal", "Unrecognized goal type", "Timeout", "Approximate solution",
          "Exact solution", "Crash", "Abort", "Infeasible"]                       # ompl::base::PlannerStatus, in order
OUTCOME = ["solved", "rejected by the gate", "no trajectory", "over budget"]
# (column name and SQL type, how to get it from a run record)
PROPERTIES = [
    ("time REAL", lambda r: r.get("t_ready_r2_s", r.get("t_ready_s"))),
    ("solved BOOLEAN", lambda r: int(bool(r["solved_r2"]))),
    ("status ENUM", lambda r: 6 if r["solved_r2"] else (4 if r.get("why") == "over budget" else 0)),
    ("outcome ENUM", lambda r: 0 if r["solved_r2"] else (3 if r.get("why") == "over budget" else (2 if r.get("why") == "no trajectory" else 1))),
    ("query INTEGER", None),
    ("seed INTEGER", lambda r: r.get("seed", 0)),
    ("solution length REAL", lambda r: _m(r, "joint_length_rad")),
    ("solution clearance REAL", lambda r: _m(r, "clearance_min_m")),
    ("trajectory duration REAL", lambda r: r.get("t_exec_r2_s") if r["solved_r2"] else None),
    ("length over best known REAL", lambda r: _m(r, "length_ratio_best")),
    ("cartesian length REAL", lambda r: _m(r, "cartesian_length_m")),
    ("jerk dimensionless REAL", lambda r: _m(r, "jerk_dimensionless")),
    ("passed without slowdown BOOLEAN", lambda r: int(bool(r.get("solved_r1")))),
]


def _m(r, key):
    return (r.get("metrics") or {}).get(key) if r["solved_r2"] else None


def _v(x):
    if x is None:
        return ""
    return repr(float(x)) if isinstance(x, float) else str(x)


def log_text(st, res, version=None):
    """The OMPL benchmark log of one results/<set>.json."""
    from . import __version__
    version = version or __version__
    names = [n for n, p in res["planners"].items() if p.get("records")]
    index = {q: i for i, q in enumerate(res.get("query_names") or sorted({r["query"] for n in names for r in res["planners"][n]["records"]}))}
    host = next((res["planners"][n].get("host") for n in names if res["planners"][n].get("host")), None) or "UNKNOWN"
    total = sum((r.get("t_ready_s") or 0.0) for n in names for r in res["planners"][n]["records"])
    L = [f"planner-bench version {version}", f"Experiment {st}", "0 experiment properties", f"Running on {host}",
         f"Starting at {time.strftime('%Y-%m-%d %H:%M:%S')}", "<<<|",
         f"planner-bench problem set {st}: {res['queries']} queries" + (f" (subsample {res['subset']} of {res['queries_in_set']})" if res.get("subset") else "")
         + f", {res['dof']} joints, budget {res['budget_s']:g} s; solved = passed the 1 kHz gate; time = time to an executable trajectory",
         "|>>>", "<<<|", f"{host}", "|>>>", "0 is the random seed", f"{res['budget_s']:g} seconds per run", "0 MB per run",
         f"{max(len(res['planners'][n]['records']) for n in names)} runs per planner", f"{total!r} seconds spent to collect the data",
         "2 enum types", "status|" + "|".join(STATUS), "outcome|" + "|".join(OUTCOME), f"{len(names)} planners"]
    for n in names:
        p = res["planners"][n]
        common = {"entry": n, "version": (p.get("version") or "").replace("\n", " "), "runs_on_python": p.get("python") or ""}
        L += [p.get("label") or n, f"{len(common)} common properties"] + [f"{k} = {v}" for k, v in common.items()]
        L += [f"{len(PROPERTIES)} properties for each run"] + [name for name, _ in PROPERTIES] + [f"{len(p['records'])} runs"]
        for r in p["records"]:
            L.append("; ".join(_v(index[r["query"]] if get is None else get(r)) for _, get in PROPERTIES) + "; ")
        L.append(".")
    return "\n".join(L) + "\n"


def export(results_dir="results", out="results/ompl"):
    from . import tables
    out = Path(out); out.mkdir(parents=True, exist_ok=True); made = []
    for st, res in tables.load_results(results_dir).items():
        (out / f"{st}.log").write_text(log_text(st, res)); made.append(out / f"{st}.log")
    return made
