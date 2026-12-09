"""Diagnostic D4 (docs/record/runs.md): what the Python call per collision check costs the benchmark's OMPL entries.

    source local/env.sh; PYTHONPATH=$VAMP_BUILD python scripts/diagnostics/ompl_overhead.py [--driver .ompl_build/build/ompl_driver] [--runs 5]

OMPL RRT-Connect plans the 230 problems of the `r9` subsample twice: through the benchmark's own adapter (OMPL's
Python bindings calling VAMP's checker through Python, once per state), and by scripts/build/ompl_driver (OMPL's C++ library
calling the same VAMP checker directly). Same resolution, same simplification, same span timed (from receiving the
query to the simplified path). Writes results/diagnostics/ompl_overhead.json. Nothing here is a benchmark entry."""
import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import stats  # noqa: E402
from planner_bench.config import load_setup  # noqa: E402
from planner_bench.scene import matrix_to_euler_xyz, quat_to_matrix  # noqa: E402

SETS = ("panda_mbm", "ur5_mbm", "ur5e_rail_pillars", "ur5e_rail_free", "ur5e_pillars")
ap = argparse.ArgumentParser(); ap.add_argument("--driver", default=".ompl_build/build/ompl_driver"); ap.add_argument("--runs", type=int, default=5)
ap.add_argument("--subset", default="r9"); ap.add_argument("--out", default="results/diagnostics/ompl_overhead.json"); ap.add_argument("--limit", type=int, default=0)
a = ap.parse_args()
fl = lambda v: " ".join(repr(float(x)) for x in v)
euler = lambda q: matrix_to_euler_xyz(quat_to_matrix(q))
load = lambda: open("/proc/loadavg").read().split()[:3]
out = {"diagnostic": "D4", "planner": "OMPL RRT-Connect, OMPL's defaults, motions checked every 0.02 rad, then simplifySolution()",
       "runs_per_query": a.runs, "subset": a.subset, "load_average_start": load(), "sets": {}, "records": {"python": [], "compiled": []}}
for st in SETS:
    setup = load_setup(ROOT / "src" / "planner_bench" / "sets" / st / "setup.yaml", a.subset); rob = setup.robot
    qs = setup.queries[: a.limit or None]
    # --- compiled: OMPL's C++ library, VAMP's checker called directly
    lines = [f"robot {setup.robot_cfg['vamp_module']} seed 1 resolution 0.02 time_limit {setup.budget_s} runs {a.runs}",
             f"bounds {rob.dof} {fl(rob.lower)} {fl(rob.upper)}", f"problems {len(qs)}"]
    for q in qs:
        sc = q.scene
        lines.append(f"{q.name} {fl(q.start)} {fl(q.goal)}")
        lines.append(f"{len(sc.boxes)} " + " ".join(f"{fl(b.position)} {fl(euler(b.quat_xyzw))} {fl(b.half_extents)}" for b in sc.boxes))
        lines.append(f"{len(sc.spheres)} " + " ".join(f"{fl(s.position)} {float(s.radius)!r}" for s in sc.spheres))
        lines.append(f"{len(sc.cylinders)} " + " ".join(f"{fl(c.position)} {fl(euler(c.quat_xyzw))} {float(c.radius)!r} {float(c.length)!r}" for c in sc.cylinders))
    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as f:
        f.write("\n".join(lines) + "\n"); pf = f.name
    t0 = time.time()
    r = subprocess.run([a.driver], stdin=open(pf), capture_output=True, text=True); os.unlink(pf)
    if r.returncode:
        raise SystemExit(f"{a.driver} failed on {st}: {r.stderr[-500:]}")
    for line in r.stdout.splitlines():
        w = line.split()
        if w and w[0] == "RESULT":
            out["records"]["compiled"].append({"set": st, "query": w[1], "run": int(w[2]), "solved": bool(int(w[3])), "t_plan_s": float(w[4]),
                                               "t_solve_s": float(w[5]), "checks": int(w[6]), "checks_solve": int(w[7]), "waypoints": int(w[8])})
    t_c = time.time() - t0
    # --- through Python: the benchmark's own adapter, as the `ompl-rrtconnect` entry runs it
    from planner_bench.planners.ompl_planner import Ompl
    P = Ompl(setup, {"algorithm": "rrtconnect"}); P.plan(qs[0])
    out["python_version"] = P.version(); t0 = time.time()
    for q in qs:
        for k in range(a.runs):
            tr, info = P.plan(q)
            out["records"]["python"].append({"set": st, "query": q.name, "run": k, "solved": tr is not None, "t_plan_s": info["t_plan_s"],
                                             "checks": info["checks"], "waypoints": info.get("waypoints")})
    out["sets"][st] = {"queries": len(qs), "wall_s": {"compiled": t_c, "python": time.time() - t0}, "load_average_after": load()}
    print(st, out["sets"][st], flush=True)
out["compiled_version"] = subprocess.run("ldd %s | grep -o 'libompl[^ ]*' | head -1" % a.driver, shell=True, capture_output=True, text=True).stdout.strip()


def summary(R):
    S = [r for r in R if r["solved"]]; g = {}
    for r in R:
        g.setdefault((r["set"], r["query"]), [])
        if r["solved"]:
            g[(r["set"], r["query"])].append(r["t_plan_s"])
    t = [r["t_plan_s"] for r in S]; ck = [r["checks"] for r in S]
    return {"runs": len(R), "solved": len(S), "t_plan_median_s": float(np.median(t)), "t_plan_ci95_s": stats.cluster_bootstrap(list(g.values())),
            "checks_median": float(np.median(ck)), "checks_total": int(sum(ck)), "t_plan_total_s": float(sum(t)),
            "time_per_check_us": 1e6 * float(sum(t)) / max(1, sum(ck)), "checks_per_second": float(sum(ck)) / float(sum(t))}


for scope in ("all",) + SETS:
    sel = lambda R: [r for r in R if scope in ("all", r["set"])]
    p, c = summary(sel(out["records"]["python"])), summary(sel(out["records"]["compiled"]))
    out.setdefault("summary", {})[scope] = {"python": p, "compiled": c, "factor_median_planning_time": p["t_plan_median_s"] / c["t_plan_median_s"],
                                            "factor_time_per_check": p["time_per_check_us"] / c["time_per_check_us"]}
Path(a.out).parent.mkdir(parents=True, exist_ok=True); Path(a.out).write_text(json.dumps(out, indent=1))
for k, v in out["summary"].items():
    print(k, f"python {v['python']['t_plan_median_s'] * 1e3:.2f} ms, compiled {v['compiled']['t_plan_median_s'] * 1e3:.3f} ms, factor {v['factor_median_planning_time']:.1f}; "
             f"per check {v['python']['time_per_check_us']:.2f} us vs {v['compiled']['time_per_check_us']:.3f} us, factor {v['factor_time_per_check']:.1f}; "
             f"solved {v['python']['solved']}/{v['python']['runs']} vs {v['compiled']['solved']}/{v['compiled']['runs']}")
