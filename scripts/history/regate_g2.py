"""Run G2 (docs/runs.md): R10's kept Panda and UR5 trajectories judged again under the position rule (decision 2).

    python scripts/history/regate_g2.py [--runs runs/r10] [--results results] [--jobs 6]   -> results/diagnostics/g2_position_rule.json

For every stored trajectory of every entry (R10 kept every tenth problem's, all runs), the gate of this code judges it
again exactly as runner.gate_record does (as returned, then after one uniform slow-down if only limits fail), with the
set's model and limits, and the verdicts and executed duration are compared with R10's record of the same run (which
the old rule produced). Nothing is planned.
"""
import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import gate  # noqa: E402
from planner_bench.config import load_setup  # noqa: E402
from planner_bench.runner import load_traj  # noqa: E402
from planner_bench.traj import slow_down  # noqa: E402

G = {}


def init(st, subset="r9", setup_name="setup.yaml"):
    d = ROOT / "src/planner_bench/sets" / st
    if not d.exists():
        d = ROOT / "src/planner_bench/examples" / st
    s = load_setup(d / setup_name, subset if (d / "subsets.json").exists() else None)
    G.update(setup=s, queries={q.name: q for q in s.queries})


def job(args):
    pdir, file, query, t_ready = args
    s = G["setup"]; q = G["queries"][query]; tr = load_traj(Path(pdir) / file)
    r1 = gate.check(s.robot, q.scene, tr, s.limits, q.start, q.goal); ok = t_ready <= s.budget_s
    if r1["valid_tol"]:
        return bool(ok), bool(r1["valid"] and ok), r1["duration_s"], ",".join(r1["reasons_tol"])
    f = gate.slow_down_factor(r1, tol=True)
    if f is None:
        return False, False, None, ",".join(r1["reasons_tol"])
    r2 = gate.check(s.robot, q.scene, slow_down(tr, f), s.limits, q.start, q.goal)
    zero_ok = set(r1["reasons"]) <= gate.LIMIT_REASONS
    return bool(r2["valid_tol"] and ok), bool(r2["valid"] and zero_ok and ok), r2["duration_s"], ",".join(r2["reasons_tol"])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", default="runs/r10"); ap.add_argument("--results", default="results"); ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--out", default="results/diagnostics/g2_position_rule.json")
    ap.add_argument("--sets", default="mbm_panda,mbm_ur5"); ap.add_argument("--subset", default="r9"); ap.add_argument("--setup-name", default="setup.yaml")
    a = ap.parse_args()
    out = {"what": __doc__.split("\n\n")[0], "gate": {"step_ms": gate.H_STEP, "tol_velocity": gate.TOL, "tol_fd": gate.TOL_FD}, "sets": {}}
    for st in a.sets.split(","):
        res = json.loads((ROOT / a.results / f"{st}.json").read_text())
        S = out["sets"][st] = {}
        with ProcessPoolExecutor(a.jobs, initializer=init, initargs=(st, a.subset, a.setup_name)) as ex:
            for name, p in res["planners"].items():
                pdir = ROOT / a.runs / st / name
                if not (pdir / "timings.json").exists():
                    continue
                files = {(r["query"], r.get("seed", 0)): r.get("file") for r in json.loads((pdir / "timings.json").read_text())["records"]}
                recs = [r for r in p["records"] if files.get((r["query"], r.get("seed", 0))) and (pdir / files[(r["query"], r.get("seed", 0))]).exists()]
                jobs = [(str(pdir), files[(r["query"], r.get("seed", 0))], r["query"], r["t_ready_s"]) for r in recs]
                E = S[name] = {"trajectories": len(recs), "changed": 0, "changed_zero": 0, "pass_to_fail": 0, "fail_to_pass": 0,
                               "duration_changed_over_0_5pct": 0, "new_failures": {}}
                for r, (tol, zero, dur, why) in zip(recs, ex.map(job, jobs, chunksize=4)):
                    E["changed"] += tol != r["solved_r2"]; E["changed_zero"] += zero != r.get("solved_r2_zero", r["solved_r2"])
                    E["pass_to_fail"] += r["solved_r2"] and not tol; E["fail_to_pass"] += tol and not r["solved_r2"]
                    if r["solved_r2"] and not tol:
                        E["new_failures"][why] = E["new_failures"].get(why, 0) + 1
                    if tol and r["solved_r2"] and dur and r.get("t_exec_r2_s") and abs(dur / r["t_exec_r2_s"] - 1) > 0.005:
                        E["duration_changed_over_0_5pct"] += 1
                print(st, name, E, flush=True)
    Path(ROOT / a.out).write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
