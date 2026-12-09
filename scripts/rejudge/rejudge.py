"""G4 re-judge (docs/record/runs.md, "Fourth review"): every stored trajectory of the current results, under G3 as recorded
and under G4. No planning.

    python scripts/rejudge/rejudge.py [--jobs 6] [--out results/diagnostics/rejudge_current_rule.json]

G4 differs from G3 in two places (fourth review, items B and C):
  B  the harness spline: a joint whose quintic leaves its limits while its knots do not is interpolated by a bounded
     piecewise quintic (traj.spline_through). Every stored trajectory of a spline-timed entry (CHOMP, CHOMP det., STOMP,
     TrajOpt both settings: chomp_planner.spline_timed of the stored knots; PyRoki and cuRobo v0.7's knot rows:
     spline_through of the stored timed knots) is timed again from its knots, with the set's joint limits;
  C  where jerk is judged (the Panda): the rest acceleration at 0.25 of the limit, read at 1 ms; jerk as libfranka
     differences positions at 1 ms.
For each stored file: the G3 verdict of the stored positions (the gate of commit 9a9029e, loaded from git), the G4
verdict of the positions the harness makes now, whether B changed the positions (`bounded_joints`), and, where the
results file holds the same run, its recorded verdict. A verdict is solved_r2 at the stated tolerance within the budget,
as scripts/history/regate_g3.py counts it. Counted per source, set and entry; changes listed with their G4 reasons.

Sources: R12's kept tenth (every set and example), R10's kept tenth (the Panda and UR5 entries carried from R10), R9's
stored trajectories of the Panda and UR5 sets (the torque track's carried rows) and the Panda example's carried entries
(runs/planning/2026-11-23_panda_6/panda_6, every trajectory kept).
"""
import argparse
import importlib.util
import json
import subprocess
import sys
import types
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
import numpy as np  # noqa: E402

from planner_bench import gate  # noqa: E402
from planner_bench.config import load_setup  # noqa: E402
from planner_bench.paths import results_file  # noqa: E402
from planner_bench.planners.chomp_planner import spline_timed  # noqa: E402
from planner_bench.runner import load_traj  # noqa: E402
from planner_bench.traj import Trajectory, spline_through  # noqa: E402

G3_COMMIT = "9a9029e"
SETS = ROOT / "src/planner_bench/sets"; EX = ROOT / "src/planner_bench/examples"
EVEN = {"chomp", "chomp-det", "stomp", "trajopt", "trajopt-margin"}          # evenly timed points -> spline_timed
TIMED = {"pyroki", "curobo", "curobo-patched"}                               # timed knots -> spline_through
SOURCES = [  # (label, runs directory, set, setup file, subset, results file to compare with or None)
    *[("R12 kept tenth", ROOT / "runs/planning/2026-12-02" / s, s, SETS / s / "setup.yaml", "r9", s) for s in ("panda_mbm", "ur5_mbm")],
    ("R12 kept tenth", ROOT / "runs/planning/2026-12-02/panda_6", "panda_6", EX / "panda_6/setup.yaml", None, "panda_6"),
    *[("R12 kept tenth", ROOT / "runs/planning/2026-12-02" / s, s, SETS / s / "setup.yaml", "r12", s) for s in ("ur5e_rail_pillars", "ur5e_rail_free", "ur5e_pillars")],
    ("R12 kept tenth", ROOT / "runs/planning/2026-12-02/ur5e_cell", "ur5e_cell", EX / "ur5e_cell/setup.yaml", None, "ur5e_cell"),
    *[("R10 kept tenth", ROOT / "runs/planning/2026-11-25" / s, s, SETS / s / "setup.yaml", "r9", s) for s in ("panda_mbm", "ur5_mbm")],
    *[("R9", ROOT / "runs/planning/2026-11-24" / s, s, SETS / s / "setup.yaml", "r9", None) for s in ("panda_mbm", "ur5_mbm")],
    ("Panda example", ROOT / "runs/planning/2026-11-23_panda_6/panda_6", "panda_6", EX / "panda_6/setup.yaml", None, "panda_6"),
]
_S = {}
_G3 = None


def g3():
    """The gate as it was at G3_COMMIT, as a module of the package (its relative import of traj is the current traj,
    whose slow_down is unchanged)."""
    global _G3
    if _G3 is None:
        src = subprocess.run(["git", "-C", str(ROOT), "show", f"{G3_COMMIT}:src/planner_bench/gate.py"], capture_output=True, text=True, check=True).stdout
        m = types.ModuleType("planner_bench._gate_g3"); m.__package__ = "planner_bench"
        exec(compile(src, "gate_g3.py", "exec"), m.__dict__); _G3 = m
    return _G3


def _setup(path, subset):
    k = (str(path), subset)
    if k not in _S:
        _S[k] = load_setup(path, subset)
    return _S[k]


def retime(entry, tr, setup):
    """The trajectory the harness makes now from the stored planner output (B), or the stored one if not spline-timed."""
    if tr.knots_q is None or (entry not in EVEN and entry not in TIMED):
        return tr, None
    lo, hi = setup.robot.lower, setup.robot.upper
    if entry in EVEN:
        old = spline_timed(tr.knots_q, setup.limits); new = spline_timed(tr.knots_q, setup.limits, lo, hi)
    else:
        old = spline_through(tr.knots_t, tr.knots_q); new = spline_through(tr.knots_t, tr.knots_q, lo, hi)
    repro = float(np.abs(old.q - tr.q).max()) if old.q.shape == tr.q.shape else float("inf")
    return Trajectory(new.q, knots_t=tr.knots_t, knots_q=tr.knots_q), {"bounded_joints": new.bounded_joints, "reproduces_stored": repro}


def verdict(G, setup, q, tr, t_ready):
    r1, r2, _, t = G.judge(setup.robot, q.scene, tr, setup.limits, q.start, q.goal, tol=True)
    fin = r2 or r1
    return bool(fin["valid_tol"] and (t_ready or 0) + t <= setup.budget_s), fin["reasons_tol"], (r2 or {}).get("scale")


def job(args):
    label, pdir, st, setup_path, subset, resname = args
    pdir = Path(pdir); setup = _setup(setup_path, subset); qs = {q.name: q for q in setup.queries}
    meta = json.loads((pdir / "timings.json").read_text())
    recorded = {}
    if resname:
        p = json.loads(results_file(ROOT / "results", resname).read_text())["planners"].get(pdir.name)
        if p and (label.startswith("R12") or "carried" in str(p.get("gate_rule", ""))):
            recorded = {(r["query"], r.get("seed", 0)): bool(r.get("solved_r2")) for r in p.get("records", [])}
    G3 = g3()
    out = {"source": label, "set": st, "entry": pdir.name, "files": 0, "pass_g3": 0, "pass_g4": 0, "pass_to_fail": 0, "fail_to_pass": 0,
           "retimed_bounded": 0, "g3_disagrees_with_results_file": 0, "reproduce_err_max": 0.0, "g4_reasons_of_changes": Counter(), "changes": []}
    for w in meta.get("records", []):
        if not w.get("returned") or not (pdir / w["file"]).exists() or w["query"] not in qs:
            continue
        q = qs[w["query"]]; tr = load_traj(pdir / w["file"]); out["files"] += 1
        old, _, _ = verdict(G3, setup, q, tr, w.get("t_ready_s"))
        tr4, info = retime(pdir.name, tr, setup)
        if info:
            out["retimed_bounded"] += bool(info["bounded_joints"]); out["reproduce_err_max"] = max(out["reproduce_err_max"], info["reproduces_stored"])
        new, why, scale = verdict(gate, setup, q, tr4, w.get("t_ready_s"))
        rec = recorded.get((w["query"], w.get("seed", 0)))
        if rec is not None and rec != old:
            out["g3_disagrees_with_results_file"] += 1
        out["pass_g3"] += old; out["pass_g4"] += new
        if old != new:
            out["pass_to_fail" if old else "fail_to_pass"] += 1
            reason = why if old else ["passes" + (f" after slow-down" if scale else " as returned")]
            out["g4_reasons_of_changes"].update(reason)
            out["changes"].append({"query": w["query"], "seed": w.get("seed", 0), "g3": old, "g4": new, "g4_reasons": why,
                                   "bounded_joints": (info or {}).get("bounded_joints"), "in_results_file": rec is not None})
    out["g4_reasons_of_changes"] = dict(out["g4_reasons_of_changes"])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--jobs", type=int, default=6); ap.add_argument("--out", default=str(ROOT / "results/diagnostics/rejudge_current_rule.json"))
    a = ap.parse_args()
    jobs = [(label, str(p.parent), st, str(sp), sub, res) for label, d, st, sp, sub, res in SOURCES
            for p in sorted(d.glob("*/timings.json")) if any(p.parent.glob("*.npz"))]
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(job, jobs))
    tot = defaultdict(Counter)
    for r in rows:
        for k in ("files", "pass_g3", "pass_g4", "pass_to_fail", "fail_to_pass", "retimed_bounded"):
            tot[(r["source"], r["set"])][k] += r[k]
    res = {"rule": gate.rule_summary(), "compared_with": f"gate.py at {G3_COMMIT} (G3)", "rows": rows,
           "totals": [{"source": k[0], "set": k[1], **v} for k, v in tot.items()]}
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))
    for r in rows:
        flag = r["pass_to_fail"] or r["fail_to_pass"] or r["retimed_bounded"] or r["g3_disagrees_with_results_file"]
        if flag:
            print(f"{r['source']:15s} {r['set']:12s} {r['entry']:20s} files {r['files']:4d} pass {r['pass_g3']:4d} -> {r['pass_g4']:4d} "
                  f"(-{r['pass_to_fail']} +{r['fail_to_pass']}) bounded {r['retimed_bounded']} g3!=file {r['g3_disagrees_with_results_file']} "
                  f"repro {r['reproduce_err_max']:.1e} {r['g4_reasons_of_changes']}")
    print("files", sum(r["files"] for r in rows), "changes", sum(r["pass_to_fail"] + r["fail_to_pass"] for r in rows))


if __name__ == "__main__":
    main()
