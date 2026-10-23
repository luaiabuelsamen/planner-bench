"""Run planners (each in its own process and, if configured, its own Python), then gate every trajectory here.

R1  the trajectory exactly as the planner returned it.
R2  if R1 fails only on velocity/acceleration/jerk: the same trajectory played uniformly slower, by the smallest
    factor that brings the worst ratio to 1. The rescaling time is added to the time to trajectory.
A query counts as solved only if its trajectory passes the gate and was ready within the budget.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from . import gate
from .config import load_setup
from .traj import Trajectory, slow_down

PKG_PARENT = str(Path(__file__).resolve().parents[1])


def run_workers(setup_path, names, out, setup, python=None, limit=0, quiet=False):
    python = python or {}
    for name in names:
        opts = dict(setup.planners.get(name) or {})
        py = python.get(name) or opts.pop("python", None) or sys.executable
        env = os.environ.copy()
        env.update({k: str(v) for k, v in (opts.pop("env", None) or {}).items()})
        env["PYTHONPATH"] = PKG_PARENT + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
        cmd = [py, "-m", "planner_bench.worker", str(setup_path), name, str(out), "--options", json.dumps(opts)]
        if limit:
            cmd += ["--limit", str(limit)]
        if not quiet:
            print(f"--- {name} ({py})", flush=True)
        subprocess.run(cmd, env=env, stdout=subprocess.DEVNULL if quiet else None)


def load_traj(path):
    d = np.load(path)
    return Trajectory(d["q"], d["qd"] if "qd" in d else None, d["qdd"] if "qdd" in d else None)


def gate_planner(setup, pdir, limit=0):
    meta_f = pdir / "timings.json"
    if not meta_f.exists():
        return {"error": "worker wrote no output"}
    meta = json.loads(meta_f.read_text())
    out = {k: meta.get(k) for k in ("label", "version", "build_s", "warmup_s", "model_check", "error", "python", "host", "machine")}
    queries = {q.name: q for q in setup.queries[: limit or None]}
    recs = []
    for r in meta.get("records", []):
        q = queries[r["query"]]
        rec = {"query": q.name, "scene": q.scene_name, "t_ready_s": r["t_ready_s"], "info": r.get("info", {}),
               "solved_r1": False, "solved_r2": False}
        if not r["returned"]:
            rec["why"] = "no trajectory"
            recs.append(rec); continue
        tr = load_traj(pdir / r["file"])
        r1 = gate.check(setup.robot, q.scene, tr, setup.limits, q.start, q.goal)
        rec["R1"] = r1
        in_budget = r["t_ready_s"] <= setup.budget_s
        rec["solved_r1"] = bool(r1["valid"] and in_budget)
        s = gate.slow_down_factor(r1)
        if r1["valid"]:
            rec["solved_r2"], rec["t_ready_r2_s"], rec["t_exec_r2_s"] = rec["solved_r1"], r["t_ready_s"], r1["duration_s"]
        elif s is not None:
            t0 = time.perf_counter(); tr2 = slow_down(tr, s); t_scale = time.perf_counter() - t0
            r2 = gate.check(setup.robot, q.scene, tr2, setup.limits, q.start, q.goal)
            r2.update(scale=float(s), t_scale_s=t_scale); rec["R2"] = r2
            rec["t_ready_r2_s"] = r["t_ready_s"] + t_scale; rec["t_exec_r2_s"] = r2["duration_s"]
            rec["solved_r2"] = bool(r2["valid"] and rec["t_ready_r2_s"] <= setup.budget_s)
        if not rec["solved_r2"]:
            if not in_budget and (r1["valid"] or (rec.get("R2") or {}).get("valid")):
                rec["why"] = "over budget"
            else:
                rec["why"] = ", ".join((rec.get("R2") or r1)["reasons"])
        recs.append(rec)
    out["records"] = recs
    return out


def run(setup_path, planners=None, out="planner_bench_out", python=None, limit=0, quiet=False):
    setup_path = Path(setup_path).resolve()
    setup = load_setup(setup_path)
    names = list(planners or setup.planners or ["straight-line"])
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    run_workers(setup_path, names, out, setup, python, limit, quiet)
    res = {"setup": str(setup_path), "setup_version": setup.raw.get("version"), "robot": setup.robot_cfg.get("urdf"), "dof": setup.robot.dof,
           "budget_s": setup.budget_s, "gate": {"tolerance": gate.TOL, "rate_hz": 1000, "end_tolerance": gate.END_TOL},
           "limits": {k: v.tolist() for k, v in setup.limits.items()},
           "queries": len(setup.queries[: limit or None]), "planners": {}}
    for name in names:
        res["planners"][name] = gate_planner(setup, out / name, limit)
    (out / "results.json").write_text(json.dumps(res, indent=1, default=float))
    return res
