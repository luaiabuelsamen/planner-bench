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

from . import gate, metrics
from .config import load_setup
from .traj import Trajectory, slow_down

PKG_PARENT = str(Path(__file__).resolve().parents[1])


def run_workers(setup_path, names, out, setup, python=None, limit=0, quiet=False, seeds=1, planners=None, subset=None):
    python = python or {}
    planners = setup.planners if planners is None else planners
    for name in names:
        opts = dict(planners.get(name) or {})
        py = python.get(name) or opts.pop("python", None) or sys.executable
        env = os.environ.copy()
        env.update({k: str(v) for k, v in (opts.pop("env", None) or {}).items()})
        env["PYTHONPATH"] = PKG_PARENT + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
        cmd = [py, "-m", "planner_bench.worker", str(setup_path), name, str(out), "--options", json.dumps(opts), "--seeds", str(seeds)]
        if limit:
            cmd += ["--limit", str(limit)]
        if subset:
            cmd += ["--subset", subset]
        if not quiet:
            print(f"--- {name} ({py})", flush=True)
        subprocess.run(cmd, env=env, stdout=subprocess.DEVNULL if quiet else None)


def load_traj(path):
    d = np.load(path)
    return Trajectory(d["q"], d["qd"] if "qd" in d else None, d["qdd"] if "qdd" in d else None)


def board_cost(meta):
    """Peak memory and energy per plan from what the worker logged (worker.py, power.py)."""
    b = meta.get("board") or {}
    out = {"peak_rss_mb": b.get("peak_rss_mb"), "tegrastats": b.get("tegrastats", False), "energy_from": b.get("energy_from")}
    if b.get("peak_ram_mb") is not None and b.get("idle_ram_mb") is not None:
        out["board_ram_rise_mb"] = b["peak_ram_mb"] - b["idle_ram_mb"]
    if b.get("samples"):
        out["energy"] = metrics.energy(b["samples"], b["intervals"], b.get("idle_w"), b.get("idle_std_w"), b["n_plans"])
    else:
        out["energy"] = {"reliable": False, "why_not": "no tegrastats on this machine", "gross_j_per_plan": None, "net_j_per_plan": None}
    return out


CACHE_VERSION = "1"    # raise when gate.py or metrics.py change what they compute


def gate_planner(setup, pdir, limit=0, cache=False):
    """Gate and measure one planner's worker output. cache=True keeps the result next to it (gated.json) and reuses
    it while the worker output, the setup file and CACHE_VERSION are unchanged: measuring is slower than planning."""
    meta_f = pdir / "timings.json"
    if not meta_f.exists():
        return {"error": "worker wrote no output"}
    key = [CACHE_VERSION, meta_f.stat().st_mtime_ns, setup.path.stat().st_mtime_ns, limit] + ([setup.subset] if setup.subset else [])
    cache_f = pdir / "gated.json"
    if cache and cache_f.exists():
        c = json.loads(cache_f.read_text())
        if c.get("key") == key:
            return c["out"]
    out = _gate_planner(setup, pdir, limit)
    if cache:
        cache_f.write_text(json.dumps({"key": key, "out": out}, default=float))
    return out


def _gate_planner(setup, pdir, limit=0):
    meta_f = pdir / "timings.json"
    meta = json.loads(meta_f.read_text())
    out = {k: meta.get(k) for k in ("label", "version", "adapter", "build_s", "warmup_s", "model_check", "error", "python", "host",
                                    "machine", "seeds", "seeded", "anytime")}
    out["seeds"] = out["seeds"] or 1
    out["board"] = board_cost(meta)
    queries = {q.name: q for q in setup.queries[: limit or None]}
    ee = setup.robot_cfg.get("end_effector")
    recs, paths = [], {}
    for r in meta.get("records", []):
        q = queries[r["query"]]
        rec = {"query": q.name, "scene": q.scene_name, "seed": r.get("seed", 0), "t_ready_s": r["t_ready_s"], "info": r.get("info", {}),
               "solved_r1": False, "solved_r2": False}
        if not r["returned"]:
            rec["why"] = "no trajectory"
            recs.append(rec); continue
        tr = load_traj(pdir / r["file"]); executed = tr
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
            r2.update(scale=float(s), t_scale_s=t_scale); rec["R2"] = r2; executed = tr2
            rec["t_ready_r2_s"] = r["t_ready_s"] + t_scale; rec["t_exec_r2_s"] = r2["duration_s"]
            rec["solved_r2"] = bool(r2["valid"] and rec["t_ready_r2_s"] <= setup.budget_s)
        if not rec["solved_r2"]:
            if not in_budget and (r1["valid"] or (rec.get("R2") or {}).get("valid")):
                rec["why"] = "over budget"
            else:
                rec["why"] = ", ".join((rec.get("R2") or r1)["reasons"])
        # every measure is taken on the trajectory that would be executed: slowed down if that is what passed
        rec["metrics"] = metrics.trajectory_metrics(setup.robot, q.scene, executed, setup.limits, ee)
        if rec["solved_r2"]:
            paths.setdefault(q.name, []).append((rec["t_ready_r2_s"], rec["metrics"]["joint_length_rad"], metrics.resample(executed.q, n=64)))
        recs.append(rec)
    out["records"] = recs
    out["repeat"] = {name: metrics.repeatability([p[0] for p in ps], [p[1] for p in ps], [p[2] for p in ps]) for name, ps in paths.items()}
    return out


def _gate_job(args):
    setup_path, subset, pdir, limit, cache = args
    return gate_planner(load_setup(setup_path, subset), Path(pdir), limit, cache)


def best_known(res):
    """Per query: the shortest joint-space path among every run of every planner that passed the gate. Each solved
    run then gets metrics.length_ratio_best = its length / that. This is the best path known to this results file,
    not a proven optimum."""
    best = {}
    for name, p in res["planners"].items():
        for r in p.get("records") or []:
            if r["solved_r2"]:
                L = r["metrics"]["joint_length_rad"]
                if r["query"] not in best or L < best[r["query"]]["joint_length_rad"]:
                    best[r["query"]] = {"joint_length_rad": L, "planner": name, "seed": r.get("seed", 0)}
    for p in res["planners"].values():
        for r in p.get("records") or []:
            if "metrics" in r:
                b = best.get(r["query"])
                r["metrics"]["length_ratio_best"] = r["metrics"]["joint_length_rad"] / b["joint_length_rad"] if b and r["solved_r2"] else None
    res["best_known"] = best
    return res


def collect(setup_path, names, out, limit=0, note=None, cache=False, subset=None, jobs=1):
    """Gate and measure the worker output already in `out` (no planning), and write results.json.
    jobs > 1 measures that many planners at once (measuring is not timed; never do it while a planner is being timed)."""
    setup_path = Path(setup_path).resolve(); setup = load_setup(setup_path, subset); out = Path(out)
    qs = setup.queries[: limit or None]
    res = {"setup": str(setup_path), "setup_version": setup.raw.get("version"), "robot": setup.robot_cfg.get("urdf"), "dof": setup.robot.dof,
           "budget_s": setup.budget_s, "gate": {"tolerance": gate.TOL, "rate_hz": 1000, "end_tolerance": gate.END_TOL},
           "limits": {k: v.tolist() for k, v in setup.limits.items()},
           "queries": len(qs), "query_names": [q.name for q in qs], "subset": setup.subset, "queries_in_set": setup.queries_in_set,
           "scenes": {q.scene_name: {"obstacles": len(q.scene.shapes)} for q in qs}, "planners": {}}
    if note:
        res["note"] = note
    if jobs > 1 and len(names) > 1:
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(jobs) as ex:
            done = list(ex.map(_gate_job, [(str(setup_path), subset, str(out / n), limit, cache) for n in names]))
        res["planners"].update(zip(names, done))
    else:
        for name in names:
            res["planners"][name] = gate_planner(setup, out / name, limit, cache)
    best_known(res)
    (out / "results.json").write_text(json.dumps(res, indent=1, default=float))
    return res


def run(setup_path, planners=None, out="planner_bench_out", python=None, limit=0, quiet=False, seeds=1, planners_cfg=None):
    setup_path = Path(setup_path).resolve()
    setup = load_setup(setup_path)
    cfg = setup.planners if planners_cfg is None else planners_cfg
    names = list(planners or cfg or ["straight-line"])
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    run_workers(setup_path, names, out, setup, python, limit, quiet, seeds, cfg)
    return collect(setup_path, names, out, limit)
