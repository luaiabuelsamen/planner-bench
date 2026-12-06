"""Run planners (each in its own process and, if configured, its own Python), then gate every trajectory here.

R1  the trajectory exactly as the planner returned it.
R2  if R1 fails only on judged limits: the same trajectory played uniformly slower, by the smallest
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
    g = lambda k: d[k] if k in d else None
    return Trajectory(d["q"], g("qd"), g("qdd"), g("knots_t"), g("knots_q"))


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


CACHE_VERSION = "5"    # raise when gate.py or metrics.py change what they compute (3: positions only, decision 2; 4: G3; 5: G4)


def gate_planner(setup, pdir, limit=0, cache=False, pool=None, drop=False, keep_every=0):
    """Gate and measure one planner's worker output. cache=True keeps the result next to it (gated.json) and reuses
    it while the worker output, the setup file and CACHE_VERSION are unchanged: measuring is slower than planning.

    drop=True (a run that cannot keep its trajectories on the disk): once measured, the trajectories are deleted,
    except those of every keep_every-th query of the run (keep_every 0: none kept), and gated.json is marked durable:
    it is then the record of that run and is returned whatever the key, because it cannot be measured again.
    An older gated.json (another CACHE_VERSION) is not thrown away: the gate is applied again to every stored
    trajectory, and the slower path measures are taken from it wherever the executed trajectory is the same."""
    meta_f = pdir / "timings.json"
    if not meta_f.exists():
        return {"error": "worker wrote no output"}
    key = [CACHE_VERSION, meta_f.stat().st_mtime_ns, setup.path.stat().st_mtime_ns, limit] + ([setup.subset] if setup.subset else [])
    cache_f = pdir / "gated.json"; old = None
    if cache and cache_f.exists():
        c = json.loads(cache_f.read_text())
        if c.get("key") == key or c.get("durable"):
            return c["out"]
        if c.get("key", [None])[1:] == key[1:]:
            old = c["out"]
    out = _gate_planner(setup, pdir, limit, pool, old)
    if cache:
        cache_f.write_text(json.dumps({"key": key, "out": out, **({"durable": True, "kept_every": keep_every} if drop else {})}, default=float))
    if drop:
        names = [q.name for q in setup.queries[: limit or None]]
        kept = set(names[::keep_every]) if keep_every else set()
        for r in json.loads(meta_f.read_text()).get("records", []):
            if r.get("file") and r["query"] not in kept:
                (pdir / r["file"]).unlink(missing_ok=True)
    return out


_POOL = {}


def _pool_init(setup_path, subset, limit):
    setup = load_setup(setup_path, subset)
    _POOL.update(setup=setup, queries={q.name: q for q in setup.queries[: limit or None]})


def _pool_job(args):
    pdir, r, old = args
    return gate_record(_POOL["setup"], _POOL["queries"][r["query"]], r, Path(pdir), old)


def gate_record(setup, q, r, pdir, old=None):
    """One run of one query: both verdicts of the gate and every measure. Returns (record, (time, length, path) | None).

    Two verdicts (gate.py). `solved_r1`, `solved_r2`: penetrations of at most gate.PEN_TOL are accepted, the stated
    tolerance that the figures use. `solved_r1_zero`, `solved_r2_zero`: zero tolerance. r1 is the trajectory as
    returned; r2 also allows the uniform slow-down when the only failures are velocity, acceleration or jerk.
    old: an earlier record of the same run; its path measures are reused if the executed trajectory is the same."""
    rec = {"query": q.name, "scene": q.scene_name, "seed": r.get("seed", 0), "t_ready_s": r["t_ready_s"], "info": r.get("info", {}),
           "solved_r1": False, "solved_r2": False, "solved_r1_zero": False, "solved_r2_zero": False}
    if not r["returned"]:
        rec["why"] = rec["why_zero"] = "no trajectory"
        return rec, None
    tr = load_traj(pdir / r["file"])
    # R1 as returned; R2, if R1 fails only on judged limits (penetrations up to PEN_TOL accepted), the full gate on the
    # trajectory slowed down by the smallest factor that passes the limits (gate.slow_down_search, G3)
    r1, r2, executed, t_scale = gate.judge(setup.robot, q.scene, tr, setup.limits, q.start, q.goal, tol=True)
    rec["R1"] = r1
    # what the positions as returned imply, by differencing window (fig_recheck; third review, item 5)
    rec["implied_acc_as_returned"] = metrics.recheck_windows(tr.q, setup.limits)
    in_budget = r["t_ready_s"] <= setup.budget_s
    rec["solved_r1"] = bool(r1["valid_tol"] and in_budget); rec["solved_r1_zero"] = bool(r1["valid"] and in_budget)
    limits_only_zero = gate.slowable(r1, tol=False)
    if r1["valid_tol"]:
        rec["solved_r2"], rec["solved_r2_zero"] = rec["solved_r1"], rec["solved_r1_zero"]
        rec["t_ready_r2_s"], rec["t_exec_r2_s"] = r["t_ready_s"], r1["duration_s"]
    elif r2 is not None:
        rec["R2"] = r2
        rec["t_ready_r2_s"] = r["t_ready_s"] + t_scale; rec["t_exec_r2_s"] = r2["duration_s"]
        in_budget = rec["t_ready_r2_s"] <= setup.budget_s
        rec["solved_r2"] = bool(r2["valid_tol"] and in_budget)
        rec["solved_r2_zero"] = bool(r2["valid"] and limits_only_zero and in_budget)
    final = rec.get("R2") or r1
    if not rec["solved_r2"]:
        rec["why"] = "over budget" if final["valid_tol"] else ", ".join(final["reasons_tol"])
    if not rec["solved_r2_zero"]:
        zero = final if limits_only_zero else r1           # without the tolerance a collision is never slowed down
        rec["why_zero"] = "over budget" if zero["valid"] else ", ".join(zero["reasons"])
    # every measure is taken on the trajectory that would be executed: slowed down if that is what passed
    ee = setup.robot_cfg.get("end_effector")
    if old is not None and old.get("metrics") and ("R2" in old) == ("R2" in rec) and old.get("query") == q.name:
        m = dict(old["metrics"]); m.pop("length_ratio_best", None)
    else:
        m = metrics.trajectory_metrics(setup.robot, q.scene, executed, setup.limits, ee)
    m["recheck"] = dict(m["recheck"]); m["recheck"]["by_window"] = metrics.recheck_windows(executed.q, setup.limits)
    rec["metrics"] = m
    path = (rec["t_ready_r2_s"], m["joint_length_rad"], metrics.resample(executed.q, n=64)) if rec["solved_r2"] else None
    return rec, path


def _gate_planner(setup, pdir, limit=0, pool=None, old=None):
    meta_f = pdir / "timings.json"
    meta = json.loads(meta_f.read_text())
    out = {k: meta.get(k) for k in ("label", "version", "adapter", "build_s", "warmup_s", "model_check", "error", "python", "host",
                                    "machine", "seeds", "seeded", "anytime")}
    out["seeds"] = out["seeds"] or 1
    out["board"] = board_cost(meta)
    queries = {q.name: q for q in setup.queries[: limit or None]}
    olds = {(r["query"], r.get("seed", 0)): r for r in ((old or {}).get("records") or [])}
    jobs = [(r, olds.get((r["query"], r.get("seed", 0)))) for r in meta.get("records", [])]
    if pool is not None and len(jobs) > 1:
        done = list(pool.map(_pool_job, [(str(pdir), r, o) for r, o in jobs], chunksize=4))
    else:
        done = [gate_record(setup, queries[r["query"]], r, pdir, o) for r, o in jobs]
    recs, paths = [], {}
    for rec, p in done:
        recs.append(rec)
        if p is not None:
            paths.setdefault(rec["query"], []).append(p)
    out["records"] = recs
    out["repeat"] = {name: metrics.repeatability([p[0] for p in ps], [p[1] for p in ps], [p[2] for p in ps]) for name, ps in paths.items()}
    return out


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


def collect(setup_path, names, out, limit=0, note=None, cache=False, subset=None, jobs=1, drop=False, keep_every=0):
    """Gate and measure the worker output already in `out` (no planning), and write results.json.
    jobs > 1 measures that many trajectories at once (measuring is not timed; never do it while a planner is being
    timed). drop, keep_every: see gate_planner."""
    setup_path = Path(setup_path).resolve(); setup = load_setup(setup_path, subset); out = Path(out)
    qs = setup.queries[: limit or None]
    res = {"setup": str(setup_path), "setup_version": setup.raw.get("version"), "robot": Path(setup.robot_cfg.get("urdf")).name, "dof": setup.robot.dof,
           "budget_s": setup.budget_s,
           "gate": dict(gate.rule_summary(), tolerance=gate.TOL, end_tolerance=gate.END_TOL, jerk_judged=gate.jerk_judged(setup.limits),
                        verdicts="solved_r1, solved_r2: penetrations up to penetration_tolerance_m accepted; solved_r1_zero, solved_r2_zero: none accepted"),
           "limits": {k: v.tolist() for k, v in setup.limits.items()},
           "queries": len(qs), "query_names": [q.name for q in qs], "subset": setup.subset, "queries_in_set": setup.queries_in_set,
           "scenes": {q.scene_name: {"obstacles": len(q.scene.shapes)} for q in qs}, "planners": {}}
    if note:
        res["note"] = note
    pool = None
    if jobs > 1:
        from concurrent.futures import ProcessPoolExecutor
        pool = ProcessPoolExecutor(jobs, initializer=_pool_init, initargs=(str(setup_path), subset, limit))
    try:
        for name in names:
            res["planners"][name] = gate_planner(setup, out / name, limit, cache, pool, drop, keep_every)
    finally:
        if pool is not None:
            pool.shutdown()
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
