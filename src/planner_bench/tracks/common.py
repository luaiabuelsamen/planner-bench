"""What the planning tracks (cycle, scene_error) share: a derived problem set next to a bundled one, one planner at a
time through the benchmark's own worker, and the gate without the slower measures.

Trajectories of these tracks are measured as soon as a planner has finished and then deleted (they would not fit
the board's disk next to the main run's); what is kept is one compact record file per planner, runs/<track>/.../
records.json, from which the results file is rebuilt.
"""
from __future__ import annotations

import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

from .. import gate
from ..config import load_setup
from ..traj import slow_down

ROOT = Path(__file__).resolve().parents[1]
MIN_FREE_GB = 8.5
# Board memory (GB) that must be available before a planner starts: what the planner was measured to take in R9 (the rise
# in board memory while it ran) plus a margin of about 0.4 GB. The board is shared, and a planner that runs it out of
# memory can get someone else's process killed. GPU planners take 1.1 to 2.0 GB of the Jetson's unified memory.
NEED_GB = {"vamp-fcit": 1.7, "chomp": 1.3, "chomp-det": 1.3, "curobo": 2.5, "curobo-default": 2.5, "curobo-patched": 2.5, "curobo-v2": 2.5, "pyroki": 2.5}
NEED_DEFAULT_GB = 0.5


def write_derived_set(track, base, queries, note):
    """Write tracks/<track>/<base>/setup.yaml + problems.json: the base set's robot, limits and budget with other queries."""
    raw = yaml.safe_load((ROOT / "sets" / base / "setup.yaml").read_text())
    d = Path(__file__).parent / track / base; d.mkdir(parents=True, exist_ok=True)
    rc = dict(raw["robot"])
    for k in ("urdf", "srdf"):
        if rc.get(k):
            rc[k] = f"../../../sets/{base}/{rc[k]}"
    out = {"robot": rc, "limits": raw["limits"], "budget_s": raw.get("budget_s", 30), "problems": "problems.json"}
    (d / "setup.yaml").write_text(f"# {note}\n# Robot, limits and budget are those of sets/{base}/setup.yaml.\n" + yaml.safe_dump(out, sort_keys=False, default_flow_style=None, width=200))
    (d / "problems.json").write_text(json.dumps({"queries": queries}, indent=0))
    return d / "setup.yaml"


def free_gb():
    return shutil.disk_usage("/").free / 2 ** 30


def available_gb():
    for line in open("/proc/meminfo"):
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) / 2 ** 20
    return float("inf")


def planner_options(cfg, name):
    """An entry of benchmark/planners.yaml for a track run: its options without the per-set run counts."""
    return {k: v for k, v in (cfg[name] or {}).items() if k not in ("by_set", "sets", "seeds")}


GPU_PLANNERS = ("curobo", "curobo-default", "curobo-patched", "curobo-v2", "pyroki")


def run_planner(setup_path, name, cfg, out, log, gpu_wait_s=3600):
    """Plan one planner over a derived set (one run per query, seed index 0) into out/<name>/. Returns False when it was
    skipped (disk below the floor, or the GPU busy for gpu_wait_s) and says why in the log."""
    from .. import runner
    if free_gb() < MIN_FREE_GB:
        log(f"STOP {name}: {free_gb():.1f} GB free, below {MIN_FREE_GB}"); return False
    need = NEED_GB.get(name, NEED_DEFAULT_GB)
    if available_gb() < need:
        log(f"SKIPPED {name}: {available_gb():.2f} GB of memory available, {need:g} GB needed before it starts")
        return False
    if name in GPU_PLANNERS:
        t0 = time.time()
        while subprocess.run([sys.executable, "scripts/gpu_idle.py", "--seconds", "30"], capture_output=True).returncode:
            if time.time() - t0 > gpu_wait_s:
                log(f"SKIPPED {name}: the GPU was busy for {gpu_wait_s} s"); return False
            log(f"{name}: GPU busy, waiting"); time.sleep(300)
    opts = planner_options(cfg, name)
    setup = load_setup(setup_path)
    log(f"start {name} on {Path(setup_path).parent.name}; load {open('/proc/loadavg').read().split()[:3]}; {free_gb():.1f} GB disk free, {available_gb():.1f} GB memory available")
    t0 = time.time()
    runner.run_workers(setup_path, [name], out, setup, None, 0, True, 1, {name: opts}, None)
    log(f"end {name} after {time.time() - t0:.0f} s; load {open('/proc/loadavg').read().split()[:3]}")
    f = Path(out) / name / "timings.json"
    return f.exists() and f.stat().st_mtime >= t0 - 1


def gate_run(setup, query, tr, t_ready, scene=None):
    """The gate's verdict on one returned trajectory, as runner.py applies it (R1 as returned; R2 slowed down if only
    the limits failed), without the path measures. Returns (record, the trajectory that would be executed)."""
    scene = scene if scene is not None else query.scene
    r1 = gate.check(setup.robot, scene, tr, setup.limits, query.start, query.goal)
    rec = {"solved": False, "t_ready_s": t_ready, "t_plan_ready_s": t_ready, "t_exec_s": None, "why": None, "min_clearance_m": r1["min_clearance_m"]}
    executed = tr; in_budget = t_ready is not None and t_ready <= setup.budget_s
    if r1["valid"]:
        rec.update(solved=bool(in_budget), t_exec_s=r1["duration_s"])
        if not in_budget:
            rec["why"] = "over budget"
        return rec, executed
    s = gate.slow_down_factor(r1)
    if s is None:
        rec["why"] = ", ".join(r1["reasons"]); return rec, executed
    t0 = time.perf_counter(); executed = slow_down(tr, s); t_scale = time.perf_counter() - t0
    r2 = gate.check(setup.robot, scene, executed, setup.limits, query.start, query.goal)
    rec.update(t_ready_s=t_ready + t_scale, t_exec_s=r2["duration_s"], min_clearance_m=r2["min_clearance_m"], scale=float(s))
    rec["solved"] = bool(r2["valid"] and rec["t_ready_s"] <= setup.budget_s)
    if not rec["solved"]:
        rec["why"] = "over budget" if r2["valid"] else ", ".join(r2["reasons"])
    return rec, executed


def load_worker(pdir):
    """(meta, {query name: (worker record, Trajectory | None)}) of a worker's output directory."""
    from ..runner import load_traj
    pdir = Path(pdir); meta = json.loads((pdir / "timings.json").read_text())
    return meta, {r["query"]: (r, load_traj(pdir / r["file"]) if r.get("returned") else None) for r in meta.get("records", [])}


def drop_trajectories(pdir):
    for f in Path(pdir).glob("*.npz"):
        f.unlink()


def logger(path):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)

    def log(msg):
        line = f"== {time.strftime('%F %T')} | {msg}"
        print(line, flush=True)
        with open(path, "a") as f:
            f.write(line + "\n")
    return log
