"""Runs one planner over a setup's queries, in whatever Python environment that planner needs.

    python -m planner_bench.worker SETUP.yaml PLANNER OUT_DIR [--options JSON] [--seeds N] [--subset NAME]

Warm-up: the planner is built, then plans the first query once, untimed (both reported). Then every query is planned
N times (seed index 0..N-1; a deterministic planner returns the same path each time, and only its time varies), each
timed from the moment the planner receives it to the moment its 1 kHz trajectory is ready. Trajectories go to
OUT_DIR/<planner>/<query index>_<seed>.npz, timings to OUT_DIR/<planner>/timings.json. The gate and every measure run
later, in the harness.

Board cost, recorded here because it belongs to the planner's process: peak resident memory, the rise in board RAM
(on a Jetson that includes GPU memory), and board power from tegrastats while planning (power.py). When the timed
plans together last less than ENERGY_WINDOW_S, the queries are planned again in a loop until they do, so that enough
0.1 s power samples fall inside planning; those extra plans are used for energy only.
"""
from __future__ import annotations

import argparse
import json
import platform
import sys
import time
import traceback
from pathlib import Path

import numpy as np

from .config import load_setup
from .planners import get
from .power import PowerLog, peak_rss_mb

ENERGY_WINDOW_S = 5.0
ENERGY_MAX_PLANS = 5000


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("setup"); ap.add_argument("planner"); ap.add_argument("out")
    ap.add_argument("--options", default="{}"); ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--seeds", type=int, default=1); ap.add_argument("--no-power", action="store_true")
    ap.add_argument("--subset", default=None, help="a pre-registered subsample of the set (subsets.json)")
    a = ap.parse_args(argv)
    setup = load_setup(a.setup, a.subset)
    out = Path(a.out) / a.planner; out.mkdir(parents=True, exist_ok=True)
    for old in out.glob("*.npz"):
        old.unlink()
    opts = json.loads(a.options)
    queries = setup.queries[: a.limit or None]
    meta = {"planner": a.planner, "python": sys.executable, "host": platform.node(), "machine": platform.machine(),
            "seeds": a.seeds, "subset": a.subset, "records": []}
    log = None if a.no_power else PowerLog()
    board = {"tegrastats": bool(log and log.available)}
    if log and log.available:
        board["idle_w"], board["idle_std_w"], board["idle_ram_mb"] = log.idle(3.0)
    try:
        adapter = opts.pop("planner", a.planner); label = opts.pop("label", None)  # e.g. a second cuRobo under its own name
        seeds = int(opts.pop("seeds", a.seeds)); meta["seeds"] = seeds
        t0 = time.perf_counter(); P = get(adapter)(setup, opts); meta["build_s"] = time.perf_counter() - t0
        meta["version"] = P.version(); meta["model_check"] = P.model_check(); meta["label"] = label or P.label; meta["adapter"] = adapter
        meta["seeded"] = bool(P.seeded); meta["anytime"] = bool(P.anytime)
        P.reseed(0)
        t0 = time.perf_counter(); P.plan(queries[0]); meta["warmup_s"] = time.perf_counter() - t0
    except Exception as e:  # the planner could not be built: report why, plan nothing
        meta["error"] = f"{type(e).__name__}: {e}"; meta["traceback"] = traceback.format_exc()
        (out / "timings.json").write_text(json.dumps(meta, indent=1))
        print(f"[{a.planner}] not run: {meta['error']}", file=sys.stderr)
        if log:
            log.stop()
        return 2
    intervals = []
    for i, q in enumerate(queries):
        for seed in range(seeds):
            rec = {"query": q.name, "seed": seed}
            P.reseed(seed)
            w0 = time.time()
            try:
                t0 = time.perf_counter(); tr, info = P.plan(q); rec["t_ready_s"] = time.perf_counter() - t0
            except Exception as e:
                tr, info = None, {"status": f"error: {type(e).__name__}: {e}"}; rec["t_ready_s"] = None
            intervals.append((w0, time.time()))
            if P.anytime and hasattr(P, "trace") and "cost_trace" not in (info or {}):
                try:                                         # cost against time, measured outside the timed plan
                    info = dict(info or {}); info["cost_trace"] = P.trace(q); info["cost_trace_kind"] = "one fresh run per budget"
                except Exception as e:
                    info["cost_trace_error"] = f"{type(e).__name__}: {e}"
            rec["info"] = info; rec["returned"] = tr is not None
            if tr is not None:
                rec["file"] = f"{i:04d}_{seed}.npz"
                np.savez_compressed(out / rec["file"], **tr.to_npz_dict())
            meta["records"].append(rec)
            t = rec["t_ready_s"]
            print(f"[{a.planner}] {i + 1}/{len(queries)} seed {seed} {q.name}: "
                  f"{'trajectory' if tr is not None else info.get('status', 'no trajectory')}"
                  f"{'' if t is None else f' in {t * 1e3:.1f} ms'}", flush=True)
    n_plans = len(intervals)
    if log and log.available:
        planned = sum(b - a_ for a_, b in intervals); k = 0
        if planned < ENERGY_WINDOW_S:                        # too short for 0.1 s power samples: plan again, back to back
            intervals, n_plans, planned = [], 0, 0.0
            w0 = time.time()
            while planned < ENERGY_WINDOW_S and n_plans < ENERGY_MAX_PLANS:
                P.reseed(k % seeds)
                try:
                    P.plan(queries[k % len(queries)])
                except Exception:
                    pass
                k += 1; n_plans += 1; planned = time.time() - w0
            intervals = [(w0, time.time())]
            board["energy_from"] = f"{n_plans} extra plans, back to back"
        else:
            board["energy_from"] = "the timed plans"
        time.sleep(0.3)
        ram = [s[2] for s in log.samples if s[2] is not None]
        board.update(samples=[(s[0], s[1]) for s in log.samples], intervals=intervals, n_plans=n_plans,
                     peak_ram_mb=max(ram) if ram else None)
        log.stop()
    board["peak_rss_mb"] = peak_rss_mb()
    meta["board"] = board
    (out / "timings.json").write_text(json.dumps(meta, indent=1, default=float))
    return 0


if __name__ == "__main__":
    sys.exit(main())
