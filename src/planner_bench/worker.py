"""Runs one planner over a setup's queries, in whatever Python environment that planner needs.

    python -m planner_bench.worker SETUP.yaml PLANNER OUT_DIR [--options JSON]

Warm-up: the planner is built, then plans the first query once, untimed (both reported). Then every query is timed
from the moment the planner receives it to the moment its 1 kHz trajectory is ready. Trajectories go to
OUT_DIR/<planner>/<query>.npz, timings to OUT_DIR/<planner>/timings.json. The gate runs later, in the harness.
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


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("setup"); ap.add_argument("planner"); ap.add_argument("out")
    ap.add_argument("--options", default="{}"); ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args(argv)
    setup = load_setup(a.setup)
    out = Path(a.out) / a.planner; out.mkdir(parents=True, exist_ok=True)
    opts = json.loads(a.options)
    queries = setup.queries[: a.limit or None]
    meta = {"planner": a.planner, "python": sys.executable, "host": platform.node(), "machine": platform.machine(), "records": []}
    try:
        adapter = opts.pop("planner", a.planner); label = opts.pop("label", None)  # e.g. a second cuRobo under its own name
        t0 = time.perf_counter(); P = get(adapter)(setup, opts); meta["build_s"] = time.perf_counter() - t0
        meta["version"] = P.version(); meta["model_check"] = P.model_check(); meta["label"] = label or P.label; meta["adapter"] = adapter
        t0 = time.perf_counter(); P.plan(queries[0]); meta["warmup_s"] = time.perf_counter() - t0
    except Exception as e:  # the planner could not be built: report why, plan nothing
        meta["error"] = f"{type(e).__name__}: {e}"; meta["traceback"] = traceback.format_exc()
        (out / "timings.json").write_text(json.dumps(meta, indent=1))
        print(f"[{a.planner}] not run: {meta['error']}", file=sys.stderr)
        return 2
    for i, q in enumerate(queries):
        rec = {"query": q.name}
        try:
            t0 = time.perf_counter(); tr, info = P.plan(q); rec["t_ready_s"] = time.perf_counter() - t0
        except Exception as e:
            tr, info = None, {"status": f"error: {type(e).__name__}: {e}"}; rec["t_ready_s"] = None
        rec["info"] = info; rec["returned"] = tr is not None
        if tr is not None:
            np.savez_compressed(out / f"{i:04d}.npz", **tr.to_npz_dict())
            rec["file"] = f"{i:04d}.npz"
        meta["records"].append(rec)
        t = rec["t_ready_s"]
        print(f"[{a.planner}] {i + 1}/{len(queries)} {q.name}: {'trajectory' if tr is not None else info.get('status', 'no trajectory')}"
              f"{'' if t is None else f' in {t * 1e3:.1f} ms'}", flush=True)
    (out / "timings.json").write_text(json.dumps(meta, indent=1, default=float))
    return 0


if __name__ == "__main__":
    sys.exit(main())
