"""Runs one entry of the Cartesian track over its tasks, in whatever Python environment that entry needs.

    python -m planner_bench.tracks.cartesian_worker ENTRY OUT_DIR [--options JSON] [--repeats N] [--limit N]

The entry is built, plans the first task once untimed (warm-up), then plans every task N times, each timed from the
moment it receives the task to the moment its 1 kHz trajectory is ready. The first trajectory of each task goes to
OUT_DIR/<entry>/<task>.npz; whether the repeats returned the same samples bit for bit is recorded. Judging happens
later, in the harness (cartesian.collect).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import traceback
from pathlib import Path

import numpy as np

from ..config import load_setup
from .cartesian import load_tasks, track_setup
from .cartesian_planners import get


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("entry"); ap.add_argument("out"); ap.add_argument("--options", default="{}")
    ap.add_argument("--repeats", type=int, default=3); ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args(argv)
    meta_tasks, tasks = load_tasks(); tasks = tasks[: a.limit or None]
    setup = track_setup(meta_tasks)
    out = Path(a.out) / a.entry; out.mkdir(parents=True, exist_ok=True)
    for old in out.glob("*.npz"):
        old.unlink()
    opts = json.loads(a.options); adapter = opts.pop("planner", a.entry); label = opts.pop("label", None)
    meta = {"entry": a.entry, "python": sys.executable, "repeats": a.repeats, "records": [], "loadavg_start": open("/proc/loadavg").read().split()[:3]}
    try:
        t0 = time.perf_counter(); E = get(adapter)(setup, opts); meta["build_s"] = time.perf_counter() - t0
        meta.update(label=label or E.label, version=E.version(), speed_input=bool(E.speed_input), kinds=list(E.kinds))
        first = next(t for t in tasks if t.kind in E.kinds)
        E.prepare(first); t0 = time.perf_counter(); E.plan(first); meta["warmup_s"] = time.perf_counter() - t0
    except Exception as e:
        meta["error"] = f"{type(e).__name__}: {e}"; meta["traceback"] = traceback.format_exc()
        (out / "timings.json").write_text(json.dumps(meta, indent=1))
        print(f"[{a.entry}] not run: {meta['error']}", file=sys.stderr)
        return 2
    for task in tasks:
        rec = {"task": task.name, "t_ready_s": [], "returned": False}
        if task.kind not in E.kinds:
            rec["info"] = {"status": f"not supported: this entry has no {task.kind} motion"}; rec["supported"] = False
            meta["records"].append(rec); continue
        first_q, same = None, True
        try:
            E.prepare(task)
        except Exception as e:
            rec["info"] = {"status": f"error in set-up: {type(e).__name__}: {e}"}; rec["t_ready_s"] = [None]
            meta["records"].append(rec); continue
        for k in range(a.repeats):
            try:
                t0 = time.perf_counter(); tr, info = E.plan(task); rec["t_ready_s"].append(time.perf_counter() - t0)
            except Exception as e:
                tr, info = None, {"status": f"error: {type(e).__name__}: {e}"}; rec["t_ready_s"].append(None)
            if k == 0:
                rec["info"] = info; rec["returned"] = tr is not None
                if (info or {}).get("unsupported"):
                    rec["supported"] = False; break
                if tr is not None:
                    first_q = tr.q; rec["file"] = f"{task.name}.npz"
                    np.savez_compressed(out / rec["file"], **tr.to_npz_dict())
            else:
                same = same and ((tr is None) == (first_q is None)) and (tr is None or (tr.q.shape == first_q.shape and np.array_equal(tr.q, first_q)))
        rec["repeats_identical"] = bool(same)
        meta["records"].append(rec)
        t = rec["t_ready_s"][0]
        print(f"[{a.entry}] {task.name}: {'trajectory' if rec['returned'] else (rec['info'] or {}).get('status', 'no trajectory')[:90]}"
              f"{'' if t is None else f' in {t * 1e3:.1f} ms'}", flush=True)
    E.close()
    meta["loadavg_end"] = open("/proc/loadavg").read().split()[:3]
    (out / "timings.json").write_text(json.dumps(meta, indent=1, default=float))
    return 0


if __name__ == "__main__":
    sys.exit(main())
