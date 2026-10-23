"""planner-bench: VAMP, cuRobo and PyRoki on your robot and scene, behind one 1 kHz gate.

    planner-bench demo                       Panda, six MotionBenchMaker scenes, every planner installed here
    planner-bench demo --example ur5e_cell   UR5e in three cells (VAMP needs a build with ur5e: scripts/build_vamp.sh)
    planner-bench run setup.yaml             your robot (spherized URDF + SRDF), limits, scenes, queries
    planner-bench check setup.yaml           load the setup and report the shared model, without planning
"""
from __future__ import annotations

import argparse
import importlib.util
import subprocess
import sys
from pathlib import Path

from . import report, runner
from .config import load_setup

EXAMPLES = {d.name: d / "setup.yaml" for d in sorted((Path(__file__).parent / "examples").iterdir()) if (d / "setup.yaml").exists()}
EXAMPLE = EXAMPLES["panda_mbm"]
NEEDS = {"vamp": "vamp", "pyroki": "pyroki", "curobo": "curobo"}


def _python_map(items):
    out = {}
    for it in items or []:
        k, _, v = it.partition("=")
        if not v:
            raise SystemExit(f"--python expects PLANNER=/path/to/python, got {it!r}")
        out[k] = v
    return out


GPU_PROBE = {"pyroki": "import jax; print(jax.default_backend())", "curobo": "import torch; print('gpu' if torch.cuda.is_available() else 'cpu')"}


# Left out of the demo even with a GPU, to keep it under a minute: on a Jetson Orin NX GPU, PyRoki took up to 35 s
# per query (docs/results_gpu.json).
SLOW = {"pyroki": "up to 35 s per query, even on a GPU (add it with --planners)"}


def _demo_reason(name, python, setup=None):
    """Why the demo leaves this planner out (None: include it). GPU planners are left out without a GPU, because
    they take tens of seconds per query on a CPU (PyRoki on a Jetson Orin NX CPU: 21-76 s per query), not because they fail."""
    py = python.get(name, sys.executable)
    if name not in NEEDS:
        return None
    if name in SLOW:
        return SLOW[name]
    if name not in python and importlib.util.find_spec(NEEDS[name]) is None:
        return "not installed"
    module = ((setup.planners.get("vamp") or {}).get("module") if setup else None) or "panda"
    if name == "vamp":
        r = subprocess.run([py, "-c", f"import vamp; print(hasattr(vamp, {module!r}))"], capture_output=True, text=True)
        if r.stdout.strip() != "True":
            return f"this VAMP has no {module} module (build one with scripts/build_vamp.sh)"
    if name in GPU_PROBE:
        r = subprocess.run([py, "-c", GPU_PROBE[name]], capture_output=True, text=True)
        if r.returncode:
            return "not importable in " + py
        if r.stdout.strip().splitlines()[-1:] in (["cpu"], []):
            return "no GPU (add it with --planners)"
    return None


def _finish(res, out):
    rows = report.write(res, out)
    print()
    print(report.table(res, rows))
    print(f"wrote {out}/table.md, {out}/figure.png, {out}/results.json")
    return 0 if any(r["solved_r2"] for r in rows) else 1


def main(argv=None):
    ap = argparse.ArgumentParser(prog="planner-bench", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("demo", "run"):
        p = sub.add_parser(name)
        if name == "run":
            p.add_argument("setup")
        else:
            p.add_argument("--example", default="panda_mbm", choices=list(EXAMPLES), help="bundled example (default: panda_mbm)")
        p.add_argument("--planners", help="comma-separated (default: the setup's planners; demo: those installed)")
        p.add_argument("--python", action="append", metavar="PLANNER=PYTHON", help="run that planner with this interpreter")
        p.add_argument("--out", default="planner_bench_out")
        p.add_argument("--limit", type=int, default=0, help="only the first N queries")
        p.add_argument("--quiet", action="store_true")
    c = sub.add_parser("check"); c.add_argument("setup")
    a = ap.parse_args(argv)

    if a.cmd == "check":
        s = load_setup(a.setup); r = s.robot
        print(f"robot {r.urdf_path.name}: {r.dof} planned joints {r.dof_names}")
        print(f"  {len(r.sphere_radius)} spheres on {len(r.links)} links, {len(r.self_pairs)} sphere pairs checked for self-collision")
        if getattr(r, "nonsphere_collision_links", 0):
            print(f"  note: {r.nonsphere_collision_links} non-sphere collision elements are ignored")
        print("  limits: " + ", ".join(f"{k} {v.tolist()}" for k, v in s.limits.items()))
        hit = lambda q, c: (q.scene.distance(r.spheres(c[None])) - r.sphere_radius).min() < 0 or r.self_distance(c[None])[0] < 0
        bad = [q.name for q in s.queries if hit(q, q.start) or hit(q, q.goal)]
        print(f"{len(s.queries)} queries in {len({q.scene_name for q in s.queries})} scenes; budget {s.budget_s:g} s")
        print("start/goal in collision: " + (", ".join(sorted(set(bad))) if bad else "none"))
        return 1 if bad else 0

    python = _python_map(a.python)
    setup = EXAMPLES[a.example] if a.cmd == "demo" else Path(a.setup)
    if a.planners:
        names = [x.strip() for x in a.planners.split(",") if x.strip()]
    else:
        names = list(load_setup(setup).planners) or ["straight-line"]
    if a.cmd == "demo" and not a.planners:
        why = {n: _demo_reason(n, python, load_setup(setup)) for n in names}
        names = [n for n in names if why[n] is None]
        for n, w in why.items():
            if w:
                print(f"demo: {n} left out: {w}")
    res = runner.run(setup, names, a.out, python, a.limit, a.quiet)
    return _finish(res, a.out)


if __name__ == "__main__":
    sys.exit(main())
