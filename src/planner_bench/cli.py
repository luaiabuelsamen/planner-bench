"""planner-bench: a motion-planning benchmark. Many planners, one robot model, one 1 kHz gate, measures beyond time.

    planner-bench demo                       Panda, six MotionBenchMaker scenes, every planner installed here
    planner-bench demo --example ur5e_cell   UR5e in three cells (VAMP needs a build with ur5e: scripts/build/build_vamp.sh)
    planner-bench run setup.yaml             your robot (spherized URDF + SRDF), limits, scenes, queries
    planner-bench check setup.yaml           load the setup and report the shared model, without planning
    planner-bench bench                      the benchmark: benchmark/planners.yaml on the two example sets (--sets demo),
                                             or on the five full problem sets (--sets full; hours to days)
    planner-bench track NAME                 a track beyond point-to-point planning: torque, cartesian, controller, cycle, scene-error
    planner-bench report                     every table and figure, from results/*.json
    planner-bench export-ompl                the results as OMPL benchmark logs, for Planner Arena
    planner-bench import-mbm PKL ...         a MotionBenchMaker problem set in the form VAMP ships (problems.pkl) as a setup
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
EXAMPLE = EXAMPLES["panda_6"]
# the full problem sets (scripts/sets/import_vamp_bench_sets.py); the examples above are the quick demo
SET_ORDER = ("panda_mbm", "ur5_mbm", "ur5e_rail_free", "ur5e_rail_pillars", "ur5e_pillars")    # the order of `--sets full`
SETS = {d.name: d / "setup.yaml" for d in sorted((Path(__file__).parent / "sets").iterdir(),
                                                 key=lambda d: (d.name not in SET_ORDER, SET_ORDER.index(d.name) if d.name in SET_ORDER else 0, d.name))
        if (d / "setup.yaml").exists()} if (Path(__file__).parent / "sets").is_dir() else {}
ALL_SETS = {**EXAMPLES, **SETS}
NEEDS = {"vamp": "vamp", "pyroki": "pyroki", "curobo": "curobo", "ompl-rrtconnect": "ompl"}
# planners the demo adds to the example's own list when they are installed (none needs a GPU or a compiled robot)
DEMO_EXTRA = {"ptp": {}, "ompl-rrtconnect": {"planner": "ompl", "algorithm": "rrtconnect"}}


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
# per query (docs/record/early/results_gpu.json).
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
            return f"this VAMP has no {module} module (build one with scripts/build/build_vamp.sh)"
    if name in GPU_PROBE:
        r = subprocess.run([py, "-c", GPU_PROBE[name]], capture_output=True, text=True)
        if r.returncode:
            return "not importable in " + py
        if r.stdout.strip().splitlines()[-1:] in (["cpu"], []):
            return "no GPU (add it with --planners)"
    return None


def load_planners_file(path):
    """A planners file: the `planners:` section of a setup on its own, so one list serves every problem set.
    ${NAME} is replaced by that environment variable (interpreters and build paths differ per machine)."""
    import os
    import re
    import yaml
    text = Path(path).read_text()
    missing = sorted({m for m in re.findall(r"\$\{(\w+)\}", text) if m not in os.environ})
    text = re.sub(r"\$\{(\w+)\}", lambda m: os.environ.get(m.group(1), ""), text)
    d = yaml.safe_load(text) or {}
    return dict(d.get("planners", d)), missing


def bench(a):
    """Run planners on bundled problem sets into RUNS/<set>/<planner>/, then gate and measure everything found
    there into RESULTS/<set>.json. Planners already run are kept: only the ones named are run again."""
    cfg, missing = load_planners_file(a.planners_file)
    names = [x.strip() for x in a.planners.split(",") if x.strip()] if a.planners else list(cfg)
    unknown = [n for n in names if n not in cfg]
    if unknown:
        raise SystemExit(f"not in {a.planners_file}: {unknown}")
    from .paths import OLD_SET_NAMES, results_file
    sets = {"demo": list(EXAMPLES), "full": list(SETS), "all": list(ALL_SETS)}.get(a.sets) or [OLD_SET_NAMES.get(x.strip(), x.strip()) for x in a.sets.split(",")]
    unknown = [s for s in sets if s not in ALL_SETS]
    if unknown:
        raise SystemExit(f"no such problem set: {unknown} (have: {list(ALL_SETS)})")
    from .config import load_subsets
    Path(a.results).mkdir(parents=True, exist_ok=True)
    for st in sets:
        setup_path = ALL_SETS[st].with_name(a.setup_name)    # another setup file of the same set: same problems, other limits
        if not setup_path.exists():
            raise SystemExit(f"{st}: no {a.setup_name}")
        subset = a.subset if a.subset and a.subset in load_subsets(setup_path) else None    # sets without that subsample run whole
        setup = load_setup(setup_path, subset); out = Path(a.runs) / st; out.mkdir(parents=True, exist_ok=True)
        if not a.collect_only:
            per_set = {n: {k: v for k, v in (cfg[n] or {}).items() if k != "sets"} for n in names
                       if st in ((cfg[n] or {}).get("sets") or sets)}
            for n, o in per_set.items():                      # options that differ per problem set: {by_set: {ur5e_cell: {...}}}
                o.update((o.pop("by_set", None) or {}).get(st) or {})
            runner.run_workers(setup_path, list(per_set), out, setup, _python_map(a.python), a.limit, a.quiet, a.seeds, per_set, subset)
        if a.no_collect:
            continue
        have = [n for n in cfg if (out / n / "timings.json").exists()]
        have += sorted(d.name for d in out.iterdir() if d.is_dir() and (d / "timings.json").exists() and d.name not in cfg)
        res = runner.collect(setup_path, have, out, a.limit, note=f"planner-bench bench, problem set {st}", cache=not a.no_cache,
                             subset=subset, jobs=a.jobs, drop=a.drop_trajectories, keep_every=a.keep_every)
        for n, p in res["planners"].items():
            if (cfg.get(n) or {}).get("label"):
                p["label"] = cfg[n]["label"]
        res["setup"] = f"src/planner_bench/{'sets' if st in SETS else 'examples'}/{st}/{a.setup_name}"; res["problem_set"] = st
        res["tier"] = "full" if st in SETS else "demo"
        import json
        from .paths import relativise
        import os
        res = relativise(res, os.environ.get("PLANNER_BENCH_ROOT") or Path.cwd())   # no machine paths in a results file
        f = results_file(a.results, st); f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(json.dumps(res, indent=1, default=float))
        print(f"{st}: {len(have)} planners -> {f}")
    return 0


def report_all(a):
    """Tables and figures from the results files: docs/results/*.md, results/summary.json, results/figures/*.png."""
    import json
    from . import plots, tables
    results = tables.load_results(a.results)
    if not results:
        raise SystemExit(f"no results in {a.results}/")
    tables.write_results_pages(results, a.doc)
    (Path(a.results) / "summary.json").write_text(json.dumps(tables.summary(results), indent=1, default=float))
    made = plots.write_all(results, Path(a.results) / "figures")
    if tables.update_readme(results):
        print("updated the results table in README.md")
    for doc in tables.update_documents(results):
        print("updated", doc)
    print(f"wrote {a.doc}, {a.results}/summary.json and {len(made)} figures in {a.results}/figures/")
    return 0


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
            from .paths import OLD_EXAMPLE_NAMES
            p.add_argument("--example", default="panda_6", choices=list(EXAMPLES), type=lambda s: OLD_EXAMPLE_NAMES.get(s, s),
                           help="bundled example (default: panda_6; the old name panda_mbm still works)")
        p.add_argument("--planners", help="comma-separated (default: the setup's planners; demo: those installed)")
        p.add_argument("--python", action="append", metavar="PLANNER=PYTHON", help="run that planner with this interpreter")
        p.add_argument("--out", default="planner_bench_out")
        p.add_argument("--limit", type=int, default=0, help="only the first N queries")
        p.add_argument("--quiet", action="store_true")
        p.add_argument("--seeds", type=int, default=1, help="plan every query this many times (seed index 0..N-1)")
    c = sub.add_parser("check"); c.add_argument("setup")
    b = sub.add_parser("bench", help="run the benchmark: planners from a planners file, on the bundled problem sets")
    b.add_argument("--planners-file", default="benchmark/planners.yaml")
    b.add_argument("--planners", help="comma-separated (default: every planner in the file)")
    b.add_argument("--sets", default="demo", help=f"demo (the examples: {','.join(EXAMPLES)}), full ({','.join(SETS)}), all, or a comma-separated list "
                                                     "(the names before 0.8.1, mbm_panda, mbm_ur5, rail_pillars and rail_free, still work)")
    b.add_argument("--subset", help="run only this pre-registered subsample (subsets.json in the set's directory)")
    b.add_argument("--setup-name", default="setup.yaml", help="the setup file in each set's directory (e.g. setup_acc12.yaml: same problems, other limits)")
    b.add_argument("--jobs", type=int, default=1, help="measure this many trajectories at once, after planning (default 1)")
    b.add_argument("--drop-trajectories", action="store_true", help="delete each trajectory once it is measured (the measures are then the record of the run)")
    b.add_argument("--keep-every", type=int, default=0, help="with --drop-trajectories: keep the trajectories of every N-th query of the run")
    b.add_argument("--seeds", type=int, default=5); b.add_argument("--runs", default="runs"); b.add_argument("--results", default="results")
    b.add_argument("--python", action="append", metavar="PLANNER=PYTHON"); b.add_argument("--limit", type=int, default=0)
    b.add_argument("--no-cache", action="store_true", help="measure every planner's stored trajectories again")
    b.add_argument("--quiet", action="store_true"); b.add_argument("--collect-only", action="store_true", help="no planning: gate and measure what is in --runs")
    b.add_argument("--no-collect", action="store_true", help="plan only; gate and measure later with --collect-only")
    r = sub.add_parser("report", help="tables and figures from the results files")
    r.add_argument("--results", default="results"); r.add_argument("--doc", default="docs/results", help="a directory for the pages (default docs/results), or one .md file")
    k = sub.add_parser("track", help="a track beyond point-to-point planning (docs/ROADMAP.md): writes results/tracks/<name>.json")
    k.add_argument("name", choices=["torque", "cartesian", "controller", "cycle", "scene-error"])
    k.add_argument("--results", default="results"); k.add_argument("--runs", default="runs"); k.add_argument("--jobs", type=int, default=1)
    k.add_argument("--planners-file", default="benchmark/planners.yaml"); k.add_argument("--planners"); k.add_argument("--collect-only", action="store_true")
    k.add_argument("--sets", help="comma-separated problem sets to recompute (torque; the others are kept as they are)")
    k.add_argument("--label", help="the run the recomputed sets rest on, recorded in the track's file (torque)")
    x = sub.add_parser("export-ompl", help="results as OMPL benchmark logs (for ompl_benchmark_statistics.py and Planner Arena)")
    x.add_argument("--results", default="results"); x.add_argument("--out", default="results/ompl")
    m = sub.add_parser("import-mbm", help="a MotionBenchMaker problem set in VAMP's form (problems.pkl) as a setup directory")
    m.add_argument("pkl"); m.add_argument("--urdf", required=True); m.add_argument("--srdf"); m.add_argument("--out", required=True)
    for k in ("velocity", "acceleration", "jerk"):
        m.add_argument(f"--{k}", type=float, nargs="+", required=k != "velocity", help="one value for every joint, or one per joint")
    m.add_argument("--end-effector"); m.add_argument("--vamp-module"); m.add_argument("--budget", type=float, default=30.0)
    a = ap.parse_args(argv)
    if a.cmd == "import-mbm":
        from . import mbm
        one = lambda v: v[0] if len(v) == 1 else v
        limits = {k: one(getattr(a, k)) for k in ("velocity", "acceleration", "jerk") if getattr(a, k)}
        robot = {k: v for k, v in (("end_effector", a.end_effector), ("vamp_module", a.vamp_module)) if v}
        f, n, left = mbm.write_set(a.pkl, a.urdf, a.out, limits, a.srdf, robot, a.budget)
        print(f"wrote {f}: {n} queries ({left} marked invalid upstream left out); check it with: planner-bench check {f}")
        return 0
    if a.cmd == "export-ompl":
        from . import ompl_log
        for f in ompl_log.export(a.results, a.out):
            print("wrote", f)
        return 0
    if a.cmd == "track":
        import importlib
        return importlib.import_module(f".tracks.{a.name.replace('-', '_')}", __package__).main(a)
    if a.cmd == "bench":
        return bench(a)
    if a.cmd == "report":
        return report_all(a)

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
    cfg = None
    if a.cmd == "demo":
        cfg = {**DEMO_EXTRA, **load_setup(setup).planners}
        if not a.planners:
            names = list(load_setup(setup).planners) + list(DEMO_EXTRA)
    if a.cmd == "demo" and not a.planners:
        why = {n: _demo_reason(n, python, load_setup(setup)) for n in names}
        names = [n for n in names if why[n] is None]
        for n, w in why.items():
            if w:
                print(f"demo: {n} left out: {w}")
    res = runner.run(setup, names, a.out, python, a.limit, a.quiet, a.seeds, cfg)
    return _finish(res, a.out)


if __name__ == "__main__":
    sys.exit(main())
