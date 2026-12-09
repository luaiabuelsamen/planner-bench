"""Scene-error sweep: what happens when the scene the planner is given is not quite the true one.

For each chosen query the planner gets a scene in which every obstacle is moved by 2, 5, 10 or 20 mm along a
direction fixed per obstacle (scripts/sets/make_scene_error_problems.py). Its trajectory is gated against the scene it was
given, as always; a trajectory that passes is then checked at every 1 ms sample against the true scene.

  solved             passed the gate in the scene the planner was given (the shifted one)
  collides           of those: the robot touches a true obstacle at some sample (how deep is recorded too)
  closest approach   of the planner's own runs on the same queries with no error (the main run): the smallest
                     distance to an obstacle. A planner that keeps d millimetres clear cannot be made to collide by a
                     shift of less than d; the tables set the two side by side.
A start or goal that lies inside a shifted obstacle makes the query unsolvable for every planner; those are counted.
Robot spheres only, static scenes, translations only: no rotation or size error, and no sensor model.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from ... import gate
from ...config import load_setup
from ...scene import Scene
from .. import common, write

SETS = ("panda_mbm", "ur5_mbm", "ur5e_pillars")
ERRORS_MM = (2, 5, 10, 20)
HERE = Path(__file__).parent / "problems"


def setup_path(st):
    return HERE / st / "setup.yaml"


def against_truth(setup, query, true_scene, tr, t_ready):
    """Gate a trajectory against the scene the planner was given (query.scene); if it passes, check the trajectory that
    would be executed against the true scene."""
    g, ex = common.gate_run(setup, query, tr, t_ready)
    rec = {"solved": g["solved"], "why": g["why"], "t_ready_s": g["t_ready_s"], "clearance_given_scene_m": g["min_clearance_m"]}
    if g["solved"]:
        t = gate.check(setup.robot, true_scene, ex, setup.limits, query.start, query.goal)
        rec.update(collides=bool(t["colliding_samples"] > 0), colliding_samples=t["colliding_samples"], clearance_true_scene_m=t["min_clearance_m"])
    return rec


def measure(st, name, runs_dir):
    setup = load_setup(setup_path(st)); raw = json.loads((HERE / st / "problems.json").read_text())["queries"]
    meta, recs = common.load_worker(Path(runs_dir) / "tracks" / "scene_error" / st / name)
    out = {"label": meta.get("label"), "version": meta.get("version"), "error": meta.get("error"), "records": []}
    for q, r in zip(setup.queries, raw):
        rec = {"query": q.name, "base": r["base"], "family": r["family"], "error_mm": r["error_mm"], "ends_blocked": r["ends_clear_of_shifted_scene_m"] < 0,
               "gate_rule": gate.RULE}
        w, tr = recs.get(q.name, ({"t_ready_s": None, "info": {"status": "not run"}}, None))
        if tr is None:
            rec.update(solved=False, returned=False, why=(w.get("info") or {}).get("status", "no trajectory"))
        else:
            rec.update(returned=True, **against_truth(setup, q, Scene.from_dict(r["true_scene"]), tr, w["t_ready_s"]))
        out["records"].append(rec)
    return out


def run_one(name, st, cfg, runs_dir, log):
    if (Path(runs_dir) / "tracks" / "scene_error" / "records" / st / f"{name}.json").exists():      # measured in an earlier start of this run
        log(f"kept {name} on {st} from an earlier start"); return True
    out = Path(runs_dir) / "tracks" / "scene_error" / st
    if not common.run_planner(setup_path(st), name, cfg, out, log):
        log(f"no output for {name} on {st}"); return False
    rec = measure(st, name, runs_dir)
    if (cfg.get(name) or {}).get("label"):
        rec["label"] = cfg[name]["label"]
    f = Path(runs_dir) / "tracks" / "scene_error" / "records" / st / f"{name}.json"; f.parent.mkdir(parents=True, exist_ok=True)
    f.write_text(json.dumps(rec, default=float))
    common.drop_trajectories(out / name)
    s = [r for r in rec["records"] if r["solved"]]
    log(f"measured {name} on {st}: {len(s)}/{len(rec['records'])} solved, {sum(r['collides'] for r in s)} of them collide with the true scene")
    return True


def run(planners_file="benchmark/planners.yaml", names=None, runs_dir="runs", results_dir="results"):
    from ...cli import load_planners_file
    cfg, _ = load_planners_file(planners_file)
    names = names or list(cfg)
    log = common.logger(Path(runs_dir) / "tracks" / "scene_error" / "log" / "T5.log")
    log(f"T5 start: {names}")
    again = [(n, st) for n in names for st in SETS if not run_one(n, st, cfg, runs_dir, log)]
    left = [(n, st) for n, st in again if not run_one(n, st, cfg, runs_dir, log)]      # what was skipped is tried once more at the end
    log(f"T5 done; not run: {left}")
    return collect(planners_file, runs_dir, results_dir)


def collect(planners_file="benchmark/planners.yaml", runs_dir="runs", results_dir="results"):
    """results/tracks/scene_error.json, with each planner's closest approach on the same queries in the main run (0 mm)."""
    from ...cli import load_planners_file
    cfg, _ = load_planners_file(planners_file)
    res = {"track": "scene_error", "errors_mm": list(ERRORS_MM), "sets": {}, "gate": gate.rule_summary()}
    for st in SETS:
        raw = json.loads((HERE / st / "problems.json").read_text())["queries"]
        base = sorted({r["base"] for r in raw}); d = Path(runs_dir) / "tracks" / "scene_error" / "records" / st
        main = json.loads((Path(results_dir) / f"{st}.json").read_text())["planners"]
        planners = {}
        for n in cfg:
            if not (d / f"{n}.json").exists():
                continue
            p = json.loads((d / f"{n}.json").read_text())
            p["no_error"] = [{"base": r["query"], "solved": bool(r["solved_r2"]), "gate_rule": (main.get(n) or {}).get("gate_rule") or "G3",
                              "clearance_m": (r.get("metrics") or {}).get("clearance_min_m") if r["solved_r2"] else None}
                             for r in (main.get(n) or {}).get("records", []) if r["query"] in base and r.get("seed", 0) == 0]
            planners[n] = p
        res["sets"][st] = {"queries": len(base), "ends_blocked": {str(mm): sum(r["error_mm"] == mm and r["ends_clear_of_shifted_scene_m"] < 0 for r in raw) for mm in ERRORS_MM},
                           "planners": planners}
    return write("scene_error", res, results_dir)


def summarize(res, planner):
    """Per error size over every set: (runs, solved, of those colliding, deepest penetration), and the planner's closest
    approach with no error on the same queries."""
    recs = [r for s in res["sets"].values() for r in (s["planners"].get(planner) or {}).get("records", [])]
    zero = [r["clearance_m"] for s in res["sets"].values() for r in (s["planners"].get(planner) or {}).get("no_error", []) if r["clearance_m"] is not None]
    if not recs:
        return None
    out = {"by_error": {}, "clearance_no_error_m": zero}
    for mm in res["errors_mm"]:
        R = [r for r in recs if r["error_mm"] == mm]; S = [r for r in R if r["solved"]]; C = [r for r in S if r["collides"]]
        out["by_error"][mm] = {"runs": len(R), "solved": len(S), "collide": len(C),
                               "deepest_m": float(-min(r["clearance_true_scene_m"] for r in C)) if C else 0.0,
                               "closer_than_error_no_error": int(sum(c < 1e-3 * mm for c in zero)), "no_error_runs": len(zero)}
    return out


def main(a):
    names = [x.strip() for x in a.planners.split(",")] if a.planners else None
    print(collect(a.planners_file, a.runs, a.results) if a.collect_only else run(a.planners_file, names, a.runs, a.results))
    return 0
