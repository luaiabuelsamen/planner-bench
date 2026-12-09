"""Whole-cycle measures: pick-and-place cycles of five point-to-point legs (approach, pick, transfer, place, return)
built from existing queries (scripts/sets/make_cycle_problems.py), each leg planned on its own by every planner.

  cycle completed   all five legs passed the gate within the budget
  cycle time        planning plus motion, summed over the five legs: time to an executable trajectory + its duration
  planning share    the planning part of that sum
  planning time     time until the planner answered, over every leg it answered (solved or not): median, 95th and
                    99th percentile. With N answers the 99th percentile is close to the largest; N is given.
  determinism       every leg is planned twice, in two fresh processes, with the same input and the same seed index.
                    "Identical" is the same 1 kHz samples bit for bit. Otherwise the difference is the largest joint
                    distance between the two paths at 64 points evenly spaced along each, and the difference in
                    duration; "same within tolerance" is at most SAME_RAD and SAME_S.
The legs go through the benchmark's own worker and gate. Their trajectories are measured and then deleted.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from ... import metrics
from ...config import load_setup
from ... import gate
from .. import common, write

SETS = ("panda_mbm", "ur5e_pillars", "ur5e_rail_pillars")
PASSES = 2
SAME_RAD, SAME_S = 1e-6, 1e-6
HERE = Path(__file__).parent / "problems"


def setup_path(st):
    return HERE / st / "setup.yaml"


def path_difference(a, b):
    """Largest joint distance (rad) between two 1 kHz paths at 64 points evenly spaced along each."""
    return float(np.abs(metrics.resample(a, n=64) - metrics.resample(b, n=64)).max())


def measure(st, name, runs_dir):
    """Gate both passes of one planner on one set, compare them, and return its leg records."""
    setup = load_setup(setup_path(st)); raw = json.loads((HERE / st / "problems.json").read_text())["queries"]
    passes = [common.load_worker(Path(runs_dir) / "tracks" / "cycle" / f"pass{p}" / st / name) for p in range(1, PASSES + 1)]
    meta = passes[0][0]
    out = {"label": meta.get("label"), "version": meta.get("version"), "error": meta.get("error"), "seeded": meta.get("seeded"), "records": []}
    for q, r in zip(setup.queries, raw):
        rec = {"query": q.name, "cycle": r["cycle"], "leg": r["leg"], "passes": [], "gate_rule": gate.RULE}
        trs = []
        for _, recs in passes:
            w, tr = recs.get(q.name, ({"t_ready_s": None, "info": {"status": "not run"}}, None))
            if tr is None:
                rec["passes"].append({"solved": False, "returned": False, "t_answer_s": w.get("t_ready_s"), "why": (w.get("info") or {}).get("status", "no trajectory")})
                trs.append(None); continue
            g, ex = common.gate_run(setup, q, tr, w["t_ready_s"])
            rec["passes"].append({"solved": g["solved"], "returned": True, "t_answer_s": w["t_ready_s"], "t_ready_s": g["t_ready_s"], "t_exec_s": g["t_exec_s"],
                                  "why": g["why"], "scale": g.get("scale")})
            trs.append(tr)
        a, b = trs[0], trs[1]
        if a is not None and b is not None:
            same = a.q.shape == b.q.shape and np.array_equal(a.q, b.q)
            rec["determinism"] = {"both_returned": True, "identical": bool(same), "path_difference_rad": 0.0 if same else path_difference(a.q, b.q),
                                  "duration_difference_s": abs(a.duration - b.duration)}
        else:
            rec["determinism"] = {"both_returned": False, "same_outcome": (a is None) == (b is None)}
        out["records"].append(rec)
    return out


def blocked_cycles(st):
    """The legs whose start or goal collides on the set's current model at zero tolerance (with an obstacle or the arm
    with itself), and the cycles they belong to: no planner can complete those cycles, so they are reported and left
    out of the share of cycles completed (third review, item 4)."""
    setup = load_setup(setup_path(st)); raw = json.loads((HERE / st / "problems.json").read_text())["queries"]
    legs, cycles = [], set()
    for q, r in zip(setup.queries, raw):
        for which, x in (("start", q.start), ("goal", q.goal)):
            c = x[None]
            hit = bool((q.scene.distance(setup.robot.spheres(c)) - setup.robot.sphere_radius < 0).any() or (setup.robot.self_distance(c) < 0).any())
            if hit:
                legs.append({"query": q.name, "cycle": r["cycle"], "leg": r["leg"], "end": which}); cycles.add(r["cycle"])
    return {"legs": legs, "cycles": sorted(cycles)}


NO_MOTION_RAD = 1e-9


def no_motion_legs(st):
    """Legs whose start equals their goal (T8 amendment 1): no motion, so not part of the cycle for any entry."""
    raw = json.loads((HERE / st / "problems.json").read_text())["queries"]
    goal = lambda q: q["goal"][0] if isinstance(q["goal"][0], list) else q["goal"]
    return [q["name"] for q in raw if float(np.abs(np.asarray(q["start"], float) - np.asarray(goal(q), float)).max()) <= NO_MOTION_RAD]


def no_motion_failed(p):
    """T8 amendment 1, revised after the fifth review: a leg whose start equals its goal counts as passed (at no time)
    only when the planner answered it (returned a trajectory, even one sample); a leg the planner failed with its own
    error (nothing returned) stays failed. Older records without "returned" count as answered."""
    return p.get("returned", True) is False


def run_one(name, st, cfg, runs_dir, log):
    if (Path(runs_dir) / "tracks" / "cycle" / "records" / st / f"{name}.json").exists():      # measured in an earlier start of this run
        log(f"kept {name} on {st} from an earlier start"); return True
    for p in range(1, PASSES + 1):
        if not common.run_planner(setup_path(st), name, cfg, Path(runs_dir) / "tracks" / "cycle" / f"pass{p}" / st, log):
            log(f"no output for {name} on {st} (pass {p})"); return False
    rec = measure(st, name, runs_dir)
    if (cfg.get(name) or {}).get("label"):
        rec["label"] = cfg[name]["label"]
    f = Path(runs_dir) / "tracks" / "cycle" / "records" / st / f"{name}.json"; f.parent.mkdir(parents=True, exist_ok=True)
    f.write_text(json.dumps(rec, default=float))
    for p in range(1, PASSES + 1):
        common.drop_trajectories(Path(runs_dir) / "tracks" / "cycle" / f"pass{p}" / st / name)
    log(f"measured {name} on {st}: {sum(r['passes'][0]['solved'] for r in rec['records'])}/{len(rec['records'])} legs solved")
    return True


def run(planners_file="benchmark/planners.yaml", names=None, runs_dir="runs", results_dir="results"):
    from ...cli import load_planners_file
    cfg, _ = load_planners_file(planners_file)
    names = names or list(cfg)
    log = common.logger(Path(runs_dir) / "tracks" / "cycle" / "log" / "T4.log")
    log(f"T4 start: {names}")
    again = [(n, st) for n in names for st in SETS if not run_one(n, st, cfg, runs_dir, log)]
    left = [(n, st) for n, st in again if not run_one(n, st, cfg, runs_dir, log)]      # what was skipped is tried once more at the end
    log(f"T4 done; not run: {left}")
    return collect(planners_file, runs_dir, results_dir)


def collect(planners_file="benchmark/planners.yaml", runs_dir="runs", results_dir="results"):
    from ...cli import load_planners_file
    cfg, _ = load_planners_file(planners_file)
    res = {"track": "cycle", "passes": PASSES, "same_tolerance": {"rad": SAME_RAD, "s": SAME_S}, "sets": {}}
    res["gate"] = gate.rule_summary()
    for st in SETS:
        raw = json.loads((HERE / st / "problems.json").read_text())["queries"]
        d = Path(runs_dir) / "tracks" / "cycle" / "records" / st
        blocked = blocked_cycles(st)
        res["sets"][st] = {"cycles": len({r["cycle"] for r in raw}), "legs": len(raw), "cycles_blocked": blocked["cycles"], "legs_blocked": blocked["legs"],
                           "legs_no_motion": no_motion_legs(st),
                           "planners": {n: json.loads((d / f"{n}.json").read_text()) for n in cfg if (d / f"{n}.json").exists()}}
    return write("cycle", res, results_dir)


def summarize(res, planner):
    """One planner over every set: legs, cycles, cycle time, planning-time percentiles, determinism."""
    # legs that are no motion leave the cycle for every entry when answered, and fail it when the planner failed them
    # (T8 amendment 1, revised after the fifth review); older files without the list keep every leg
    legs = [r for s in res["sets"].values() for r in (s["planners"].get(planner) or {}).get("records", [])
            if r.get("query") not in set(s.get("legs_no_motion") or [])]
    if not legs:
        return None
    cyc, blocked = {}, set()
    for st, s in res["sets"].items():                   # cycles with a leg whose start or goal collides on the current model leave
        for r in (s["planners"].get(planner) or {}).get("records", []):     # the denominator (third review, item 4)
            if r["cycle"] in set(s.get("cycles_blocked") or []):
                blocked.add((st, r["cycle"])); continue
            if r.get("query") in set(s.get("legs_no_motion") or []):
                if no_motion_failed(r["passes"][0]):     # the planner failed it with its own error: the cycle is not completed
                    cyc.setdefault((st, r["cycle"]), []).append(r["passes"][0])
                continue
            cyc.setdefault((st, r["cycle"]), []).append(r["passes"][0])
    done = [c for c in cyc.values() if all(p["solved"] for p in c)]
    total = [sum(p["t_ready_s"] + p["t_exec_s"] for p in c) for c in done]
    plan = [sum(p["t_ready_s"] for p in c) for c in done]
    answers = [p["t_answer_s"] for r in legs for p in r["passes"] if p.get("t_answer_s") is not None]
    both = [r["determinism"] for r in legs if r["determinism"].get("both_returned")]
    pct = lambda q: float(np.percentile(answers, q)) if answers else None
    return {"legs": len(legs), "legs_solved": sum(r["passes"][0]["solved"] for r in legs), "cycles": len(cyc), "cycles_blocked": len(blocked), "cycles_completed": len(done),
            "cycle_time_s": total, "planning_s": plan, "planning_share": [p / t for p, t in zip(plan, total)],
            "answers": len(answers), "t_p50_s": pct(50), "t_p95_s": pct(95), "t_p99_s": pct(99), "t_max_s": max(answers) if answers else None,
            "pairs": len(both), "identical": sum(d["identical"] for d in both),
            "same_within_tolerance": sum(d["path_difference_rad"] <= SAME_RAD and d["duration_difference_s"] <= SAME_S for d in both),
            "path_difference_rad": [d["path_difference_rad"] for d in both],
            "outcome_differs": sum(r["passes"][0]["solved"] != r["passes"][1]["solved"] for r in legs)}


def main(a):
    names = [x.strip() for x in a.planners.split(",")] if a.planners else None
    print(collect(a.planners_file, a.runs, a.results) if a.collect_only else run(a.planners_file, names, a.runs, a.results))
    return 0
