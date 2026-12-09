"""Run S2 (docs/runs.md): how many gate verdicts of the stored UR5e trajectories change when the cuRobo-derived sphere
model is replaced by the one made from Universal Robots' meshes with foam (scripts/sets/make_ur5e_spheres.py), and why.

    python scripts/history/regate_spheres_s2.py --code GATE_SRC --old OLD_DIR [--runs runs runs/r10] [--jobs 6]
                                        -> results/diagnostics/ur5e_spheres_s2.json

--code: the planner_bench source whose gate judges (the gate the stored verdicts were given under, so that only the
model changes); --old: a directory holding the replaced files as <set>/<file> (from git history). Three models:
  old        the cuRobo-derived spheres and their SRDF (as run in R9 and R10)
  new        the foam spheres and the new SRDF (Universal Robots' pairs plus the pair found never in contact by dense sampling)
  new_ur     the foam spheres with Universal Robots' SRDF pairs only
Every stored trajectory of every planner on the three sets is judged on each; nothing is planned again. The
trajectories were planned against the old model, so this measures how different the models are along paths planners
took, not how planners do on the new one (that is R11). For each change from pass to fail it records whether the new
model fails on an obstacle, on self-collision, or on both. Also: the problems whose start or goal collides on each.
"""
import argparse
import json
import re
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FILES = {"ur5e_pillars": ("ur5e_spherized.urdf", "ur5e.srdf"), "rail_pillars": ("ur5e_rail_spherized.urdf", "ur5e_rail.srdf"),
         "rail_free": ("ur5e_rail_spherized.urdf", "ur5e_rail.srdf")}
G = {}


def mods():
    from planner_bench import gate
    from planner_bench.config import load_setup
    from planner_bench.robot import load_robot
    from planner_bench.runner import load_traj
    from planner_bench.traj import slow_down
    return gate, load_setup, load_robot, load_traj, slow_down


def verdict(robot, setup, q, tr, t_ready):
    gate, *_, slow_down = mods()
    r1 = gate.check(robot, q.scene, tr, setup.limits, q.start, q.goal); ok = t_ready <= setup.budget_s
    final = r1
    if r1["valid_tol"]:
        tol = ok
    else:
        s = gate.slow_down_factor(r1, tol=True)
        tol = False
        if s is not None:
            final = gate.check(robot, q.scene, slow_down(tr, s), setup.limits, q.start, q.goal); tol = bool(final["valid_tol"] and ok)
    why = set(final["reasons_tol"]) & {"collision", "self-collision"}
    return bool(tol), "+".join(sorted(why))


def init(code, st, subset, old_dir):
    sys.path.insert(0, code)
    gate, load_setup, load_robot, load_traj, _ = mods()
    setup = load_setup(ROOT / "src/planner_bench/sets" / st / "setup.yaml", subset); d = setup.path.parent; u, s = FILES[st]
    import os
    ur_only = Path(G.get("tmp", "/tmp")) / f"{st}_ur_only_{os.getpid()}.srdf"      # one per process: the workers start at once
    txt = (d / s).read_text(); never = re.findall(r'<disable_collisions [^>]*reason="Never: UR\'s meshes[^"]*" />', txt)
    for n in never:
        txt = txt.replace(n, "")
    ur_only.write_text(txt)
    G.update(setup=setup, queries={q.name: q for q in setup.queries}, load_traj=load_traj,
             models={"old": load_robot(Path(old_dir) / st / u, Path(old_dir) / st / s), "new": load_robot(d / u, d / s),
                     "new_ur": load_robot(d / u, ur_only)})


def job(args):
    pdir, r = args; q = G["queries"][r["query"]]
    tr = G["load_traj"](Path(pdir) / r["file"])
    return {k: verdict(m, G["setup"], q, tr, r["t_ready_s"]) for k, m in G["models"].items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--code", required=True); ap.add_argument("--old", required=True)
    ap.add_argument("--runs", nargs="+", default=["runs", "runs/r10"]); ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--subset", default="r9"); ap.add_argument("--out", default="results/diagnostics/ur5e_spheres_s2.json")
    a = ap.parse_args()
    G["tmp"] = "/tmp"
    out = {"what": __doc__.split("\n\n")[0], "models": ["old", "new", "new_ur"], "sets": {}, "planners": {}}
    blank = lambda: {"trajectories": 0, **{f"{m}_{k}": 0 for m in ("new", "new_ur") for k in
                                           ("changed", "pass_to_fail", "fail_to_pass", "p2f_obstacle", "p2f_self", "p2f_both", "p2f_other")}}
    T = blank()
    for st in FILES:
        init(a.code, st, a.subset, a.old)
        setup = G["setup"]
        hit = lambda rob, q, c: ((q.scene.distance(rob.spheres(c[None])) - rob.sphere_radius).min() < -1e-4 if q.scene.shapes else False,
                                 rob.self_distance(c[None])[0] < -1e-4)
        S = out["sets"][st] = {"problems": len(setup.queries), **blank()}
        if st == "ur5e_pillars":                 # Universal Robots' named configurations (tests/test_ur5e_model.py), per model
            sys.path.insert(0, str(ROOT / "tests")); from test_ur5e_model import UR_CONFIGS
            import numpy as np
            out["ur_named_configurations_self_distance_m"] = {k: {n: float(m.self_distance(np.array([q], float))[0]) for n, q in UR_CONFIGS.items()}
                                                              for k, m in G["models"].items()}
        for k, m in G["models"].items():
            h = [(hit(m, q, q.start), hit(m, q, q.goal)) for q in setup.queries]
            S[f"start_or_goal_collides_{k}"] = sum(any(x[0]) or any(x[1]) for x in h)
            S[f"start_or_goal_self_{k}"] = sum(x[0][1] or x[1][1] for x in h)
        with ProcessPoolExecutor(a.jobs, initializer=init, initargs=(a.code, st, a.subset, a.old)) as ex:
            for runs in a.runs:
                for pdir in sorted(p for p in (Path(runs) / st).glob("*") if (p / "timings.json").exists()):
                    recs = [r for r in json.loads((pdir / "timings.json").read_text()).get("records", [])
                            if r.get("returned") and r.get("file") and (pdir / r["file"]).exists() and r["query"] in G["queries"]]
                    P = out["planners"].setdefault(pdir.name, blank())
                    for v in ex.map(job, [(str(pdir), r) for r in recs], chunksize=4):
                        o = v["old"][0]
                        for d in (S, P, T):
                            d["trajectories"] += 1
                            for m in ("new", "new_ur"):
                                n, why = v[m]
                                d[f"{m}_changed"] += o != n; d[f"{m}_pass_to_fail"] += o and not n; d[f"{m}_fail_to_pass"] += n and not o
                                if o and not n:
                                    d[f"{m}_p2f_" + {"collision": "obstacle", "self-collision": "self", "collision+self-collision": "both"}.get(why, "other")] += 1
        print(st, S, flush=True)
    out["total"] = dict(T, new_changed_share=T["new_changed"] / max(1, T["trajectories"]),
                        new_ur_changed_share=T["new_ur_changed"] / max(1, T["trajectories"]))
    Path(ROOT / a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(ROOT / a.out).write_text(json.dumps(out, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    print("total", out["total"])


if __name__ == "__main__":
    main()
