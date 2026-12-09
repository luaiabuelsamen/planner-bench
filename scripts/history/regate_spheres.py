"""How many gate verdicts change if the three UR5e problem sets use the sphere model fitted to Universal Robots' meshes
(scripts/sets/make_ur5e_set_spheres.py) instead of the one derived from cuRobo's configs.

    python scripts/history/regate_spheres.py [--runs runs runs/r10] [--jobs 6]     ->  results/diagnostics/ur5e_spheres.json

Every stored trajectory of every planner on the three sets goes through the gate twice, once per sphere model; nothing
is planned again. The trajectories were planned against the old model, so a change of verdict says how different the
two models are along paths that planners actually take, not how planners would do on the new one. Also checked: how
many problems have a start or goal that collides on the new model."""
import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import gate  # noqa: E402
from planner_bench.config import load_setup  # noqa: E402
from planner_bench.robot import load_robot  # noqa: E402
from planner_bench.runner import load_traj  # noqa: E402
from planner_bench.traj import slow_down  # noqa: E402

NEW = {"ur5e_pillars": ("ur5e_spherized_ur.urdf", "ur5e_ur.srdf"), "rail_pillars": ("ur5e_rail_spherized_ur.urdf", "ur5e_rail_ur.srdf"),
       "rail_free": ("ur5e_rail_spherized_ur.urdf", "ur5e_rail_ur.srdf")}
G = {}


def verdict(robot, setup, q, tr, t_ready):
    """(solved at the stated tolerance, solved at zero tolerance, deepest penetration), as runner.gate_record decides them."""
    r1 = gate.check(robot, q.scene, tr, setup.limits, q.start, q.goal); ok = t_ready <= setup.budget_s
    zero_limits = set(r1["reasons"]) <= gate.LIMIT_REASONS; final = r1
    if r1["valid_tol"]:
        tol, zero = ok, bool(r1["valid"] and ok)
    else:
        s = gate.slow_down_factor(r1, tol=True)
        if s is None:
            tol = zero = False
        else:
            final = gate.check(robot, q.scene, slow_down(tr, s), setup.limits, q.start, q.goal)
            tol, zero = bool(final["valid_tol"] and ok), bool(final["valid"] and zero_limits and ok)
    return bool(tol), bool(zero), max(final["penetration_m"], final["self_penetration_m"])


def init(st, subset):
    setup = load_setup(ROOT / "src" / "planner_bench" / "sets" / st / "setup.yaml", subset); d = setup.path.parent
    rc = setup.robot_cfg
    G.update(setup=setup, queries={q.name: q for q in setup.queries},
             new=load_robot(d / NEW[st][0], d / NEW[st][1], rc.get("joints"), rc.get("fixed_joint_values")))


def job(args):
    pdir, r = args; setup = G["setup"]; q = G["queries"][r["query"]]
    tr = load_traj(Path(pdir) / r["file"])
    return (r["query"], r.get("seed", 0)) + verdict(setup.robot, setup, q, tr, r["t_ready_s"]) + verdict(G["new"], setup, q, tr, r["t_ready_s"])


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--runs", nargs="+", default=["runs", "runs/r10"]); ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--subset", default="r9"); ap.add_argument("--out", default="results/diagnostics/ur5e_spheres.json")
    a = ap.parse_args()
    out = {"what": "gate verdicts of stored trajectories on the cuRobo-derived UR5e sphere model (old) and on the one fitted to Universal Robots' meshes (new)",
           "penetration_tolerance_m": gate.PEN_TOL, "sets": {}, "planners": {}}
    T = {"trajectories": 0, "changed": 0, "changed_zero": 0, "pass_to_fail": 0, "fail_to_pass": 0}
    for st in NEW:
        init(st, a.subset); setup = G["setup"]; new = G["new"]
        hit = lambda rob, q, c: (q.scene.distance(rob.spheres(c[None])) - rob.sphere_radius).min() < 0 or rob.self_distance(c[None])[0] < 0
        bad = sorted({q.name for q in setup.queries if hit(new, q, q.start) or hit(new, q, q.goal)})
        S = out["sets"][st] = {"problems": len(setup.queries), "start_or_goal_collides_on_new": len(bad), "spheres_old": int(len(setup.robot.sphere_radius)),
                               "spheres_new": int(len(new.sphere_radius)), **{k: 0 for k in T}}
        with ProcessPoolExecutor(a.jobs, initializer=init, initargs=(st, a.subset)) as ex:
            for runs in a.runs:
                for pdir in sorted(p for p in (Path(runs) / st).glob("*") if (p / "timings.json").exists()):
                    recs = [r for r in json.loads((pdir / "timings.json").read_text()).get("records", [])
                            if r.get("returned") and (pdir / r["file"]).exists() and r["query"] in G["queries"]]
                    P = out["planners"].setdefault(pdir.name, {k: 0 for k in T})
                    for _, _, ot, oz, _, nt, nz, npen in ex.map(job, [(str(pdir), r) for r in recs], chunksize=4):
                        for d in (S, P, T):
                            d["trajectories"] += 1; d["changed"] += ot != nt; d["changed_zero"] += oz != nz
                            d["pass_to_fail"] += ot and not nt; d["fail_to_pass"] += nt and not ot
        print(st, S, flush=True)
    out["total"] = dict(T, changed_share=T["changed"] / max(1, T["trajectories"]))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True); Path(a.out).write_text(json.dumps(out, indent=1))
    print("total", out["total"])
