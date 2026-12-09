"""Item 7d of the third review (docs/record/runs.md, R12): new start and goal configurations, by IK on the current UR5e model,
for the `ur5e_rail_pillars` problems whose start or goal collides on it, for the same tool poses.

    python scripts/sets/recover_rail_pillars_ik.py [--write]

The set's problems came from vamp-bench, whose starts and goals were computed by IK against the replaced sphere model;
on the current model 40 of the 103 collide (S2; all on the floor obstacle, none in self-collision). For each such
problem and each colliding end (start, goal), the task pose is the tool0 pose of the original configuration (the
kinematics are unchanged: decisions.md, 1). IK: damped least squares on all 7 joints (rail and arm) within their
limits (scipy.optimize.least_squares, position error in m and orientation error as a rotation vector in rad, equally
weighted), from the original configuration and from RESTARTS random configurations (seed 0). A solution counts if it
reaches the pose within POS_TOL and ORI_TOL and is free at zero tolerance (obstacles and checked sphere pairs), the
rule every start and goal must meet. Of those, the one closest to the original configuration (largest joint change)
is taken. An end that does not collide is left as it is. A problem is recovered if every colliding end is.

Without --write: prints and writes results/diagnostics/rail_pillars_ik.json only. With --write: also replaces the
recovered problems' start and goal in sets/ur5e_rail_pillars/problems.json, keeping the originals beside them
(`original_start`, `original_goal`, `recomputed_by_ik`), and lists them in `collide_on_model.recovered_by_ik`.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench.config import load_setup  # noqa: E402

SET = ROOT / "src/planner_bench/sets/ur5e_rail_pillars"
LINK, POS_TOL, ORI_TOL, RESTARTS, SEED = "tool0", 1e-5, 1e-4, 60, 0


def free(rob, scene, q):
    c = np.asarray(q, float)[None]
    o = bool(scene.shapes) and float((scene.distance(rob.spheres(c)) - rob.sphere_radius).min()) < 0
    return not o and float(rob.self_distance(c)[0]) >= 0


def solve(rob, scene, q0, rng):
    T = rob.link_pose(q0[None], LINK)[0]; p, R = T[:3, 3], T[:3, :3]
    lo, hi = rob.lower, rob.upper

    def res(q):
        Tq = rob.link_pose(q[None], LINK)[0]
        return np.r_[Tq[:3, 3] - p, Rotation.from_matrix(R.T @ Tq[:3, :3]).as_rotvec()]
    starts = [q0] + [rng.uniform(lo, hi) for _ in range(RESTARTS)]
    found = []
    for s in starts:
        r = least_squares(res, np.clip(s, lo, hi), bounds=(lo, hi), xtol=1e-12, ftol=1e-12, gtol=1e-12, max_nfev=400)
        e = res(r.x)
        if np.linalg.norm(e[:3]) <= POS_TOL and np.linalg.norm(e[3:]) <= ORI_TOL and free(rob, scene, r.x):
            found.append(r.x)
    if not found:
        return None, 0
    best = min(found, key=lambda x: float(np.abs(x - q0).max()))
    return best, len(found)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--from-json", help="take the solutions of an earlier run's results/diagnostics/rail_pillars_ik.json, check "
                    "each again on the current model (pose and collision), and write those that still hold")
    a = ap.parse_args()
    setup = load_setup(SET / "setup.yaml"); rob = setup.robot
    P = json.loads((SET / "problems.json").read_text())
    bad = P["collide_on_model"]["queries"]; bad = dict(bad) if isinstance(bad, (dict, list)) else {}
    names = list(bad) if isinstance(P["collide_on_model"]["queries"], dict) else [k for k, _ in P["collide_on_model"]["queries"]]
    rng = np.random.default_rng(SEED); out = {"rule": __doc__.split("\n\n")[2].replace("\n", " "), "problems": {}}
    byname = {q.name: q for q in setup.queries}; raw = {q["name"]: q for q in P["queries"]}
    prev = json.loads(Path(a.from_json).read_text())["problems"] if a.from_json else None
    for n in names:
        q = byname[n]; rec = {}
        for end, x in (("start", q.start), ("goal", q.goal)):
            if free(rob, q.scene, x):
                continue
            if prev is not None:                      # re-check an earlier solution on the model as it is now
                p = (prev.get(n) or {}).get(end) or {}
                sol, k = (np.asarray(p["q"]), p["solutions_free"]) if p.get("q") else (None, 0)
                if sol is not None:
                    T0, T1 = rob.link_pose(x[None], LINK)[0], rob.link_pose(sol[None], LINK)[0]
                    ok = (np.linalg.norm(T0[:3, 3] - T1[:3, 3]) <= POS_TOL and np.linalg.norm(Rotation.from_matrix(T0[:3, :3].T @ T1[:3, :3]).as_rotvec()) <= ORI_TOL
                          and free(rob, q.scene, sol) and np.all(sol >= rob.lower) and np.all(sol <= rob.upper))
                    sol = sol if ok else None
            else:
                sol, k = solve(rob, q.scene, x, rng)
            rec[end] = {"solutions_free": k, "q": None if sol is None else sol.tolist(),
                        "largest_joint_change_rad": None if sol is None else float(np.abs(sol - x).max())}
        rec["recovered"] = all(v["q"] is not None for v in rec.values())
        out["problems"][n] = rec
        print(n, {e: (v["solutions_free"], None if v["q"] is None else round(v["largest_joint_change_rad"], 3)) for e, v in rec.items() if e != "recovered"},
              "recovered" if rec["recovered"] else "not recovered", flush=True)
    rec_names = [n for n, r in out["problems"].items() if r["recovered"]]
    out["recovered"] = rec_names; out["not_recovered"] = [n for n in names if n not in rec_names]
    print(f"recovered {len(rec_names)} of {len(names)}")
    (ROOT / "results/diagnostics/rail_pillars_ik.json").write_text(json.dumps(out, indent=1))
    if a.write:
        for n in rec_names:
            r = raw[n]; r["recomputed_by_ik"] = [e for e in ("start", "goal") if e in out["problems"][n]]
            for e in r["recomputed_by_ik"]:
                r[f"original_{e}"] = r[e]; r[e] = out["problems"][n][e]["q"]
        P["collide_on_model"]["recovered_by_ik"] = rec_names
        c = P["collide_on_model"]["queries"]
        if isinstance(c, dict):
            P["collide_on_model"]["queries"] = {k: v for k, v in c.items() if k not in rec_names}
        else:
            P["collide_on_model"]["queries"] = [x for x in c if x[0] not in rec_names]
        (SET / "problems.json").write_text(json.dumps(P))


if __name__ == "__main__":
    main()
