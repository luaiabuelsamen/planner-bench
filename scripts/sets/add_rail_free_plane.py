"""Fourth review, item A (docs/record/runs.md, "Fourth review"): the mounting plane in `ur5e_rail_free`, and new starts and goals by
IK for the problems it puts in collision.

    python scripts/sets/add_rail_free_plane.py [--jobs 6] [--write]

The obstacle is `ur5e_rail_pillars`' floor, the same box in the same place (top 40 mm below the arm's mounting plane; S3
measured it there), added to the scene of every `ur5e_rail_free` problem. For every problem whose start or goal then
collides (obstacles or checked sphere pairs, zero tolerance), each colliding end is recomputed by the procedure of item
7d (scripts/sets/recover_rail_pillars_ik.py: the tool0 pose of the original configuration; damped least squares on all 7
joints within their limits from the original and 60 random configurations, seed 0; a solution must reach the pose
within 0.01 mm and 1e-4 rad and be free at zero tolerance; the one closest to the original is taken). A problem is
recovered if every colliding end is; one that is not is listed in `collide_on_model` (left out of every subsample).
The random generator is seeded per problem (seed 0 plus the problem's index in the file), so the result does not
depend on the order the problems are solved in.

Without --write: prints and writes results/diagnostics/rail_free_plane_ik.json only. With --write: also writes the
plane into every scene of sets/ur5e_rail_free/problems.json, the recovered problems' new ends (originals kept as
`original_start` / `original_goal`, `recomputed_by_ik`), and the problems not recovered into `collide_on_model`.
"""
import argparse
import importlib.util
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench.config import load_setup  # noqa: E402

SET = ROOT / "src/planner_bench/sets/ur5e_rail_free"; PILLARS = ROOT / "src/planner_bench/sets/ur5e_rail_pillars"
_spec = importlib.util.spec_from_file_location("recover_ik", ROOT / "scripts/sets/recover_rail_pillars_ik.py")
IK = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(IK)


def floor_box():
    q = json.loads((PILLARS / "problems.json").read_text())["queries"][0]
    (box,) = [b for b in q["scene"]["box"] if b["name"] == "floor"]
    return box


def with_plane(P, box):
    P = json.loads(json.dumps(P))
    for q in P["queries"]:
        sc = q.setdefault("scene", {}); sc.setdefault("box", [])
        if not any(b.get("name") == "mounting_plane" for b in sc["box"]):
            sc["box"].append(dict(box, name="mounting_plane"))
    return P


def candidate_setup(P, tmp):
    """The set's setup with the plane, from a scratch copy of the set's folder (nothing in the package is changed)."""
    import shutil
    d = Path(tmp) / "ur5e_rail_free"; shutil.copytree(SET, d, dirs_exist_ok=True)
    (d / "problems.json").write_text(json.dumps(P))
    return load_setup(d / "setup.yaml")


def work(args):
    tmp, name, idx = args
    setup = load_setup(Path(tmp) / "ur5e_rail_free/setup.yaml"); rob = setup.robot
    q = {x.name: x for x in setup.queries}[name]; rng = np.random.default_rng(IK.SEED + idx); rec = {}
    for end, x in (("start", q.start), ("goal", q.goal)):
        if IK.free(rob, q.scene, x):
            continue
        tool_z = float(rob.link_pose(x[None], IK.LINK)[0][2, 3])
        sol, k = IK.solve(rob, q.scene, x, rng)
        rec[end] = {"solutions_free": k, "q": None if sol is None else sol.tolist(), "tool0_z_m": tool_z,
                    "largest_joint_change_rad": None if sol is None else float(np.abs(sol - x).max())}
    rec["recovered"] = all(v["q"] is not None for v in rec.values())
    return name, rec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--write", action="store_true"); ap.add_argument("--jobs", type=int, default=6)
    a = ap.parse_args()
    import tempfile
    P0 = json.loads((SET / "problems.json").read_text()); box = floor_box(); P = with_plane(P0, box)
    with tempfile.TemporaryDirectory() as tmp:
        setup = candidate_setup(P, tmp); rob = setup.robot
        names = [q.name for q in setup.queries]
        bad = [n for n, q in zip(names, setup.queries) if not (IK.free(rob, q.scene, q.start) and IK.free(rob, q.scene, q.goal))]
        print(f"plane {box}: {len(bad)} of {len(names)} problems have a start or goal in collision", flush=True)
        idx = {q["name"]: i for i, q in enumerate(P["queries"])}
        with ProcessPoolExecutor(a.jobs) as ex:
            res = dict(ex.map(work, [(tmp, n, idx[n]) for n in bad]))
    out = {"rule": __doc__.split("\n\n")[1].replace("\n", " "), "plane": box, "problems_in_set": len(names), "in_collision": bad,
           "problems": res, "recovered": [n for n in bad if res[n]["recovered"]], "not_recovered": [n for n in bad if not res[n]["recovered"]]}
    subs = json.loads((SET / "subsets.json").read_text())
    r9 = subs["r9"]["queries"]
    out["r9"] = {"in_collision": [n for n in r9 if n in bad], "recovered": [n for n in r9 if n in out["recovered"]],
                 "not_recovered": [n for n in r9 if n in out["not_recovered"]]}
    for n in bad:
        r = res[n]
        print(n, {e: (v["solutions_free"], round(v["tool0_z_m"], 3), None if v["q"] is None else round(v["largest_joint_change_rad"], 2))
                  for e, v in r.items() if e != "recovered"}, "recovered" if r["recovered"] else "NOT recovered")
    print(f"recovered {len(out['recovered'])} of {len(bad)}; not recovered {len(out['not_recovered'])}; "
          f"in r9: {len(out['r9']['in_collision'])} collide, {len(out['r9']['recovered'])} recovered, {len(out['r9']['not_recovered'])} dropped")
    (ROOT / "results/diagnostics/rail_free_plane_ik.json").write_text(json.dumps(out, indent=1))
    if a.write:
        raw = {q["name"]: q for q in P["queries"]}
        for n in out["recovered"]:
            r = raw[n]; r["recomputed_by_ik"] = [e for e in ("start", "goal") if e in res[n]]
            for e in r["recomputed_by_ik"]:
                r[f"original_{e}"] = r[e]; r[e] = res[n][e]["q"]
        P["mounting_plane"] = {"obstacle": "mounting_plane", "as": "ur5e_rail_pillars' floor (fourth review, item A; docs/record/runs.md)"}
        P["collide_on_model"] = {"model": "UR5e model of the third review, with the mounting plane (fourth review, item A)",
                                 "rule": "start or goal enters an obstacle or a checked sphere pair at all (zero tolerance), after the IK recovery",
                                 "queries": {n: "mounting plane; no collision-free IK solution for the same tool pose" for n in out["not_recovered"]},
                                 "recovered_by_ik": out["recovered"]}
        (SET / "problems.json").write_text(json.dumps(P))
        drop = set(out["not_recovered"])
        subs["r13"] = {"rule": "every problem of ur5e_rail_free left with the mounting plane (fourth review, item A; docs/record/runs.md, R13): problems "
                               "whose start or goal collides with it take ends recomputed by IK for the same tool poses; those with no "
                               "collision-free IK solution are dropped. The set keeps too few problems for a subsample, so all are run; "
                               "r9's that remain are among them", "queries": [q["name"] for q in P["queries"] if q["name"] not in drop],
                       "recovered_by_ik": out["r9"]["recovered"], "dropped": out["r9"]["not_recovered"]}
        (SET / "subsets.json").write_text(json.dumps(subs, indent=1))
        load_setup(SET / "setup.yaml", "r13")
        print("written", SET / "problems.json", "and subsample r13:", len(subs["r13"]["queries"]), "of r9's", len(r9))


if __name__ == "__main__":
    main()
