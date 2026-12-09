"""S3 (docs/runs.md, third review item 7c): what the UR5e base spheres and rail_free's mounting plane change.

    python scripts/history/regate_s3.py --new DIR [--jobs 6] [--out results/diagnostics/ur5e_base_s3.json]

DIR is a copy of src/planner_bench with the candidate model (scripts/sets/add_ur5e_base_spheres.py --out, and the mounting
plane in sets/rail_free/problems.json). Nothing is planned. Counted:
  - problems of the three UR5e sets, the UR5e example and the UR5e cycle and scene-error sets whose start or goal
    collides at zero tolerance on the current model and on the candidate (obstacle, self, both);
  - Universal Robots' named configurations (tests/test_ur5e_model.py) on the candidate: self-collision free or not;
  - every stored UR5e trajectory of R11's kept tenth and the UR5e example, judged under G3 (gate.judge, tolerance) on
    both models: verdict changes per set and entry, with reasons.
"""
import argparse
import json
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench import gate  # noqa: E402
from planner_bench.config import load_setup  # noqa: E402
from planner_bench.runner import load_traj  # noqa: E402

PKG = ROOT / "src/planner_bench"
SETUPS = {"rail_pillars": "sets/rail_pillars/setup.yaml", "rail_free": "sets/rail_free/setup.yaml", "ur5e_pillars": "sets/ur5e_pillars/setup.yaml",
          "ur5e_cell": "examples/ur5e_cell/setup.yaml", "cycle/ur5e_pillars": "tracks/cycle/ur5e_pillars/setup.yaml",
          "cycle/rail_pillars": "tracks/cycle/rail_pillars/setup.yaml", "scene_error/ur5e_pillars": "tracks/scene_error/ur5e_pillars/setup.yaml"}


def ends(setup):
    rob = setup.robot; out = {}
    for q in setup.queries:
        o = s = False
        for c in (q.start, q.goal):
            o |= bool(q.scene.shapes) and float((q.scene.distance(rob.spheres(c[None])) - rob.sphere_radius).min()) < 0
            s |= float(rob.self_distance(c[None])[0]) < 0
        if o or s:
            out[q.name] = "both" if o and s else ("obstacle" if o else "self")
    return out


def job(a):
    st, pdir, new = a
    sub = None if st == "ur5e_cell" else "r11"
    cur, cand = load_setup(PKG / SETUPS[st], sub), load_setup(Path(new) / SETUPS[st], sub)
    qc, qn = {q.name: q for q in cur.queries}, {q.name: q for q in cand.queries}
    meta = json.loads((Path(pdir) / "timings.json").read_text())
    out = {"set": st, "entry": Path(pdir).name, "files": 0, "pass_current": 0, "pass_candidate": 0, "changes": [], "reasons": Counter()}
    for r in meta.get("records", []):
        if not r.get("returned") or not (Path(pdir) / r["file"]).exists():
            continue
        tr = load_traj(Path(pdir) / r["file"]); out["files"] += 1; v = []
        for s, Q in ((cur, qc[r["query"]]), (cand, qn[r["query"]])):
            r1, r2, _, t = gate.judge(s.robot, Q.scene, tr, s.limits, Q.start, Q.goal, tol=True)
            f = r2 or r1; v.append((bool(f["valid_tol"] and r["t_ready_s"] + t <= s.budget_s), f["reasons_tol"]))
        out["pass_current"] += v[0][0]; out["pass_candidate"] += v[1][0]
        if v[0][0] != v[1][0]:
            out["changes"].append({"query": r["query"], "seed": r.get("seed", 0), "current": v[0][0], "candidate": v[1][0], "reasons": v[1][1]})
            out["reasons"].update(v[1][1] or ["passes"])
    out["reasons"] = dict(out["reasons"])
    return out


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--new", required=True); ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--out", default=str(ROOT / "results/diagnostics/ur5e_base_s3.json")); a = ap.parse_args()
    res = {"problems": {}, "named_configurations": {}, "trajectories": []}
    for st, rel in SETUPS.items():
        c, n = ends(load_setup(PKG / rel)), ends(load_setup(Path(a.new) / rel))
        res["problems"][st] = {"current": c, "candidate": n, "newly_blocked": sorted(set(n) - set(c)), "freed": sorted(set(c) - set(n))}
        print(f"{st:26s} blocked: current {len(c):3d}, candidate {len(n):3d}; newly {sorted(set(n) - set(c))}")
    sys.path.insert(0, str(ROOT / "tests"))
    from test_ur5e_model import UR_CONFIGS as NAMED  # noqa: E402
    cand = load_setup(Path(a.new) / SETUPS["ur5e_pillars"]).robot
    import numpy as np
    for k, q in NAMED.items():
        d = float(cand.self_distance(np.asarray(q, float)[None])[0]); res["named_configurations"][k] = d
        print(f"named {k:20s} self distance {d * 1e3:7.1f} mm")
    jobs = [(st, str(p), a.new) for st in ("rail_pillars", "rail_free", "ur5e_pillars", "ur5e_cell")
            for p in sorted((ROOT / "runs/r11" / st).glob("*/timings.json")) for p in [p.parent] if any(p.glob("*.npz"))]
    with ProcessPoolExecutor(a.jobs) as ex:
        res["trajectories"] = list(ex.map(job, jobs))
    for r in res["trajectories"]:
        if r["changes"]:
            print(f"{r['set']:12s} {r['entry']:22s} files {r['files']:3d} pass {r['pass_current']:3d} -> {r['pass_candidate']:3d} {r['reasons']}")
    print("files", sum(r["files"] for r in res["trajectories"]), "changes", sum(len(r["changes"]) for r in res["trajectories"]))
    Path(a.out).write_text(json.dumps(res, indent=1, default=float))


if __name__ == "__main__":
    main()
