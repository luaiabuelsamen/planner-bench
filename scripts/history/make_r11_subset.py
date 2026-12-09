"""Problems of the UR5e sets that the UR5e model of 2026-11-26 rules out, and the subsample r11 (docs/runs.md, S2, R11).

    python scripts/history/make_r11_subset.py

For each of the three UR5e sets: every problem whose start or goal collides on the set's model, judged at zero tolerance
(an obstacle or a checked sphere pair entered at all, as tests/test_sets.py has always required of every start and goal), is listed in the set's
problems.json under `collide_on_model`, with the reason (obstacle, self, both); the queries themselves are unchanged.
subsets.json gets `r11`: the pre-registered subsample r9, in its order, without those problems. Nothing is drawn anew.
Also prints the six-query UR5e example's state (its queries are not changed either).
"""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench.config import load_setup  # noqa: E402

MODEL = "UR5e model of 2026-11-26 (scripts/sets/make_ur5e_spheres.py)"


def collides(rob, q, c):
    o = bool(q.scene.shapes) and float((q.scene.distance(rob.spheres(c[None])) - rob.sphere_radius).min()) < 0
    s = float(rob.self_distance(c[None])[0]) < 0
    return o, s


for st in ("rail_pillars", "rail_free", "ur5e_pillars"):
    d = ROOT / "src/planner_bench/sets" / st
    setup = load_setup(d / "setup.yaml"); rob = setup.robot
    bad = {}
    for q in setup.queries:
        o, s = (a or b for a, b in zip(collides(rob, q, q.start), collides(rob, q, q.goal)))
        if o or s:
            bad[q.name] = "both" if o and s else ("obstacle" if o else "self")
    p = json.loads((d / "problems.json").read_text())
    p["collide_on_model"] = {"model": MODEL, "rule": "start or goal enters an obstacle or a checked sphere pair at all (zero tolerance)",
                             "queries": bad}
    (d / "problems.json").write_text(json.dumps(p))
    subs = json.loads((d / "subsets.json").read_text())
    r9 = subs["r9"]["queries"]
    subs["r11"] = {"queries": [n for n in r9 if n not in bad],
                   "rule": f"r9 without the problems whose start or goal collides on the {MODEL} (problems.json, collide_on_model); "
                            "scripts/history/make_r11_subset.py; nothing drawn anew"}
    (d / "subsets.json").write_text(json.dumps(subs, indent=1))
    why = {k: sum(v == k for v in bad.values()) for k in ("obstacle", "self", "both")}
    print(f"{st}: {len(bad)} of {len(setup.queries)} problems ruled out {why}; r11 keeps {len(subs['r11']['queries'])} of {len(r9)}")
ex = load_setup(ROOT / "src/planner_bench/examples/ur5e_cell/setup.yaml")
print("ur5e_cell example:", {q.name: [collides(ex.robot, q, q.start), collides(ex.robot, q, q.goal)] for q in ex.queries})

# The cycle track's UR5e legs (src/planner_bench/tracks/cycle/<set>/problems.json) were generated with every start and
# goal at least 5 mm clear of the scene on the replaced model. Legs that are less clear on the new one are listed
# (`below_clearance_on_model`, with their clearance in metres); no leg is changed or removed (docs/runs.md, T6).
sys.path.insert(0, str(ROOT / "src"))
from planner_bench.tracks import cycle  # noqa: E402
for st in ("rail_pillars", "ur5e_pillars"):
    setup = load_setup(cycle.setup_path(st)); rob = setup.robot
    f = cycle.HERE / st / "problems.json"; p = json.loads(f.read_text())
    low = {}
    for q in setup.queries:
        c = min(float((q.scene.distance(rob.spheres(x[None])) - rob.sphere_radius).min()) for x in (q.start, q.goal))
        if c < 0.005:
            low[q.name] = round(c, 6)
    p["below_clearance_on_model"] = {"model": MODEL, "rule": "start or goal less than 5 mm clear of the scene (the generator's rule)", "queries": low}
    f.write_text(json.dumps(p))
    print(f"cycle {st}: {len(low)} of {len(setup.queries)} legs below 5 mm on the new model; colliding: {sum(v < 0 for v in low.values())}")
