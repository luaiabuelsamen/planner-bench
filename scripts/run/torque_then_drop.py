"""After one planner has been measured on one set (bench --collect-only, trajectories still on disk): compute the
torque track's records for it from its trajectories, then delete them except every KEEP-th problem's, and mark the
measurement as the durable record of the run (as `bench --drop-trajectories` does). docs/record/runs.md, R11.

    python scripts/run/torque_then_drop.py SET PLANNER RUNS_DIR RESULTS_DIR SUBSET KEEP

Torque needs a dynamics model of the set's robot (src/planner_bench/dynamics_models/); for sets without one, only the
deletion is done.
"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from planner_bench.config import load_setup  # noqa: E402
from planner_bench.paths import results_file  # noqa: E402

st, planner, runs, results, subset, keep = sys.argv[1:7]
keep = int(keep)
root = Path(__file__).resolve().parents[2] / "src/planner_bench"
setup_path = root / "sets" / st / "setup.yaml"
if not setup_path.exists():
    setup_path = root / "examples" / st / "setup.yaml"
setup = load_setup(setup_path, subset if subset != "-" else None)
pdir = Path(runs) / st / planner
res = json.loads(results_file(results, st).read_text())["planners"][planner]
n_torque = None
try:
    from planner_bench.tracks import torque
    torque.build(setup.robot, setup.robot_cfg)                      # raises if the robot has no dynamics model
    n_torque = len(torque.store(setup_path, subset if subset != "-" else None, pdir, res))
except Exception as e:                                               # no model: say so, delete anyway
    print(f"torque not computed for {st} {planner}: {type(e).__name__}: {str(e)[:200]}")
names = [q.name for q in setup.queries]
kept = set(names[::keep]) if keep else set()
gone = 0
for r in json.loads((pdir / "timings.json").read_text()).get("records", []):
    if r.get("file") and r["query"] not in kept and (pdir / r["file"]).exists():
        (pdir / r["file"]).unlink(); gone += 1
g = pdir / "gated.json"
c = json.loads(g.read_text()); c.update(durable=True, kept_every=keep); g.write_text(json.dumps(c, default=float))
print(f"{st} {planner}: torque records {n_torque}; {gone} trajectories deleted; kept every {keep}th problem's")
