# STATUS — planner-bench

Goal: a general motion-planning benchmark (many planners, many measures, one results table), replacing the VAMP-against-cuRobo comparison. Four milestones, one local commit each. Local commits only.

## Milestones

| | What | State |
|---|---|---|
| M1 | Measures: path length, clearance, jerk, re-check, repeatability, cost against time, board cost, scaling | **done** (2026-11-23) |
| M2 | More planners: VAMP's others, OMPL, CHOMP/TrajOpt/STOMP, industrial PTP and LIN | next |
| M3 | Plots from one script | first versions generated; to be checked and finished |
| M4 | README under 80 lines; history under `docs/`; proposal for the public repo | not started |

## M1: done

- **Module:** `src/planner_bench/metrics.py`, with 19 known-answer tests in `tests/test_metrics.py`. Definitions: `docs/measures.md`.
- **Recomputed for the planners already in the repo** (straight line, VAMP, PyRoki, cuRobo, cuRobo patched) on both problem sets: run R5 in `docs/runs.md`. It had to be a re-run: earlier runs kept no trajectories. Trajectories are now kept in `runs/` (not committed).
- **Numbers:** `results/panda_mbm.json`, `results/ur5e_cell.json`; every table in `docs/results.md` is generated from them by `planner-bench report`.
- **Not measured, and said so:**
  - Scaling with the number of joints: the two sets differ in robot and scenes as well as joints. Scaling with obstacle count is a rank correlation over three to six scenes.
  - Energy below about a factor of two: board power is the whole board, with other sessions logged in.
- **Found on the way:**
  - VAMP: 4 of 60 runs rejected for collision between waypoints (0.01 to 4.1 mm).
  - cuRobo: all gate-passing runs fail the positions-only re-check on acceleration and jerk (its 1 ms positions are linear between knots).

## Running now

Nothing.

## Failed or blocked

Nothing yet.

Updated: 2026-11-23
