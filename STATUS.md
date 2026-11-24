# STATUS — planner-bench

Goal: a general motion-planning benchmark (many planners, many measures, one results table), replacing the VAMP-against-cuRobo comparison. Four milestones, one local commit each. Local commits only: nothing is pushed.

## Milestones

| | What | State |
|---|---|---|
| M1 | Measures: path length, clearance, jerk, re-check, repeatability, cost against time, board cost, scaling | **done** (2026-11-23) |
| M2 | More planners: VAMP's others, OMPL, CHOMP, industrial PTP and LIN, cuRoboV2 | **done** (2026-11-23) |
| M3 | Plots from one script | **done** (2026-11-23) |
| M4 | README under 80 lines; history under `docs/`; proposal for the public repo | drafted, not committed as final |

## M1: done

- **Module:** `src/planner_bench/metrics.py`, with known-answer tests in `tests/test_metrics.py`. Definitions: `docs/measures.md`.
- **Numbers:** `results/panda_mbm.json`, `results/ur5e_cell.json`; every table in `docs/results.md` is generated from them by `planner-bench report`.
- **Trajectories are now kept** (`runs/`, on this machine, not committed). Earlier runs had kept none, so everything was run again.
- **Not measured, and said so:**
  - Scaling with the number of joints: the two sets differ in robot and scenes as well as joints. Scaling with obstacle count is a rank correlation over three to six scenes.
  - Energy differences below about a factor of two: board power is the whole board, with other sessions logged in.

## M2: done

- **20 planner entries** in `benchmark/planners.yaml`, described in `docs/planners.md`:
  - baselines: straight line, trapezoidal PTP, trapezoidal LIN;
  - VAMP: RRT-Connect, PRM, FCIT\*, AORRTC, RRT\*;
  - OMPL: RRT-Connect (two edge-check steps), PRM, KPIECE, RRT\*, BIT\*;
  - CHOMP from MoveIt 2 (as documented, and with stochastic descent off);
  - PyRoki; cuRobo v0.7 (as released, and patched); cuRoboV2.
- **Did not install, not attempted further:**
  - TrajOpt: no aarch64 wheel (`tesseract-robotics` has none; `trajopt` on PyPI is an empty placeholder).
  - STOMP: no Python package, and not in this ROS install.
  - CHOMP has no standalone package either; it runs through the MoveIt libraries of the ROS Humble install already on this board (`scripts/build_chomp.sh`, 25 s). It is the one entry that needs ROS.
- **Every run was written down first:** `docs/runs.md`, runs R5 to R8, with two amendments and one correction.
- **A bug in planner-bench's own timing was found and fixed** (see the correction in `docs/runs.md`): with unequal joint limits, Ruckig bent waypoint segments off the straight line, sometimes into obstacles. The twelve affected entries were run again. The same construction is in vamp-bench's `bench/v2_timing.py`; whether it changed any vamp-bench number was not checked (inferred risk, not measured).

## M3: done

- **One command, `planner-bench report`,** draws six figures into `results/figures/` from `results/*.json` (`src/planner_bench/plots.py`): success against time budget, speed against quality, planner by scene, distributions of length ratio, clearance and jerk, board cost, and cost against time for the improving planners.
- **Colour:** one colour per planner family; within a family, one marker and line style per planner, the same in every figure; every mark is also named on an axis or by a label.
- **Greyscale:** each figure is also written through a luminance conversion (`results/figures/greyscale/`), and all six were looked at in that form: every planner can still be told apart by marker, line style and label.

## Running now

Nothing.

## Failed or blocked

- TrajOpt and STOMP: see above.
- Nothing is blocked.

## Open, for Luai

- **cuRobo v0.7's 1 ms positions** are linear between its optimisation knots, so they imply velocity steps (up to 23 times the acceleration limit over 4 ms) while the acceleration it reports is within limits. The gate uses the reported values and passes them; the positions-only re-check fails every one. Decide whether the gate should use positions only, or the adapter should ask cuRobo for another interpolation. cuRoboV2's output does not have this.
- **OMPL's times include a Python call per collision check.** A C++ harness would be needed for a fair speed comparison with VAMP.
- **Six queries per set is small.** The measures and plots are ready for larger sets (the 699 MotionBenchMaker Panda problems are on this machine); running them is a matter of GPU time for PyRoki and cuRobo.

Updated: 2026-11-23
