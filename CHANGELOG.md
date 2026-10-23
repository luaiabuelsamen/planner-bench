# Changelog

## Unreleased (2026-10-23)

- **UR5e example** (`src/planner_bench/examples/ur5e_cell/`):
  - Universal Robots' UR5e, with 67 spheres fitted to UR's meshes, in three cells with six queries.
  - Its README table and figure come from run R3 (`docs/runs.md`).
- **`scripts/spherize_urdf.py`:** fits spheres to a URDF's collision meshes.
- **`scripts/build_vamp.sh`:** builds VAMP with extra robot modules.
- **`planner-bench demo --example NAME`:** the demo leaves VAMP out, and says why, when VAMP lacks the robot's module.
- **cuRobo adapter:** new `maximum_trajectory_dt` option; the default is unchanged.
- **Figure:** a planner that solved nothing is labelled "none solved".

## Unreleased (2026-10-21)

- **GPU run.** The README figure and table now come from the GPU run (`docs/results_gpu.json`): PyRoki and cuRobo on the Jetson's GPU, with VAMP and the straight line on its CPU. The CPU-only run moved to `docs/results_cpu.json`, `docs/table_cpu.md` and `docs/figure_cpu.png`.
- **cuRobo adapter** has now been run: 5/6 on the bundled example.
- **Demo:** it now leaves PyRoki out on every machine, because PyRoki took up to 35 s per query on the GPU.
- **Runner:** a planner's `env: {PYTHONPATH: ...}` now adds to planner-bench's path instead of replacing it.
- **Install:** tested from a clean clone on the Jetson: VAMP compiles from source (463 s for the whole install), then 24 tests pass and the demo runs in 11 s.
- **Figure:** one legend below both panels, so it no longer covers the data.
- **Correction:** PyRoki's per-query time on the CPU was given as 21–75 s; the measured range is 21–76 s (75.6 s on `cage_1`).
