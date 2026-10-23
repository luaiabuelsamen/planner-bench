# Changelog

## Unreleased (2026-10-23, R4)

- **UR5e example v0.2.** Each goal joint takes the value nearest the start's among its whole-turn equivalents. Start and goal poses are unchanged from v0.1, and `shelf_mid_to_side` now has a solution. `setup.yaml` carries `version`, and `results.json` records it as `setup_version`.
- **`tests/test_solvable.py`.**
  - Every bundled query must be solved by a long VAMP RRT-Connect run.
  - No UR5e query may need its shoulder lift to cross the band where the upper arm hits the mount.
- **Planner aliases:** `name: {planner: ADAPTER, label: ...}` runs an adapter under another name, for example stock and patched cuRobo in one table.
- **README UR5e table and figure** now come from run R4: example v0.2, including patched cuRobo. R3 (v0.1) stays in `docs/results_ur5e.json`.
- **Planner colours** changed to a set validated across all pairs, including for colour-vision deficiencies. VAMP's blue and cuRobo's purple were hard to tell apart under deuteranopia.

## Unreleased (2026-10-23, later)

- **Correction: the cuRobo adapter gave cuRobo sphere obstacles that its PRIMITIVE checker silently ignores** (that checker loads cuboids only).
  - Spheres are now passed as their bounding boxes, as cylinders already were.
  - Only the UR5e `pillars` scenes contain a sphere (the lamp), and R3's cuRobo returned no trajectory there, so no published result changes.
  - Found when a fixed cuRobo's trajectory went 47 mm into the lamp, and the gate flagged it.
- **Correction:** the README said the cause of cuRobo's UR5e failures had not been found. It is a cuRobo v0.7 optimizer bug, documented with a fix in `docs/curobo_newton_fix.md`.
- **Correction:** the README said it was not known whether `shelf_mid_to_side` has a solution. It has none; the README gives the argument.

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
