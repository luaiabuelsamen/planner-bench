# Changelog

## Unreleased (2026-11-25, local; after a second outside review)

- **The controller-in-the-loop track is preliminary.** It ran under processor emulation, in one of its two registered modes, and the cause of its largest deviations is inferred. Its figure is removed from the README and the gallery; its tables stay in `docs/results.md` under a "preliminary" heading that says why (`tracks.PRELIMINARY`). Corrected: the fast plans that leave their path do so by 217 mm in the median over those 19; the 90 mm given before was the median over all 23 fast plans.
- **Cycle track re-timed** (run T4b): the 16 entries timed in T4 on a board with about 1 GB of memory and a full swap ran again on the idle board, so all 23 entries are timed in the same board state. Medians moved by −6% to +2%; cycles completed did not change (`scripts/run_t4b.sh`).
- **The ring rule, tightened.** A ring now also needs the best and the runner-up to differ by at least a minimum meaningful difference stated per column (`docs/figs/README.md`, generated with the figures). Time is ringed on planning time only, never on time to trajectory, cycle time or planning share, which include the harness's time. Entries whose five repeats returned the same path every time (read from the results) are never ringed for a spread. The torque columns lose their rings: how a trajectory was timed sets its torque, and who timed it differs.
- **Budget table corrected from the data.** `docs/planners.md` said VAMP FCIT\*, AORRTC and RRT\* run 10,000 iterations and OMPL BIT\* 1 s, always. In the results AORRTC and BIT\* stop early on exactly the runs whose straight line passes the gate; FCIT\* always draws its 10,000 samples (10 batches, which is why it reports 10 iterations), VAMP RRT\* and OMPL RRT\* always run to their cap. The table now has a column counting this, and the flags are computed from the results (`tables.effort`), not set by hand. An entry that reached its cap in more than half its runs (now five: FCIT\*, AORRTC, VAMP RRT\*, OMPL RRT\* and BIT\*) is never ringed for time spread.
- **cuRobo builds named in every figure.** The Cartesian track ran only the patched cuRobo v0.7 build; its figure row and its tables now say "patched", read from `benchmark/cartesian.yaml`. Every other figure plots the release. (The controller figure, which also showed the patched build, is gone: item above.)
- **Figure fixes.** Where a dot is cut at the axis, its arrowhead is drawn outside the dot (it was hidden under it: LIN and Descartes speed error in the Cartesian figure). The "within the limit" shading of the re-check figure now covers the whole region, bands included. `results/figures/distributions.png` shows jerk only for the entries that time their own trajectory, as `docs/measures.md` says.
- **Captions say what is scored.** The torque track and the (preliminary) controller section score trajectories as the gate passed them: for VAMP, OMPL, CHOMP, STOMP and TrajOpt that is the harness's time law, not the planner's. The captions in the README, the gallery and `docs/results.md` now say so, and that cuRobo is judged on the acceleration it reports (the controller is sent positions only).
- **Housekeeping.** The working log `docs/dev/STATUS.md` is replaced by `docs/LIMITATIONS.md`, a reader's list of known limitations and open decisions. `docs/results.md` says that only every tenth problem's trajectories of the main run were kept, and why. `docs/ROADMAP.md`'s "Today" covers the five tracks. `CITATION.cff` carries the package version. One CI workflow (`tests.yml`, now also running the demo). Licence: the cuRobo-derived UR5e sphere models ship in the package; `pyproject.toml`'s licence field, `NOTICE` and the README now say they are under NVIDIA's non-commercial licence, not MIT. Nothing is excluded yet; the decision is open (`docs/LIMITATIONS.md`).

## 0.5.0 (2026-11-25, local; runs D3, G1, R10, D4, S1)

Changes made after an outside review of the results. Plans and results of each run: `docs/runs.md`.

- **One penetration rule.** Every run carries its penetration depth and two verdicts: with penetrations of at most 0.1 mm accepted (the arms' pose repeatability; what the figures show) and at zero tolerance. Tables give both.
- **Five runs per problem** for the CPU entries and three for the GPU entries on the same 230 problems. Trajectories are measured and deleted (`bench --drop-trajectories --keep-every 10`); every tenth problem's are kept.
- **Intervals.** `src/planner_bench/stats.py`: Wilson intervals on runs and a bootstrap over problems for shares, a bootstrap over problems for medians. Tables give n and the 95% interval; the Solved column draws it.
- **The ring** in a figure marks a best value only where its interval is clear of the runner-up's, and never an entry that runs to a fixed time or iteration count for its time spread. Spread measures need five repeats.
- **Time, split.** Planning time (the planner's own work) and harness time (time-parameterisation and rescaling in Python) are separate columns; build and warm-up time is a column of the cost figure. Every entry's stopping rule is in one table in `docs/planners.md`.
- **OMPL's Python call per collision check, measured** against a compiled driver on the same checker (`scripts/ompl_driver`, `scripts/ompl_overhead.py`).
- **cuRobo v0.7.** The figures show the release; the patched build is in the tables. What its 1 ms positions imply is reported per output interpolation and per differencing window (`scripts/curobo_interpolation.py`).
- **Entries named for what they are** (`about:` in `benchmark/planners.yaml`, `src/planner_bench/entries.py`): CHOMP and "CHOMP, deterministic"; "STOMP (library optimiser, task re-implemented)", STOMP\* in figures; baselines are not counted as planners.
- **Trajectory duration replaces jerk** in the main figure; jerk stays in the tables for the entries that time their own trajectory.
- **Figures** (`scripts/figs.py`, `scripts/fig_system.py`): names and counts come from the planners file and the result files; one labelled line per family in the time figure; hollow dots for scene families with fewer than five problems; arrowheads where a bar is cut at the axis; the gallery `docs/figs/README.md` is generated.
- **UR5e sphere models fitted to Universal Robots' meshes** (`scripts/make_ur5e_set_spheres.py`, BSD-3-Clause) are included beside the cuRobo-derived ones; they are not used yet (`docs/runs.md`, S1).
- **Repository hygiene:** result files carry no machine paths (`scripts/relative_paths.py`); tests for that, for links and for counts (`tests/test_public.py`); a CI workflow for the tests that need no GPU, ROS or Docker; the working log moved to `docs/dev/STATUS.md`.

## 0.4.0 (2026-11-24, local; runs T1 to T5)

Five tracks beyond point-to-point planning, the order of `docs/ROADMAP.md`. Each lives in `src/planner_bench/tracks/`, runs with `planner-bench track NAME`, writes `results/tracks/NAME.json`, and has a section at the end of `docs/results.md` and a figure in `docs/figs/`.

- **`torque`:** joint torques by inverse dynamics (Pinocchio) on the stored trajectories at 0, 1, 3 and 5 kg at the tool, against the manufacturers' torque limits. Rigid-body models from the manufacturers' description files in `src/planner_bench/dynamics_models/` (`scripts/make_dynamics_models.py`).
- **`cartesian`:** tool paths (lines, arcs, blended waypoint sequences) at a commanded tool speed; 42 problems for the UR5e. Entries: the LIN baseline extended to arcs and sequences, MoveIt's Pilz planner and `computeCartesianPath` (`scripts/cartesian_driver`, `scripts/build_cartesian.sh`), cuRobo v0.7 with a line constraint, Descartes plus TrajOpt in Docker (`scripts/descartes_driver`, `scripts/build_descartes.sh`). Entries are listed in `benchmark/cartesian.yaml`.
- **`controller`:** UR5e trajectories sent to Universal Robots' controller simulator over RTDE and compared with the controller's own commanded stream (`scripts/ursim_controller.sh`).
- **`cycle`:** pick-and-place cycles of five legs built from existing queries: whole-cycle time, 95th and 99th percentile of planning time, determinism over two passes.
- **`scene-error`:** plans made against a scene whose obstacles are shifted by 2 to 20 mm, checked against the true scene.
- **`planner-bench export-ompl`:** results as OMPL benchmark logs, readable by OMPL's `ompl_benchmark_statistics.py` (the database Planner Arena loads).
- **`planner-bench import-mbm`:** a MotionBenchMaker problem set in the form VAMP ships it (`problems.pkl`) as a setup directory.
- **Figures:** `scripts/figs.py` draws one figure per track in the existing style; its row figure now takes other row sets.
- **Found on the way:** the UR5e robot files of the three UR5e sets carry the UR5's link masses (kinematics unaffected; the torque track uses Universal Robots' own values).

## 0.3.0 (2026-11-24, local; run R9)

- **Full problem sets** (`src/planner_bench/sets/`): the five sets vamp-bench ran, imported unchanged by `scripts/import_vamp_bench_sets.py`: Panda and UR5 MotionBenchMaker (699 and 689 problems), and a UR5e on a rail with pillars, on a rail without obstacles, and fixed with pillars (103 each). `planner-bench bench --sets full`. The two six-query examples stay as the quick demo (`--sets demo`, the default).
- **Setup format:** `problems: problems.json` holds many queries, each with its own scene and a `family` it is reported under. `subsets.json` holds named, pre-registered subsamples (`scripts/make_subsample.py`, `--subset`). Results record the subsample and the size of the whole set.
- **Planners: STOMP and TrajOpt,** each built from source in a Docker image on the board and driven like CHOMP (`scripts/build_stomp.sh`, `scripts/build_trajopt.sh`, `docs/planners.md`). Both check the shared sphere model exactly.
- **Fixed: spline trajectories could end up to 1 ms early and fail the gate's rest check** (`spline_through`; CHOMP, PyRoki). The duration is now a whole number of milliseconds. `docs/runs.md`, second correction of 2026-11-23.
- **VAMP build** (`scripts/build_vamp.sh`) now includes VAMP's UR5 and the modules of every bundled robot.
- **`bench`:** `--sets demo|full|all`, `--subset`, `--no-collect`, `--jobs` (measure several planners at once, after planning). `scripts/run_full.sh` is the full run as it was done.
- **Tables and figures** cover any number of sets: the README table and the figures are about the full sets; the examples' figures go to `results/figures/demo/`. `tradeoff.png` pools the sets; `tradeoff_by_set.png` is new.
- **Licence note:** the UR5e sphere models of three of the new sets derive from cuRobo's robot configs and are for non-commercial use only (`NOTICE`).

## 0.2.0 (2026-11-23, local; runs R5–R8)

- **Fixed: waypoint paths could leave the straight line when timed.** `ruckig_through` called Ruckig on all joints with phase synchronisation. With unequal joint limits (the Panda) Ruckig silently falls back to time synchronisation, and segments bent by up to 0.06 rad, sometimes into obstacles the planner had avoided. Each segment is now timed along the line itself. Every waypoint-planner entry was run again (R8). The same construction is in vamp-bench's `bench/v2_timing.py`; its results were not re-examined here.
- **Measures** (`metrics.py`, `docs/measures.md`): path length (joint and tool), length over the best known, clearance, jerk as executed and under one common time law, a positions-only re-check between the 1 kHz samples, repeatability over seeds, cost against time for improving planners, peak memory, warm-up and energy per plan, and what the problem sets allow on scaling. Known-answer tests for each.
- **Planners:** VAMP's PRM, FCIT\*, AORRTC and RRT\*; OMPL RRT-Connect, PRM, KPIECE, RRT\* and BIT\* through its Python bindings; CHOMP from MoveIt 2 through a C++ driver; trapezoidal PTP and LIN baselines; cuRoboV2. `docs/planners.md`.
- **Seeds:** every query is planned several times (`--seeds`); results count runs.
- **`planner-bench bench`** runs `benchmark/planners.yaml` on the bundled problem sets and keeps the 1 kHz trajectories in `runs/`; **`planner-bench report`** writes every table (`docs/results.md`, the README's table) and figure (`results/figures/`) from `results/*.json`.
- **Peak memory** is read from `VmHWM`; `ru_maxrss` starts at the parent's peak on Linux.
- **VAMP's Halton skip** (its seed) moved out of the timed plan.
- **README** cut to under 80 lines; the earlier results and the gate's description moved to `docs/history.md` and `docs/gate.md`.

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
