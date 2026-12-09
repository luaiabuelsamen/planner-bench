# Changelog

## 0.8.1 (2026-12-09): layout and README, no number changed

- **README:** opens with a findings paragraph; every number in it is quoted from a committed table and linked to it. "Solved" now states the gate's uniform slow-down and its effect on cuRobo v0.7 and PyRoki; process history moved to the docs.
- **Pooled values:** `scripts/figures/figs.py` writes the Solved shares and planning times the quality figure plots into a table in docs/figs/README.md (tested against the figure).
- **System figure:** the gate states the rest-to-rest rule.
- **Version:** pyproject.toml, CITATION.cff and the package agree on 0.8.1.

The repository is reorganised so that a reader can find their way without the history. Every table, figure and
results file was regenerated after each step and compared with the previous release: identical, except for file paths
and problem-set names written inside them; every figure is pixel-identical. Old paths are mapped at the top of
[docs/record/runs.md](docs/record/runs.md).

- **Problem-set names, robot first:** `mbm_panda` -> `panda_mbm`, `mbm_ur5` -> `ur5_mbm`, `rail_pillars` ->
  `ur5e_rail_pillars`, `rail_free` -> `ur5e_rail_free`; the six-query Panda example `panda_mbm` -> `panda_6`. In
  src/, results/ (examples now under `results/examples/`), the identifiers inside the results JSON, planners.yaml, the
  tests and the docs. The old names still work as `bench --sets` aliases and `demo --example panda_mbm` gives `panda_6`.
  **One change of meaning:** `bench --sets panda_mbm` now runs the full Panda set, not the example.
- **docs/:** `docs/results/` replaces docs/results.md, one page per problem set and track plus an index
  (`planner-bench report --doc` takes a directory; a `.md` path still writes one file); `docs/method/` (gate, measures,
  planners, adding, running and two set-up notes); `docs/record/` (runs.md with a header and the path map above the
  unedited log, decisions.md, history.md, the v0.1/v0.2 outputs in `early/`, the fourth and fifth reviews, and a
  glossary of run codes). LIMITATIONS.md -> docs/results/limitations.md. The README and docs/results/ say what each run
  code stands for (`planner_bench/glossary.py`); the results files keep the codes as stored.
- **scripts/:** grouped into build/, sets/, run/, rejudge/, figures/, diagnostics/ and history/ (scripts that only
  reproduce a past step). `run/plan.sh` is the former run_r11.sh with flags added (proved to issue the same commands
  for the R12 and R13 invocations); `run/merge.py` is merge_r13.py; `rejudge/rejudge.py` is regate_g4.py;
  `run/torque_from_runs.py` is torque_t8.py.
- **src/:** `planners/industrial.py`, `line.py` -> `industrial_planner.py`, `line_planner.py`; the Cartesian,
  controller, cycle and scene-error tracks are packages (`tracks/cartesian/{planners,worker,curobo,descartes}.py`,
  `tracks/controller/link.py`, `tracks/<track>/problems/<set>/`). Diagnostics files renamed by what they are
  (`g4_rejudge.json` -> `rejudge_current_rule.json`, `g3_rejudge.json` -> `rejudge_rest_to_rest_rule.json`, `g2_*` ->
  `rejudge_position_rule*`, `ur5e_base_s3*` -> `ur5e_base_spheres_effect*`, `ur5e_spheres_s2` -> `ur5e_spheres_foam_effect`).
- **tests:** `test_new_planners.py` -> `test_adapters.py`; paths and set names in tests follow the moves; the
  docs tests read docs/results/ page by page, and the preliminary-track test compares the page's wording of a quoted
  sentence (run codes in words). No assertion is weakened; the same 227 tests run.
- **runs/** (not in git) is grouped as `runs/planning/<date>/`, `runs/tracks/<track>/`, `runs/diagnostics/<name>/` and
  `runs/superseded/`, with `runs/MANIFEST.json` and `runs/main/<set>/<entry>` links; docs/method/running.md says which
  outputs need it.

## 0.8.0 (unreleased, local; fourth review of 2026-12-06)

- **Gate rule G4 (docs/runs.md, "Fourth review").** On the Panda (where jerk is judged) the end-acceleration tolerance
  is a quarter of the limit, as on the UR robots (G3 raised it above the Panda's acceleration limits), read at 1 ms by
  a difference exact for a cubic last 2 ms ending at rest; jerk is judged as libfranka differences positions, at 1 ms;
  a knot-timed trajectory is slowed by scaling its knot times. The harness spline keeps a joint within its position
  limits where the planner's knots are (a bounded C2 piecewise quintic for that joint only). Tests changed openly:
  - `tests/test_gate.py::test_jerk_is_not_pass_fail_where_no_published_limit_exists` asserted that the judged and the
    reported jerk readings are equal; under G4 the judged one is at 1 ms and the reported one at 2 ms, so it now
    asserts both exceed the limit and the 1 ms reading is at least the 2 ms one.
  - `test_too_fast_fails_on_limits_and_slow_down_fixes_it` slows the trajectory as the gate now does where jerk is
    judged (from its knots) before checking it.
  - New: a clamped stop at 0.69 of the acceleration limit fails on the Panda (real limits); the rest tolerance is the
    same fraction on every robot; the Panda's Ruckig stops pass; the Panda's jerk is libfranka's 1 ms difference; a
    trapezoid fails jerk on the Panda; the monotone slope bound; the spline stays within limits its knots respect and is
    unchanged otherwise; a knot-timed slow-down is the same spline played slower.
- **`rail_free` gets its mounting plane** (owner's decision): 6 of the 91 problems it put in collision were recovered
  by IK for the same tool poses, 85 dropped; the set has 18 problems, all run (subsample `r13`).
- **Figures:** the pooled figures pool the four sets with obstacles; `rail_free` is shown on its own.
- **R13 and T8 run** (resumed after a board restart; runs wait while the load is above 2 or the GPU is busy). No v0.5
  record is left in the cycle or scene-error tracks; every UR track record not planned again is marked `G3, identical
  under G4`.
- **Cycle track, T8 amendment 1:** a leg whose start equals its goal (each Panda cycle's approach) is left out of its
  cycle for every entry (`tracks/cycle.py`: `no_motion_legs`, `legs_no_motion` in `cycle.json`). New tests:
  `test_a_leg_that_is_no_motion_leaves_the_cycle`, `test_the_panda_cycle_approach_legs_are_the_only_legs_without_motion`.
- **Captions:** the carried rows' re-judge count is over the run each row rests on (1,607 trajectories, 0 changes);
  the UR5's R10 rows are named as carried under G3; the Cartesian caption reads G4.

## 0.7.0 (unreleased, local; third review of 2026-12-01)

- **Item 1, one rest-to-rest rule (gate rule G3, docs/runs.md).** The gate judges every trajectory with its first and
  last positions held for 20 ms before and after, and requires rest at both ends (velocity under 0.01 rad/s,
  acceleration under a quarter of the limit, read at the first and last sample). The harness's spline for timed knots
  is now a quintic that starts and ends at zero velocity and acceleration (it was a clamped cubic, which stopped with
  up to the acceleration limit left). Trajectories the harness times now carry the planner's waypoints or knots.
  Tests changed openly with it:
  - `tests/test_gate.py::test_an_end_still_moving_is_not_at_rest_but_a_clamped_stop_is` encoded the finding (it
    accepted the clamped stop). Replaced by `test_a_clamped_spline_with_end_acceleration_fails_rest` and
    `test_an_end_still_moving_is_not_at_rest`; new: a trajectory starting in motion fails, padding sees a velocity
    step at either end, the harness spline starts and ends at rest, a Ruckig stop at the Panda's jerk limits passes.
  - `test_too_fast_fails_on_limits_and_slow_down_fixes_it` now allows the end-acceleration reasons beside the limits
    in its first verdict, and is marked as an expected failure in this commit only: the one-shot slow-down factor
    (item 2) does not fix it once padding sees the ends.
  - `tests/test_new_planners.py::test_ptp_is_synchronised_and_within_velocity_and_acceleration`: the trapezoid now also
    fails on its start and end acceleration.
  - `tests/test_cartesian.py::test_baseline_holds_a_free_line_and_warns_when_it_slows`: the Cartesian baseline's
    slowed trapezoid stops with acceleration left; its outcome is "silent", not "warned".
- **Item 2, slow-down search and jerk (G3).** The one-shot slow-down factor (which assumed jerk falls as 1/s³; for an
  acceleration step at a fixed sampling step it falls as 1/s²) is replaced by a bisection for the smallest factor in
  [1, 10] that passes the judged limits, recorded per run with its number of trials. Jerk is pass/fail only where a
  published limit exists (the Panda, Franka's libfranka limits); on the UR5 and UR5e (500 rad/s³, unsourced) it is
  reported, not judged (`limits.jerk_judged: false` in their setups). Tests: the expected-failure mark of item 1 is
  removed (the search fixes that trajectory); new: a trapezoid passes with enough slow-down where the old factor does
  not, a run needing more than the cap fails with "slow-down cap", jerk is not pass/fail on the UR setups and is on the
  Panda's, a clamped stop fails rest on a robot without a jerk limit. `test_ptp_is_synchronised...` keeps its check
  that the old factor fails and adds that the search passes. `test_baseline_holds_a_free_line...` (Cartesian): on the
  UR5e the baseline's trapezoid starts and stops with more than a quarter of the acceleration limit, so its free line is
  no longer "held" (changed openly; the trapezoid is what the baseline is).
- **Item 7a, short trajectories (G3).** A trajectory with fewer than 7 samples (the span of the rest differences) fails
  "too short"; `gate.position_derivatives` raises on input too short to difference (it returned zeros, so such a
  trajectory was judged as if at rest). Padding makes every trajectory of 7 or more samples long enough to difference
  in full. The torque track differences the padded positions too. Test fixture changed openly: the resting trajectory
  of the penetration tests (`tests/test_gate.py::_resting`) had 5 samples and now has 50; new tests for the rejection.
- **Item 7b, the added self-collision pair.** Forearm against wrist 2 is skipped on the evidence of dense sampling:
  the closest approach found on Universal Robots' meshes is 8.2 mm. The documents, the SRDF reason and the scripts no
  longer say it was "checked exhaustively" or "proven" (the entry below said "proven never to touch"; it was not a proof).
- **Item 7c, the UR5e base (S3).** The base carries 6 spheres covering it above its mounting flange, none below the
  mounting plane; the base against the upper arm is not checked (their meshes come within 0.02 mm at the shoulder).
  VAMP's UR5e modules are regenerated with Cricket and VAMP is rebuilt without network (`scripts/build_vamp_offline.sh`;
  identical plans to the previous build on 32 trajectories before the change). A mounting plane for `rail_free` was
  measured and not added (91 of its 103 problems start or end below the plane). Tests changed openly:
  `tests/test_ur5e_model.py` said the base carries no spheres and allowed only proven-never extra pairs; it now
  requires the base spheres and allows exactly the base/upper-arm pair with its measurement. New: no base sphere
  reaches below the mounting plane. `tests/test_cli.py::test_ur5e_example_loads` counts 36 spheres, not 30. `scripts/ur5e_never_pairs.py` covers the base link and has a `--sample-only` mode.
- **Item 7d, the colliding `rail_pillars` problems.** All 40 problems whose start or goal collided on the current
  UR5e model were recovered by IK for the same tool poses on the current model (`scripts/recover_rail_pillars_ik.py`);
  the originals are kept beside them in `problems.json`. Subsample `r12` (`scripts/make_r12_subset.py`) is R9's `r9`
  whole again: 30 + 30 + 30 UR5e problems, 9 of them recovered.
- **Item 7e, carried rows.** On the Panda and UR5 sets, the entries not planned again keep R10's records, marked
  `carried` (`scripts/merge_r12.py`); fig_quality's caption and each results table name them and give what G3 did to
  their stored trajectories (from `results/diagnostics/g3_rejudge.json`). The 12 rad/s² sensitivity table says it was
  judged under decision 2's rule and not run again.
- **Item 7f, SphereTree.** docs/LICENSES.md records that the UR5e arm spheres were computed with foam running
  SphereTree, whose notice permits use for educational, research and non-profit purposes, as an open question for a
  lawyer (not resolved).
- **R12 and T7 (items 1, 3, 4, 7c, 7d planned again).** cuRobo v0.7's main row (its own knots through the harness
  spline) solves 232 of 270 UR5e, 201 of 210 Panda and 39 of 210 UR5 runs; CUBIC solves none (diagnostic). Every
  track record with a figure is under G3 or carried and marked: in the cycle track cuRobo v0.7 completes 8 of 14 cycles
  (4 of 18 before). The 4 `rail_pillars` cycles with a colliding leg end now leave the table's denominator as well as
  the figure's (`tracks.cycle.summarize`). T7 was cut by a power loss and resumed as registered, with the tracks' disk
  floor at 8 GB for the resumption (docs/runs.md, "T7 resumption").
- **Test changed openly:** `tests/test_cycle.py::test_cycles_are_closed_loops_of_five_legs_with_free_endpoints`
  compared the cycles' pick and place legs with the bundled `rail_pillars` queries, some of which item 7d recomputed
  by IK. It now compares them with the configurations the cycles were built from (`original_start`/`original_goal`,
  kept beside the recomputed ones). Nothing else in it changed. The four tests the review asked for (trapezoid passes
  with enough slow-down, clamped spline fails rest, starting in motion fails, jerk not pass/fail on UR robots) were
  already added with items 1 and 2.
- **Figures:** fig_recheck's labels moved beside the line ends (they overlapped); captions of the quality, torque,
  cycle and scene-error figures and the track tables name the current time law (quintic) and the runs they rest on;
  docs/LIMITATIONS.md gives the subsample as 230 problems again (R12 restored the 9 recovered problems).

## Unreleased (2026-11-26, local; the four open decisions; runs S2, D5, R11, R11s, G2, T6)

The owner settled the four decisions that were open in docs/LIMITATIONS.md; each is in docs/decisions.md with its
sources, and was committed on its own before anything was run on it.

- **UR5e collision model replaced (decision 1).** The UR5e files are now made only from Universal Robots' description
  (BSD-3-Clause) and foam (MIT, used as a tool): 30 spheres that cover UR's collision meshes (no point more than 1 mm
  outside; largest gap 0.33 mm), reaching past them by 10 to 20 mm on average per link, and Universal Robots' own
  self-collision pairs plus one pair proven never to touch (`scripts/make_ur5e_spheres.py`, `scripts/ur5e_never_pairs.py`).
  VAMP's UR5e modules are regenerated from them. The cuRobo-derived files, the NVIDIA licence file and the cuRobo
  source quoted in a document are gone, and a test keeps NVIDIA's licence header out of tracked files; the git history
  still has them. docs/LICENSES.md gives the source and licence of every model file. Problems whose start or goal
  collides on the new model are listed and left out (subsample `r11`).
- **Every planner judged on its positions (decision 2).** The gate differences the 1 kHz positions at 2 ms for every
  planner and never uses reported derivatives. cuRobo v0.7's main row outputs CUBIC; LINEAR_CUDA is the new row
  "cuRobo v0.7, default output". QUINTIC raises in v0.7.7 (D5).
- **UR5e limits (decision 3):** 180°/s, 5 rad/s² (Universal Robots' MoveIt configuration), 500 rad/s³ (no published
  source); 12 rad/s² as a sensitivity run in docs/results.md.
- **Controller track (decision 4):** stays preliminary; how to run it on x86 is in docs/running.md, and a GitHub Actions
  workflow runs it on manual dispatch only.
- **Results, UR5e (R11; docs/runs.md).** On the new model, gate and limits, the sampling planners solve 94 to 100% of
  the UR5e runs (93 to 100% before), cuRobo V2 99% (99%), PyRoki 69% (64%), CHOMP, STOMP and TrajOpt within two points
  of before; trajectories take longer at 5 rad/s² (VAMP RRT-Connect's median 3.7 s against 2.6 s). **Every cuRobo v0.7
  row solves nothing** (87% before, judged then on the acceleration cuRobo reports): its CUBIC output ends still moving,
  and its default output's positions imply many times the acceleration limit. The PTP baseline drops from 53% to 0: its
  trapezoid's jerk, judged on positions, is not fixed by a slow-down.
- **Panda and UR5 (G2):** the entries timed by the harness keep R10's records (on R10's kept tenth the position rule
  changes none of their verdicts, after amendment 1); cuRobo v0.7 drops from 201 and 49 of 210 to 0 on both sets;
  cuRobo V2 unchanged. Amendment 1: the rest condition uses a third-order difference, so that a jerk-limited stop reads
  as at rest.
- **The model change itself (S2):** on the stored UR5e trajectories planned on the old model, 22% of the verdicts change,
  all from pass to fail, mostly near obstacles; none on the obstacle-free set.
- **Tracks (T6):** at 5 rad/s² 99 to 100% of UR5e trajectories stay within Universal Robots' torque limits with 5 kg
  (49 to 66% before, at 12 rad/s²); fewer UR5e cycles complete, mostly because 14 of `rail_pillars`' 30 legs collide on
  the new model; cuRobo v0.7 holds no Cartesian path.
- **Open:** VAMP's Panda spheres equal a cuRobo v0.7 config's in 51 of 59 spheres (a replacement trial makes 687 of 699
  Panda problems collide); the UR5's 12 rad/s² has no source; the git history must be dropped before a public release.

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
