# STATUS — planner-bench

Goal: a general motion-planning benchmark (many planners, many measures, one results table), replacing the VAMP-against-cuRobo comparison. Four milestones, one local commit each. Local commits only: nothing is pushed.

## Milestones

| | What | State |
|---|---|---|
| M1 | Measures: path length, clearance, jerk, re-check, repeatability, cost against time, board cost, scaling | **done** (2026-11-23) |
| M2 | More planners: VAMP's others, OMPL, CHOMP, industrial PTP and LIN, cuRoboV2 | **done** (2026-11-23) |
| M3 | Plots from one script | **done** (2026-11-23) |
| M4 | README under 80 lines; history under `docs/`; proposal for the public repo | **done** (2026-11-23) |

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

## M4: done

- **README:** 78 lines: what it is, one figure, one results table, how to run it, your robot, adding a planner. Its table is written by `planner-bench report`, and `tests/test_docs.py` fails if it differs from the results files or if the README reaches 80 lines.
- **Moved under `docs/`:** the earlier results (`history.md`), the gate and its limits (`gate.md`), every run's plan and result (`runs.md`), measure definitions (`measures.md`), planner descriptions (`planners.md`), running and GPU setup (`running.md`), adding a planner, robot or problem set (`adding.md`), all generated tables and figures (`results.md`).

## Proposal for the public vamp-bench repo (not acted on)

Recommended: keep it, freeze it, and point it here.

1. **Publish planner-bench as its own repository** under that name. It is the general benchmark; nothing in it is named after one planner.
2. **Leave vamp-bench's content and history as they are.** It is a pre-registered study with a report PDF, and its URL may already be cited. Renaming it to planner-bench would attach a VAMP-against-cuRobo history and a 222-line README to the new name.
3. **Replace the top of its README with about ten lines:** what the study was (VAMP against cuRobo v1 and V2 on one Jetson), its one headline table, a link to the report PDF, and "the general benchmark is planner-bench". Move the rest of that README, unchanged, to `docs/STUDY.md`.
4. **Archive it on GitHub** (read-only) once step 3 is in, unless the two checks below call for a correction first.

Two things to check in vamp-bench before archiving (inferred from what was found here, not measured there):
- Its `bench/v2_timing.py` times VAMP's paths with the same Ruckig call that bent segments here. Its held-out set is a UR5e on a rail, whose rail joint has other limits than the arm joints, so VAMP's success there may be understated.
- Its statement that cuRobo v1's trajectories are smoother than VAMP's rests on the velocity and acceleration cuRobo reports. Its 1 ms positions were linear between knots in every run here.

Before publishing planner-bench: the owner's check that publishing is in order, noted in the previous status, and a decision on the cuRobo question below.

## Second job (started 2026-11-23 22:44): full problem sets, TrajOpt and STOMP

| | What | State |
|---|---|---|
| G1a | The five full problem sets imported (1,697 problems), subsample support, tables and figures for many sets | **done** (2026-11-23) |
| G2 | STOMP and TrajOpt built from source in Docker, adapters, tests | **done** (2026-11-23) |
| G1b | Run R9: all 23 planner entries on a pre-registered subsample of 230 problems | **done** (2026-11-24 08:38, 9 h, no crash, nothing skipped) |
| G1c | Results, tables and figures regenerated from R9 | **done** (2026-11-24) |

- **Sets:** `src/planner_bench/sets/` (`mbm_panda` 699, `mbm_ur5` 689, `rail_pillars`, `rail_free`, `ur5e_pillars` 103 each). The figure of 699 problems sometimes quoted for the five sets is the Panda set alone.
- **Subsample, not the whole:** the whole would need on the order of 60 GB and over 100 hours (inferred). R9 runs 230 problems, stratified by scene family, drawn before any planner ran (`docs/runs.md`, R9).
- **STOMP:** image `planner-bench/stomp:latest` (0.2 MB on top of `ros:humble-ros-base`). The stomp library is built from source; stomp_moveit does not exist for Humble, so its task is re-implemented on the shared collision model.
- **TrajOpt:** image `planner-bench/trajopt:latest` (21 MB on top of the base), tesseract core and trajopt 0.35.0 from source. Two entries: upstream defaults, and the settings of an upstream example.
- **A second harness bug found and fixed:** spline trajectories could end up to 1 ms early and fail the rest check; it explains all six "not at rest" failures of CHOMP on the UR5e example in the earlier results (`docs/runs.md`, second correction).
- **Not run:** the other 1,467 problems. `planner-bench bench --sets full` runs them; it needs more disk than this board has free.
- **Licence:** the UR5e sphere models of three new sets derive from cuRobo's configs (NVIDIA licence, non-commercial only): `NOTICE`. Decide before publishing.

## Third job (started 2026-11-24 08:45): the five roadmap tracks

One track per item of `docs/ROADMAP.md`, each behind the existing robot model, gate and stored trajectories (`src/planner_bench/tracks/`, `planner-bench track NAME`), each planned in `docs/runs.md` before it ran, one commit each (plus one small commit per plan, so the plan is on record before the run).

| | Track | State |
|---|---|---|
| 1 | Payload and torque feasibility (plan T1) | **done** (2026-11-24 08:57) |
| 2 | Cartesian industrial track (plan T2, two amendments) | **done** (2026-11-24 10:09) |
| 3 | Controller in the loop (plan T3, three amendments) | **done in one of two modes** (2026-11-24 12:04); it left a memory fault on the board, see below |
| 4 | Whole-cycle measures (plan T4) | **done** (16 entries 2026-11-24 14:49; the other 7 at 17:41, after the reboot) |
| 5 | Scene-error sweep (plan T5) | **done** (16 entries 2026-11-24 14:53; the other 7 at 20:06, after the reboot) |

### Track 1: payload and torque feasibility — done

- **What:** inverse dynamics (Pinocchio 4.1.0, installed in `.venv` from PyPI) on the 5,775 stored trajectories that passed the gate, at 0, 1, 3 and 5 kg at the tool. `src/planner_bench/tracks/torque.py`, 11 known-answer tests in `tests/test_torque.py`.
- **Inertias and limits are from the manufacturers' description files, not identified on a robot:** Universal Robots' `ur_description` 2.5.0 for the UR5e and UR5; Franka's `franka_description` for the Panda (values its own file calls not official). Friction and motor inertia are not modelled.
- **Result:** without a payload at least 98% of every planner's solved runs are within the torque limits. With the UR5e's rated 5 kg, the waypoint planners keep about half (VAMP RRT-Connect 86/175), the slower-moving entries most (PTP 48/48, CHOMP 96/106, cuRobo v0.7 70/81).
- **Found:** the three UR5e sets' robot files carry UR5 link masses. Harmless for planning; the torque track does not use them.
- **Limits:** Panda only at 0 and 1 kg and UR5 at 0, 1, 3 kg (gripper plus payload must be within the rating); the rail's force is not judged (no manufacturer's limit).
- **Time left for the other four (estimate made at 08:57):** track 2 about 4 to 6 hours (a C++ driver for Pilz and MoveIt's Cartesian function is the long part), track 3 about 2 hours if URSim starts, tracks 4 and 5 about 1 hour of work and 3 to 4 hours of timed runs each.

### Track 2: Cartesian industrial track — done

- **Problems:** 42 tool paths for the UR5e at a commanded tool speed (lines, arcs, blended sequences; free, beside a box, and 12 that cannot be held), generated from a fixed seed before any entry ran. `src/planner_bench/tracks/cartesian_problems.json`.
- **Entries (5):** the trapezoidal LIN baseline extended to arcs and sequences; MoveIt's Pilz planner (LIN, CIRC, blended sequence) and MoveIt's `computeCartesianPath`, both through a new C++ driver on the ROS install (`scripts/cartesian_driver`); cuRobo v0.7 with its partial-pose constraint (fixed-orientation lines only); Descartes plus TrajOpt, which did build in the existing Docker image (`scripts/descartes_driver`).
- **Measures:** path deviation (max, RMS), orientation deviation, corner round-off and overshoot, speed accuracy and fluctuation, and refused / warned / silent verdicts; 18 known-answer tests in `tests/test_cartesian.py`. They are properties of the plan, not measured robot accuracy.
- **Results:** Pilz holds every line and arc and refuses all 10 paths that cannot be held, but on 8 of 10 blended sequences its mean tool speed is 8% off in the median (−18% to +16%) without saying so. MoveIt's Cartesian function holds every path but has no tool-speed input in this MoveIt version (4 to 17 times the commanded speed). cuRobo holds a line to 0.4 mm but lets the orientation drift about 1°. Descartes plus TrajOpt follows every path exactly and refuses blocked and unreachable ones; its timing is the baseline's.
- **Corrected after the run (amendment 1 in `docs/runs.md`):** two of the four "too fast" problems were mislabelled by the generator and are withdrawn from scoring; "warned" now has to name the fault.
- **Not entered:** cuRobo V2 (no path or partial-pose input found in its planner). MoveIt's later tool-speed limit for Cartesian paths is not in the installed version.
- **Caveat:** Pilz and MoveIt return sparse waypoints; the 1 kHz stream is my quintic interpolation of them (what a joint trajectory controller does). Joint limits are judged on the planners' own waypoint values; the stream's acceleration peaks (up to 11 times the limit for Pilz, at very short steps) are reported and not judged.

### Track 3: controller in the loop — done for the streamed mode; the second mode could not be run

- **What ran:** 66 UR5e trajectories (40 from the point-to-point benchmark, 26 from the Cartesian track) streamed to Universal Robots' controller simulator, one `servoj` target per 2 ms cycle over RTDE, and the controller's own commanded stream compared with the plan. `src/planner_bench/tracks/controller.py`, `controller_link.py`, `scripts/ursim_controller.sh`, 10 known-answer tests.
- **How the simulator runs here:** only its controller container, under processor emulation (its inner images are amd64), with no PolyScope user interface: the full stack needs more disk than this job may use. No real physics. Chosen interface: RTDE servo streaming, because it gives the controller's commanded stream with the controller's own timestamps.
- **Result:** every plan that stays below 2.8 rad/s (43 trajectories: TrajOpt, PyRoki, STOMP, all Cartesian entries) is commanded as planned, 30 ms late and within 1.1 mm of its path (one exception). Of the 23 that reach 2.8 rad/s or more (VAMP, OMPL, both cuRobo versions, some CHOMP), 19 leave their path, by 90 mm in the median and up to 1.15 m, and 8 of the 10 cuRobo trajectories had not arrived a second after the plan ended. The cause is inferred, not shown: plans that sit on the joint speed limit leave the controller's servo filter no room.
- **Two STOMP trajectories ended in a protective stop** (controller code C403A0, meaning not found), after which the controller refused every move until restarted.
- **Not done:** the second mode (the same targets inside a controller program, no client in the timing loop), which would have settled whether the lag is the controller's. See the next point.
- **A fault this track left on the board, needing a reboot:** on this kernel, emulated amd64 programs run from an overlay filesystem are never released; each start of the simulator's controller left its 1.5 GB in-memory image store pinned. Ten starts: about 14 GB of memory and compressed swap are held by nothing visible, and 1.2 to 1.4 GB is available. Reproduced with a 20 MB test (`docs/runs.md`, T3 amendment 3). I stopped using the simulator when I found it. **Until the board is rebooted, GPU planners should not be started on it.**
- **Disk:** two early attempts to start the full simulator took free disk under the 8 GB floor for about a minute (6.1 GB) and for seconds (8.08 and 8.18 GB) before they were removed.

### Track 4: whole-cycle measures — done

- **What:** 18 pick-and-place cycles of five legs (approach, pick, transfer, place, return) built from existing queries of the Panda, UR5e and UR5e-on-a-rail sets; every leg planned twice in fresh processes. `src/planner_bench/tracks/cycle.py`, `tests/test_cycle.py`, `scripts/make_cycle_problems.py`.
- **Result:** OMPL RRT-Connect completes all 18 cycles, VAMP RRT-Connect 16 (it fails 3 of 90 legs). A cycle takes 10 to 14 s for the sampling planners and is almost all motion: planning is 0.3% of it for VAMP RRT-Connect. The tail is where they differ: 99th percentile of planning time 15 ms for VAMP RRT-Connect, 1.9 s for OMPL RRT-Connect, 30 s (the whole budget) for OMPL PRM and KPIECE. 15 of 16 entries return the same trajectory bit for bit when run twice; OMPL PRM does not on 5 of 85 legs.
- **The last seven entries** (VAMP FCIT*, both CHOMP entries, PyRoki, both cuRobo v0.7 entries, cuRobo V2) ran on 2026-11-24 after the board was rebooted: cuRobo V2 and VAMP FCIT* complete 17 of 18 cycles, cuRobo v0.7 9 (patched: 10), the CHOMP entries 4 and 2, PyRoki 2. cuRobo v0.7 and PyRoki do not return the same trajectory twice (27 of 76 and 6 of 44 legs identical). `docs/runs.md`, T4 and T5 completion result.
- **Caveat:** the first 16 entries ran with about 1 GB of memory available and a full swap, the last 7 with the board's memory back.

### Track 5: scene-error sweep — done

- **What:** 35 queries of the main run (Panda and UR5 in MotionBenchMaker scenes, UR5e with pillars), each planned against a scene whose every obstacle is shifted by 2, 5, 10 or 20 mm in a fixed random direction, then checked against the true scene. `src/planner_bench/tracks/scene_error.py`, `tests/test_scene_error.py`, `scripts/make_scene_error_problems.py`.
- **Result:** collisions with the true scene rise with the error: VAMP RRT-Connect 2 of 30 solved runs at 2 mm, 13 of 33 at 10 mm; OMPL RRT-Connect 6 of 32 and 15 of 34. TrajOpt with a 5 mm margin has 0 of 22 at 2 mm and 1 of 17 at 5 mm, then 7 of 20 at 10 mm: a margin protects up to about its own size. Planners collide at least two times less often than their closest-approach distances alone would suggest.
- **The last seven entries** ran on 2026-11-24 after the reboot: cuRobo v0.7, which keeps 11 mm clear, collides with the true scene in 0 of 22 solved runs at 2 and 5 mm and 5 of 21 at 20 mm; cuRobo V2, which passes 2 mm from obstacles, in 4 of 25 at 2 mm and 12 of 19 at 20 mm.
- **Limits:** translations only; no rotation, size error, missing obstacle or sensor noise.

## Fifth job (started 2026-11-24 15:49): fixes after an outside review

An outside review found the benchmark not ready to show to the planners' authors. Its nine items (0 to 8), each planned in `docs/runs.md` before anything ran (D3, G1, R10, D4, S1):

| | Item | State |
|---|---|---|
| 0 | Finish tracks 4 and 5 after the reboot | **done** (4ca1f58) |
| 1 | cuRobo v0.7: the release in the figures; what its positions imply, per output setting and window (D3) | **done** |
| 2 | One penetration rule for every planner: depth for every run, counts at 0 and at 0.1 mm (G1) | **done** |
| 3 | Statistics: five runs per problem on the CPU, three on the GPU (R10); intervals; ring rule; spreads need five | **R10 running** (started 2026-11-24 22:47; about 19 h estimated) |
| 4 | Time: planning time split from harness time (R10), OMPL's Python overhead measured (D4), one budget table, build and warm-up column, Panda re-timed on an idle board (R10) | D4, the budget table and the column **done**; the split and the re-timing come with R10 |
| 5 | Entries named for what they are; planners counted without baselines | **done** |
| 6 | Trajectory duration replaces jerk in the main figure; jerk only for self-timed entries, in the tables | **done**; no pass-through-waypoints law (below) |
| 7 | Figures: names and counts read from files; one line per family in the time figure; hollow small scene columns; arrowheads; sample and runs in every caption | **done** |
| 8 | Licence (S1), working log moved, wording, relative paths, link test, OMPL log export, CI | **done**, except the licence switch, which the rule leaves to the owner (below) |

### Decisions for the owner

- **UR5e sphere models (S1).** Spheres fitted to Universal Robots' meshes (BSD-3) change the gate's verdict on 35% of the stored UR5e trajectories (1,073 of 3,024, all from pass to fail), far above the 1% the review set. So both models are in the repository, every result still uses the cuRobo-derived one (NVIDIA, non-commercial), and the NOTICE entry stays. Options: publish with the non-commercial files and say so; refit with a smaller margin than 30 mm and test again (a new plan); or switch and re-run the three UR5e sets (about 3 hours of board time, and every UR5e number changes).
- **No common time law that passes through waypoints.** The Ruckig installed (community edition 0.19.4) computes trajectories through intermediate waypoints only by sending them to Ruckig's remote service; checking this sent one test query (one joint, numbers only) to that service. TOPP-RA is not installed, and installing it was outside this job. The main figure therefore shows duration as executed, and the docs say the sampling planners' durations are upper bounds because the harness stops at every waypoint.
- **OMPL's speed.** OMPL's times are upper bounds, about 3.4 times a compiled OMPL with the same checker (D4). A fair speed comparison with VAMP would need the OMPL entries moved to the compiled driver, which links OMPL 1.6 rather than the 2.0.1 bindings the entries use.

## Running now

R10 (`scripts/run_r10.sh`, log `runs/logs/R10.log`), from a frozen copy of the code in `.scratch/r10_code`. No container of this job is running.

## What the third job needs from the owner

- **Done since:** the board was rebooted and tracks 4 and 5 were finished for the seven entries that could not run (2026-11-24, fourth job).
- **Track 3's open question** (is the controller's lag on fast plans the controller's own, or the streaming client's) needs the second mode, which needs the simulator again; decide whether it is worth another memory leak per start, or a machine with an x86 processor.
- **The benchmark's UR5e limits:** tracks 1 and 3 both point at them. 12 rad/s² (cuRobo's value) asks for more torque than Universal Robots' description file allows once the arm carries 5 kg, and plans that sit on 180°/s were not followed by the simulated controller. Lower limits for the UR5e sets would change every UR5e number; that is a decision about the benchmark.
- **Two of the Cartesian "too fast" problems are mislabelled** and withdrawn from scoring; the generator should test the middle half of the path before the next version of that problem set.

## R9 in brief (numbers: `docs/results.md`, `docs/runs.md`)

- Solved runs over the five sets: VAMP RRT-Connect 441/460, OMPL RRT-Connect 445/460 (458/460 with the fine edge check), cuRoboV2 184/230, cuRobo v0.7 165/230, CHOMP without stochastic descent 159/230, TrajOpt with example settings 151/230, STOMP 211/460, PyRoki 62/230, TrajOpt with defaults 54/230 (the straight line's count).
- The README has no table: a separate job changed it to figures only during the run and added a test for that. The headline table is the first table of each set in `docs/results.md`, and `planner_bench.tables.readme_table` still builds the one-table summary.
- `docs/figs/` (that job's figure set) was redrawn from R9 with `scripts/figs.py`, extended to five sets and the three new entries.
- Stored trajectories: 4.0 GB in `runs/` (not committed). Free disk: 12 GB.

## Failed or blocked

- Nothing failed to build. Nothing is blocked.

## Open, for the owner

- **cuRobo v0.7's 1 ms positions** are linear between its optimisation knots, so they imply velocity steps (up to 23 times the acceleration limit over 4 ms) while the acceleration it reports is within limits. The gate uses the reported values and passes them; the positions-only re-check fails every one. Decide whether the gate should use positions only, or the adapter should ask cuRobo for another interpolation. cuRoboV2's output does not have this.
- **OMPL's times include a Python call per collision check.** A C++ harness would be needed for a fair speed comparison with VAMP.
- **The public repo:** the proposal above needs a yes or no, and the two checks in it need someone to run them in vamp-bench.

Updated: 2026-11-24 20:15
