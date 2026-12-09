# planner-bench

A benchmark for robot-arm motion planners: every planner gets the same robot model, obstacles and limits, and every trajectory goes through the same 1 kHz check. It reports success, planning time, path length, clearance, trajectory duration, repeatability and board cost for <!-- counts:start -->16 planners in 22 planner entries, beside 3 baselines that do not plan around obstacles,<!-- counts:end --> on five problem sets, and it runs on your own robot.

**Findings.** On the 200 problems with obstacles, VAMP's five sampling planners solve 85.2 to 96.3% of runs and OMPL RRT-Connect 97.3% (OMPL's other four: 39.0 to 89.0%), against 75.5% for the best optimiser, cuRobo V2, 67.5% for CHOMP (deterministic) and 56.5% for TrajOpt (example settings), a gap of 21.8 points between the best sampling planner and the best optimiser. VAMP RRT-Connect plans in a median 2.3 ms, OMPL RRT-Connect in 47.6 ms and cuRobo V2 in 967 ms. Two GPU optimisers pass mostly because the gate slows their trajectories down: cuRobo v0.7 solves 27.2% of runs as returned and 66.5% after slow-down, PyRoki 2.7% and 23.2%. TrajOpt with its default settings solves 11.5% of runs, the same share as the straight line, which plans around nothing.

**How it works.**
![Block diagram: the problem, the planners, one gate for every planner, and the measures](docs/figs/fig_system.png)

**Quality.** <!-- sample-pooled:start -->200 of 1,594 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample-pooled:end -->, pooled over the four sets with obstacles. The second column, Solved on `ur5e_rail_free` alone (18 problems; its only obstacle is the arm's mounting plane), is pooled nowhere and checks the harness rather than ranking planners: every entry drawn, and the straight-line baseline, which plans around nothing, solves 88.9% of its runs there, except cuRobo v0.7 (77.8%) and PyRoki (79.6%). The 1,697 problems in the other captions count each set's whole problem file, including the 85 of `ur5e_rail_free`'s 103 whose start or goal collides with that plane and which are never run (1,612 without them). One row per planner entry, one column per measure; the dot is the median over solved runs and the bar the middle half (on Solved, the 95% interval; the small tick is the share as returned, before the gate's slow-down). A black ring marks the best of a column only where its interval is clear of the runner-up's and the two differ by at least a stated minimum ([docs/figs/README.md](docs/figs/README.md)); time is ringed on planning time only. OMPL's times include a Python call per collision check, <!-- d4:start -->about 3.4 times a compiled OMPL's with the same collision checker (2.7 to 6.0 over the five sets; measured for RRT-Connect, inferred for the other OMPL entries)<!-- d4:end --> ([measured in docs/method/planners.md](docs/method/planners.md#ompl-cpu-through-its-python-bindings)).
![Solved, planning time, time to trajectory, path length, closest approach and trajectory duration, one row per planner entry](docs/figs/fig_quality.png)

**Cost and repeatability.** <!-- sample-pooled:start -->200 of 1,594 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample-pooled:end -->. Pooled as above. A spread needs five repeats, so entries with fewer have none.
![Time spread, path spread, strict re-check failures, build and warm-up time, peak memory and energy per plan](docs/figs/fig_cost.png)

**Which scene families each planner solves.** <!-- sample:start -->218 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample:end -->.
![Planner by scene family grid](docs/figs/fig_scenes.png)

**Solved within time.** <!-- sample:start -->218 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample:end -->. One line per family (its entry that solves most) and a band for the family's range; entries stop by different rules ([docs/method/planners.md](docs/method/planners.md)), and this figure is where those budgets are compared.
![Share of runs solved within a given time, per problem set](docs/figs/fig_time.png)

**What cuRobo's 1 ms positions imply, by output and by window.** <!-- d3:start -->Median peak acceleration implied by the 1 ms positions as returned, over every trajectory returned on the five problem sets in the current results files (each set's own limits; the gate differences acceleration over 4 ms): cuRobo v0.7 (its knots through the harness spline): 1.2 times the limit at 4 ms, 1.2 at 20 ms, 1.0 at 100 ms (447 trajectories); cuRobo v0.7, CUBIC output (diagnostic): 1.0 times the limit at 4 ms, 1.0 at 20 ms, 0.9 at 100 ms (385 trajectories); cuRobo v0.7, LINEAR_CUDA output (diagnostic): 22.1 times the limit at 4 ms, 5.0 at 20 ms, 1.0 at 100 ms (445 trajectories); cuRobo V2: 1.0 times the limit at 4 ms, 1.0 at 20 ms, 0.9 at 100 ms (501 trajectories).<!-- d3:end -->
![Peak acceleration implied by the 1 ms positions as returned against the differencing window, for cuRobo v0.7's three outputs and cuRobo V2](docs/figs/fig_recheck.png)

**Beyond point-to-point planning,** five tracks, each written down before it ran ([docs/record/runs.md](docs/record/runs.md)), with its limits in [docs/method/measures.md](docs/method/measures.md); they rest on one or two runs per problem, and each figure's caption in [docs/figs/README.md](docs/figs/README.md) says which rows were planned again and which are earlier records judged again by the current gate. The fifth, a UR controller simulator in the loop, ran under processor emulation in one of its two modes and is preliminary: tables only, in [docs/results/index.md](docs/results/index.md).

**Torque with a payload.** Share of solved runs whose joint torques stay within the manufacturer's limits with 0 to 5 kg at the tool, by inverse dynamics on stored trajectories; inertias are from description files, not identified on a robot. Torques are of the trajectory as the gate passed it, so for most entries they score the harness's time law, not the planner's.
![Share of solved runs within torque limits at four payloads, and peak torque over limit at 5 kg](docs/figs/fig_torque.png)

**Cartesian tool paths.** Lines, arcs and blended sequences at a commanded tool speed, scored on the plan (not measured accuracy); † takes no tool speed.
![Path and speed held, path deviation, corner round-off, speed error and honest refusal for five Cartesian entries](docs/figs/fig_cartesian.png)

**Whole pick-and-place cycles.** Five legs each, planned twice: the share of cycles completed, cycle time, the share of it spent planning, planning time to the 99th percentile, and whether the same cycle gives the same plan. Cycles with a leg whose start or end collides on the current robot model are left out of the share completed; the caption gives how many, and how approach legs that start where they end are counted ([docs/figs/README.md](docs/figs/README.md#track-whole-pick-and-place-cycles)).
![Cycles completed, cycle time, planning share, planning time to the 99th percentile and determinism](docs/figs/fig_cycle.png)

**Scene-error sweep.** Plans made against obstacles shifted by 2 to 20 mm, checked against the true scene: the share of solved runs that collide, beside each entry's closest approach with no error, taken from its runs in the main benchmark ([docs/figs/README.md](docs/figs/README.md#track-scene-error-sweep)).
![Share of solved runs that collide with the true scene at four error sizes, and closest approach without error](docs/figs/fig_scene_error.png)

- **Problem sets:** Panda and UR5 in seven MotionBenchMaker scenes, and a UR5e on a rail with pillars, on a rail with only its mounting plane (18 problems), and fixed with pillars. The figures are for a pre-registered stratified subsample (drawn and written down in [docs/record/runs.md](docs/record/runs.md) on 2026-11-24, before any planner ran on it, except `ur5e_rail_free`'s 18, all its problems still valid once its mounting plane was added (chosen on 2026-12-06); five runs per problem since 2026-11-25), on a Jetson Orin NX 16 GB; the whole does not fit the board's disk and time.
- **A run** is one query planned once. "Solved" passed the 1 kHz gate within 30 s (judged on positions, at rest at both ends, jerk only where a published limit exists), with penetrations of at most 0.1 mm accepted for every planner alike (the tables also give the count at zero tolerance: [docs/method/gate.md](docs/method/gate.md)). A trajectory that fails only on velocity, acceleration or jerk is first played uniformly slower, by up to 10 times, and judged again; if it then passes it counts as solved. Of the entries drawn, only cuRobo v0.7 and PyRoki change, and by much (pooled, as returned against after slow-down): cuRobo v0.7 27.2% against 66.5%, PyRoki 2.7% against 23.2%; each set's share as returned is in its Success table (e.g. [docs/results/panda_mbm.md](docs/results/panda_mbm.md#success)). The other measures are medians over that planner's own solved runs, so a planner that solves only the easy queries looks short and quick.
- **Read with care:** OMPL's times are upper bounds (the quality caption above). Time to trajectory includes the harness's own Python time-parameterisation; planning time does not. "STOMP\*" is the STOMP library's optimiser with MoveIt's task re-implemented here ([docs/method/planners.md](docs/method/planners.md)).

Every number and figure is generated from `results/*.json`. All tables and figures: [docs/results/index.md](docs/results/index.md). What each measure means: [docs/method/measures.md](docs/method/measures.md). What is planned next and why: [docs/ROADMAP.md](docs/ROADMAP.md).

## Run it

```bash
pip install -e ".[vamp,ompl]"     # VAMP has no aarch64 wheel: about 8 minutes to compile on a Jetson
planner-bench demo                # the Panda set with the planners installed here; writes planner_bench_out/
planner-bench bench --planners vamp,ompl-rrtconnect,ptp --seeds 5   # the two six-query examples
planner-bench bench --sets full --subset r9 --seeds 5              # what the figures show (GPU entries: 3 runs, set in benchmark/planners.yaml)
planner-bench track cartesian     # a track: torque, cartesian, controller, cycle or scene-error
planner-bench report              # docs/results/ and results/figures/, from results/*.json
```

The GPU planners (cuRobo, PyRoki) and CHOMP need their own environments, STOMP and TrajOpt run in Docker images built from source, and each track has its own needs: [docs/method/running.md](docs/method/running.md).

## Your robot

```bash
planner-bench check my_setup.yaml           # load everything, report the model and any colliding start or goal
planner-bench run my_setup.yaml --seeds 5   # plan, gate, measure; writes a table, a figure and results.json
```

A setup file names the robot (a URDF whose collision geometry is spheres), its limits, the scenes, the queries and the planners. The format, a complete example and how to make spheres from meshes are in [docs/method/adding.md](docs/method/adding.md).

## Add a planner

Write one class with a `plan(query)` method that returns a 1 kHz trajectory, register it, and list it in `benchmark/planners.yaml`: [docs/method/adding.md](docs/method/adding.md) has the template. The existing entries are described in [docs/method/planners.md](docs/method/planners.md).

## More

- [docs/method/gate.md](docs/method/gate.md): what the 1 kHz gate checks, and what the benchmark does not do. [docs/results/limitations.md](docs/results/limitations.md): known limitations and open decisions.
- [docs/record/runs.md](docs/record/runs.md): every run, written down before it was run. [docs/record/history.md](docs/record/history.md): the earlier results.
- [docs/method/curobo_newton_fix.md](docs/method/curobo_newton_fix.md): the cuRobo optimiser fix behind the "patched" rows of the tables (every figure shows cuRobo v0.7 as released, except the Cartesian one, where only the patched build ran and is labelled so).
- The method (one gate, time to an executable trajectory) comes from [vamp-bench](https://github.com/luaiabuelsamen/vamp-bench).

MIT, except bundled models: the Panda and UR5 sets come from VAMP (Apache 2.0; most of the Panda's spheres equal a cuRobo v0.7 config's, an open question); the UR5e files are Universal Robots' description (BSD-3-Clause) with collision spheres fitted to its meshes by foam, and Universal Robots' self-collision pairs (Apache 2.0). Where every model file comes from: [docs/LICENSES.md](docs/LICENSES.md) and `NOTICE`.
