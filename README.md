# planner-bench

A benchmark for robot-arm motion planners: every planner gets the same robot model, obstacles and limits, and every trajectory goes through the same 1 kHz check. It reports success, planning time, path length, clearance, trajectory duration, repeatability and board cost for <!-- counts:start -->16 planners in 22 planner entries, beside 3 baselines that do not plan around obstacles,<!-- counts:end --> on five problem sets, and it runs on your own robot.

**How it works.**
![Block diagram: the problem, the planners, one gate for every planner, and the measures](docs/figs/fig_system.png)

**Quality.** <!-- sample:start -->218 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample:end -->. Pooled over the four sets with obstacles; `ur5e_rail_free`, whose only obstacle is the arm's mounting plane, has its own Solved column and is pooled nowhere, because its easy problems would lift the optimisers' share. One row per planner entry, one column per measure; the dot is the median over solved runs and the bar the middle half (on Solved, the 95% interval). A black ring marks the best of a column only where its interval is clear of the runner-up's and the two differ by at least a stated minimum ([docs/figs/README.md](docs/figs/README.md)); time is ringed on planning time only.
![Solved, planning time, time to trajectory, path length, closest approach and trajectory duration, one row per planner entry](docs/figs/fig_quality.png)

**Cost and repeatability.** <!-- sample:start -->218 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample:end -->. Pooled as above. A spread needs five repeats, so entries with fewer have none.
![Time spread, path spread, strict re-check failures, build and warm-up time, peak memory and energy per plan](docs/figs/fig_cost.png)

**Which scene families each planner solves.** <!-- sample:start -->218 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample:end -->.
![Planner by scene family grid](docs/figs/fig_scenes.png)

**Solved within time.** <!-- sample:start -->218 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample:end -->. One line per family (its entry that solves most) and a band for the family's range; entries stop by different rules ([docs/method/planners.md](docs/method/planners.md)), and this figure is where those budgets are compared.
![Share of runs solved within a given time, per problem set](docs/figs/fig_time.png)

**What cuRobo's 1 ms positions imply, by output and by window.** <!-- d3:start -->Median peak acceleration implied by the 1 ms positions as returned, over every trajectory returned on the five problem sets in the current results files (each set's own limits; the gate differences acceleration over 4 ms): cuRobo v0.7 (its knots through the harness spline): 1.2 times the limit at 4 ms, 1.2 at 20 ms, 1.0 at 100 ms (447 trajectories); cuRobo v0.7, CUBIC output (diagnostic): 1.0 times the limit at 4 ms, 1.0 at 20 ms, 0.9 at 100 ms (385 trajectories); cuRobo v0.7, LINEAR_CUDA output (diagnostic): 22.1 times the limit at 4 ms, 5.0 at 20 ms, 1.0 at 100 ms (445 trajectories); cuRobo V2: 1.0 times the limit at 4 ms, 1.0 at 20 ms, 0.9 at 100 ms (501 trajectories).<!-- d3:end -->
![Peak acceleration implied by the 1 ms positions as returned against the differencing window, for cuRobo v0.7's three outputs and cuRobo V2](docs/figs/fig_recheck.png)

**Beyond point-to-point planning,** five tracks, each with its plan in [docs/record/runs.md](docs/record/runs.md) (the first run of each track) and its limits in [docs/method/measures.md](docs/method/measures.md); they rest on one or two runs per problem. The fifth, a UR controller simulator in the loop, ran under processor emulation in one of its two modes and is preliminary: tables only, in [docs/results/index.md](docs/results/index.md).

**Torque with a payload.** Share of solved runs within the manufacturer's torque limits, by inverse dynamics on stored trajectories: solved runs of the latest run that planned the entry (the planning run of 2026-12-06 or the planning run of 2026-12-02), otherwise the earlier run's stored Panda and UR5 trajectories (1 or 2 runs per problem) judged again under the current gate rule; rows from the planning run of 2026-12-02 are under the rest-to-rest rule, which the current rule judges identically on the UR robots and carries on the Panda (captions say which); inertias are from description files, not identified on a robot. Torques are of the trajectory as the gate passed it, so for most entries they score the harness's time law, not the planner's.
![Share of solved runs within torque limits at four payloads, and peak torque over limit at 5 kg](docs/figs/fig_torque.png)

**Cartesian tool paths.** Lines, arcs and blended sequences at a commanded tool speed, scored on the plan (not measured accuracy); † takes no tool speed.
![Path and speed held, path deviation, corner round-off, speed error and honest refusal for five Cartesian entries](docs/figs/fig_cartesian.png)

**Whole pick-and-place cycles.** Five legs each, planned twice; the Panda's planned again under the current gate rule, the UR5e's are records judged under the rest-to-rest rule, which the current rule judges identically there, except CHOMP deterministic, planned again; the Panda's approach legs, which start where they end, count as passed when the entry answered them and as failed when the planner failed them with its own error ([docs/record/runs.md](docs/record/runs.md), the tracks' re-run under the current rule and its registered amendment, revised); cycles a leg of which starts or ends in collision on the current model are left out of the share completed, and the caption says how many ([docs/figs/README.md](docs/figs/README.md); [docs/record/runs.md](docs/record/runs.md), the tracks' re-run under the rest-to-rest rule).
![Cycles completed, cycle time, planning share, planning time to the 99th percentile and determinism](docs/figs/fig_cycle.png)

**Scene-error sweep.** Plans made against obstacles shifted by 2 to 20 mm, checked against the true scene; rows planned again under the current gate rule or records judged under the rest-to-rest rule, which the current rule judges identically, as the caption lists; the closest-approach-with-no-error column uses main-benchmark records, some carried from earlier runs, as the caption lists ([docs/record/runs.md](docs/record/runs.md), the tracks' re-run under the current rule).
![Share of solved runs that collide with the true scene at four error sizes, and closest approach without error](docs/figs/fig_scene_error.png)

- **Problem sets:** Panda and UR5 in seven MotionBenchMaker scenes, and a UR5e on a rail with pillars, on a rail with only its mounting plane (18 problems), and fixed with pillars. The figures are for a pre-registered stratified subsample ([docs/record/runs.md](docs/record/runs.md), the full run of 2026-11-24 and the five-repeat run of 2026-11-25), on a Jetson Orin NX 16 GB; the whole does not fit the board's disk and time.
- **A run** is one query planned once. "Solved" passed the 1 kHz gate within 30 s (judged on positions, at rest at both ends, jerk only where a published limit exists), with penetrations of at most 0.1 mm accepted for every planner alike (the tables also give the count at zero tolerance: [docs/method/gate.md](docs/method/gate.md)). The other measures are medians over that planner's own solved runs, so a planner that solves only the easy queries looks short and quick.
- **Read with care:** OMPL's times include a Python call per collision check and are upper bounds, <!-- d4:start -->about 3.4 times a compiled OMPL's with the same collision checker (2.7 to 6.0 over the five sets; measured for RRT-Connect, inferred for the other OMPL entries)<!-- d4:end -->. Time to trajectory includes the harness's own Python time-parameterisation; planning time does not. "STOMP\*" is the STOMP library's optimiser with MoveIt's task re-implemented here ([docs/method/planners.md](docs/method/planners.md)).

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
