# planner-bench

A benchmark for robot-arm motion planners: every planner gets the same robot model, obstacles and limits, and every trajectory goes through the same 1 kHz check. It reports success, planning time, path length, clearance, trajectory duration, repeatability and board cost for <!-- counts:start -->16 planners in 22 planner entries, beside 3 baselines that do not plan around obstacles,<!-- counts:end --> on five problem sets, and it runs on your own robot. Every problem set has its own page in [docs/results/](docs/results/index.md).

**Findings.** We find that the sampling-based planners are both the fastest and the most reliable on these problems. Over the four problem sets with obstacles, VAMP RRT-Connect solves 96.3% of runs with a median planning time of 2.26 ms and OMPL RRT-Connect 97.3% in 47.6 ms, against 75.5% in 967 ms for the best optimiser, cuRobo V2 ([pooled values](docs/figs/README.md#pooled-values-four-sets-with-obstacles)). Most of the difference lies in whether a trajectory can be executed, which benchmarks that count collision-free paths do not test. As returned, cuRobo v0.7's trajectories pass the 1 kHz check in 27.2% of runs and 66.5% only after they are slowed down, PyRoki's in 2.7% and 23.2%, and TrajOpt solves 11.5% with its default settings and 56.5% with its example settings. The check judges commanded positions the way an arm controller does, at 1 ms and as libfranka differences them on the Panda ([gate](docs/method/gate.md)), so the share as returned is the closer estimate of what would run on a real arm without re-timing. These outcomes are properties of the trajectories and should hold on other hardware; planning times, energy, and the success of planners stopped by a time budget will change with it. Whole pick-and-place cycles keep the ranking, with OMPL and VAMP completing 14 and 13 of 14 cycles and CHOMP 2 ([cycles](docs/results/track_cycle.md#cycles-cycle-time-tail-of-the-planning-time-determinism)). For a production cell the slow cases matter as much as the median: VAMP FCIT* plans in a median 46 ms but takes 233 s at the 99th percentile, and with obstacles displaced by 5 mm the planners that keep a larger clearance collide least (cuRobo v0.7 in 0 of 22 solved runs, cuRobo V2 in 11 of 23; [scene error](docs/results/track_scene_error.md#against-the-planners-closest-approach-with-no-error-same-queries-main-run)).

**How it works.** "Solved" means the trajectory passed the gate within the budget; a trajectory that fails only on velocity, acceleration or jerk is first played uniformly slower and judged again ([measures](docs/method/measures.md#success), [gate](docs/method/gate.md)). Other measures are medians over each planner's own solved runs, so a planner that solves only easy queries looks short and quick. The problem sets are Panda and UR5 in seven MotionBenchMaker scenes, and a UR5e on a rail with pillars, on a rail with only its mounting plane, and fixed with pillars. The figures are for a pre-registered stratified subsample, run on a Jetson Orin NX 16 GB ([scope](docs/results/limitations.md#scope)). Every number and figure is generated from `results/*.json`: all tables and figures in [docs/results/index.md](docs/results/index.md), what each measure means in [docs/method/measures.md](docs/method/measures.md), what comes next in [docs/ROADMAP.md](docs/ROADMAP.md).
![Block diagram: the problem, the planners, one gate for every planner, and the measures](docs/figs/fig_system.png)

**Quality.** <!-- sample-pooled:start -->200 of 1,594 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample-pooled:end -->, pooled over the four sets with obstacles. One row per planner entry; the dot is the median over solved runs and the bar the middle half, on Solved the 95% interval, and the small tick on Solved is the share as returned, before the slow-down. A black ring marks a column's best only where it is clearly ahead of the runner-up ([rules](docs/figs/README.md)). The second column, Solved on `ur5e_rail_free` alone, checks the harness rather than ranking planners: its only obstacle is the mounting plane, and every entry drawn solves 88.9% of its runs there, as does the straight line, except cuRobo v0.7 at 77.8% and PyRoki at 79.6% ([rail-free Success](docs/results/ur5e_rail_free.md#success)). Some rows are records judged under an earlier rule, which the current rule judges identically; the [figure notes](docs/figs/README.md#quality) name them. OMPL's times include a Python call per collision check, <!-- d4:start -->about 3.4 times a compiled OMPL's with the same collision checker (2.7 to 6.0 over the five sets; measured for RRT-Connect, inferred for the other OMPL entries)<!-- d4:end --> ([measured in docs/method/planners.md](docs/method/planners.md#ompl-cpu-through-its-python-bindings)).
![Solved, planning time, time to trajectory, path length, closest approach and trajectory duration, one row per planner entry](docs/figs/fig_quality.png)

**Cost and repeatability.** <!-- sample-pooled:start -->200 of 1,594 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample-pooled:end -->, pooled as above. A spread needs five repeats, so entries with fewer have none.
![Time spread, path spread, strict re-check failures, build and warm-up time, peak memory and energy per plan](docs/figs/fig_cost.png)

**Which scene families each planner solves.** <!-- sample:start -->218 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample:end -->.
![Planner by scene family grid](docs/figs/fig_scenes.png)

**Solved within time.** <!-- sample:start -->218 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 runs per problem for GPU entries<!-- sample:end -->. One line per family, its entry that solves most, and a band for the family's range. Entries stop by different rules, and this figure is where those budgets are compared ([planners](docs/method/planners.md)).
![Share of runs solved within a given time, per problem set](docs/figs/fig_time.png)

**What cuRobo's 1 ms positions imply, by output and by window** (question 3).
![Peak acceleration implied by the 1 ms positions as returned against the differencing window, for cuRobo v0.7's three outputs and cuRobo V2](docs/figs/fig_recheck.png)

**Beyond point-to-point planning.** Four tracks with figures below, and a fifth, a UR controller simulator in the loop, that is preliminary and has tables only ([results](docs/results/index.md)); what each measures and its limits are in [docs/method/measures.md](docs/method/measures.md#tracks). **Torque with a payload.** Share of solved runs whose joint torques stay within the manufacturer's limits at four payloads, by inverse dynamics on the trajectories as the gate passed them (question 3).
![Share of solved runs within torque limits at four payloads, and peak torque over limit at 5 kg](docs/figs/fig_torque.png)

**Cartesian tool paths.** Lines, arcs and blended sequences at a commanded tool speed, scored on the plan; † takes no tool speed.
![Path and speed held, path deviation, corner round-off, speed error and honest refusal for five Cartesian entries](docs/figs/fig_cartesian.png)

**Whole pick-and-place cycles** (question 4). The share of cycles completed, cycle time, the share of it spent planning, the tail of the planning time, and whether the same cycle gives the same plan.
![Cycles completed, cycle time, planning share, planning time to the 99th percentile and determinism](docs/figs/fig_cycle.png)

**Scene-error sweep** (question 5). Plans made against shifted obstacles and checked against the true scene, beside each entry's closest approach with no error.
![Share of solved runs that collide with the true scene at four error sizes, and closest approach without error](docs/figs/fig_scene_error.png)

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

- [docs/method/gate.md](docs/method/gate.md): what the gate checks. [docs/results/limitations.md](docs/results/limitations.md): known limitations and open decisions. [docs/method/curobo_newton_fix.md](docs/method/curobo_newton_fix.md): the cuRobo optimiser fix behind the "patched" rows.
- [docs/record/runs.md](docs/record/runs.md): every run, written down before it ran. [docs/record/history.md](docs/record/history.md): earlier results. The method, one gate and time to an executable trajectory, comes from [vamp-bench](https://github.com/luaiabuelsamen/vamp-bench).

MIT, except bundled models: the Panda and UR5 sets come from VAMP (Apache 2.0); the UR5e files are Universal Robots' description (BSD-3-Clause) with collision spheres fitted to its meshes by foam, and Universal Robots' self-collision pairs (Apache 2.0). Where every model file comes from, and the open licence questions: [docs/LICENSES.md](docs/LICENSES.md) and `NOTICE`.
