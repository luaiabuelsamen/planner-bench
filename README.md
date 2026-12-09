# planner-bench

A benchmark for robot-arm motion planners: every planner gets the same robot model, obstacles and limits, and every trajectory goes through the same 1 kHz check. It reports success, planning time, path length, clearance, trajectory duration, repeatability and board cost for <!-- counts:start -->16 planners in 22 planner entries, beside 3 baselines that do not plan around obstacles,<!-- counts:end --> on five problem sets, and it runs on your own robot. The answers below quote the Panda, MotionBenchMaker set unless they say otherwise; every set has its own page in [docs/results/](docs/results/index.md).

**1. Speed versus feasibility.** Faster planning does not cost executability here: VAMP RRT-Connect, ringed fastest in planning time in the quality figure ([ring list](docs/figs/README.md#minimum-meaningful-difference-per-figure-and-column)), solves 95.7% of runs at a median 2.5 ms, OMPL RRT-Connect 97.4% at 55.7 ms, cuRobo V2 90.0% at 1.48 s and TrajOpt with example settings 65.7% at 639.3 ms ([Success](docs/results/panda_mbm.md#success), [Time](docs/results/panda_mbm.md#time)). OMPL's time is an upper bound for OMPL (quality caption below), and the tradeoff figures plot speed against path quality for every set ([figures](docs/results/index.md#figures)).

**2. CPU versus GPU.** On the Jetson the GPU entries pay far more warm-up, memory and energy per plan: cuRobo v0.7 3.94 s, 1524 MB and 6.32 J, cuRobo V2 6.53 s, 1681 MB and 25.7 J, against 15.7 ms, 101 MB and 0.135 J for VAMP RRT-Connect ([Board cost](docs/results/panda_mbm.md#board-cost)). For that, cuRobo v0.7 solves 95.7% of runs after the gate's slow-down, the same share as VAMP RRT-Connect, at a median planning time of 181.4 ms ([Success](docs/results/panda_mbm.md#success), [Time](docs/results/panda_mbm.md#time)). The repository has no result that varies the workload or the board, so it cannot say when the GPU's cost pays off.

**3. Trajectory integrity.** How positions are interpolated decides whether they are executable: cuRobo v0.7's default LINEAR_CUDA output implies 22.1 times the acceleration limit at the gate's 4 ms window, its CUBIC output 1.0 times and its own knots through the harness spline 1.2 times ([cuRobo figure notes](docs/figs/README.md#what-curobos-1-ms-positions-imply-by-output-and-by-window)). Time parameterisation decides most of the GPU optimisers' success: as returned, cuRobo v0.7 solves 147/210 runs and PyRoki 3/210, after the gate's uniform slow-down 201/210 and 34/210 ([Success](docs/results/panda_mbm.md#success)). Where a planner does not time its own trajectory the harness does, stopping at every waypoint of a sampling planner's path, so those durations are upper bounds and the torque track scores the harness's time law, not the planner's ([limitations](docs/results/limitations.md#trajectories)).

**4. Industrial applicability.** Single-leg success carries over to whole five-leg pick-and-place cycles for the samplers, and the optimisers fall further behind: OMPL RRT-Connect solves 70/84 legs and completes 14/14 cycles, VAMP RRT-Connect 68/84 and 13/14, cuRobo V2 67/84 and 12/14, while CHOMP, deterministic solves 45/84 legs and completes 2/14 cycles ([cycle track](docs/results/track_cycle.md#cycles-cycle-time-tail-of-the-planning-time-determinism)). The tail of the planning time matters too: VAMP FCIT*'s median is 46 ms and its 99th percentile 233.12 s (same table).

**5. Robustness.** Entries that keep their distance from obstacles tolerate shifted obstacles best: with obstacles moved 5 mm, cuRobo v0.7 collides in 0/22 solved runs and CHOMP, deterministic in 1/24, with median closest approaches of 12.3 mm and 18.0 mm without error, while cuRobo V2 collides in 11/23 and VAMP RRT-Connect in 5/32, at 1.9 mm and 2.2 mm ([scene-error track](docs/results/track_scene_error.md#against-the-planners-closest-approach-with-no-error-same-queries-main-run)). The sweep only translates obstacles; rotation, size error and missing obstacles are not tested ([limitations](docs/results/limitations.md#tracks)).

**6. Planner selection.** If single-query success and planning time decide, see 1. If the board's warm-up, memory or energy is limited, see 2. If the trajectory must come out executable without re-timing, see 3. If the planner runs whole cycles against a cycle time, see 4. If the scene model may be off by millimetres, see 5.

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
