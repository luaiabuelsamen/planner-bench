# planner-bench

A benchmark for robot-arm motion planners: every planner gets the same robot model, obstacles and limits, and every trajectory goes through the same 1 kHz check. It reports success, time, path length, clearance, smoothness, repeatability and board cost, for every planner in the table below on two problem sets, and it runs on your own robot.

**How it works.**
![Block diagram: the problem, the planners, one gate for every planner, and the measures](docs/figs/fig_system.png)

**Quality.** One row per planner, one column per measure; the dot is the median over solved runs and the bar is the middle half. A black ring marks the best in a column.
![Solved, time to trajectory, path length, closest approach and jerk for 14 planners](docs/figs/fig_quality.png)

**Cost and repeatability.**
![Time spread, path spread, strict re-check failures, peak memory and energy per plan](docs/figs/fig_cost.png)

**Which scenes each planner solves.**
![Planner by scene grid](docs/figs/fig_scenes.png)

**Solved within time.**
![Share of runs solved within a given time, per robot](docs/figs/fig_time.png)

**Reported against implied acceleration.** cuRobo v0.7 reports peak acceleration within the limit; its 1 ms positions imply up to 23 times the limit.
![Reported against implied peak acceleration, one dot per run](docs/figs/fig_recheck.png)

- **Problem sets:** a Panda in six MotionBenchMaker scenes and a UR5e in three cells, six queries each, on a Jetson Orin NX 16 GB.
- **A run** is one query planned once; each planner plans every query 5 times (3 for PyRoki, CHOMP and cuRoboV2). "Runs solved" passed the 1 kHz gate within 30 s. The other columns are medians over that planner's own solved runs of both sets, so a planner that solves only the easy queries looks short and smooth.
- **Read with care:** OMPL's times include a Python call per collision check, and cuRobo v0.7's positions fail a stricter positions-only re-check on every run ([docs/planners.md](docs/planners.md)).

Every number and figure is generated from `results/*.json`. All tables and figures: [docs/results.md](docs/results.md). What each measure means: [docs/measures.md](docs/measures.md). What is planned next and why: [docs/ROADMAP.md](docs/ROADMAP.md).

## Run it

```bash
pip install -e ".[vamp,ompl]"     # VAMP has no aarch64 wheel: about 8 minutes to compile on a Jetson
planner-bench demo                # the Panda set with the planners installed here; writes planner_bench_out/
```

The whole benchmark, one planner at a time or all at once:

```bash
planner-bench bench --planners vamp,ompl-rrtconnect,ptp --seeds 5   # trajectories to runs/, measures to results/
planner-bench report                                                # docs/results.md, results/figures/, the table above
```

The GPU planners (cuRobo, PyRoki) and CHOMP need their own environments: [docs/running.md](docs/running.md).

## Your robot

```bash
planner-bench check my_setup.yaml           # load everything, report the model and any colliding start or goal
planner-bench run my_setup.yaml --seeds 5   # plan, gate, measure; writes a table, a figure and results.json
```

A setup file names the robot (a URDF whose collision geometry is spheres), its limits, the scenes, the queries and the planners. The format, a complete example and how to make spheres from meshes are in [docs/adding.md](docs/adding.md).

## Add a planner

Write one class with a `plan(query)` method that returns a 1 kHz trajectory, register it, and list it in `benchmark/planners.yaml`: [docs/adding.md](docs/adding.md) has the template. The existing entries are described in [docs/planners.md](docs/planners.md).

## More

- [docs/gate.md](docs/gate.md): what the 1 kHz gate checks, and what the benchmark does not do.
- [docs/runs.md](docs/runs.md): every run, written down before it was run. [docs/history.md](docs/history.md): the earlier results.
- [docs/curobo_newton_fix.md](docs/curobo_newton_fix.md): the cuRobo optimiser fix behind the "patched" row.
- The method (one gate, time to an executable trajectory) comes from [vamp-bench](https://github.com/luaiabuelsamen/vamp-bench).

MIT. The bundled Panda example comes from VAMP's resources (Apache 2.0) and the UR5e model from Universal Robots' description (BSD-3-Clause): see `NOTICE`.
