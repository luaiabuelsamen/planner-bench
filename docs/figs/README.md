# Figures

Drawn by `scripts/figs.py` and `scripts/fig_system.py` from `results/*.json`. One colour per planner family throughout: blue for VAMP's samplers, green for OMPL's, orange for the optimisers. A black ring marks the best planner in a column.

These are drawn from run R9 (`docs/runs.md`): a pre-registered stratified subsample of 230 of the 1,697 problems in the five full problem sets, 1 or 2 runs per query. The six-query examples' tables are in `docs/results.md` and their figures in `results/figures/demo/`.

## How the benchmark works
![Block diagram: problem, planners, one gate, measures](fig_system.png)

## Quality
One row per planner, one column per measure. The dot is the median over that planner's solved runs and the bar is the middle half.
"Solved" in every figure is the count with penetrations of at most 0.1 mm accepted, for every planner alike (`docs/gate.md`); the tables of `docs/results.md` give the zero-tolerance count beside it.
In every figure the row "cuRobo v0.7" is the release as NVIDIA ships it; the build with the one-line optimiser fix is in the tables of `docs/results.md`, and is named "patched" in the two track figures whose runs used it (controller, Cartesian).
![Solved, time, path length, closest approach and jerk for 17 planners](fig_quality.png)

## Cost and repeatability
![Time spread, path spread, strict re-check failures, peak memory and energy per plan](fig_cost.png)

## Which scene families each planner solves
![Planner by scene family grid](fig_scenes.png)

## Solved within time
![Share of runs solved within a given time, per problem set](fig_time.png)

## What cuRobo v0.7's 1 ms positions imply, by output setting and by window
One line per output interpolation of cuRobo v0.7 that runs here: the median over the trajectories it returns, with the band from the 5th to the 95th percentile. <!-- d3:start -->With `linear_cuda` and `linear` as its output interpolation, cuRobo v0.7's 1 ms positions fail the positions-only re-check on acceleration (differenced over 4 ms) in at least 95% of the trajectories it returns. With `cubic` 11% do. The size of the implied acceleration depends on the window: with `linear_cuda` (cuRobo's default, which the benchmark's cuRobo v0.7 entries use) the median peak is 15.8 times the limit at 4 ms, 3.3 times at 20 ms and 0.7 times at 100 ms, and its optimiser's knots are 60 ms apart in the median run. The acceleration cuRobo reports beside those positions peaks at 1.00 times the limit.<!-- d3:end -->
![Peak acceleration implied by the 1 ms positions against the differencing window, for each output interpolation of cuRobo v0.7](fig_recheck.png)

## Track: payload and torque feasibility
Share of each planner's solved runs whose joint torques stay within the manufacturer's limits with 0, 1, 3 and 5 kg at the tool, by inverse dynamics on the stored trajectories; inertias and limits are from description files, not identified on a robot.
![Share of solved runs within torque limits at four payloads, and peak torque over limit at 5 kg](fig_torque.png)

## Track: Cartesian tool paths
Lines, arcs and blended sequences at a commanded tool speed: how often each entry holds path and speed, how far its plan leaves the path, how much it rounds corners, how far its speed is off, and whether it refuses paths that cannot be held; entries marked * take no tool speed and are scored on the path only, and all values are properties of the plan, not measured robot accuracy.
![Path and speed held, path deviation, corner round-off, speed error and honest refusal for five Cartesian entries](fig_cartesian.png)

## Track: controller in the loop
What Universal Robots' controller simulator commands when a plan is streamed to it, against the plan: share of trajectories that reach the plan's end, lag, deviation at the same time, distance from the planned path, and added duration; the simulator has no real physics and ran here under emulation without its user interface, so this is not robot accuracy.
![Completed, lag, deviation in time, off the path and added duration for 13 planners on a simulated UR controller](fig_controller.png)

## Track: whole pick-and-place cycles
Eighteen cycles of five legs built from existing queries: cycles completed, planning plus motion time, the planning share of it, planning time from the median to the 99th percentile, and how often two runs of the same input give the same trajectory bit for bit.
![Cycles completed, cycle time, planning share, planning time to the 99th percentile and determinism](fig_cycle.png)

## Track: scene-error sweep
Each planner is given a scene whose obstacles are shifted by 2, 5, 10 or 20 mm and its trajectory is checked against the true scene: the share of its solved runs that collide, beside its closest approach to an obstacle when there is no error.
![Share of solved runs that collide with the true scene at four error sizes, and closest approach without error](fig_scene_error.png)
