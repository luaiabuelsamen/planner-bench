# Figures

Drawn by `scripts/figs.py` and `scripts/fig_system.py` from `results/*.json`. One colour per planner family throughout: blue for VAMP's samplers, green for OMPL's, orange for the optimisers. A black ring marks the best planner in a column.

These are drawn from the two small problem sets (six queries per robot, 3 to 5 repeats each). They will be redrawn when the full problem sets have run.

## How the benchmark works
![Block diagram: problem, planners, one gate, measures](fig_system.png)

## Quality
One row per planner, one column per measure. The dot is the median over that planner's solved runs and the bar is the middle half.
![Solved, time, path length, closest approach and jerk for 14 planners](fig_quality.png)

## Cost and repeatability
![Time spread, path spread, strict re-check failures, peak memory and energy per plan](fig_cost.png)

## Which scenes each planner solves
![Planner by scene grid](fig_scenes.png)

## Solved within time
![Share of runs solved within a given time, per robot](fig_time.png)

## Reported against implied acceleration
cuRobo v0.7 reports peak acceleration within the limit; its 1 ms positions imply up to 23 times the limit. Every other planner, cuRobo V2 included, stays within it.
![Reported against implied peak acceleration](fig_recheck.png)
