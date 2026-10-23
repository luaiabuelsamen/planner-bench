| Planner | Solved as returned | Solved after slow-down | Time to trajectory (median) | Execution time (median) | Not solved, why |
|---|---|---|---|---|---|
| straight line | 0/6 | 0/6 | – | – | collision (6) |
| VAMP | 5/6 | 5/6 | 13.3 ms | 2.85 s | no trajectory (1) |
| PyRoki | 0/6 | 0/6 | – | – | no trajectory (5); collision (1) |
| cuRobo | 0/6 | 0/6 | – | – | no trajectory (6) |

Gate: every 1 ms sample collision-free (shared sphere model, exact obstacle shapes), within joint limits, and |velocity|, |acceleration|, |jerk| at most 1.01 times the limits; starts at the start and ends at the goal at rest. Solved also requires the trajectory to be ready within 30 s. Times are medians over solved queries, after one untimed warm-up query.
