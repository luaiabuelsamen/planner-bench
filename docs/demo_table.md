| Planner | Solved as returned | Solved after slow-down | Time to trajectory (median) | Execution time (median) | Not solved, why |
|---|---|---|---|---|---|
| straight line | 1/6 | 1/6 | 5.1 ms | 1.33 s | collision (5) |
| VAMP | 6/6 | 6/6 | 16.5 ms | 3.21 s | – |
| PyRoki | 0/6 | 1/6 | 21.16 s | 4.53 s | no trajectory (5) |

Gate: every 1 ms sample collision-free (shared sphere model, exact obstacle shapes), within joint limits, and |velocity|, |acceleration|, |jerk| at most 1.01 times the limits; starts at the start and ends at the goal at rest. Solved also requires the trajectory to be ready within 30 s. Times are medians over solved queries, after one untimed warm-up query.
