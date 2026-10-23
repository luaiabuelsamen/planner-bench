| Planner | Solved as returned | Solved after slow-down | Time to trajectory (median) | Execution time (median) | Not solved, why |
|---|---|---|---|---|---|
| straight line | 0/6 | 0/6 | – | – | collision (4); collision, self-collision (2) |
| VAMP | 6/6 | 6/6 | 16.4 ms | 3.08 s | – |
| PyRoki | 0/6 | 0/6 | – | – | no trajectory (4); self-collision, acceleration, jerk, not at rest (1); collision, self-collision, acceleration, jerk (1) |
| cuRobo | 0/6 | 0/6 | – | – | no trajectory (6) |
| cuRobo (patched) | 3/6 | 3/6 | 232.4 ms | 1.47 s | no trajectory (3) |

Gate: every 1 ms sample collision-free (shared sphere model, exact obstacle shapes), within joint limits, and |velocity|, |acceleration|, |jerk| at most 1.01 times the limits; starts at the start and ends at the goal at rest. Solved also requires the trajectory to be ready within 30 s. Times are medians over solved queries, after one untimed warm-up query.
