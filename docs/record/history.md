# Earlier runs (October 2026)

These are the results the README showed before the benchmark was widened in November 2026. They used one seed per query and reported success and time only. The tables are as generated then; the raw files are in `docs/`. Each run's plan, written before it ran, is in [runs.md](runs.md), and dated changes are in `CHANGELOG.md`.

## Panda, six MotionBenchMaker scenes (run R2, GPU)

![Solved vs. time to an executable trajectory, and execution time, for a straight line, VAMP, PyRoki and cuRobo on a Panda](early/figure_gpu.png)

| Planner | Solved as returned | Solved after slow-down | Time to trajectory (median) | Execution time (median) | Not solved, why |
|---|---|---|---|---|---|
| straight line | 1/6 | 1/6 | 5.1 ms | 1.33 s | collision (5) |
| VAMP | 6/6 | 6/6 | 16.5 ms | 3.21 s | – |
| PyRoki | 1/6 | 2/6 | 14.84 s | 5.89 s | no trajectory (3); collision (1) |
| cuRobo | 5/6 | 5/6 | 209.6 ms | 2.17 s | no trajectory (1) |

The run above is the bundled example: a Panda in six MotionBenchMaker scenes, on a Jetson Orin NX 16 GB. VAMP and the straight line ran on the CPU, and PyRoki and cuRobo on the GPU (setup: `docs/method/jetson_gpu_setup.md`). Its raw output is in `docs/record/early/results_gpu.json`, and a run with everything on the CPU is in `docs/record/early/results_cpu.json`.

In this run:
- **Between-knot overshoot (PyRoki).** On `table_pick_1`, PyRoki's trajectory as returned reached 5.2 times the acceleration limit between its knots. It passed after a 2.28× slow-down.
- **Between-knot collision (PyRoki).** On `box_1`, PyRoki's own check passed at the knots, but the spline between them went 0.9 mm into an obstacle.
- **Failures.** cuRobo failed `cage_1` (trajectory optimisation, after 12.2 s). PyRoki returned nothing on three queries after 3 or 4 attempts each.

## UR5e in three cells (run R4, example v0.2)

![Solved vs. time and execution time for a straight line, VAMP, PyRoki, cuRobo and patched cuRobo on a UR5e in three cells](early/figure_ur5e_v02.png)

| Planner | Solved as returned | Solved after slow-down | Time to trajectory (median) | Execution time (median) | Not solved, why |
|---|---|---|---|---|---|
| straight line | 0/6 | 0/6 | – | – | collision (4); collision, self-collision (2) |
| VAMP | 6/6 | 6/6 | 16.4 ms | 3.08 s | – |
| PyRoki | 0/6 | 0/6 | – | – | no trajectory (4); self-collision, acceleration, jerk, not at rest (1); collision, self-collision, acceleration, jerk (1) |
| cuRobo | 0/6 | 0/6 | – | – | no trajectory (6) |
| cuRobo (patched) | 3/6 | 3/6 | 232.4 ms | 1.47 s | no trajectory (3) |

The UR5e works in three cells: a shelf, pillars under a beam with a lamp, and a bin on a table. There are six queries, and each straight line between start and goal collides. Every query has a solution: `tests/test_solvable.py` checks this with a long VAMP run. Run it with:

The run above (example v0.2) was on the same Jetson: VAMP and the straight line on the CPU, PyRoki and both cuRobo rows on the GPU. Its raw output is in `docs/record/early/results_ur5e_v02.json`.

**The two cuRobo rows** are the same cuRobo v0.7.7 source, differing only in a fix to its optimizer (`docs/method/curobo_newton_fix.md`).
- **Why stock cuRobo fails:** the UR5e's 21 base spheres sit 2 mm above the mount and add a collision cost that no joint motion can reduce. In cuRobo's finetune stage that cost stays above the optimizer's fixed initial best cost (5e6), so no iterate is accepted and a zero trajectory is returned.
- **The fix:** with `best_cost` starting at +inf, cuRobo solves 3 of 6.
- **`pillars_left_to_right`:** both rows reject the query because its goal lies inside the lamp's bounding box. cuRobo receives sphere obstacles as boxes, the only primitive its PRIMITIVE checker loads.
- **The bin queries:** patched cuRobo fails `bin_pick_to_place` and `bin_approach` (`TRAJOPT_FAIL`). It solved the same start and goal poses in v0.1, where their goals' wrist joints were a whole turn further from the start (`docs/record/early/results_ur5e_curobo_fixed.json`).

**PyRoki** returned trajectories on the two bin queries. The gate rejected both: for self-collision, acceleration and jerk, and on `bin_approach` also for a 0.2 mm collision with an obstacle. On the other four, its own check failed on every attempt.

**Example v0.1** (`docs/record/early/results_ur5e.json`) had a query with no solution: `shelf_mid_to_side` asked the shoulder-lift joint to go from −1.67 to 3.08 rad.
- **Why it was unsolvable:** for every lift in [0.17, 2.96] rad, the upper arm hits the mounting surface at any shoulder-pan angle, and a revolute joint limited to ±2π cannot wrap around that band.
- **The change in v0.2:** each goal joint takes the value nearest the start's among its whole-turn equivalents. Start and goal poses are unchanged.
- **The check:** a test now fails if any query would have to cross that band.

**The robot model.** It is built from Universal Robots' own UR5e description (BSD-3-Clause).
- **Spheres:** `scripts/sets/spherize_urdf.py` fitted 67 spheres to UR's collision meshes. They cover every mesh sample and reach up to 33 mm past the mesh.
- **SRDF:** it skips pairs of adjacent links, and pairs whose meshes never touched in 200,000 random configurations (an exact mesh test).
- **Mount assumption:** the SRDF also skips three pairs against the base, because every contact found needed the arm at least 5 cm below the mounting plane. So every scene keeps the mounting surface as an obstacle.
- **Match with VAMP:** VAMP's compiled module reproduces the spheres to 3×10⁻⁷ m. Its collision verdicts agreed with planner-bench's on all 9,000 random configurations tested.
- **Rebuild:** `scripts/sets/make_ur5e_example.py` lists the steps.
