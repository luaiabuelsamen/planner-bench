# planner-bench

Compare VAMP, cuRobo and PyRoki on your own robot and scene. Every trajectory goes through the same 1 kHz gate, and you get one table and one figure.

![Solved vs. time to an executable trajectory, and execution time, for a straight line, VAMP, PyRoki and cuRobo on a Panda](docs/figure_gpu.png)

| Planner | Solved as returned | Solved after slow-down | Time to trajectory (median) | Execution time (median) | Not solved, why |
|---|---|---|---|---|---|
| straight line | 1/6 | 1/6 | 5.1 ms | 1.33 s | collision (5) |
| VAMP | 6/6 | 6/6 | 16.5 ms | 3.21 s | – |
| PyRoki | 1/6 | 2/6 | 14.84 s | 5.89 s | no trajectory (3); collision (1) |
| cuRobo | 5/6 | 5/6 | 209.6 ms | 2.17 s | no trajectory (1) |

The run above is the bundled example: a Panda in six MotionBenchMaker scenes, on a Jetson Orin NX 16 GB. VAMP and the straight line ran on the CPU, and PyRoki and cuRobo on the GPU (setup: `docs/jetson_gpu_setup.md`). Its raw output is in `docs/results_gpu.json`, and a run with everything on the CPU is in `docs/results_cpu.json`.

In this run:
- **Between-knot overshoot (PyRoki).** On `table_pick_1`, PyRoki's trajectory as returned reached 5.2 times the acceleration limit between its knots. It passed after a 2.28× slow-down.
- **Between-knot collision (PyRoki).** On `box_1`, PyRoki's own check passed at the knots, but the spline between them went 0.9 mm into an obstacle.
- **Failures.** cuRobo failed `cage_1` (trajectory optimisation, after 12.2 s). PyRoki returned nothing on three queries after 3 or 4 attempts each.

## One command

```bash
pip install -e ".[vamp]"      # add ,pyroki for PyRoki; cuRobo is installed separately (CUDA)
planner-bench demo
```

On an aarch64 machine such as a Jetson, `vamp-planner` has no wheel and compiles from source: a fresh `pip install -e ".[vamp,pyroki]"` took about 8 minutes on the Jetson Orin NX.

The demo runs the bundled Panda example with the planners it can use, then writes `planner_bench_out/table.md`, `figure.png` and `results.json`. With VAMP it takes about 10 s on the Jetson's CPU.

The demo leaves out:
- **cuRobo, without a GPU.**
- **PyRoki, on every machine.** It took up to 35 s per query on the Jetson's GPU and 21–76 s on its CPU, which would put the demo over a minute.

To include them, name them: `--planners straight-line,vamp,pyroki,curobo`.

## What it is for

A planner's own success rate and timing come from its own collision model, limits and post-processing, so numbers from different papers do not compare. planner-bench gives every planner:
- the same robot spheres;
- the same obstacles;
- the same joint limits;
- the same check at every millisecond of the trajectory.

Each planner is timed from receiving a query until its trajectory is ready to send to a 1 kHz controller.

## Your robot

```bash
planner-bench check my_setup.yaml     # load everything, report the model and any colliding start/goal
planner-bench run my_setup.yaml       # plan, gate, write the table and figure
```

```yaml
robot:
  urdf: my_robot_spherized.urdf   # collision geometry as <sphere> elements
  srdf: my_robot.srdf             # optional: <disable_collisions> pairs are not checked
  joints: [j1, j2, j3, j4, j5, j6]  # optional: planned joints, in configuration order
limits:                           # per joint (or one value for all); velocity defaults to the URDF's
  velocity: [3.14, 3.14, 3.14, 3.14, 3.14, 3.14]
  acceleration: 12.0
  jerk: 500.0
budget_s: 30
scenes:
  cell: {box: [{position: [0.6, 0, 0.3], half_extents: [0.2, 0.4, 0.02], orientation_quat_xyzw: [0, 0, 0, 1]}]}
queries:
  - {name: over_the_table, scene: cell, start: [0, -1.57, 1.57, 0, 0, 0], goal: [1.2, -1.0, 1.2, 0, 1.0, 0]}
planners:
  vamp: {module: my_robot}                 # a VAMP robot module built from the same URDF/SRDF
  pyroki: {python: /path/to/jax/env/bin/python}
  curobo: {python: /path/to/curobo/env/bin/python}
```

Each planner runs in its own process, with the interpreter given by its `python:` entry (default: the current one). So cuRobo can stay in its own CUDA environment. `--python PLANNER=/path/to/python` overrides that entry on the command line. The full format is in `src/planner_bench/config.py`, and `src/planner_bench/examples/panda_mbm/setup.yaml` is a complete example.

## Second example: a UR5e

![Solved vs. time and execution time for a straight line, VAMP, PyRoki, cuRobo and patched cuRobo on a UR5e in three cells](docs/figure_ur5e_v02.png)

| Planner | Solved as returned | Solved after slow-down | Time to trajectory (median) | Execution time (median) | Not solved, why |
|---|---|---|---|---|---|
| straight line | 0/6 | 0/6 | – | – | collision (4); collision, self-collision (2) |
| VAMP | 6/6 | 6/6 | 16.4 ms | 3.08 s | – |
| PyRoki | 0/6 | 0/6 | – | – | no trajectory (4); self-collision, acceleration, jerk, not at rest (1); collision, self-collision, acceleration, jerk (1) |
| cuRobo | 0/6 | 0/6 | – | – | no trajectory (6) |
| cuRobo (patched) | 3/6 | 3/6 | 232.4 ms | 1.47 s | no trajectory (3) |

The UR5e works in three cells: a shelf, pillars under a beam with a lamp, and a bin on a table. There are six queries, and each straight line between start and goal collides. Every query has a solution: `tests/test_solvable.py` checks this with a long VAMP run. Run it with:

```bash
scripts/build_vamp.sh .vamp_build                      # VAMP with the ur5e module, about 2 minutes
PYTHONPATH=.vamp_build planner-bench demo --example ur5e_cell   # about 8 s with VAMP on the Jetson's CPU
```

The run above (example v0.2) was on the same Jetson: VAMP and the straight line on the CPU, PyRoki and both cuRobo rows on the GPU. Its raw output is in `docs/results_ur5e_v02.json`.

**The two cuRobo rows** are the same cuRobo v0.7.7 source, differing only in a fix to its optimizer (`docs/curobo_newton_fix.md`).
- **Why stock cuRobo fails:** the UR5e's 21 base spheres sit 2 mm above the mount and add a collision cost that no joint motion can reduce. In cuRobo's finetune stage that cost stays above the optimizer's fixed initial best cost (5e6), so no iterate is accepted and a zero trajectory is returned.
- **The fix:** with `best_cost` starting at +inf, cuRobo solves 3 of 6.
- **`pillars_left_to_right`:** both rows reject the query because its goal lies inside the lamp's bounding box. cuRobo receives sphere obstacles as boxes, the only primitive its PRIMITIVE checker loads.
- **The bin queries:** patched cuRobo fails `bin_pick_to_place` and `bin_approach` (`TRAJOPT_FAIL`). It solved the same start and goal poses in v0.1, where their goals' wrist joints were a whole turn further from the start (`docs/results_ur5e_curobo_fixed.json`).

**PyRoki** returned trajectories on the two bin queries. The gate rejected both: for self-collision, acceleration and jerk, and on `bin_approach` also for a 0.2 mm collision with an obstacle. On the other four, its own check failed on every attempt.

**Example v0.1** (`docs/results_ur5e.json`) had a query with no solution: `shelf_mid_to_side` asked the shoulder-lift joint to go from −1.67 to 3.08 rad.
- **Why it was unsolvable:** for every lift in [0.17, 2.96] rad, the upper arm hits the mounting surface at any shoulder-pan angle, and a revolute joint limited to ±2π cannot wrap around that band.
- **The change in v0.2:** each goal joint takes the value nearest the start's among its whole-turn equivalents. Start and goal poses are unchanged.
- **The check:** a test now fails if any query would have to cross that band.

**The robot model.** It is built from Universal Robots' own UR5e description (BSD-3-Clause).
- **Spheres:** `scripts/spherize_urdf.py` fitted 67 spheres to UR's collision meshes. They cover every mesh sample and reach up to 33 mm past the mesh.
- **SRDF:** it skips pairs of adjacent links, and pairs whose meshes never touched in 200,000 random configurations (an exact mesh test).
- **Mount assumption:** the SRDF also skips three pairs against the base, because every contact found needed the arm at least 5 cm below the mounting plane. So every scene keeps the mounting surface as an obstacle.
- **Match with VAMP:** VAMP's compiled module reproduces the spheres to 3×10⁻⁷ m. Its collision verdicts agreed with planner-bench's on all 9,000 random configurations tested.
- **Rebuild:** `scripts/make_ur5e_example.py` lists the steps.

## What the gate checks

The trajectory is sampled every 1 ms. At every sample:
- No robot sphere penetrates an obstacle, and no sphere pair checked for self-collision penetrates.
- Every joint is within its position limits.
- |velocity|, |acceleration| and |jerk| are at most 1.01 times the limits.

The trajectory must also start at the start configuration and end at the goal at rest, both within 10⁻³ rad.

Obstacles are checked with their exact shapes. A planner may represent a shape more conservatively, which can only make it refuse more:
- VAMP checks cylinders as capsules.
- cuRobo gets each cylinder and each sphere as its bounding box: its PRIMITIVE collision checker loads boxes only.

**Two results per planner.** "As returned" is the trajectory exactly as the planner produced it. If it fails only on velocity, acceleration or jerk, "after slow-down" plays the same trajectory uniformly slower. The slow-down factor is the smallest that brings the worst ratio to 1, and the time to rescale counts toward the time to trajectory. A query is solved only if its trajectory passes and was ready within `budget_s`.

**Timing.** Each planner is built, then plans the first query once, untimed. The build time and that warm-up are reported in `results.json`. Every query is then timed, including the first. Times are wall-clock times on your machine, so compare planners run on the same machine.

## Planners

| Planner | How it produces a trajectory | Needs |
|---|---|---|
| `vamp` | RRT-Connect and simplification on the CPU, then Ruckig under the shared limits | `vamp-planner`, and a VAMP robot module for your robot |
| `pyroki` | Trajectory optimisation in JAX (50 knots, limits as constraints, swept-sphere collision), retried with longer durations; a cubic spline through the knots | `pyroki`, JAX (a GPU for useful speed) |
| `curobo` | cuRobo v0.7 `MotionGen.plan_single_js`, interpolated at 1 ms | `nvidia-curobo` and CUDA |
| `straight-line` | The straight joint-space line, timed with Ruckig, no collision checking: a reference for what the gate rejects | nothing |

**The same robot model.** Every adapter is built from the setup's spherized URDF, with the same spheres, zero padding and the same self-collision pairs. Self-collision pairs follow VAMP's robot generator (Cricket):
- links joined by fixed joints form one rigid body and are never checked against each other;
- an SRDF pair disables collision checking between the two whole bodies.

**VAMP needs a compiled robot.** Each robot is compiled into the planner. Panda, UR5, Fetch and Baxter ship with VAMP; the released version (0.6.4) and its main branch cannot load a URDF at run time. For another robot:
1. Generate a module with [Cricket](https://github.com/CoMMALab/cricket) from the same spherized URDF and SRDF (`fkcc_gen robot.json`; see `scripts/vamp_modules/ur5e.json`).
2. Build VAMP with it: `scripts/build_vamp.sh DIR path/to/robot.hh`. On the Jetson this took about 2 minutes.
3. Point the setup at it: `vamp: {module: robot, env: {PYTHONPATH: DIR}}`.

The UR5e module is already generated (`scripts/vamp_modules/ur5e.hh`), and `scripts/build_vamp.sh DIR` builds VAMP with it.

The VAMP adapter compares the module's spheres with the URDF's on random configurations, and the table notes any difference. On the bundled Panda the two agree to 2×10⁻⁷ m. Their collision verdicts agree on more than 99% of random configurations. Every disagreement is VAMP's capsule being stricter near a cylinder.

## What it does not do

- **No meshes at run time.** The robot must be described by spheres, and obstacles must be boxes, spheres or cylinders. To make spheres from meshes, use `scripts/spherize_urdf.py`. It covers each link's collision mesh, reaching at most about `--margin` past it, and was used for the UR5e example. Other options are [foam](https://github.com/CoMMALab/foam) and cuRobo's sphere-fitting tools.
- **No pose goals and no IK.** Queries are joint-space start and goal configurations.
- **No dynamics.** Joint torque limits, payload and tracking error are not checked. The gate checks kinematic limits only.
- **One seed per planner** in this version, and medians over the queries you give it. With few queries, the medians are rough.
- **Tested on one machine.** Every planner has run on a Jetson Orin NX: cuRobo v0.7.7 and PyRoki with JAX 0.6.2. Other GPUs and versions have not been tried.

## Where the method comes from

The gate, the as-returned and slowed-down results, and the time to an executable trajectory come from [vamp-bench](https://github.com/luaiabuelsamen/vamp-bench), a pre-registered comparison of VAMP, cuRobo v1, cuRoboV2 and PyRoki on one Jetson. planner-bench applies that method to any robot and scene.

## Development

```bash
pip install -e ".[test]"
pytest -q        # CPU only; the VAMP agreement tests run when VAMP is installed
```

## Licence

MIT. The bundled Panda example (`src/planner_bench/examples/panda_mbm/`) comes from VAMP's resources and is under the Apache License 2.0. See `NOTICE`.
