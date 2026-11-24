# The planners

Every entry of `benchmark/planners.yaml`, what it runs, and what its time includes. All of them get the same robot spheres, obstacles and limits, and all of their trajectories go through the same gate ([gate.md](gate.md)).

## How a path becomes a trajectory

The gate checks a 1 kHz trajectory, so each adapter has to produce one. Time to trajectory includes this step.

- **Waypoint planners (VAMP, OMPL):** Ruckig under the shared limits, stopping at each waypoint, with each segment exactly on the straight joint-space line the planner checked. Stopping costs execution time at every waypoint, and the sampling is a few milliseconds of Python per trajectory (the straight-line row's time is that cost alone).
- **Optimisers that return timed positions (cuRobo, PyRoki):** their own timing, sampled at 1 ms.
- **CHOMP:** about 100 positions, timed with a cubic spline at the shortest duration within the shared limits.
- **PTP, LIN:** their own trapezoidal profile.

## Baselines that do not plan around obstacles

| Entry | What it does |
|---|---|
| `straight-line` | The straight joint-space line, timed with Ruckig (jerk-limited). Shows what the gate rejects when nothing avoids obstacles. |
| `ptp` | Point-to-point as a robot controller does it: the same straight joint-space line on one synchronised trapezoidal velocity profile. Its acceleration jumps, so it breaks the jerk limit as returned and passes only after the gate's slow-down. |
| `lin` | A straight Cartesian line of the tool to the goal's tool pose, on a trapezoidal profile, with joint positions from differential inverse kinematics. It can end in another joint configuration of the same pose (reported as "goal"), or stop at a singularity or joint limit (reported as no trajectory). Its planning time is a Python implementation's, not a controller's. |

## VAMP (CPU, SIMD collision checking)

`vamp` is RRT-Connect; `vamp-prm` PRM; `vamp-fcit` FCIT\*; `vamp-aorrtc` AORRTC; `vamp-grrtstar` VAMP's RRT\* variant. All are followed by VAMP's simplification. The three improving planners run for 10,000 iterations. PRM is capped at 10,000 iterations too: VAMP's planners have no time limit, and at VAMP's default cap of one million PRM planned one query for more than ten minutes (`docs/runs.md`, R6 amendment 1). VAMP needs a robot module compiled from the same URDF ([adding.md](adding.md)); the adapter compares the module's spheres with the URDF's and the table notes any difference. VAMP checks cylinders as capsules, which is stricter than the gate.

## OMPL (CPU, through its Python bindings)

`ompl-rrtconnect`, `ompl-prm`, `ompl-kpiece` stop at the first solution. `ompl-rrtconnect-fine` is `ompl-rrtconnect` with motions checked every 0.005 rad, not 0.02: four times the collision checks for the same paths. `ompl-rrtstar` and `ompl-bitstar` run for 1 s. All are followed by OMPL's own `simplifySolution`.

- **Collision checker:** VAMP's compiled module for the same spheres when it is available, otherwise planner-bench's NumPy model.
- **What its time includes:** one Python call per collision check. In the smoke test OMPL made about 130,000 checks per second; how much of that is the Python call was not measured. A C++ OMPL program would not pay it, so read OMPL's times here as upper bounds for OMPL with this checker.
- **Seeds:** OMPL takes one seed per process, so a whole run is reproducible but a single repeat is not.

## CHOMP (CPU, MoveIt 2)

`chomp` runs MoveIt's `chomp_motion_planner` library with the parameters of MoveIt's CHOMP tutorial; `chomp-det` is the same with stochastic descent off. A small C++ driver (`scripts/chomp_driver`) links MoveIt's libraries; no ROS node runs.

- **Model:** the shared spheres and the exact obstacle shapes go in, but CHOMP optimises against MoveIt's 2 cm distance field with a clearance cost, so its own collision model is coarser than the shared one.
- **Needs ROS.** This is the one entry that does. CHOMP has no standalone package for aarch64.

## PyRoki (GPU, JAX)

Trajectory optimisation over 50 knots with limits as constraints and swept-sphere collision, retried with longer durations until its own check passes or the budget runs out; a cubic spline through the knots.

## cuRobo (GPU)

- `curobo`: cuRobo v0.7.7 `MotionGen.plan_single_js`, interpolated at 1 ms.
- `curobo-patched`: the same source with a one-line fix to its optimiser ([curobo_newton_fix.md](curobo_newton_fix.md)). Without it, cuRobo solves no UR5e query.
- `curobo-v2`: cuRoboV2 (v0.8), a different library under the same import name, with the settings of NVIDIA's own benchmark script and at most 20 attempts (NVIDIA uses 100, so its success here is a lower bound).
- Obstacles reach cuRobo as boxes (cylinders and spheres as their bounding boxes): its primitive checker loads boxes only.
- **cuRobo v0.7's 1 ms positions are linear between optimisation knots.** They imply velocity steps, while the velocity and acceleration it reports alongside are smooth. The gate uses the reported ones; the positions-only re-check ([measures.md](measures.md)) flags every cuRobo v0.7 trajectory, and none of cuRoboV2's.

## Not included, and why

- **TrajOpt:** no aarch64 wheel (`tesseract-robotics` has none; `trajopt` on PyPI is an empty placeholder). A source build needs the Tesseract stack.
- **STOMP:** no Python package, and not in this ROS install. The ros-industrial `stomp` core library could be wrapped like CHOMP was.
- **Planners that need Drake** (for example pyroboplan's trajectory optimisation): Drake has no Linux aarch64 wheel.
