# The planners

Every entry of `benchmark/planners.yaml`, what it runs, and what its time includes. All of them get the same robot spheres, obstacles and limits, and all of their trajectories go through the same gate ([gate.md](gate.md)).

## How a path becomes a trajectory

The gate checks a 1 kHz trajectory, so each adapter has to produce one. Time to trajectory includes this step.

- **Waypoint planners (VAMP, OMPL):** Ruckig under the shared limits, stopping at each waypoint, with each segment exactly on the straight joint-space line the planner checked. Stopping costs execution time at every waypoint, and the sampling is a few milliseconds of Python per trajectory (the straight-line row's time is that cost alone).
- **Optimisers that return timed positions (cuRobo, PyRoki):** their own timing, sampled at 1 ms.
- **CHOMP, STOMP, TrajOpt:** positions only (about 100, 40 and 11), timed with a cubic spline at the shortest duration within the shared limits. None of the three checked the spline between its positions; the gate does.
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

## STOMP (CPU, in Docker)

`stomp` runs the ros-industrial `stomp` library (0.1.2, `d6d2ed8`), built from source in a Docker image (`scripts/build_stomp.sh`; nothing is installed on the host). The library is only the optimiser. Its task (noise, cost, update filter) follows MoveIt 2's stomp_moveit (main, `8c99e52`) with that package's default parameters: 40 timesteps, 15 rollouts, at most 1000 iterations, noise 0.1 rad, stop at the first valid trajectory, and a 10 s limit.

- **Why not stomp_moveit itself:** it does not exist for ROS 2 Humble (apt has it for Iron and Rolling only), and MoveIt 2 main from source does not fit this board's disk. So `scripts/stomp_driver` re-implements its task; `stomp_planner.py` lists every difference.
- **Model: the shared one, exactly.** A state collides if a robot sphere penetrates an obstacle (exact distance to boxes, spheres and cylinders) or a checked sphere pair overlaps: the gate's rule. The driver agreed with the shared model on all 4,524 configurations compared. STOMP checks its 40 waypoints and every 0.05 rad on the straight segments between them, not the spline.
- **Two departures from stomp_moveit as written,** both needed for a usable result: the start and goal stay fixed (its smoothed update moves them), and joint limits are applied to the positions (its filter applies them to the update). `params: {literal_update_filter: 1}` restores its behaviour.
- **Seeds:** each run's noise is seeded with its seed index. A run ended by the time limit returns nothing.
- **Its time includes** the pipe to the container (about 10 ms per plan).

## TrajOpt (CPU, in Docker)

`trajopt` runs tesseract-robotics/trajopt 0.35.0 (trust-region sequential convex optimisation with the OSQP solver), built from source with tesseract's core libraries in a Docker image (`scripts/build_trajopt.sh`). A small C++ driver (`scripts/trajopt_driver`) builds the problem the way tesseract_planning's TrajOpt planner does for one joint-to-joint move with its default profiles: 11 states on the straight joint-space line, a collision cost and constraint, and velocity, acceleration and jerk costs. tesseract_planning itself is not built.

- **Model: the shared one.** The same spheres, self-collision pairs and exact obstacle shapes, checked by Bullet. Its verdicts agreed with the shared model on all 2,700 random configurations compared, and its smallest distances differed by at most 3 µm.
- **The defaults have no safety margin and check only the 11 states,** not the motion between them. A converged result can therefore pass through an obstacle between two states; the gate catches that, and `info` records TrajOpt's own between-states check.
- **`trajopt-margin`** is `trajopt` with the collision and solver settings of tesseract_planning 0.35.0's car seat example (`examples/src/car_seat_example.cpp`, lines 317 to 344), the one example there that sets a TrajOpt profile for joint-to-joint free-space moves among obstacles: both collision terms checked continuously between states (segments of 0.1), a 5 mm margin with coefficient 50 on the cost, a zero-margin constraint with coefficient 10, and up to 200 iterations. The 11 states and the smoothing costs are unchanged. The two entries are both run so that the choice is not made by result, as for CHOMP.
- **Other differences from the gate:** the fixed start and goal states and the robot's static base are left out of TrajOpt's collision terms; a converged state may penetrate by about 0.1 mm (its constraint tolerance), which the gate treats like any other planner's penetration ([gate.md](gate.md): reported with its depth, accepted up to 0.1 mm at the stated tolerance, rejected at zero); the gate checks the spline through the 11 states, TrajOpt the states or the straight lines between them.
- **Local optimiser, one start:** a run that does not converge returns no trajectory. Deterministic.
- **Not built:** FCL, the point-cloud loader (it alone needs about 1 GB of packages; two small source edits remove it), tesseract_planning, trajopt_ifopt.

## PyRoki (GPU, JAX)

Trajectory optimisation over 50 knots with limits as constraints and swept-sphere collision, retried with longer durations until its own check passes or the budget runs out; a cubic spline through the knots.

## cuRobo (GPU)

- `curobo` ("cuRobo v0.7"): cuRobo v0.7.7 as released, `MotionGen.plan_single_js`, interpolated at 1 ms with its default interpolation (`linear_cuda`). This is the row the figures show.
- `curobo-patched` ("cuRobo v0.7, patched optimiser"): the same source with a one-line fix to its optimiser ([curobo_newton_fix.md](curobo_newton_fix.md)). It is in the tables of [results.md](results.md) only. On the six-query UR5e example, with that example's sphere model, the release solves no query and the patched build solves half; on the three UR5e problem sets, which use another sphere model and other queries, the release solves about as many as the patched build (the counts are side by side in the tables). The fix matters on some models and not on others; it is not needed for cuRobo to solve UR5e problems in general.
- `curobo-v2`: cuRoboV2 (v0.8), a different library under the same import name, with the settings of NVIDIA's own benchmark script and at most 20 attempts (NVIDIA uses 100, so its success here is a lower bound).
- Obstacles reach cuRobo as boxes (cylinders and spheres as their bounding boxes): its primitive checker loads boxes only.
- **What cuRobo v0.7's 1 ms positions imply depends on its output interpolation and on the window they are differenced over** ([runs.md](runs.md), D3; table in [results.md](results.md)). <!-- d3:start -->With `linear_cuda` and `linear` as its output interpolation, cuRobo v0.7's 1 ms positions fail the positions-only re-check on acceleration (differenced over 4 ms) in at least 95% of the trajectories it returns. With `cubic` 11% do. The size of the implied acceleration depends on the window: with `linear_cuda` (cuRobo's default, which the benchmark's cuRobo v0.7 entries use) the median peak is 15.8 times the limit at 4 ms, 3.3 times at 20 ms and 0.7 times at 100 ms, and its optimiser's knots are 60 ms apart in the median run. The acceleration cuRobo reports beside those positions peaks at 1.00 times the limit. With `linear` and `cubic` cuRobo fills in positions only (its velocity and acceleration fields stay zero), so there the gate has to difference the positions itself, over 1 ms. None of the 167 trajectories returned with `linear` passes the gate (jerk: 167, acceleration: 163, joint limits: 1), so it is not a setting that can simply be switched to. None of the 147 trajectories returned with `cubic` passes the gate (not at rest: 147, jerk: 80, acceleration: 17), so it is not a setting that can simply be switched to. Not run: `quintic` (listed in cuRobo's InterpolateType, but its interpolation function raises 'Unknown interpolation type' for it in v0.7.7); `kunz_stilman_optimal` (needs the trajectory_smoothing package, which is not in cuRobo's environment on this board).<!-- d3:end --> The gate uses the velocity and acceleration cuRobo reports where it reports them; the positions-only re-check ([measures.md](measures.md)) does not. A controller that takes only the positions sees what the re-check sees; one that takes the reported velocity and acceleration as feed-forward does not. cuRobo V2's output does not show this.

## Not included, and why

- **Planners that need Drake** (for example pyroboplan's trajectory optimisation): Drake has no Linux aarch64 wheel.
