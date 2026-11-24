# What is measured

Every measure is computed by the harness (`src/planner_bench/metrics.py`), the same way for every planner, from the planner's 1 kHz trajectory and the scene. Lengths, clearance and the re-check use planner-bench's own forward kinematics and exact obstacle shapes, not any planner's. Each has a known-answer test in `tests/test_metrics.py`. The numbers are in [results.md](results.md).

A **run** is one query planned once. A planner plans every query several times (seed index 0, 1, …). Unless a table says otherwise, a number is the median over the runs that passed the gate.

## Success

- **Solved:** the trajectory passes the 1 kHz gate ([gate.md](gate.md)) and was ready within the budget (30 s). "As returned" is the trajectory untouched; the main count also allows a uniform slow-down when the only failures are velocity, acceleration or jerk.
- **Solved within a time budget:** the share of all runs with a gate-passing trajectory ready within 1 ms, 3 ms, … 30 s.
- **Time to trajectory:** from the planner receiving the query to its 1 kHz trajectory being ready. **Planning** is the part before time-parameterisation, where the adapter can separate it.

## Path length

- **Joint-space length (rad):** the length of the polyline through the trajectory's samples. Waiting at a waypoint adds nothing.
- **Tool path length (m):** the distance the end-effector origin travels.
- **Length ÷ straight line:** joint-space length over the distance between start and goal. A lower bound on the next ratio, since the straight line usually collides.
- **Length ÷ best known:** joint-space length over the shortest gate-passing path any planner found for that query, over all runs in the results file. It is the best path known to the file, not a proven optimum, and it gets shorter as planners are added.

## Clearance

The distance from the nearest robot sphere to the nearest obstacle, sampled every 0.01 rad along the path.

- **Closest approach:** the minimum over the path. The table gives the median over runs, and the worst run.
- **Mean clearance:** the average over the path of that nearest distance.
- Spheres that no planned joint moves (the robot's base) are left out: their distance never changes. On the UR5e the base sits 2 mm above the mount in every scene.

## Smoothness

Two pairs of numbers, because a planner's jerk depends on how its path was timed as much as on the path.

- **As executed:** integrated squared jerk (rad²/s⁵, summed over joints) and peak jerk (rad/s³) of the trajectory that would be sent to the robot, slowed down if that is what passed the gate.
- **Under the common time law:** the same two numbers after one time law is applied to every planner's path.
  1. The path is reduced to its geometry and resampled every 0.05 rad of joint-space arc length.
  2. A natural cubic spline goes through the samples. This rounds corners over about 0.05 rad.
  3. The spline is traversed rest to rest with the minimum-jerk (quintic) law, in the shortest duration for which every joint meets the shared velocity, acceleration and jerk limits.
- **Dimensionless jerk:** integrated squared jerk × duration⁵ ÷ length², under the common law. It does not depend on speed. A straight line scores exactly 720; anything above is curvature.
- **Limits of the common law:** it is a measure of path shape, not an executable trajectory (it is not collision checked). The 0.05 rad spacing sets how hard a sharp corner is punished, so compare planners with each other, not with numbers from elsewhere. Sampling planners' paths have corners and score orders of magnitude above optimisers' paths.

## Re-check

The gate samples every 1 ms and uses the velocity and acceleration a planner supplies. The re-check trusts positions only and looks between the samples.

- **Collision, self-collision, joint limits:** positions are interpolated until no joint moves more than 1 mrad between checks (at most 16 points per millisecond).
- **Velocity, acceleration, jerk:** central differences of the positions over 2, 4 and 8 ms, with a 1% tolerance on velocity and 5% on acceleration and jerk. Differencing over a few milliseconds keeps single-precision rounding below the tolerance. It also averages over spikes shorter than that, so it can miss a violation the gate's 1 ms difference sees.
- **Reported:** how many runs have a violation, by type, among the runs that passed the gate and among all runs that returned a trajectory.

## Repeatability

Over the solved runs of one query (then the median over queries):

- **Time spread and length spread:** standard deviation ÷ mean.
- **Distance between repeated paths:** each pair of runs is compared at 64 equal fractions of arc length; the mean joint-space distance, averaged over pairs. Zero means the same path every time. Also given as a share of the path length.
- A planner that does not use the seed returns the same path each time, so only its time spread says anything. The table marks which planners use the seed.

## Cost against time (improving planners)

For planners that keep improving a solution: the median path cost ÷ best known length, by planning time.

- **OMPL RRT\*, BIT\*:** one run, and the best cost after each time slice.
- **VAMP FCIT\*, AORRTC, RRT\*:** VAMP stops at an iteration budget, so the planner is run from scratch at a ladder of budgets, as VAMP's own `convergence_benchmark.py` does. Each run gives one point.
- Costs are the planners' raw path lengths, before simplification.

## Board cost

- **Build and warm-up:** the time to construct the planner, and its first, untimed plan.
- **Peak process memory:** the planner process's peak resident memory (`VmHWM`). On a Jetson this leaves out GPU allocations.
- **Board RAM rise:** peak RAM in use on the whole board while the planner ran, minus the RAM in use before it started (tegrastats). It includes GPU memory, which the Jetson shares with the CPU, and anything else that changed on the board meanwhile.
- **Energy per plan:** board input power (tegrastats `VDD_IN`, sampled every 0.1 s) while planning.
  - If a planner's timed plans last under 5 s in total, it plans the queries again, back to back, for 5 s, and the energy comes from that loop.
  - "Whole board" is mean power while planning × planning time ÷ plans. "Above idle" subtracts the power measured for 3 s before the planner started.
  - A reading is marked **reliable** only with at least 20 power samples while planning and a rise over idle of at least three standard deviations of the idle reading. Otherwise the number is still shown, marked not reliable, with the reason.
  - **What it cannot tell:** `VDD_IN` is the whole board. Other sessions were logged in on the Jetson during the runs, the idle reading drifts by a few tenths of a watt, and a plan shorter than 0.1 s is never seen on its own, only as an average over the loop. Treat differences below about a factor of two as noise. Not measured on machines without tegrastats.

## Scaling

- **Obstacle count:** the scenes of one problem set have different numbers of obstacles, so the tables give the rank correlation between a scene's obstacle count and the median time to trajectory in it. With three to six scenes per set this is a weak indication.
- **Number of joints:** the Panda has 7 and the UR5e 6, but the sets also differ in robot and scenes. The results compare the sets; they do not isolate the joint count. A controlled scaling needs problem sets that the benchmark does not have yet.

## Tracks

Measures beyond point-to-point planning, one track each (`src/planner_bench/tracks/`, results in `results/tracks/`, tables at the end of [results.md](results.md)). `planner-bench track NAME` runs one.

### Payload and torque feasibility (`planner-bench track torque`)

Can the robot's motors produce the planned motion with a load at the tool? Computed on the stored trajectories; no planner is run again.

- **Joint torque:** inverse dynamics (Pinocchio's recursive Newton-Euler algorithm) at every 1 ms sample of the trajectory that would be executed, using the velocity and acceleration the gate used.
- **Payload:** a point mass at the origin of the setup's end-effector link: 0, 1, 3 and 5 kg. A payload is reported for a robot only if gripper plus payload is within its rated payload.
- **Peak torque ÷ limit:** the largest |torque| ÷ limit over all judged joints and all samples of one run. **Within limits:** that ratio is at most 1.
- **Where the numbers come from:** link masses, centres of mass and torque limits are from the manufacturers' description files (`src/planner_bench/dynamics_models/`; `scripts/make_dynamics_models.py` names each source). **They are not identified on a real robot.** Universal Robots' inertia tensors are cylinder approximations; the Panda's values are an identification from the literature that Franka's file ships and calls not official.
- **What is left out:** joint friction, motor and gear inertia, and any limit that depends on speed. Real torques are higher, so "within limits" here is necessary, not sufficient.
- **Model check:** the benchmark's robot file gives the kinematics and the manufacturer's file the inertias; before use, the two are checked to be the same mechanism at random configurations (`torque.match`). A joint with no manufacturer's limit (the rail) is not judged.

### Cartesian tool paths (`planner-bench track cartesian`)

The problem is a tool path with a commanded constant tool speed: a straight line, a circular arc, or straight legs through waypoints with a blend radius. The names follow ISO 9283 clause 8, which defines them for a real robot measured with an external instrument. **Here everything is computed on the planned 1 kHz trajectory through the kinematic model. These are properties of the plan, not measured robot accuracy.**

- **Path deviation (ISO: path accuracy):** distance of each planned tool position from the commanded path; the maximum and the RMS over a run. In a sequence, samples inside a blend sphere (the blend radius around a corner) are left out, so cutting the corner there is free and leaving the legs outside it counts.
- **Orientation deviation:** angle between the planned tool orientation and the commanded one at the closest path point.
- **Corner round-off (ISO: CR):** the smallest distance between a corner point and the planned path. 0 means the path goes through the corner.
- **Corner overshoot (ISO: CO):** how far the planned path goes beyond the second leg, on the outside of the corner, after its closest approach to the corner.
- **Lowest speed in the blend:** smallest tool speed inside the blend sphere ÷ commanded. 0 is a stop at the corner.
- **Speed accuracy (ISO: AV):** (mean planned tool speed − commanded) ÷ commanded, over the middle half of the path length.
- **Speed fluctuation (ISO: FV):** (largest − smallest planned tool speed) ÷ commanded, over the same part. **Peak speed:** largest ÷ commanded there.
- **Held:** path deviation at most 1 mm, orientation at most 0.5°, end reached within 1 mm, speed accuracy within 5%, no collision and no joint position limit broken at any 1 ms sample, joint velocity and acceleration within the limits.
- **Refused, warned, silent:** a planner that returns no trajectory refused, with a reason. One that returns a trajectory that is not *held* was *silent*, unless what it returned names that fault (*warned*). Problems where the path cannot be held (too fast for a joint, blocked, out of reach) test whether a planner refuses.
- **No speed input:** an entry that cannot be told a tool speed is scored on the path only, and not on the too-fast problems.
- **Waypoints and the 1 kHz stream:** Pilz and MoveIt return sparse waypoints with velocities and accelerations. The 1 kHz trajectory is the quintic interpolation a joint trajectory controller applies. Joint velocity and acceleration limits are judged on the planner's own waypoint values; the interpolated stream's peaks are reported beside them and not judged, because they depend on the interpolation as much as on the planner. Jerk is not judged: trapezoidal profiles have none to speak of.
- **Speed is commanded; acceleration is not.** Every entry that takes a tool acceleration gets 1 m/s².
