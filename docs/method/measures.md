# What is measured

Every measure is computed by the harness (`src/planner_bench/metrics.py`), the same way for every planner, from the planner's 1 kHz trajectory and the scene. Lengths, clearance and the re-check use planner-bench's own forward kinematics and exact obstacle shapes, not any planner's. Each has a known-answer test in `tests/test_metrics.py`. The numbers are in [results.md](../results/index.md).

A **run** is one query planned once. A planner plans every query several times (seed index 0, 1, …). Unless a table says otherwise, a number is the median over the runs that passed the gate.

## Success

- **Solved:** the trajectory passes the 1 kHz gate ([gate.md](gate.md)) and was ready within the budget (30 s). Counted at two penetration tolerances, the same for every planner: **0.1 mm** (the stated tolerance; the figures and every median below use it) and **zero**. "As returned" is the trajectory untouched; the main count also allows a uniform slow-down when the only failures are judged limits (velocity, acceleration, and jerk where a published limit exists), by the smallest factor up to 10 that passes, found by search; the factor is recorded per run (`R2.scale`; [gate.md](gate.md)).
- **Penetration depth:** for every run that returned a trajectory, the deepest any robot sphere is inside an obstacle, and the deepest overlap of a checked sphere pair, at any 1 ms sample. The tables list the depths of every rejected run that touches something.
- **Solved within a time budget:** the share of all runs with a gate-passing trajectory ready within 1 ms, 3 ms, … 30 s.

## Time

- **Time to trajectory:** from the planner receiving the query to its 1 kHz trajectory being ready. It has two parts, and they are reported separately because only the first is the planner's:
  - **Planning time:** from receiving the query to the planner's own output: a path (the sampling planners, after their own simplification), positions without times (CHOMP, STOMP, TrajOpt), or a timed trajectory (cuRobo, PyRoki, the baselines). It includes the planner building its own collision environment for the query, and for the planners behind a driver or a container the pipe to it.
  - **Harness time:** the rest. The harness turns the planner's output into 1 kHz samples (Ruckig or a spline, sampled in Python: about 2.6 ms for a straight line, more for many waypoints) and, when the gate slows a trajectory down, rescales it. A C++ pipeline would spend far less here; do not read it as the planner's.
- **Build and warm-up:** what a planner costs once per start, before its first plan: constructing it (loading models, compiling kernels) and one untimed plan. Seconds for the CPU planners, tens of seconds to minutes for the GPU planners; see Board cost.
- **Budgets differ.** Every entry stops at 30 s, but several stop earlier by their own rule (an iteration cap, 1 s, 10 s per attempt): the table in [planners.md](planners.md) lists every entry's, and the solved-within-time figure is where they are compared.

## Intervals, and what the ring means

- **n** is given with every share: runs solved of runs made.
- **A share's 95% interval** is given two ways: the Wilson interval on runs, and a percentile bootstrap that resamples whole problems (2,000 resamples). Runs of one problem are not independent: a planner that fails a problem on one seed tends to fail it on the others, and an entry that ignores the seed repeats itself exactly. The Wilson interval is then too narrow, so the figures draw, and the ring uses, the wider of the two.
- **A median's 95% interval** is the same bootstrap over problems.
- **The ring** in a figure marks the best entry of a column only if its interval and the runner-up's do not overlap, the two values differ by at least the column's stated minimum meaningful difference (for example 1 ms for planning time, 0.1 mm for path deviation), and both entries solve at least half their runs. Otherwise the column has no ring. Time is ringed on the planner's own planning time, never on a time that includes the harness's; spread columns never ring an entry whose repeats returned the same path every time. The differences, column by column, are in [figs/README.md](../figs/README.md).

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

## Trajectory duration, and jerk

- **Motion time as executed** is what the main figure shows: the duration of the trajectory that passed the gate. Who timed it differs by planner ([planners.md](planners.md)), and the tables say which:
  - cuRobo, PyRoki and the baselines time their own trajectory.
  - **For the sampling planners (VAMP, OMPL) the harness's time law stops at every waypoint** (Ruckig, rest to rest on each straight segment, so that the trajectory stays on the lines the planner checked). That costs time at every waypoint; a controller that blends through waypoints would be faster. Their duration is therefore an upper bound on what those paths need, not a property of the planners.
  - CHOMP, STOMP and TrajOpt return positions without times; the harness puts its spline through them (a quintic that starts and ends at rest; a cubic up to v0.6) at the shortest duration within the limits. PyRoki's and cuRobo v0.7's timed knots go through the same spline at their own times.
  - **The harness's spline respects joint position limits (G4).** Where the quintic would leave a joint's position limit by more than the gate's tolerance (10⁻⁵ rad) between knots that are within it, that joint is interpolated instead by a bounded piecewise quintic through the same knots at the same times: each knot keeps its value, takes the slope of the shape-preserving cubic (PCHIP) cut to 2 times the smaller of its two neighbouring segment slopes (the largest that keeps a quintic segment with zero end accelerations monotone is 15/7), and zero acceleration. Every segment stays between its two knots, the curve is C2, and it starts and ends at rest. Every other joint, and every trajectory whose quintic stays within its limits, is unchanged. Up to G3 the quintic overshot a limit between knots that respected it by up to 8.6 mrad, and the run failed on "joint limits" (fourth review, item B). The joints so interpolated are reported per trajectory (`bounded_joints`).
  - Because the timing is not one law for everyone, this column never carries a ring.
- **Why there is no pass-through-waypoints law:** neither tool for it is usable here. The Ruckig on this board (community edition 0.19.4) computes a trajectory through intermediate waypoints only by sending them to a remote service, which a benchmark cannot depend on; TOPP-RA is not installed.
- **Duration under one spline law, in the tables beside it.** The one time law that is the same for every planner's path and does not stop:
  1. The path is reduced to its geometry and resampled every 0.05 rad of joint-space arc length.
  2. A natural cubic spline goes through the samples. This rounds corners over about 0.05 rad.
  3. The spline is traversed once, rest to rest, with one minimum-jerk (quintic) profile, in the shortest duration for which every joint meets the shared velocity, acceleration and jerk limits.
- **Limits of the spline law, and why it is not in the figure:** it is one profile along the whole path, so a single sharp corner slows the whole motion. Paths with corners (the sampling planners') come out several times longer under it than as executed with a stop at every waypoint, which says more about the law than about the paths. It is also not executable (the rounded corners are not collision checked) and not time-optimal. It compares how smooth path shapes are; read it as that.
- **Jerk** (integrated squared jerk, rad²/s⁵, and peak jerk, rad/s³, of the executed trajectory) is reported only for the entries that time their own trajectory, in the tables. For the others it would score the harness's time law, a stop at every waypoint or a spline through sparse positions that nobody would execute as it is, not the planner. The results files still hold it for every run.

## Re-check

Since decision 2 ([decisions.md](../record/decisions.md)) the gate, too, judges positions only, differenced at 2 ms (velocity over 4 ms where the re-check uses 2 ms; acceleration and jerk as here). What the re-check adds is the look between the 1 kHz samples, for collisions and joint limits.

- **Collision, self-collision, joint limits:** positions are interpolated until no joint moves more than 1 mrad between checks (at most 16 points per millisecond).
- **Velocity, acceleration, jerk:** central differences of the positions over 2 ms (velocity), 4 ms (acceleration) and 8 ms (jerk), with a 1% tolerance on velocity and 5% on acceleration and jerk. (The gate itself, where jerk is judged, differences jerk at 1 ms as libfranka does: [gate.md](gate.md).) Differencing over a few milliseconds keeps single-precision rounding below the tolerance. It also averages over spikes shorter than that.
- **The window matters, and is stated with every number.** A velocity step between two samples reads as an acceleration of the step divided by half the window, whatever the motion was. The results therefore also give the peak acceleration implied by the positions at windows of 2, 4, 10, 20, 50 and 100 ms (`recheck.by_window`), and the tables show 4, 20 and 100 ms where it matters (cuRobo v0.7, [runs.md](../record/runs.md), D3).
- **Reported:** how many runs have a violation, by type, among the runs that passed the gate and among all runs that returned a trajectory.

## Repeatability

Over the solved runs of one query (then the median over queries):

- **Time spread and length spread:** standard deviation ÷ mean.
- **Distance between repeated paths:** each pair of runs is compared at 64 equal fractions of arc length; the mean joint-space distance, averaged over pairs. Zero means the same path every time. Also given as a share of the path length.
- **Five repeats or nothing.** A spread is given only for an entry that planned every query at least five times, over the queries it solved all five times. With fewer the cell is empty.
- A planner that does not use the seed returns the same path each time, so only its time spread says anything. The table marks which planners use the seed. An entry that ran to its time or iteration cap in more than half its runs has a small time spread because it mostly runs out its clock; it is never marked best for it. Which entries did is read from the results, not assumed ([planners.md](planners.md), the column "Its cap, in the results"). An entry whose repeats returned the same path every time is never marked best for either spread.

## Cost against time (improving planners)

For planners that keep improving a solution: the median path cost ÷ best known length, by planning time.

- **OMPL RRT\*, BIT\*:** one run, and the best cost after each time slice.
- **VAMP FCIT\*, AORRTC, RRT\*:** VAMP stops at an iteration budget, so the planner is run from scratch at a ladder of budgets, as VAMP's own `convergence_benchmark.py` does. Each run gives one point.
- Costs are the planners' raw path lengths, before simplification.

## Board cost

- **Build and warm-up:** the time to construct the planner, and its first, untimed plan. A column of the cost figure.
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

Measures beyond point-to-point planning, one track each (`src/planner_bench/tracks/`, results in `results/tracks/`, tables at the end of [results.md](../results/index.md)). `planner-bench track NAME` runs one.

### Payload and torque feasibility (`planner-bench track torque`)

Can the robot's motors produce the planned motion with a load at the tool? Computed on the stored trajectories; no planner is run again.

- **Joint torque:** inverse dynamics (Pinocchio's recursive Newton-Euler algorithm) at every 1 ms sample of the trajectory that would be executed, using the velocity and acceleration the gate judges: the positions differenced at 2 ms, for every planner (since decision 2; T1's rows, the Panda's and the UR5's, used the planner's own where it supplied them).
- **Payload:** a point mass at the origin of the setup's end-effector link: 0, 1, 3 and 5 kg. A payload is reported for a robot only if gripper plus payload is within its rated payload.
- **Peak torque ÷ limit:** the largest |torque| ÷ limit over all judged joints and all samples of one run. **Within limits:** that ratio is at most 1.
- **Where the numbers come from:** link masses, centres of mass and torque limits are from the manufacturers' description files (`src/planner_bench/dynamics_models/`; `scripts/sets/make_dynamics_models.py` names each source). **They are not identified on a real robot.** Universal Robots' inertia tensors are cylinder approximations; the Panda's values are an identification from the literature that Franka's file ships and calls not official.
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

### Controller in the loop (`planner-bench track controller`)

Can a UR controller realise the plan? A subsample of UR5e trajectories is sent to Universal Robots' controller simulator, one joint target per 2 ms controller cycle to `servoj`, and the controller's own commanded joint stream is compared with the plan. **The simulator runs the real controller software against a simulated arm with no real physics: the simulated arm follows the commanded stream exactly. This measures what the controller commands, not how accurately a robot would move.** Time is the controller's own clock.

- **Deviation at the same time:** largest distance between the commanded stream and the plan at the same controller time, at the tool (and in joint space in the results file). A controller that is 50 ms behind a tool moving at 2 m/s shows 100 mm here without being off the path.
- **Lag:** the constant delay that best explains the difference, and the deviation left after shifting the plan by it.
- **Off the path:** largest distance of the commanded stream from the planned path as a curve, whatever the time. This is the change of shape: a corner cut, a waypoint not reached.
- **Start latency:** controller time from the first target until the commanded stream first moves (by 0.1 mrad), minus the same for the plan.
- **Added duration:** controller time until the commanded stream stays within 1 mrad of the plan's end, minus the time at which the plan itself does.
- **Completed:** no safety event (protective stop or other), the program ran, and the stream settled at the plan's end.
- **Torque warnings:** the controller has its own dynamic model and writes a warning when the torque it computes for its target exceeds a joint's limit. Counted per trajectory from its log. These are the controller's numbers for an arm with no payload, not this benchmark's.
- **Two ways of sending:** *streamed* (a client sends each target over RTDE as the controller's cycles arrive, the way a driver does) and *in a program* (the same targets written into one controller program, no client in the loop). The difference between the two is the client's timing, not the controller.

### Whole pick-and-place cycles (`planner-bench track cycle`)

- **Cycle:** five point-to-point legs in one scene (approach, pick, transfer, place, return), built from existing queries; each leg is planned on its own.
- **Cycle completed:** all five legs pass the gate within the budget. **Cycle time:** time to an executable trajectory plus its duration, summed over the five legs. **Planning share:** the planning part of that sum.
- **Planning time, median, 95th and 99th percentile:** time until the planner answered, over every answer, solved or not. A failure that takes the whole budget counts as 30 s; that is the point of a tail measure.
- **Determinism:** every leg is planned twice, in two fresh processes, same input, same seed index. *Identical* is the same 1 kHz samples bit for bit. Otherwise the two paths are compared at 64 points evenly spaced along each (largest joint difference) and by duration; *same within tolerance* is at most 1e-6 rad and 1e-6 s.

### Scene-error sweep (`planner-bench track scene-error`)

- **Given scene, true scene:** the planner gets a scene in which every obstacle is moved by 2, 5, 10 or 20 mm in a direction fixed per obstacle; the true scene is the original.
- **Solved:** passed the gate in the given scene. **Collides:** among the solved, the trajectory touches a true obstacle at some 1 ms sample. **Deepest penetration:** how far inside.
- **Closest approach with no error:** the planner's smallest distance to an obstacle on the same queries in the main run. A planner that stays d millimetres clear cannot be made to collide by a shift smaller than d, so its collision rate at an error size should follow the share of its error-free runs that come closer than that size; the table puts the two side by side.
- **Not covered:** rotations, wrong sizes, missing or extra obstacles, sensor noise.
