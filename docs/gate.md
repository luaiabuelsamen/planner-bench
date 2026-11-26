# The gate

Every trajectory from every planner goes through the same check (`src/planner_bench/gate.py`). A second, finer check that trusts only positions is described under "Re-check" in [measures.md](measures.md).

The trajectory is sampled every 1 ms. At every sample:
- No robot sphere penetrates an obstacle, and no sphere pair checked for self-collision penetrates (see the tolerance below).
- Every joint is within its position limits.
- |velocity| is at most 1.01 times its limit, |acceleration| and |jerk| at most 1.05 times theirs.

The trajectory must also start at the start configuration and end at the goal (within 10⁻³ rad), at rest (under
0.01 rad/s at its last sample).

**Positions only, for every planner** ([decisions.md](decisions.md), 2). Velocity, acceleration and jerk are central
differences of the 1 kHz positions at one step, h = 2 ms: v = [q(t+h) − q(t−h)] / 2h, a = [q(t+h) − 2q(t) + q(t−h)] / h²,
j = [q(t+2h) − 2q(t+h) + 2q(t−h) − q(t−2h)] / 2h³; the rest condition uses the second-order backward difference at the
same step. Velocity or acceleration a planner reports beside its positions is never used: a controller that is sent
positions sees what the positions imply. For a trajectory whose samples are exact, each difference is a weighted
average of the true derivative, so a trajectory within its limits passes. The 5% on acceleration and jerk covers the
rounding of single-precision positions (up to 45 rad/s³ in jerk at this step). Until v0.5 the gate used a planner's
own velocity and acceleration where it supplied them.

**One penetration rule for every planner, two counts.** For every run that returned a trajectory the results give the deepest penetration of an obstacle and of a checked sphere pair at any sample. Success is then counted twice:
- **at the stated tolerance, 0.1 mm:** a penetration of at most 0.1 mm does not fail the trajectory. This is the count the figures show. 0.1 mm is the pose repeatability of the least repeatable arm in the benchmark (Panda and UR5: ±0.1 mm; UR5e: ±0.03 mm; manufacturers' figures): a commanded penetration smaller than that cannot be told from contact on the robot. The value and the reason were written down before any count was made ([runs.md](runs.md), G1).
- **at zero tolerance:** any penetration fails. The tables give this count beside the other, and the depth of every rejected run that touches something.

The tolerance applies to penetration only, and to every planner alike: a planner whose own solver allows small penetrations (TrajOpt's constraint tolerance is about 0.1 mm) and a planner whose edge check misses a graze between waypoints (the sampling planners) are judged by the same number.

Obstacles are checked with their exact shapes. A planner may represent a shape more conservatively, which can only make it refuse more:
- VAMP checks cylinders as capsules.
- cuRobo gets each cylinder and each sphere as its bounding box: its PRIMITIVE collision checker loads boxes only.

**As returned, and after slow-down.** "As returned" is the trajectory exactly as the planner produced it. If it fails only on velocity, acceleration or jerk, "after slow-down" plays the same trajectory uniformly slower. The slow-down factor is the smallest that brings the worst ratio to 1, and the time to rescale counts toward the time to trajectory. The factor assumes that velocity, acceleration and jerk fall as 1/s, 1/s² and 1/s³; positions with steps in velocity or acceleration (a trapezoidal profile, piecewise-linear interpolation) fall more slowly and can still fail after it. The rest condition is not a limit: a trajectory that ends moving is not slowed down. A query is solved only if its trajectory passes and was ready within `budget_s`.

**Timing.** Each planner is built, then plans the first query once, untimed. The build time and that warm-up are reported in `results.json`. Every query is then timed, including the first. Times are wall-clock times on your machine, so compare planners run on the same machine.

## The same robot model for every planner

**The same robot model.** Every adapter is built from the setup's spherized URDF, with the same spheres, zero padding and the same self-collision pairs. Self-collision pairs follow VAMP's robot generator (Cricket):
- links joined by fixed joints form one rigid body and are never checked against each other;
- an SRDF pair disables collision checking between the two whole bodies.

## What the benchmark does not do

- **No meshes at run time.** The robot must be described by spheres, and obstacles must be boxes, spheres or cylinders. To make spheres from meshes: the UR5e files are made with [foam](https://github.com/CoMMALab/foam) by `scripts/make_ur5e_spheres.py` (cover each link's collision mesh, then grow the spheres until a dense sample of the mesh is inside; [decisions.md](decisions.md), 1); `scripts/spherize_urdf.py` is a simpler cover with a stated margin.
- **No pose goals and no IK.** Queries are joint-space start and goal configurations.
- **No dynamics.** Joint torque limits, payload and tracking error are not checked. The gate checks kinematic limits only.
- **A subsample, not the whole sets.** The five full problem sets hold 1,697 problems; the results are for a pre-registered stratified subsample of them ([runs.md](runs.md), R9), because the whole does not fit this board's disk and time. The two example sets have six queries each.
- **Tested on one machine.** Every planner has run on a Jetson Orin NX: cuRobo v0.7.7 and PyRoki with JAX 0.6.2. Other GPUs and versions have not been tried.
