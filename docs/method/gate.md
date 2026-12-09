# The gate

Every trajectory from every planner goes through the same check (`src/planner_bench/gate.py`). A second, finer check that trusts only positions is described under "Re-check" in [measures.md](measures.md).

The trajectory is sampled every 1 ms. The rule is **G4** ([runs.md](../record/runs.md), "Fourth review"; G3 before it, "Third
review"); every results file records it in its `gate` block (steps, tolerances, padding, rest tolerance and how it is
read, the jerk difference, slow-down search, the harness spline, which limits are pass/fail).

At every sample:
- No robot sphere penetrates an obstacle, and no sphere pair checked for self-collision penetrates (see the tolerance below).
- Every joint is within its position limits (10⁻⁵ rad). The harness's own spline keeps a joint within its limits
  wherever the planner's knots are (G4; [planners.md](planners.md)), so a planner is not failed on a limit only the
  harness's interpolation crossed.

On the positions **held still for 20 ms before the first sample and after the last** (the padding), differenced at one
step for every planner, h = 2 ms: v = [q(t+h) − q(t−h)] / 2h, a = [q(t+h) − 2q(t) + q(t−h)] / h²,
j = [q(t+2h) − 2q(t+h) + 2q(t−h) − q(t−2h)] / 2h³ (footprints 4, 4 and 8 ms):
- |velocity| is at most 1.01 times its limit and |acceleration| at most 1.05 times its limit;
- |jerk| is at most 1.05 times its limit **only where the robot's jerk limit is published** (the Panda: Franka's limits
  as libfranka encodes them). There it is differenced **at 1 ms, as libfranka differences commanded positions**:
  j = [q(t) − 3q(t−1 ms) + 3q(t−2 ms) − q(t−3 ms)] / (1 ms)³ (footprint 3 ms; G4). That is the jerk Franka's own
  controller computes from the same 1 kHz positions. On the UR5 and UR5e (500 rad/s³, no published source) jerk is
  reported (the 2 ms central difference above), not judged (`limits.jerk_judged: false` in their setups).
- **What a 1 ms jerk can and cannot see.** An acceleration step of size A that falls on a sample reads A / 2 ms (between
  samples up to 1.5 times that), exactly as libfranka reads it. On the Panda every joint's acceleration limit is its jerk
  limit times 2 ms, so a step reads A / (acceleration limit) of the jerk limit: a step larger than the limit fails, and
  so does any step between samples above about two thirds of it, but a step of up to the full limit falling exactly on a
  sample reads at most the jerk limit, as it does for the robot's own controller, which then accepts it too: at 1 kHz
  it cannot be told from the fastest ramp Franka's limits allow. The PTP baseline's trapezoid fails on jerk under G4 in
  every stored Panda run. A stop is judged by the rest condition below, at the same tolerance as on the UR robots.

The padding makes both ends part of what the limits judge, by the same mechanism for every planner: a trajectory that
starts or ends moving steps in velocity where the padding begins, which the acceleration difference sees; one that stops
with acceleration left steps in acceleration, which the jerk difference sees.

The trajectory must also start at the start configuration and end at the goal (within 10⁻³ rad), have at least 7
samples, and **start and end at rest**: at its first and at its last sample, velocity under 0.01 rad/s and acceleration
under **a quarter of the limit, on every robot** (G4). Both are read on the unpadded positions, mirrored for the start.
Velocity: [11q(T) − 18q(T−h) + 9q(T−2h) − 2q(T−3h)] / 6h at h = 2 ms (third order, exact for a cubic end; G2 amendment
1). Acceleration on the UR robots: [2q(T) − 5q(T−h) + 4q(T−2h) − q(T−3h)] / h² at h = 2 ms, exact when the last 6 ms
is a cubic. **On the Panda** (where jerk is judged): [8d₁ − d₂] / 2h² with d_k = q(T−kh) − q(T) at h = 1 ms, exact when
the last 2 ms is a cubic that ends at zero velocity (a residual velocity v adds about 3v/h, the acceleration that
stopping it within the step takes). The reason for the second form: the Panda's acceleration limit is its jerk limit
times 2 ms on every joint, so a jerk-limited stop goes from the limit to zero acceleration within the last 2 ms, and the
6 ms difference reads such a stop, which ends at zero acceleration, as up to 0.67 of the limit (0.33 at 1 ms); the 2 ms
form reads it as zero and reads a clamped stop exactly. G3 instead raised the Panda's tolerance to what the jerk limit
allows over 6 ms, 22.5 to 60 rad/s², above every Panda acceleration limit, so a stop with up to the whole limit left
passed (fourth review, item C). A clamped stop with 0.69 of the limit left now fails (`tests/test_gate.py`).

**Positions only, for every planner** ([decisions.md](../record/decisions.md), 2). Velocity or acceleration a planner reports
beside its positions is never used: a controller that is sent positions sees what the positions imply. For a trajectory
whose samples are exact, each difference is a weighted average of the true derivative, so a trajectory within its limits
(and at rest at its ends, so that the padding continues it) passes. The 5% on acceleration and jerk covers the rounding of
single-precision positions (up to 45 rad/s³ in jerk at the 2 ms step; at the 1 ms step where jerk is judged, up to
960 rad/s³, 13% of the Panda's smallest jerk limit: every trajectory judged there is in double precision). Until v0.5 the gate used a planner's own velocity and
acceleration where it supplied them; until v0.6 it differenced inside the trajectory only, checked rest at the end only
(velocity), and judged jerk on every robot.

**One penetration rule for every planner, two counts.** For every run that returned a trajectory the results give the deepest penetration of an obstacle and of a checked sphere pair at any sample. Success is then counted twice:
- **at the stated tolerance, 0.1 mm:** a penetration of at most 0.1 mm does not fail the trajectory. This is the count the figures show. 0.1 mm is the pose repeatability of the least repeatable arm in the benchmark (Panda and UR5: ±0.1 mm; UR5e: ±0.03 mm; manufacturers' figures): a commanded penetration smaller than that cannot be told from contact on the robot. The value and the reason were written down before any count was made ([runs.md](../record/runs.md), G1).
- **at zero tolerance:** any penetration fails. The tables give this count beside the other, and the depth of every rejected run that touches something.

The tolerance applies to penetration only, and to every planner alike: a planner whose own solver allows small penetrations (TrajOpt's constraint tolerance is about 0.1 mm) and a planner whose edge check misses a graze between waypoints (the sampling planners) are judged by the same number.

Obstacles are checked with their exact shapes. A planner may represent a shape more conservatively, which can only make it refuse more:
- VAMP checks cylinders as capsules.
- cuRobo gets each cylinder and each sphere as its bounding box: its PRIMITIVE collision checker loads boxes only.

**As returned, and after slow-down.** "As returned" is the trajectory exactly as the planner produced it. If it fails only on judged limits (velocity, acceleration, and jerk where judged; an end-acceleration reading beside one of those is judged again afterwards), "after slow-down" plays the same trajectory uniformly slower, by the smallest factor in [1, 10] whose padded positions pass the judged limits, found by bisection to 0.5%; the full gate then judges it again (where jerk is judged, a trajectory the harness spline
made from timed knots is slowed by scaling its knot times, which is exactly the same motion played slower; elsewhere
the 1 kHz samples are resampled with a shape-preserving cubic, whose acceleration steps between samples only a 1 ms
jerk difference would see), and the factor is recorded per run (`R2.scale`). A run that fails even ten times slower says "slow-down cap". The search replaced, in v0.7, a single factor computed from the ratios on the assumption that velocity, acceleration and jerk fall as 1/s, 1/s² and 1/s³; positions that step in acceleration fall only as 1/s² in jerk, so that factor could be too small. A trajectory whose end moves is never slowed down, and neither is one that fails on anything other than limits. The time to search and rescale counts toward the time to trajectory. A query is solved only if its trajectory passes and was ready within `budget_s`.

**Timing.** Each planner is built, then plans the first query once, untimed. The build time and that warm-up are reported in `results.json`. Every query is then timed, including the first. Times are wall-clock times on your machine, so compare planners run on the same machine.

## The same robot model for every planner

**The same robot model.** Every adapter is built from the setup's spherized URDF, with the same spheres, zero padding and the same self-collision pairs. Self-collision pairs follow VAMP's robot generator (Cricket):
- links joined by fixed joints form one rigid body and are never checked against each other;
- an SRDF pair disables collision checking between the two whole bodies.

## What the benchmark does not do

- **No meshes at run time.** The robot must be described by spheres, and obstacles must be boxes, spheres or cylinders. To make spheres from meshes: the UR5e files are made with [foam](https://github.com/CoMMALab/foam) by `scripts/sets/make_ur5e_spheres.py` (cover each link's collision mesh, then grow the spheres until a dense sample of the mesh is inside; [decisions.md](../record/decisions.md), 1); `scripts/sets/spherize_urdf.py` is a simpler cover with a stated margin.
- **No pose goals and no IK.** Queries are joint-space start and goal configurations.
- **No dynamics.** Joint torque limits, payload and tracking error are not checked. The gate checks kinematic limits only.
- **A subsample, not the whole sets.** The five full problem sets hold 1,697 problems; the results are for a pre-registered stratified subsample of them ([runs.md](../record/runs.md), R9), because the whole does not fit this board's disk and time. The two example sets have six queries each.
- **Tested on one machine.** Every planner has run on a Jetson Orin NX: cuRobo v0.7.7 and PyRoki with JAX 0.6.2. Other GPUs and versions have not been tried.
