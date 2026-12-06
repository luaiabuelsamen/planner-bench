# Known limitations and open decisions

What the results do not show, what could not be measured, and the decisions that are still open. Numbers are in [results.md](results.md); every run, with its plan written before it ran, is in [runs.md](runs.md); the decisions settled on 2026-11-26 and their sources are in [decisions.md](decisions.md).

## Scope

- **A subsample, on one board.** The figures and main tables rest on 230 of the 1,697 problems of the five problem sets: the stratified subsample drawn before any planner ran ([runs.md](runs.md), R9), whole again since R12 (the 9 `rail_pillars` problems whose start or goal collides on the current UR5e model take start and goal recomputed by IK for the same tool poses; third review, item 7d), with 5 runs per problem for CPU entries and 3 for GPU entries (R10). The whole would need on the order of 60 GB of disk and over 100 hours of board time; `planner-bench bench --sets full` runs it. Everything ran on one Jetson Orin NX 16 GB.
- **Not every trajectory is kept.** Every trajectory of the main run was measured and then deleted, except those of every tenth problem ([results.md](results.md), "Problem sets"). A measure added later can be computed on that tenth only. So on the Panda and UR5 sets the rows of the entries not planned again in the third review (every VAMP and OMPL entry, the straight line, cuRobo V2) are R10's records, judged before decision 2 and carried: G3 applied to every stored trajectory of theirs (R10's tenth and R9's) changes no verdict, and the figures and tables name them as carried ([runs.md](runs.md), G3 re-judge, R12).
- **Spreads need five repeats.** The GPU entries ran three times per problem, so they have no time or path spread.
- **Scaling** with the number of joints is not isolated: the sets differ in robot and scenes as well. Scaling with the number of obstacles is a rank correlation over three to seven scene families.

## Time

- **OMPL's times are upper bounds.** The OMPL entries run through OMPL's Python bindings and pay a Python call per collision check: about 3.4 times a compiled OMPL with the same checker for RRT-Connect (D4), inferred for the other OMPL entries. The compiled driver links OMPL 1.6 and the bindings are 2.0.1, so part of the ratio may be the version.
- **Time to trajectory includes the harness's own Python work** (time-parameterisation and sampling at 1 kHz). Planning time is reported separately and is the column the figures rank.
- **STOMP's and TrajOpt's planning time in the main run includes the harness's spline** (about 5 ms and 2 ms): their adapters stopped the clock after it. The adapters are fixed for later runs; the main run's numbers are as measured (R10 result).
- **Budgets differ by entry,** and some caps are iteration counts, not times. Which entries ran to their cap on every run is read from the results ([planners.md](planners.md)).
- **The board was shared.** Energy per plan is the whole board's power above idle; differences below about a factor of two are not resolved.

## Trajectories

- **No time law that passes through waypoints.** The Ruckig installed (community edition 0.19.4) computes trajectories through intermediate waypoints only through a remote service, which a benchmark cannot depend on, and TOPP-RA is not installed. The harness therefore stops at every waypoint of the sampling planners' paths, so their trajectory durations are upper bounds, and jerk is reported only for the entries that time their own trajectory.
- **Every planner is judged on its positions** (decision 2): velocity, acceleration and jerk are differences of the 1 kHz positions at a 2 ms step. A real peak shorter than that step is averaged; the gate does not see it. Under this rule cuRobo v0.7 solves no problem in any row: its CUBIC output (the main row) ends still moving, its default output (LINEAR_CUDA, a second row) implies many times the acceleration limit, which one uniform slow-down does not remove (R11, G2). The PTP baseline's trapezoid fails on jerk the same way. A controller sent cuRobo's reported velocity and acceleration as feed-forward would see something else; this benchmark judges what the positions imply.
- **The jerk column** of the tables still uses the generator's own acceleration where it supplies one (cuRobo V2, cuRobo v0.7's default output, the baselines); the gate does not.
- **The torque track and the controller track score trajectories as the gate passed them:** for most entries that is the harness's time law, not the planner's. Since decision 2 the torque track takes velocity and acceleration from the positions for every planner. The Panda and UR5 rows of the torque track still rest on R9's trajectories under the old rule (T1); the UR5e rows on R11's.

## Tracks

- **Controller in the loop: preliminary.** Universal Robots' controller simulator ran under processor emulation (amd64 on arm64) without its user interface, in one of its two registered modes. The second mode (targets in a controller program, no client in the timing loop) would separate the controller's behaviour from the client's and was not run. On the board's kernel each start of an emulated container with an in-memory image store pins about 1.5 GB of memory until reboot (T3 amendment 3). The cause of the large deviations on plans near the joint speed limit is inferred, not shown. The section in [results.md](results.md) says so; it has no figure.
- **Torque:** inertias and limits from the manufacturers' description files, not identified on a robot; no friction or motor inertia, so real torques are higher. Universal Robots' article on the torque limits says the full value cannot be used in an application. The Panda is judged only at 0 and 1 kg and the UR5 at up to 3 kg (gripper plus payload within the rating). The rail's force is not judged.
- **Cartesian:** values are properties of the plan, not measured robot accuracy. Pilz and MoveIt return sparse waypoints; the 1 kHz stream is the harness's quintic interpolation of them. Two "too fast" problems were mislabelled by the generator and are withdrawn from scoring (T2 amendment 1); the generator should test the middle half of the path. Only the patched cuRobo v0.7 build ran on this track.
- **Whole cycles:** every entry was timed on a board with its memory free (T4b for 16 entries, T4 completion for the other 7). Cycle times are over each entry's own completed cycles, so they are not comparable between entries that complete different cycles. Every leg is planned on its own; no planner is told about the cycle.
- **Scene error:** translations only; no rotation, size error, missing obstacle or sensor noise.

## Models and limits

- **UR5e limits** (decision 3): 180°/s, 5 rad/s² (Universal Robots' MoveIt configuration, "chosen conservatively"; Universal Robots publishes no acceleration limit) and 500 rad/s³ (no published source at all; since the third review the gate reports jerk on the UR5 and UR5e and does not fail on it, and only the harness's own time laws use the value). The 12 rad/s² used before is a sensitivity run, reported in [results.md](results.md) only. The rail's acceleration and jerk are the arm's; there is no published value for them.
- **UR5 acceleration and jerk** (12 rad/s², 500 rad/s³) have no Universal Robots source either; they were kept because no published limit contradicts them (decision 3). So the UR5 and the UR5e are held to different accelerations.
- **The UR5e sphere model covers Universal Robots' meshes** (no point more than 1 mm outside), so it reaches past them by 10 to 20 mm on average per link; the model it replaced hugged the links and left parts of them uncovered by up to 38 mm. A covering model is conservative: planners that pass obstacles closely lose some problems, and some of the sets' starts and goals (computed against the old model) collide on it and are left out (S2). Since the third review the base carries spheres (above its 20 mm mounting flange, none below the mounting plane), so the arm against its own base is checked, except the upper arm against the base: their meshes come within 0.02 mm at the shoulder, so covering spheres overlap there in every configuration and the pair is not checked (S3; a modelling choice with no source, still to be confirmed). The rail has no geometry in any source and carries none.
- **One self-collision pair is skipped beyond Universal Robots' own** (forearm against wrist 2): dense sampling of the two wrist joints over their whole range found the meshes no closer than 8.2 mm (evidence, not a proof); the spheres overlap there in ordinary configurations. Without it, 26 of the 90 UR5e problems of the subsample would have a start or goal in self-collision on the spheres (S2).
- **Collision models.** VAMP checks cylinders as capsules (stricter than the gate); cuRobo receives cylinders and spheres as their bounding boxes; CHOMP plans on MoveIt's 2 cm distance field. The gate judges every trajectory on the same sphere model.
- **Not included:** planners that need Drake (no Linux aarch64 wheel). STOMP's task (noise, cost, filter) is a re-implementation of MoveIt's stomp_moveit, which does not exist for ROS 2 Humble.

## Open decisions

- **`rail_free` and the mounting plane** (third review, item 7c). The set has no obstacles, and 91 of its 103 problems
  start or end with the arm below its mounting plane (vamp-bench's poses), so it describes an arm with nothing below its
  base, not one on a floor-standing rail. A mounting-plane obstacle (`rail_pillars`' floor) was measured and not added:
  it would rule out 91 problems and fail 149 of 993 stored UR5e trajectories (runs.md, S3). Whether to rebuild the set
  with a plane and new problems is a decision still to be taken.
- **The base against the upper arm** is not checked (above); please confirm.

- **Panda sphere provenance.** 51 of the 59 spheres of VAMP's Panda model (the Panda set and the Panda example) equal spheres of cuRobo v0.7's `spheres/franka_mesh_inside.yml`, which is under NVIDIA's licence; VAMP distributes them under Apache-2.0 and they carry no NVIDIA header. If they count as derived, decision 1 asks for their replacement. The same method on the Panda's collision meshes makes the start or goal of 687 of the 699 Panda problems collide, 685 of them in self-collision with VAMP's SRDF (`results/diagnostics/panda_foam_trial.json`): a replacement needs its own self-collision analysis and a choice of whether the Panda set stays MotionBenchMaker's problems. Not done; [LICENSES.md](LICENSES.md), "Open".
- **SphereTree's notice and the UR5e spheres** (an open question for a lawyer, not resolved here): the UR5e arm spheres
  were computed with foam, which runs SphereTree, whose notice permits use "for educational, research and non-profit
  purposes". Whether that limits the use or distribution of the numbers it computed is recorded in
  [LICENSES.md](LICENSES.md), "Open".
- **The git history** still holds the removed NVIDIA-derived UR5e files: a public release must start from a fresh history (decision 1). The history has not been rewritten.
- **The controller track's second mode, and the track itself on x86.** It stays preliminary (decision 4); `.github/workflows/controller.yml` runs it on GitHub's x86 runner on manual dispatch only, and has not been dispatched. The UR5e rows it has rest on the replaced model and the old limits (T3).
- **A fair speed comparison with OMPL** needs the OMPL entries moved to the compiled driver (or the bindings' version matched).
- **A time law through waypoints** needs TOPP-RA installed or another local implementation.
- **vamp-bench,** the earlier study this benchmark grew from: whether to freeze it and point it here, and two checks to make there first. Its `bench/v2_timing.py` times paths with the same Ruckig call that bent segments here (CHANGELOG 0.2.0), and its UR5e-on-a-rail results may understate VAMP's success; and its statement that cuRobo v1's trajectories are smoother rests on the acceleration cuRobo reports.
