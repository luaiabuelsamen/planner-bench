# Decisions

The decisions that were open in docs/results/limitations.md until 2026-11-26, as settled then after research into primary
sources: what was decided, the facts it rests on with their sources, and what was done. Runs are in [runs.md](runs.md);
numbers are in [results.md](../results/index.md); the provenance of every model file is in [LICENSES.md](../LICENSES.md).

## 1. UR5e collision spheres: replaced

**Decision (2026-11-26).** Replace the UR5e sphere models derived from cuRobo; do not keep them. Treat anything else
derived from NVIDIA-licensed cuRobo v0.7 files the same way.

**Facts it rests on.**
- cuRobo v0.7.8's `src/curobo/content/configs/robot/ur5e.yml` carries its own header, on top of the repository's
  non-commercial NVIDIA License: "Any use, reproduction, disclosure or distribution of this material and related
  documentation without an express license agreement from NVIDIA CORPORATION or its affiliates is strictly
  prohibited." The rail variant's spheres came from a file with the same header (`ur5e_x.yml`).
- cuRobo V2 (Apache-2.0) has no UR5e config. VAMP (Apache-2.0) ships a UR5 but no UR5e.
- Universal Robots' Universal_Robots_ROS2_Description (BSD-3-Clause) has the UR5e's collision meshes.
- foam (github.com/CoMMALab/foam, MIT) makes sphere models from a URDF or meshes.

**Audit.** Every robot, sphere and scene file is in [LICENSES.md](../LICENSES.md) with its source and licence. A
sphere-by-sphere comparison with cuRobo's configs (`scripts/sets/audit_spheres.py`,
`results/diagnostics/sphere_provenance.json`) found the replaced UR5e model equal to cuRobo v0.7's `ur5e.yml` in all
27 spheres, no match for VAMP's UR5, and 51 of 59 of VAMP's Panda spheres equal to cuRobo v0.7's
`spheres/franka_mesh_inside.yml`; the Panda is the open question below.

**The new UR5e model** (`scripts/sets/make_ur5e_spheres.py`; report `results/diagnostics/ur5e_spheres_foam.json`).
- Everything but the spheres is Universal Robots' own: `urdf/ur.urdf.xacro` of Universal_Robots_ROS2_Description
  (cloned, commit in each file's header) expanded with `ur_type:=ur5e`. Its kinematics equal the replaced files' at
  1,000 random configurations; its inertials are the UR5e's (the replaced files carried the UR5's).
- Spheres: foam's medial-axis method (SphereTree's `makeTreeMedial`, foam's default parameters, depth 1) on each moving
  link's collision mesh, with the number of spheres asked per link (`BRANCH`), then each sphere grown just enough that
  a dense sample of the mesh surface (100,000 points and every vertex) is inside. Checked on an independent sample of
  200,000 points against a stated tolerance of 1 mm.
- foam is used as a tool and is not in the repository. Its sphere-tree programs come from SphereTree, whose notice
  allows use "for educational, research and non-profit purposes"; nothing of SphereTree is copied here, only the
  numbers it computed. foam ships Windows binaries; SphereTree, Manifold and the mesh simplifier were built from
  source on the board.

  Per link (`results/diagnostics/ur5e_spheres_foam.json`; in parentheses the replaced cuRobo-derived model, measured the
  same way against the same meshes). "Largest gap" is the farthest any sampled point of the mesh lies outside every
  sphere; the tolerance was 1 mm.

| Link | Spheres (replaced) | Largest gap, mm (replaced) | Reach past the mesh, mean / largest, mm (replaced: mean) | Union volume / mesh volume |
|---|---|---|---|---|
| shoulder | 4 (1) | 0.00 (0.0) | 13.4 / 23.7 (25.5) | 1.67 |
| upper arm | 8 (8) | 0.33 (38.1) | 19.2 / 37.7 (3.7) | 1.70 |
| forearm | 8 (9) | 0.11 (21.6) | 20.2 / 34.4 (7.9) | 2.06 |
| wrist 1 | 4 (4) | 0.00 (12.7) | 12.6 / 20.3 (5.7) | 1.90 |
| wrist 2 | 4 (4) | 0.00 (11.8) | 13.1 / 20.1 (9.4) | 2.03 |
| wrist 3 | 2 (1) | 0.07 (2.3) | 9.6 / 21.0 (7.2) | 2.09 |
| **all** | **30** (27) | **0.33** (38.1) | | |


  Over-approximation is "how far the spheres reach past the mesh": the distance from points on the boundary of the
  spheres' union to the mesh surface (0 inside). The replaced model left parts of Universal Robots' meshes outside
  its spheres, by up to 38 mm on the upper arm and 22 mm on the forearm: it hugs the links and cuts their corners, so
  any model that covers the meshes is fatter in places, and planners lose a little room near obstacles.
- More spheres buy little: 16 spheres on the upper arm and forearm (foam's second level) bring their mean reach from
  about 19 and 20 mm to 15 and 14 mm. Other SphereTree methods (spawn, grid) fitted worse, and slower settings of the
  medial method (4× the medial spheres, 4× the cover points) changed nothing that mattered.
- The base (`base_link_inertia`) and the rail carried no spheres until the third review: in every scene that uses these
  files the base stands on a table, floor or mounting box 2 to 100 mm below it, which a cover of the base would touch.
  **Since the third review (item 7c; runs.md, S3)** the base carries 6 spheres that cover it above its 20 mm mounting
  flange and stay above the mounting plane (`scripts/sets/add_ur5e_base_spheres.py`), so the arm against its own base is
  checked, except the upper arm, whose mesh comes within 0.02 mm of the base's at the shoulder (that pair is not
  checked). The rail has no geometry in any source and carries none. In `ur5e_rail_free` (no obstacles) the arm can pass
  below the mounting plane, and 91 of its 103 problems start or end there; a mounting plane was measured and not added
  (S3), which is left to the owner.

**Self-collision.** The pairs skipped are Universal Robots' own, from `ur_moveit_config` 2.7.0
(`srdf/ur_macro.srdf.xacro`, Apache-2.0): the 11 pairs it disables, unchanged. Not from cuRobo's file, which skipped
the forearm against both outer wrist links.
- With Universal Robots' pairs alone, a covering sphere model puts the forearm into wrist 2 in many ordinary
  configurations where UR's meshes are a few centimetres apart, because the two covers reach 10 to 20 mm towards each other. With those
  pairs alone, 26 of the 90 problems of the subsample would have a start or goal in self-collision, 46% of the stored
  UR5e trajectories would change verdict (970 of them on self-collision only), and Universal Robots' own test goal
  `pos1` (below) self-collides by 7.6 mm (run S2). This is what
  turned the obstacle-free set's verdicts in run S1.
- The forearm and wrist 2 are three links apart; their relative pose depends only on the wrist 1 and wrist 2 joints.
  `scripts/sets/ur5e_never_pairs.py` sampled those two joints densely over their whole range on surface samples of UR's
  meshes (a 2° grid, then 0.25° wherever a smaller distance could hide). **What it showed: the closest approach found
  is 8.2 mm** (at wrist 1 89°, wrist 2 145°). An estimate of the smallest distance anywhere, after subtracting a sampled
  estimate of the mesh sample spacing and the grid error, stayed above zero, by 1 µm at its smallest
  (`results/diagnostics/ur5e_never_pairs.json`); that rests on sampled quantities and is not a proof. The pair is
  skipped on that evidence, with it in the SRDF: MoveIt's own criterion for disabling a pair ("Never") is a sampling
  criterion too, and this sampling is denser than MoveIt's. No other pair is added. (Until the third review this
  paragraph said "checked exhaustively"; it was not a proof, and the wording is corrected.)
- Known-answer tests (`tests/test_ur5e_model.py`): the configurations named in Universal Robots' own files are free
  of self-collision on all four UR5e files: `home`, `up` and `test_configuration` of `ur_macro.srdf.xacro`, `pos1` to
  `pos4` of `ur_robot_driver`'s `test_goal_publishers_config.yaml`, and the all-zero configuration.

**Every planner plans with it.** VAMP's compiled UR5e modules are regenerated from the new files with Cricket, VAMP's
path for adding a robot (`scripts/build/make_vamp_modules.sh`), and VAMP is rebuilt with them (`scripts/build/build_vamp.sh`); the
OMPL entries use those modules as their checker. cuRobo v0.7 and V2, PyRoki, CHOMP, STOMP and TrajOpt build their
robot from the setup's URDF and SRDF through their adapters, as before, so they get the same spheres and pairs.

**Removed.** The cuRobo-derived model files, run S1's 30 mm model, `licenses/NVIDIA_cuRobo_LICENSE.txt`, the NVIDIA
paragraphs of NOTICE and the package's licence field, and the lines of cuRobo source quoted in
docs/method/curobo_newton_fix.md. `tests/test_public.py` fails if a tracked file other than the documents that quote it
contains NVIDIA's licence header. **The git history still holds the removed files**: a public release must start from
a fresh history; the history is not rewritten here.

**Problems that the new model rules out.** The starts and goals of the three UR5e sets were computed with cuRobo's
IK against the replaced model. On the new one some collide (with an obstacle, or the arm with itself); those problems
are listed in each set's `problems.json` (`collide_on_model`) and left out of the subsample the runs use (`r11`, the
pre-registered `r9` without them): 40 of `ur5e_rail_pillars`' 103 problems (all on its floor, 4 cm below the mounting plane;
9 of the subsample's 30), 1 of `ur5e_pillars`' (not in the subsample), none of `ur5e_rail_free`'s; none in self-collision.
On the stored trajectories of R9 and R10 the new model changes 874 of 3,891 verdicts (22%), all from pass to fail, 730
of them on an obstacle only; on `ur5e_rail_free` none (run S2).

**Open: the Panda.** See [LICENSES.md](../LICENSES.md), "Open": 51 of the 59 spheres of VAMP's Panda equal spheres of a
cuRobo v0.7 config; replacing them the same way was tried and makes the start or goal of 687 of the 699 Panda
problems collide, 685 of them in self-collision (`scripts/diagnostics/panda_foam_trial.py`,
`results/diagnostics/panda_foam_trial.json`). Left for a decision.

## 2. Every planner is judged on its positions

**Decision (2026-11-26).** The gate judges every planner on the positions of its 1 kHz trajectory, differenced at one
common step, and never on velocity or acceleration a planner reports beside them. cuRobo v0.7's main row uses its
CUBIC output; its default output (LINEAR_CUDA) becomes a second, clearly named row. QUINTIC is tried once and the
outcome recorded. The same rule applies to cuRobo V2 and PyRoki.

**Facts it rests on.**
- cuRobo v0.7's `InterpolateType` lists LINEAR, CUBIC, QUINTIC, LINEAR_CUDA and KUNZ_STILMAN_OPTIMAL;
  `MotionGenConfig` defaults to LINEAR_CUDA with `interpolation_dt` 0.02. Its docstring: "Default of LINEAR_CUDA is
  found to be a good choice for most cases. Other suitable options for real robot execution are QUINTIC and CUBIC."
- `get_batch_interpolated_trajectory` (`src/curobo/util/trajectory.py`) may not handle QUINTIC (run D3's smoke test
  saw it raise "Unknown interpolation type").
- robometrics, which cuRobo's own MotionBenchMaker numbers use, checks positions only.
- Run D3 (docs/record/runs.md): with LINEAR_CUDA and LINEAR, cuRobo v0.7's positions fail a positions-only check of
  acceleration over 4 ms on at least 95% of the trajectories it returns; with CUBIC on 11%.

**What the gate does now** (`src/planner_bench/gate.py`). Velocity, acceleration and jerk are central differences of the
positions at a step of **h = 2 ms** for every planner: v = [q(t+h) − q(t−h)] / 2h, a = [q(t+h) − 2q(t) + q(t−h)] / h²,
j = [q(t+2h) − 2q(t+h) + 2q(t−h) − q(t−2h)] / 2h³ (footprints 4, 4 and 8 ms). Tolerances: 1.01 on velocity, 1.05 on
acceleration and jerk, the positions-only re-check's (they cover the rounding noise of single-precision positions).
Acceleration and jerk are therefore judged exactly as D3 and the re-check judged them; velocity over 4 ms instead of
2 ms. The rest condition (under 0.01 rad/s at the last sample) was first written with the second-order backward difference
at the same step, [3q(T) − 4q(T−h) + q(T−2h)] / 2h; before anything was planned it was amended to the third-order
difference, [11q(T) − 18q(T−h) + 9q(T−2h) − 2q(T−3h)] / 6h, exact for a constant-jerk end (G2 amendment 1), which is
what the code used. (This paragraph said "second-order" until the third review found it.) Since the third review the
gate also pads both ends, checks rest at the start as well, checks acceleration at both ends, and judges jerk only
where a published limit exists (G3, [gate.md](../method/gate.md)). For a
trajectory whose samples are exact, each difference is a weighted average of the true derivative over its footprint,
so a trajectory within its limits passes; a trajectory whose positions step or kink is judged on what the steps imply.
Why 2 ms and not 1 ms: single-precision positions near π are rounded by up to 1.2·10⁻⁷ rad, which the jerk difference
turns into up to 3 × 1.2·10⁻⁷ / h³: 360 rad/s³ at 1 ms (72% of the 500 rad/s³ limit), so float32 planners would fail
on rounding; 45 rad/s³ (9%, worst case) at 2 ms.
- Before (up to v0.5): the generator's own velocity and acceleration where it supplied them (cuRobo v0.7 with
  LINEAR_CUDA, cuRobo V2, the PTP and LIN baselines, and the harness's Ruckig and spline time laws), 1 ms differences
  otherwise.
- The slow-down (R2) is unchanged: a trajectory that fails only on limits is played uniformly slower by the factor
  that brings the worst ratio to 1, and judged again by the same rule.
- The torque track uses the same differenced velocity and acceleration (it used the planner's own before).
- The jerk measure of the tables (`metrics.executed_jerk`) is unchanged: the generator's own acceleration differenced at
  1 ms where it supplies one (cuRobo V2, cuRobo v0.7's default output, the baselines and the harness's time laws).
- Two known-answer tests changed with the rule (`tests/test_adapters.py`): the PTP baseline's trapezoid, whose
  acceleration jumps, is no longer brought within the jerk limit by one uniform slow-down (jerk from positions falls as
  1/s² there, the factor assumes 1/s³); and the LIN baseline's positions, from differential IK, imply more acceleration
  (2.3 times the limit in the test's query) than the profile it reports (0.96). The tests now check each planner's
  own profile on its own derivatives and the gate's verdict on the positions. New tests: `tests/test_gate.py`
  (reported derivatives ignored; a trajectory exactly at its limits passes; an end still moving is not at rest).

**cuRobo v0.7: why CUBIC for the main row.** cuRobo's own docstring names QUINTIC and CUBIC as the options suitable for
real robot execution; QUINTIC does not run in v0.7.7 (D5); CUBIC is the remaining one.
**Consequence, known before the runs:** cuRobo's CUBIC output ends still moving. Its CPU path fits a not-a-knot cubic
spline through the optimiser's knots and cuts it at its last step; in run D3 every one of the 147 trajectories it
returned ended at more than the gate's 0.01 rad/s (median 0.15 rad/s at the last sample), and every one was rejected
"not at rest". The rule is applied unchanged; the tables say how many cuRobo runs fail on the rest condition alone. LINEAR_CUDA, cuRobo's
default, stays as a second row, "cuRobo v0.7, default output" (entry `curobo-default`): what a user who does not change
the setting gets. The patched build (tables only) uses CUBIC too, so that it differs from the main row in the fix only.

**cuRobo V2 and PyRoki.** cuRobo V2 optimises a B-spline and evaluates it at 1 ms itself; it has no output setting
like v0.7's. PyRoki returns timed knots that the harness splines (a C2 cubic). Both are judged on their positions like
every entry; neither has a second row.

**fig_recheck.** Until the third review (2026-12-01) the figure of implied peak acceleration against the differencing
window was still drawn from run D3 (the replaced UR5e model, 12 rad/s², 230 problems), although this paragraph said it
used the new results; the review found that. Since then it is drawn from the current results files (every set at its own
limits, under the gate's current rule): every trajectory each cuRobo row returned, as returned (`implied_acc_as_returned`
in each record), for cuRobo v0.7's main row (its knots through the harness spline), its CUBIC and LINEAR_CUDA diagnostic
rows, and cuRobo V2, with the gate's 4 ms window marked. D3's table, with its LINEAR line, stays in docs/results/diagnostics.md,
labelled with D3's model and limits.

## 3. UR5e limits

**Decision (2026-11-26).** Velocity 180°/s on every joint. Acceleration 5 rad/s², from Universal Robots'
ur_moveit_config, as the main setting; 12 rad/s² as a sensitivity run on the same problems, reported in
docs/results/sensitivity_ur5e_acceleration.md only. Jerk: no source exists; one value for every planner. Torque limits from Universal Robots'
article. The Panda's and UR5's limits audited the same way and changed only if wrong.

**Sources** (copies installed with ROS 2 Humble on the board, and the UR description checkout):

| Limit | Value | Source |
|---|---|---|
| UR5e velocity | 180°/s (3.1416 rad/s), every joint | UR5e datasheet; Universal Robots' `ur_description` `config/ur5e/joint_limits.yaml` (max_velocity 180°, citing the UR5e user manual 5.8) |
| UR5e acceleration | **5 rad/s²**, every joint | Universal Robots' `ur_moveit_config` 2.7.0 `config/joint_limits.yaml`: max_acceleration 5.0, "chosen conservatively to work in most use cases"; `ur_description`'s file: "acceleration limits are not publicly available", has_acceleration_limits false |
| UR5e acceleration, sensitivity run | 12 rad/s² | the value used up to v0.5, from cuRobo's `ur5e.yml`; no Universal Robots source |
| UR5e jerk | 500 rad/s³, every joint and planner | **no published source**: Universal Robots publishes none; 500 is the value used up to v0.5 (from cuRobo's `ur5e.yml`), kept so that every planner and both acceleration settings share one value. **Since the third review (G3) the gate reports it and does not fail on it**; the harness's own time laws still use it |
| UR5e torque (torque track) | 150, 150, 150, 28, 28, 28 N·m | Universal Robots' article "Max. joint torques", as `ur_description` `config/ur5e/joint_limits.yaml` cites it; the article adds that the full value cannot be used in an application |
| Rail (`base_x`) | 1 m/s; acceleration and jerk as the arm's (5 m/s², 500 m/s³; 12 m/s² in the sensitivity run) | velocity from the rail's model in VentionMotionPlanner (`ur5e_x.urdf`, MuJoCo); no published acceleration or jerk; before, 12 and 500 from cuRobo's `ur5e_x.yml` |
| UR5 velocity | 180°/s, every joint | UR5 (CB3) datasheet; `ur_description` `config/ur5/joint_limits.yaml` (180°, citing the UR5 user manual 3.13). **Correct; unchanged** |
| UR5 acceleration, jerk | 12 rad/s², 500 rad/s³ (jerk reported, not judged, since G3) | no Universal Robots source (the UR5 file says acceleration limits are not publicly available; `ur_moveit_config`'s 5.0 applies to every UR). Not contradicted by a published limit, so **unchanged**, and stated as unsourced (docs/results/limitations.md) |
| Panda velocity, acceleration, jerk | 2.175/2.61 rad/s, 15/7.5/10/12.5/15/20/20 rad/s², 7500/3750/5000/6250/7500/10000/10000 rad/s³ | Franka's own limits as its control library libfranka encodes them (`include/franka/rate_limiting.h`: kMaxJointVelocity, kMaxJointAcceleration, kMaxJointJerk, without the safety margins), copied by vamp-bench from libfranka e88d08f with that citation. **Not re-checked in this audit**: neither libfranka nor Franka's datasheet could be fetched (no network beyond the named repositories) or is installed on the board. **Unchanged** |

**What changes.** Every UR5e number: the three UR5e sets and the UR5e example are planned again at 5 rad/s² (run R11),
and once more at 12 rad/s² for the sensitivity table (R11s). Lower acceleration makes every trajectory longer and lowers
the torque a trajectory asks for.

## 4. The controller track stays preliminary

**Decision (2026-11-26).** The controller-in-the-loop track stays preliminary and out of the README. docs/method/running.md
says how to run it on an x86 machine (the image pulled at run time, never redistributed), and a GitHub Actions
workflow runs it only on manual dispatch, so it never uses minutes by itself. URSim is not started on the Jetson again.

**Facts it rests on.** URSim's Docker image is amd64 only; Universal Robots' own Universal_Robots_Client_Library CI
runs it on GitHub's ubuntu-24.04 runners; the image's licence is not stated.

**What was done.** `.github/workflows/controller.yml` (trigger `workflow_dispatch` only; plans the UR5e set with pillars
with the CPU entries a runner can install, pulls the simulator, runs the chosen mode, uploads the results as an
artifact); docs/method/running.md, "Controller track on an x86 machine"; the track's subsample skips planners that were not
run on the machine. Neither has been run: the workflow was not dispatched (that needs a push, which is not done here),
and the simulator was not started on the board.
