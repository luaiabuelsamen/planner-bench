# Decisions

The decisions that were open in docs/LIMITATIONS.md until 2026-11-26, as settled then after research into primary
sources: what was decided, the facts it rests on with their sources, and what was done. Runs are in [runs.md](runs.md);
numbers are in [results.md](results.md); the provenance of every model file is in [LICENSES.md](LICENSES.md).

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

**Audit.** Every robot, sphere and scene file is in [LICENSES.md](LICENSES.md) with its source and licence. A
sphere-by-sphere comparison with cuRobo's configs (`scripts/audit_spheres.py`,
`results/diagnostics/sphere_provenance.json`) found the replaced UR5e model equal to cuRobo v0.7's `ur5e.yml` in all
27 spheres, no match for VAMP's UR5, and 51 of 59 of VAMP's Panda spheres equal to cuRobo v0.7's
`spheres/franka_mesh_inside.yml`; the Panda is the open question below.

**The new UR5e model** (`scripts/make_ur5e_spheres.py`; report `results/diagnostics/ur5e_spheres_foam.json`).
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
- The base (`base_link_inertia`) and the rail carry no spheres, as before: in every scene that uses these files the
  base stands on a table, floor or mounting box 2 to 100 mm below it, which a cover of the base would touch, and the
  rail is fixed below the mounting plane (in `rail_pillars` under the floor obstacle). So contact between the arm and
  its own base is not checked, as before; in `rail_free` (no obstacles) the arm can pass below the mounting plane, as
  before.

**Self-collision.** The pairs skipped are Universal Robots' own, from `ur_moveit_config` 2.7.0
(`srdf/ur_macro.srdf.xacro`, Apache-2.0): the 11 pairs it disables, unchanged. Not from cuRobo's file, which skipped
the forearm against both outer wrist links.
- With Universal Robots' pairs alone, a covering sphere model puts the forearm into wrist 2 in many ordinary
  configurations where UR's meshes are a few centimetres apart, because the two covers reach 10 to 20 mm towards each other. Run S2
  counts the starts and goals this rules out with Universal Robots' pairs alone, and checks Universal Robots' own test
  goal `pos1` (below), which collides on them. This is what
  turned the obstacle-free set's verdicts in run S1.
- The forearm and wrist 2 are three links apart; their relative pose depends only on the wrist 1 and wrist 2 joints.
  `scripts/ur5e_never_pairs.py` searched every combination of those two joints over their whole range on UR's meshes
  (2° grid, then 0.25° wherever a smaller distance could hide): the meshes are never closer than 8.2 mm (at wrist 1 89°,
  wrist 2 145°), and the lower bound left after subtracting sampling and grid error is above zero in every cell
  of the search (`results/diagnostics/ur5e_never_pairs.json`). The
  pair can never touch, so it is skipped too, with that reason in the SRDF: MoveIt's own criterion for disabling a pair
  ("Never"), checked exhaustively instead of by sampling. No other pair is added.
- Known-answer tests (`tests/test_ur5e_model.py`): the configurations named in Universal Robots' own files are free
  of self-collision on all four UR5e files: `home`, `up` and `test_configuration` of `ur_macro.srdf.xacro`, `pos1` to
  `pos4` of `ur_robot_driver`'s `test_goal_publishers_config.yaml`, and the all-zero configuration.

**Every planner plans with it.** VAMP's compiled UR5e modules are regenerated from the new files with Cricket, VAMP's
path for adding a robot (`scripts/make_vamp_modules.sh`), and VAMP is rebuilt with them (`scripts/build_vamp.sh`); the
OMPL entries use those modules as their checker. cuRobo v0.7 and V2, PyRoki, CHOMP, STOMP and TrajOpt build their
robot from the setup's URDF and SRDF through their adapters, as before, so they get the same spheres and pairs.

**Removed.** The cuRobo-derived model files, run S1's 30 mm model, `licenses/NVIDIA_cuRobo_LICENSE.txt`, the NVIDIA
paragraphs of NOTICE and the package's licence field, and the lines of cuRobo source quoted in
docs/curobo_newton_fix.md. `tests/test_public.py` fails if a tracked file other than the documents that quote it
contains NVIDIA's licence header. **The git history still holds the removed files**: a public release must start from
a fresh history; the history is not rewritten here.

**Problems that the new model rules out.** The starts and goals of the three UR5e sets were computed with cuRobo's
IK against the replaced model. On the new one some collide (with an obstacle, or the arm with itself); those problems
are listed in each set's `problems.json` (`collide_on_model`) and left out of the subsample the runs use (`r11`, the
pre-registered `r9` without them). Counts: run S2 (docs/runs.md).

**Open: the Panda.** See [LICENSES.md](LICENSES.md), "Open": 51 of the 59 spheres of VAMP's Panda equal spheres of a
cuRobo v0.7 config; replacing them the same way was tried and makes the start or goal of 687 of the 699 Panda
problems collide, 685 of them in self-collision (`scripts/panda_foam_trial.py`,
`results/diagnostics/panda_foam_trial.json`). Left for a decision.
