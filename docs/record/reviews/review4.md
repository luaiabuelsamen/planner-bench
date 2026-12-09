# planner-bench — fourth review (closed checklist)

Reviewed: `~/projects/planner-bench` at `9a9029e` (clean tree), 2026-12-06. No timed planning, no network, no Docker.
Nothing in the repository was edited. Scripts and logs are in `~/review/pb4/`:

| script | what it does |
|---|---|
| `panda_clamped.py` | a clamped cubic (zero end velocity, end acceleration) judged by `gate.limit_ratios`/`gate.rest` at each set's real limits |
| `rules.py`, `scales.py` | gate rule per record, solved counts, slow-down factors, jerk failures, cuRobo failure reasons, from `results/*.json` |
| `rejudge.py` | re-judges stored R12 trajectories (`runs/r12/...npz`) with the current `gate.judge` and compares with the results files; also checks that `spline_through(knots_t, knots_q)` reproduces the stored `q` |
| `overshoot.py` | for stored spline-timed trajectories: are the knots inside joint limits and the 1 kHz spline outside? |
| `ik_check.py` | the 7d IK recovery: tool0 pose error against the original configuration, collision of the new ends |
| `tracks.py` | `gate_rule` markers in `results/tracks/*.json` |
| `copy/` + `regen.log` | a copy of the repo without `runs/`, on which `planner-bench report` and `scripts/figs.py` were run and diffed |
| `pytest.log` | full test suite |

## Verdicts

### 1. One rest-to-rest rule — **PARTLY**

Done:
- `gate.padded` holds the first and last positions for `PAD = 20` samples; `limit_ratios` differences the padded positions (`gate.py:107-110, 167-172`). Start and end rest are both checked (`gate.py:150-160, 213-220`).
- The harness spline is a quintic with zero velocity and acceleration at both ends (`traj.py:47-63`, `make_interp_spline(k=5, bc_type=[(1,0),(2,0)]…)`).
- Tests: `test_a_clamped_spline_with_end_acceleration_fails_rest`, `test_a_trajectory_starting_in_motion_fails`, `test_padding_sees_a_velocity_step_at_either_end`, `test_the_harness_spline_starts_and_ends_at_rest` (`tests/test_gate.py:147-188`).
- Every non-carried record in the five sets and two examples has `R1.rule == "G3"` (`rules.py`). My re-judge of stored R12 files agrees with the results files: ur5e_pillars cuRobo 9/9, mbm_ur5 cuRobo 4/4, mbm_panda cuRobo 20/20, rail_free PyRoki 9/9. The stored `q` is exactly `spline_through(knots)` (max error 0.0).

Still open:
- **On the Panda the rest condition does not detect an acceleration step at the end.** `rest_acceleration_tolerance` (`gate.py:142-147`) raises the end-acceleration tolerance to `jerk × 3h` = 22.5 to 60 rad/s², which is above every Panda acceleration limit (7.5 to 20). The padded jerk difference at h = 2 ms reads an end step of size A as A/(2h) = 250·A, so a step only fails if it is above about 31 rad/s². `panda_clamped.py` at the real `mbm_panda` limits: a clamped cubic ending at **0.69 × the acceleration limit** (10 rad/s² on joint 1) gives `fails []`, `start_rest True`, `end_rest True`. The test that a clamped spline fails rest uses toy limits (jerk 200; `tests/test_gate.py:8`), and no test covers the Panda.
- The same blind spot covers jumps in acceleration inside a trajectory. The Panda PTP baseline (trapezoidal: acceleration jumps 0 → limit → 0 → −limit → 0) passes in 25/25 solved runs, with `max_jerk_ratio` at most **0.50** and `max_acc_ratio` 1.00. So the rule is the same for every planner, but at the Panda's limits it accepts stops that are not at rest.
- On the UR robots a stop with up to 0.25 × the acceleration limit left also passes. This is stated in the rule, so it is a declared tolerance, not a bug.

### 2. Slow-down search; jerk pass/fail — **CLOSED**
- `slow_down_search` bisects on the judged limits of the padded positions, with cap `SLOW_CAP = 10` and tolerance 0.5%, then runs the full gate (`gate.py:247-263, 266-285`). The factor is stored per run: every `R2` record has `scale` and `trials` (`scales.py`; e.g. cuRobo median 1.16 / max 1.17 on ur5e_pillars, PyRoki median 2.68 on rail_free). When the cap is reached the reason is `slow-down cap` (73 such records on ur5e_pillars, all for `curobo-default`).
- `test_a_trapezoid_passes_with_enough_slow_down` checks three things: the v0.6 one-shot factor fails, the search passes, and 1% less does not pass (`tests/test_gate.py:211-221`).
- Jerk: `jerk_judged: false` in `mbm_ur5`, `ur5e_pillars`, `rail_*` setups and `true` in `mbm_panda`, with the source given as Franka/libfranka `kMaxJointJerk` (`sets/mbm_panda/setup.yaml:10`). Records failing on jerk: 0 in every UR file, 560 in mbm_panda. Tested by `test_jerk_is_not_pass_fail_where_no_published_limit_exists` and `test_the_ur_setups_do_not_judge_jerk_and_the_panda_setups_do`.
- Caveat, carried into item 1: at a 2 ms step the Panda jerk check is about 4× looser than a 1 ms difference would be. "Pass/fail where published" is true, but at that resolution.

### 3. cuRobo v0.7 main row = its own knots — **CLOSED** (one doc residue, see 6)
- `output: knots` → `spline_through(np.arange(len(K)) * optimized_dt, optimized_plan)` (`curobo_planner.py:121-127`). `docs/planners.md:116-121` says so. `curobo-cubic` and `curobo-default` are labelled "(diagnostic)" in the tables and "not drawn" in the figures (`docs/planners.md:33-34`).
- Re-run R12 was registered (`fc14cf5`) before its result (`5c81ba1`). Main-row solved counts (R2) from the results files: mbm_panda 201/210, mbm_ur5 39/210, rail_free 90/90, rail_pillars 69/90, ur5e_pillars 73/90.
- No row in a figure is at 0% without a reason. In the Cartesian figure the four 0% rows give their failure reasons in the caption. fig_quality and fig_cycle have no 0% rows.
- Residue: the "who timed it" column in `docs/results.md:229-240` (generated by `tables.py:180`) says "the harness: a cubic spline through its positions" for cuRobo v0.7. It is a quintic, through timed knots. The same table calls PyRoki's timing "the planner", although the two are treated identically.

### 4. Track figures under the current rule — **PARTLY**
Done:
- Every track record has `gate_rule`, and `cycle`/`scene_error` have a `gate_rules` legend (`tracks.py`).
- Every cuRobo v0.7 row in cycle, scene-error and torque is `G3`.
- fig_cycle's caption now reads "18 cycles … 4 of them (UR5e on a rail) have a leg whose start or goal collides … share completed … over the other 14". `cycle.blocked_cycles` computes this from the current model (`tracks/cycle.py:71-84`). I recomputed cycles completed from `cycle.json`: cuRobo v0.7 8/14, cuRobo V2 12/14, VAMP 13/14, OMPL RRT-Connect 14/14, PyRoki 2/14. These match the figure.
- Torque: every record is `G3` (carried entries use R9 stored trajectories judged again).

Open:
- In **fig_cycle and fig_scene_error**, the Panda (cycle) and Panda + UR5 (scene error) records of straight line, VAMP ×5, OMPL ×7 and cuRobo V2 are still `"carried: v0.5; G3 changes no verdict of this entry's stored trajectories"`. That is 30 legs per entry for cycle and 56 runs per entry per set for scene error. Their track trajectories were deleted, so they were not re-judged. The carry rests on the main-bench re-judge, which used different trajectories. That inference is plausible for Ruckig-timed entries. But v0.5 judged cuRobo V2 on its own derivatives, so for V2 the carry is an inference, not a re-judge.
- The README calls both figures "under the current gate rule", and the scene-error caption says "every row under the gate's current rule". The fig_cycle caption does not mention the carried rows at all. The item asked for re-judge, re-run, or drop-and-say-so. This is a fourth option, and it is not disclosed where the figures are shown.

### 5. fig_recheck from current results — **CLOSED**
`tables.recheck_runs` draws on the five current results files (`tables.py:803-821`). From `implied_acc_as_returned` I recomputed the medians at 4/20/100 ms: cuRobo v0.7 1.23/1.22/1.01 (482), CUBIC 1.05/1.02/0.95 (433), LINEAR_CUDA 23.2/5.13/1.06 (487). These match the caption. The caption's 543 for cuRobo V2 includes the carried Panda/UR5 records' stored `metrics.recheck.by_window`. That measure is on positions and does not depend on the rule, so I accept it. `docs/decisions.md:179` now says the old figure came from D3, and the caption says the same.

### 6. Stale docs; gate block — **PARTLY**
- Fixed: `docs/gate.md:27` and `docs/decisions.md:139-142` say third order. The code uses third order (`gate.py:122-126`). `docs/LIMITATIONS.md:7` says 230. That is now correct: 70+70+30+30+30, with the 9 colliding rail_pillars problems in the subsample recovered by 7d. Each results file has a `gate` block (`gate.rule_summary`, `gate.py:68-79`) with step, padding, tolerances, rest, slow-down search, cap, and `jerk_pass_fail`, plus per-file `jerk_judged`.
- Open: the gate block's `rest` entry records only "0.25 of the limit". It leaves out that where jerk is judged the tolerance is `max(0.25·a, jerk·3h)` (`gate.py:142-147`), which is the clause that makes rest vacuous on the Panda (item 1). So the block does not record the full rule.
- Open: `docs/planners.md:52` says CHOMP/STOMP/TrajOpt are "timed with a cubic spline" and `:110` says PyRoki uses "a cubic spline through the knots". Both actually go through `spline_through`, the quintic (`chomp_planner.py:39-44`, `pyroki_planner.py:160`). `docs/results.md`'s time table (`tables.py:180`) says "cubic spline" for every spline-timed entry.

### 7a. Short trajectories rejected — **CLOSED**
`check` returns `reasons == ["too short"]` below `MIN_SAMPLES = 7`, and `position_derivatives` raises below 4h+1 (`gate.py:96-99, 175-180`). Tested at `tests/test_gate.py:258-272`. A 7-sample trajectory at rest passes.

### 7b. ur5e_never_pairs wording — **CLOSED**
SRDF reason: "Never, by dense sampling (not proven): closest approach found … 8.2 mm" (`sets/rail_*/ur5e_rail.srdf:17`). Same wording in `decisions.md:83-88`, `LIMITATIONS.md:40` and `LICENSES.md:20`. `ur5e_never_pairs.json` reports `min_sampled_m` 0.00822.

### 7c. Base and rail spheres, mounting plane — **PARTLY**
- 6 base spheres were added (`results/diagnostics/ur5e_base_spheres.json`).
- The base/upper-arm pair is not checked (meshes 0.02 mm apart; `ur5e_base_upper_arm_pair.json`).
- The rail mount has no geometry ("no geometry in any source").
- **The rail_free mounting plane was measured and not added.** 91 of 103 problems put the arm below it (`LIMITATIONS.md:46-51`, `runs.md:1114`). There was no re-judge with a plane. Everything is documented, but two of the three requested additions are not in the model.

### 7d. rail_pillars recovered by IK — **CLOSED**
40 of 40 problems (42 ends) were recomputed. `ik_check.py`: every original end collides on the current model. Every new end is collision-free and within joint limits. The tool0 pose matches the original to ≤ 0.001 mm / 4e-7 rad. In the r12 subsample 0 ends collide, and 9 subsample problems were recovered. Pre-registered as part of R12.

### 7e. fig_quality carried rows — **CLOSED**
The caption (`docs/figs/README.md:20`) names every carried row and says R10 deleted most trajectories, so most cannot be re-judged. G3 on the stored ones changes 0 verdicts. I recount 3,942 stored trajectories for those entries in `g3_rejudge.json`, with 0 pass→fail and 0 fail→pass. The caption says 4,007. That is a small count mismatch, not a verdict change.

### 7f. SphereTree licence — **CLOSED**
`docs/LICENSES.md:44, 75-77` records SphereTree's "educational, research and non-profit" notice and leaves it as an open question for a lawyer. (The README's licence line mentions foam but not this open question.)

### 8. Regeneration, README, tests — **CLOSED**
- On a copy without `runs/`, `planner-bench report` and `scripts/figs.py` reproduce `README.md`, `docs/results.md`, `docs/figs/README.md`, `docs/planners.md`, `docs/LIMITATIONS.md` and `results/summary.json` byte for byte. Every `docs/figs/*.png` is pixel-identical (mean abs diff 0.00). The SVGs differ only in random ids.
- The README is 76 lines.
- `pytest`: **211 passed, 5 skipped** (Docker images, VAMP pickle, and the like). The four required tests exist (`tests/test_gate.py:211, 147, 162, 232`).

## New problems (would change a headline number or mislead)

1. **`rail_free` inflates the pooled "Solved" column of fig_quality by up to 11.5 points.** The set has no obstacles, the straight-line baseline solves 150/150, and 91 of its 103 problems put the arm below its own mounting plane. It is still pooled into the README's main figure as 30 of the 230 problems. Recomputed from the results files, pooled R2 share with and without rail_free:

   | Entry | With rail_free | Without |
   |---|---|---|
   | CHOMP | 26.5% | 15.5% |
   | TrajOpt defaults | 23.0% | 11.5% |
   | PyRoki | 31.6% | 21.3% |
   | STOMP | 45.2% | 37.0% |
   | OMPL RRT* | 46.8% | 39.0% |
   | cuRobo v0.7 | 68.4% | 63.7% |
   | VAMP | 96.8% | 96.3% |

   The gap between optimisers and sampling planners is understated, and the README does not say so. Side observation: TrajOpt with defaults solves exactly what the straight line solves on every set (25, 5, 150, 30, 55).

2. **The harness spline makes optimisers fail on joint limits that their own knots respect.** In every stored file I checked, the knots are inside the limits and the 1 kHz quintic is outside, by 0.1 to 8.6 mrad (`overshoot.py`). `BOUND_TOL` is 1e-5 rad. Runs failing on "joint limits" alone, from the results files:

   | Set | Entry | Runs |
   |---|---|---|
   | mbm_ur5 | CHOMP det. | 25 |
   | mbm_ur5 | TrajOpt example | 20 |
   | mbm_ur5 | STOMP | 10 |
   | mbm_ur5 | cuRobo v0.7 | 6 |
   | mbm_ur5 | PyRoki | 5 |
   | mbm_panda | CHOMP det. | 5 |
   | rail_pillars | CHOMP det. | 5 |

   That is up to about 7 points on the UR5 for CHOMP det. Item 1 asked that optimiser entries not be penalised for the harness's spline. A bound-respecting interpolant, or a joint-limit check on the knots, would remove these failures. This is not disclosed.

3. **On the Panda the gate passes trajectories that stop or switch acceleration with a jump of up to the acceleration limit** (item 1). It also says jerk is judged there against Franka's published limit. A Franka controller, differencing at 1 kHz, would see 4× the jerk the gate reports. PTP's trapezoid passes at jerk ratio 0.50. This affects only Panda entries with acceleration jumps (PTP baseline today), so it changes little now. But "jerk pass/fail where published" overstates what is checked.

## Is the README safe to show a motion-planning researcher?

**No.** Fix first: take `rail_free` out of the pooled fig_quality / fig_scenes / fig_time numbers, or show it separately and say why (no obstacles, the arm below its mount in 91 of 103 problems). As drawn, it lifts the optimisers' Solved by 5 to 11 points and narrows the headline gap. Second: in the cycle and scene-error captions, and in the README, name the rows carried from v0.5 instead of saying "under the current gate rule".
