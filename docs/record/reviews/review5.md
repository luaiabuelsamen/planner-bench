# planner-bench — fifth review (closed checklist, final)

Reviewed: `~/projects/planner-bench` at `cc7441a` (clean tree), 2026-12-07. The fix list was items A–E of
`~/agent_jobs/planner_bench_v8.md`. The previous review is `~/review/pb4/REVIEW4.md`. No timed planning, no network,
no Docker. Nothing in the repository was edited. Disk: 15 GB free at the start; the copy used for regeneration is 115 MB.

I did not take any claim from CHANGELOG, `docs/runs.md` or commit messages as evidence. Every verdict below rests on
code, tests, or numbers recomputed from `results/*.json`, `results/tracks/*.json`, `results/diagnostics/*.json` and stored `runs/` files.

Scripts and logs in `~/review/pb5/`:

| file | what it does |
|---|---|
| `panda_clamped.py` / `.log` | (from pb4) clamped cubics at the real Panda/UR5/UR5e limits, judged by `gate.limit_ratios`/`gate.rest` |
| `rules.py` / `rules.log` | gate rule per record and solved counts per entry, all results files |
| `delta.py` / `delta.log` | solved (R2) per entry at `9a9029e` (review 4) vs now, with pass→fail / fail→pass on common runs |
| `jl.py` / `jl.log` | runs whose final verdict includes / is only "joint limits" |
| `bounded_fuzz.py` / `.log` | 20,000 random knot sets through `traj.bounded_quintic`, plus every stored R13 trajectory against the joint limits |
| `rail_free_check.py`, `ik_check.py` | the plane in the rail_free scene; collision status of the kept ends; IK recovery pose error |
| `pooled.py` / `pooled.log` | pooled Solved share over the four obstacle sets, with and without rail_free |
| `tracks2.py` / `tracks2.log` | `gate_rule` of every cycle, scene-error and torque record, per set |
| `cycle_amend.py` / `cycle_amend.log` | the Panda cycle table three ways (as is, T8 amendment 1, "answered" variant), plus a comparison with `9a9029e` |
| `copy/`, `regen.log` | a copy of the repo without `runs/`. `planner-bench report` and `scripts/figs.py` were run on it and the output diffed |
| `pytest.log`, `skips.log` | the full test suite |

## Verdicts

### A. rail_free mounting plane; not pooled: **CLOSED**
- The plane is in the scene. Every rail_free query has the box `mounting_plane`, position (0, 0, −0.14) and half extents (1.1, 1.1, 0.1) (`rail_free_check.py`).
- Of the 103 problems at `9a9029e`, **91** have a start or goal that collides with that scene (recomputed).
- `results/diagnostics/rail_free_plane_ik.json` records 6 recovered and 85 dropped. The subsample `r13` holds 18 problems.
- In those 18 problems, 0 ends collide and 0 are outside joint limits.
- The 6 IK-recovered ends match the original tool0 pose to 0.000 mm and 4e-11 rad. Each original end collided (`ik_check.py`).
- Re-run: every rail_free record is G4. Every planning entry solves 16 of 18 problems (80/90 CPU, 48/54 V2, 42/54 cuRobo v0.7, 43/54 PyRoki) (`rules.log`).
- Pooling: `scripts/figs.py:42-46` defines `POOLED` as the four obstacle sets and draws `rail_free` as its own column. fig_quality has a "Solved, rail free — not pooled" column (I viewed the PNG). fig_scenes and fig_time put rail_free last, after a separator. The captions give the reason (`docs/figs/README.md:20,28,32`).
- The caption says pooling would lift Solved "by up to 6.4 points (TrajOpt, defaults)". I recompute 11.5% pooled vs 17.9% with rail_free, a 6.4-point lift. CHOMP's lift is 6.1 (`pooled.log`).
- Remark, not a defect: the straight line still solves 88.9% of rail_free runs, so the set remains near-trivial. That is the owner's decision, and it is now kept out of every pooled number.

### B. Harness spline within joint limits: **CLOSED**
- `traj.spline_through(t, q, lower, upper)` (`traj.py:66-96`): if a joint's quintic leaves its limits by more than 1e-5 while its knots stay inside, that joint is rebuilt by `bounded_quintic`. That function is a C2 piecewise quintic Hermite: PCHIP slopes, capped at 2× the smaller adjacent secant, zero acceleration at the knots.
- 2 is below the exact monotonicity bound 15/7, and a test checks both the bound and its sharpness (`tests/test_gate.py`, `test_the_monotone_slope_bound`).
- My fuzz: 20,000 random knot sets give a largest excursion outside a segment's knot range of 3e-16.
- Every stored R13 trajectory (41 entry/set directories, `bounded_fuzz.log`) has 0 samples outside the joint limits.
- The gate passes the limits in: `gate.judge` → `slow_down(..., robot.lower, robot.upper, ...)` (`gate.py:309,316`), and so does the re-judge (`regate_g4.py:retime`).
- Results: runs whose final verdict includes joint limits fell from 76 (review 4, new problem 2) to 8. None fails on joint limits alone (`jl.log`). The 8 that remain are 3 PyRoki on mbm_ur5 and 5 CHOMP det. on rail_free, each with other reasons as well.
- Per-entry changes against review 4 (`delta.log`), mbm_ur5:

  | entry | before → after |
  |---|---|
  | CHOMP det. | 195 → 220 (+25, the 25 that review 4 counted) |
  | TrajOpt example settings | 170 → 190 (+20) |
  | STOMP | 64 → 72 |
  | PyRoki | 4 → 15 |
  | cuRobo v0.7 | 39 → 56 |
  | patched | 40 → 49 |

  rail_pillars CHOMP det. goes 105 → 110. These were re-planned (R13), not only re-judged. The re-judge per entry is in `results/diagnostics/g4_rejudge.json`.
- Documentation: the method is stated in `docs/measures.md:49` and `docs/planners.md:55-63`.

### C. Panda rest and jerk: **CLOSED**
- `rest_acceleration_tolerance` is now `REST_ACC_FRAC × a_max` on every robot (`gate.py:158-161`). On the Panda, the end acceleration is read at 1 ms by `[8d1 − d2]/2h²` (`gate.py:146-155`), which is exact for a clamped stop.
- Jerk, where it is judged, is libfranka's 1 ms backward third difference (`gate.py:179-183, 186-196`).
- Re-run of pb4's `panda_clamped.py` at the real mbm_panda limits:
  - a clamped cubic ending at **0.69 × a_max** now gives `start_rest False, end_rest False` (it was True/True in review 4);
  - at 0.31 × a_max it also fails;
  - only at 0.17 × a_max, inside the declared 0.25, does it pass. The same tolerance applies on the UR robots.
- New tests at real Panda limits pass:
  - `test_a_clamped_stop_at_069_of_the_acceleration_limit_fails_on_the_panda`
  - `test_the_rest_tolerance_is_the_same_fraction_of_the_limit_on_every_robot`
  - `test_the_pandas_ruckig_stops_read_as_at_rest_and_within_jerk`
  - `test_the_pandas_jerk_is_libfrankas_1ms_difference`
  - `test_a_trapezoid_fails_jerk_on_the_panda`
- PTP on the Panda is now 0/350 and 0/30 on the example (it was 25 and 5). The reasons are start/end acceleration and jerk.
- Ruckig-timed carried Panda rows: G4 on their stored trajectories (R9 + R10 tenth, 1,798 files) changes 0 verdicts (`g4_rejudge.json`).
- Gate block: every results file and track file records `rest.acceleration_tolerance` (no jerk-based raise), the 1 ms acceleration difference where jerk is judged, and `jerk_difference` (1 ms where judged, 2 ms where only reported).
- One changed test, `test_jerk_is_not_pass_fail_where_no_published_limit_exists`, now asserts ≥ instead of ==. It is still a real check, and the change is stated openly.

### D. Carried v0.5 track rows: **CLOSED** (one disclosure residue)
- `tracks2.log` lists every record:
  - Cycle: Panda 750 G4; UR5e 1,470 "G3, identical under G4"; rail_pillars CHOMP det. 30 G4.
  - Scene error: every *planned* record (the error sizes) on the Panda and UR5 is G4 or G3-identical (UR, no joint-limit failure).
- **No v0.5 record remains among the planned cycle or scene-error records.**
- I checked the "identical under G4" claim against the code. On a UR robot `jerk_judged` is False, so `rest`, `limit_ratios` and `slow_down` follow the G3 path. The only change is the spline bound, which affects knot-timed runs that hit limits, and those were re-planned. The claim holds by construction.
- Residue: scene error's "closest approach with no error" column (`figs.py:570`) is built from the `no_error` records. On mbm_panda and mbm_ur5 these are carried from the main bench: R10, G3 or D2 records of the straight line, VAMP, OMPL, cuRobo V2 and others. They are labelled `carried: …` in the file. The README (line 34) and the caption describe the figure's rows as G4 or G3-identical and do not mention this column. The measure is geometric, and G4 changes 0 verdicts of those entries' stored trajectories, so no number moves. It is a wording gap only.

### E. Text: **CLOSED**
- No harness "cubic spline" is left in `docs/planners.md`, `docs/results.md`, `docs/measures.md` or `tables.py`:
  - the "who timed it" column now says "a quintic spline" (`tables.py:181-183`);
  - the remaining "cubic" hits are the cuRobo CUBIC diagnostic, the natural cubic of the one-spline-law column (a different measure), and the "cubic up to v0.6" history.
- Caption count: the caption now gives **1,607** trajectories for the drawn carried rows. My recount from `g4_rejudge.json`:
  - R12 tenth for the four G3-carried rows is 89, and R10 tenth + R9 for the R10-carried rows brings the total to 1,887;
  - removing the two carried entries that are not drawn rows (straight line 105, OMPL RRT-Connect fine 175) leaves **1,607**, with 0 changes.
  - The old 4,007 vs 3,942 discrepancy is moot: the number was replaced and the new one is right.
- The gate block records the Panda tolerance (see C).

### THEN step
- On a copy without `runs/`, `planner-bench report` + `scripts/figs.py` reproduce `README.md`, `docs/results.md`, `docs/figs/README.md`, `docs/planners.md`, `docs/LIMITATIONS.md` and `results/summary.json` byte for byte, and every `docs/figs/*.png` pixel for pixel (mean abs diff 0.000).
- The README is 76 lines.
- `pytest`: **220 passed, 6 skipped**. All six skips are environment-related: vamp/trimesh not importable in this venv, the CHOMP driver path, and controller trajectories not on the machine.

## T8 amendment 1 (legs with start = goal leave the Panda cycle)

The rule is the same for every entry, and it fixes a real artefact. Each Panda cycle's approach leg starts where it ends. The straight line, PTP, LIN, VAMP and OMPL answer with one sample, which the gate fails as "too short" (< 7 samples). That failure measures nothing about planning.

**But the effect is not neutral, and the text describing it is wrong for one entry.** Panda cycles completed (of 6), recomputed from `results/tracks/cycle.json` (`cycle_amend.log`):

| entry | as recorded (no amendment) | amendment 1 (drop the leg) | "answered" variant* | approach-leg outcome |
|---|---|---|---|---|
| VAMP RRT-Connect | 0 | 5 | 5 | 6 × "too short" (one sample) |
| VAMP PRM / FCIT / AORRTC / RRT\* | 0 / 0 / 0 / 0 | 4 / 5 / 5 / 6 | 4 / 5 / 5 / 6 | "too short" |
| OMPL RRT-Connect / PRM / KPIECE / RRT\* / BIT\* | 0 / 0 / 0 / 0 / 0 | 6 / 3 / 2 / 2 / 2 | same | "too short" |
| **CHOMP, deterministic** | **0** | **2** | **0** | **6 × "CHOMP did not find a collision-free trajectory (error code −2)"** |
| CHOMP | 0 | 0 | 0 | 5 solved, 1 CHOMP error |
| STOMP | 1 | 1 | 1 | solved |
| TrajOpt example settings | 3 | 3 | 3 | solved |
| PyRoki, TrajOpt defaults | 0 | 0 | 0 | solved |
| cuRobo v0.7 / patched | 4 / 4 | 4 / 4 | 4 / 4 | solved |
| cuRobo V2 | 5 | 5 | 5 | solved |
| straight line, PTP, LIN | 0 | 0 | 0 | "too short" |

\*"Answered": a no-motion leg counts as passed, at zero time, if the entry answered it (a trajectory that passes, or a single sample at the goal), and as failed if the planner itself reported failure.

Over the 14 cycles drawn in fig_cycle:

| entry | as recorded | amendment 1 | "answered" variant |
|---|---|---|---|
| VAMP RRT-Connect | 8 | 13 | 13 |
| OMPL RRT-Connect | 8 | 14 | 14 |
| **CHOMP det.** | **2 (14%)** | **4 (29%)** | **2 (14%)** |
| every other drawn entry | unchanged | unchanged | unchanged |

At review 4 (`9a9029e`) CHOMP det. was 2/14, and its Panda approach legs failed with the same CHOMP error (`runs/cycle/before_g4/records/mbm_panda/chomp-det.json`, both passes, all six legs). So:
- For every entry except CHOMP det., the amendment gives exactly what any fair treatment of a no-op leg gives. Without it, the sampling planners would be wrongly set to 0 on the Panda.
- For **CHOMP det.** it removes six genuine planner failures: MoveIt CHOMP reports an error on a zero-length request, which is how that planner behaves. Its fig_cycle row rises from 14% to 29%, which is **+14 points in a README figure, in its favour**.
- The amendment's text says entries that "return a fixed-length trajectory pass it" and blames only the single-sample answer.
- The T8 result in `docs/runs.md` says the Panda cycles "are unchanged for every entry but … LINEAR_CUDA … CHOMP deterministic 2". In fact CHOMP det. went from 0 to 2 on the Panda, and the cause is the amendment.
- The amendment was registered at 21:58, after T8's data (21:56). The author says so, but it is still post hoc.
- The cycle-time effect is small: medians fall by up to 2.1 s (cuRobo V2, 14.15 → 12.02 s on the Panda) because the time those planners spent on no-op legs is removed.

**Fix (one line of logic plus caption):** count a no-motion leg as passed when the entry answered it (any trajectory that ends at the goal, including a single sample), and keep it failed when the planner itself reported failure. This gives identical numbers for every entry except CHOMP det. (2/14). Alternatively, keep the drop but state in the fig_cycle caption that CHOMP det. fails all six of these legs with its own error, and give 2/14 as its count with them. Also correct the T8 result sentence.

## New issues
None that meets the bar beyond the amendment finding above. Checked and not raised:
- The Panda rows of CHOMP, TrajOpt (both) and PyRoki are carried from G3 under G4. The re-judge of their R12 tenth shows 0 changes, and the caption says so.
- The Panda Ruckig rows are carried. R9 + R10 under G4 show 0 changes.
- 2 of 18 rail_free problems are unsolved by every entry. This is disclosed and is not a pooled number.

## Ready to publish?
**No, because the fig_cycle row for CHOMP deterministic (in the README) is lifted from 14% to 29% by T8 amendment 1, which drops six legs that CHOMP failed with its own error rather than as "too short", and neither the caption nor `docs/runs.md` says so.** Everything in A–E is done. After that one fix (or disclosure), the README is safe to show.
