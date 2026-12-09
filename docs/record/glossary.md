# Glossary of run codes

[runs.md](runs.md), the pre-registration log, names every run by a code. The README and the results pages say what
each one is instead; this table links each code to its entry. **R** is a planning run, **T** a track run, **D** a
diagnostic, **G** a rule of the gate, **S** a check of a sphere model. An amendment ("T8 amendment 1") is a change to
a registered plan, written down before it was applied, and is listed under its run's entry.

| code | what it is | entry in runs.md |
|---|---|---|
| R1 | CPU run, the v0.1.0 README figure | [R1: CPU run (2026-10-20), the v0.1.0 README figure](runs.md#r1-cpu-run-2026-10-20-the-v010-readme-figure) |
| R2 | GPU run | [R2: GPU run (planned 2026-10-21)](runs.md#r2-gpu-run-planned-2026-10-21) |
| R3 | UR5e example | [R3: UR5e example (planned 2026-10-22)](runs.md#r3-ur5e-example-planned-2026-10-22) |
| R4 | UR5e example v0.2 | [R4: UR5e example v0.2 (planned 2026-10-23; logged before generating v0.2)](runs.md#r4-ur5e-example-v02-planned-2026-10-23-logged-before-generating-v02) |
| R5 | The existing planners with the new measures | [R5: the existing planners again, with the new measures (planned 2026-11-23; logged before running)](runs.md#r5-the-existing-planners-again-with-the-new-measures-planned-2026-11-23-logged-before-running) |
| R6 | The new planners | [R6: the new planners (planned 2026-11-23; logged before running)](runs.md#r6-the-new-planners-planned-2026-11-23-logged-before-running) |
| R7 | cuRoboV2, and OMPL with a finer edge check | [R7: cuRoboV2, and OMPL with a finer edge check (planned 2026-11-23; logged before running)](runs.md#r7-curobov2-and-ompl-with-a-finer-edge-check-planned-2026-11-23-logged-before-running) |
| R8 | The waypoint planners again, with corrected timing | [R8: the waypoint planners again, with the corrected timing (planned 2026-11-23; logged before running)](runs.md#r8-the-waypoint-planners-again-with-the-corrected-timing-planned-2026-11-23-logged-before-running) |
| R9 | The full run of 2026-11-24 | [R9: every planner on the full problem sets, with TrajOpt and STOMP (planned 2026-11-23; logged before running)](runs.md#r9-every-planner-on-the-full-problem-sets-with-trajopt-and-stomp-planned-2026-11-23-logged-before-running) |
| R10 | The five-repeat run of 2026-11-25 | [R10: five repeats per query on the same 230 problems (planned 2026-11-24 21:55; logged before running)](runs.md#r10-five-repeats-per-query-on-the-same-230-problems-planned-2026-11-24-2155-logged-before-running) |
| R11 | The UR5e run of 2026-11-26 | [R11: the UR5e sets and the UR5e example again, on the new model, the position rule and the new limits (planned 2026-11-26; logged before running)](runs.md#r11-the-ur5e-sets-and-the-ur5e-example-again-on-the-new-model-the-position-rule-and-the-new-limits-planned-2026-11-26-logged-before-running) |
| R11s | The UR5e acceleration sensitivity run | [R11s: the same at 12 rad/s² (sensitivity; planned 2026-11-26; logged before running)](runs.md#r11s-the-same-at-12-rads²-sensitivity-planned-2026-11-26-logged-before-running) |
| R12 | The planning run of 2026-12-02 | [R12: planning again under G3, on the UR5e model with base spheres (planned 2026-12-02; logged before running)](runs.md#r12-planning-again-under-g3-on-the-ur5e-model-with-base-spheres-planned-2026-12-02-logged-before-running) |
| R13 | The planning run of 2026-12-06 | [R13/T8 resumption (registered 2026-12-06 11:16, before anything is planned again)](runs.md#r13t8-resumption-registered-2026-12-06-1116-before-anything-is-planned-again) |
| T1 | The torque track's first run | [T1: payload and torque feasibility of the R9 trajectories (planned 2026-11-24 09:10; logged before running)](runs.md#t1-payload-and-torque-feasibility-of-the-r9-trajectories-planned-2026-11-24-0910-logged-before-running) |
| T2 | The Cartesian track's run | [T2: Cartesian industrial track (planned 2026-11-24 09:39; logged before running)](runs.md#t2-cartesian-industrial-track-planned-2026-11-24-0939-logged-before-running) |
| T3 | The controller track's run | [T3: controller in the loop, "can the controller realise the plan" (planned 2026-11-24 10:12; logged before running)](runs.md#t3-controller-in-the-loop-can-the-controller-realise-the-plan-planned-2026-11-24-1012-logged-before-running) |
| T4 | The cycle track's first run | [T4: whole-cycle measures (planned 2026-11-24 10:19; logged before running)](runs.md#t4-whole-cycle-measures-planned-2026-11-24-1019-logged-before-running) |
| T4b | The cycle track's re-run on an idle board | [T4b: the cycle track's 16 entries timed again on the idle board (planned 2026-11-25 20:34; logged before running)](runs.md#t4b-the-cycle-tracks-16-entries-timed-again-on-the-idle-board-planned-2026-11-25-2034-logged-before-running) |
| T5 | The scene-error track's first run | [T5: scene-error sweep (planned 2026-11-24 10:19; logged before running)](runs.md#t5-scene-error-sweep-planned-2026-11-24-1019-logged-before-running) |
| T6 | The tracks' UR5e re-run | [T6: the tracks for the UR5e again (planned 2026-11-26; logged before running)](runs.md#t6-the-tracks-for-the-ur5e-again-planned-2026-11-26-logged-before-running) |
| T7 | The tracks' re-run under the rest-to-rest rule | [T7 resumption (registered 2026-12-05 23:50, commit 1929a0e, before anything is planned again; the heading first said 23:55, a time typed ahead of the clock)](runs.md#t7-resumption-registered-2026-12-05-2350-commit-1929a0e-before-anything-is-planned-again-the-heading-first-said-2355-a-time-typed-ahead-of-the-clock) |
| T8 | The tracks' re-run under the current rule | [T8 amendment 1: legs that are no motion (registered 2026-12-06 21:58, after T8's planning, before any figure uses it); the heading first said 22:20, a time typed ahead of the clock](runs.md#t8-amendment-1-legs-that-are-no-motion-registered-2026-12-06-2158-after-t8s-planning-before-any-figure-uses-it-the-heading-first-said-2220-a-time-typed-ahead-of-the-clock) |
| D1 | cuRobo diagnostic | [D1: cuRobo diagnostic (post hoc, logged before running; not part of R3, and R3's table stays as run)](runs.md#d1-curobo-diagnostic-post-hoc-logged-before-running-not-part-of-r3-and-r3s-table-stays-as-run) |
| D2 | Why cuRobo failed the UR5e queries | [D2: why cuRobo fails the UR5e queries (diagnostic, 2026-10-23; logged before running)](runs.md#d2-why-curobo-fails-the-ur5e-queries-diagnostic-2026-10-23-logged-before-running) |
| D3 | The cuRobo interpolation diagnostic | [D3: cuRobo v0.7's output interpolation and the positions-only re-check (planned 2026-11-24 20:14; logged before running)](runs.md#d3-curobo-v07s-output-interpolation-and-the-positions-only-re-check-planned-2026-11-24-2014-logged-before-running) |
| D4 | The OMPL overhead diagnostic | [D4: what the Python call per collision check costs the OMPL entries (planned 2026-11-24 21:55; logged before running)](runs.md#d4-what-the-python-call-per-collision-check-costs-the-ompl-entries-planned-2026-11-24-2155-logged-before-running) |
| D5 | cuRobo v0.7's QUINTIC output, tried once | [D5: cuRobo v0.7's QUINTIC output, tried once (planned 2026-11-26; logged before running)](runs.md#d5-curobo-v07s-quintic-output-tried-once-planned-2026-11-26-logged-before-running) |
| G1 | The stated-tolerance rule | [G1: one penetration rule for every planner (planned 2026-11-24 20:14; logged before anything was computed)](runs.md#g1-one-penetration-rule-for-every-planner-planned-2026-11-24-2014-logged-before-anything-was-computed) |
| G2 | The position rule | [G2: the Panda and UR5 sets under the position rule (planned 2026-11-26; logged before running)](runs.md#g2-the-panda-and-ur5-sets-under-the-position-rule-planned-2026-11-26-logged-before-running) |
| G3 | The rest-to-rest rule | [G3 amendment 1 (2026-12-02 00:10; logged before applying, before anything is planned under G3)](runs.md#g3-amendment-1-2026-12-02-0010-logged-before-applying-before-anything-is-planned-under-g3) |
| G4 | The current rule | [Fourth review (2026-12-06): G4, `rail_free` with its mounting plane, and the carried track rows (planned 2026-12-06 06:25; logged before applying)](runs.md#fourth-review-2026-12-06-g4-rail_free-with-its-mounting-plane-and-the-carried-track-rows-planned-2026-12-06-0625-logged-before-applying) |
| S1 | UR5e sphere models from Universal Robots' meshes | [S1: UR5e sphere models from Universal Robots' meshes, and how many gate verdicts they change (planned 2026-11-24 21:55; logged before running)](runs.md#s1-ur5e-sphere-models-from-universal-robots-meshes-and-how-many-gate-verdicts-they-change-planned-2026-11-24-2155-logged-before-running) |
| S2 | The foam sphere-model check | [S2: the new UR5e model against the stored trajectories, and the problems it rules out (planned 2026-11-26; logged before running)](runs.md#s2-the-new-ur5e-model-against-the-stored-trajectories-and-the-problems-it-rules-out-planned-2026-11-26-logged-before-running) |
| S3 | The base-sphere check | [S3: the UR5e base, a mounting plane for `rail_free`, and what they change (third review, item 7c)](runs.md#s3-the-ur5e-base-a-mounting-plane-for-rail_free-and-what-they-change-third-review-item-7c) |

Reviews: the fourth and fifth independent reviews are in [reviews/](reviews/); what each review found and what
was done about it is in runs.md ("Third review", "Fourth review") and in the [changelog](../../CHANGELOG.md).
