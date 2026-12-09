# scripts/history/

Scripts that reproduce one past step only. No current result needs them; they are kept as the record of what was run.
Paths inside them name the runs/ layout of their time (`runs/r12`, `runs/logs/…`); the map from those names to today's
folders is at the top of [docs/record/runs.md](../../docs/record/runs.md) and in `runs/MANIFEST.json`. Run codes (R9, G2, T7, …) are
entries of docs/record/runs.md.

| script | the step it reproduces | what it needs |
|---|---|---|
| run_full.sh | the run of every planner on the full Panda and UR5 sets, 2026-11-24 (R9) | the planners built; a planning run |
| run_r10.sh | the five-repeat run on the 230-problem subsample, 2026-11-25 (R10) | as above |
| run_r12.sh | the planning run of 2026-12-02 (R12): its invocations of `scripts/run/plan.sh` | as above |
| run_r13.sh | the planning run of 2026-12-06 (R13): its invocations of `scripts/run/plan.sh` | as above |
| run_t4b.sh | the cycle track's 16 entries planned again on an idle board (T4b) | a track run |
| run_t6.sh | the tracks for the UR5e on the 2026-11-26 model (T6) | a track run |
| run_t7.sh | the tracks under the rest-to-rest rule, after R12 (T7) | a track run |
| run_t7_resume.sh | T7's resumption after the power loss of 2026-12-02, with pb_floor8.py | a track run |
| run_t8.sh | cycle and scene error under the current rule, after R13 (T8) | a track run |
| pb_floor8.py | the CLI with the tracks' disk floor at 8 GB (T7 resumption) | — |
| torque_t7.py | the torque track under the rest-to-rest rule (T7); replaced by `scripts/run/torque_from_runs.py` | runs/ of R12 and R9 |
| regate_g2.py | R10's kept Panda/UR5 trajectories under the position rule (G2) | the gate as it was then: it now judges with the current gate |
| regate_g3.py | every stored trajectory under the rest-to-rest rule (G3) | as above |
| regate_s3.py | what the UR5e base spheres and rail_free's mounting plane change (S3) | a copy of src/ with the candidate model (`--new`) |
| regate_spheres.py | the UR5e sphere model fitted to the meshes (S1) | the `*_spherized_ur.urdf` candidates, no longer in the tree |
| regate_spheres_s2.py | the foam sphere model (S2) | `--code`/`--old` copies of the earlier model |
| merge_g2.py | the Panda/UR5 results files after the position rule (G2) | runs/ of G2 |
| merge_r12.py | R12's rows into the results files (rest-to-rest rule); `scripts/run/merge.py` does R13's | marks rows with the gate rule in force, so it no longer reproduces R12's files |
| make_r11_subset.py | the subsample r11 on the UR5e model of 2026-11-26 | that model |
| make_r12_subset.py | the subsample r12 (r9 without colliding problems) | rail_free's problems before its mounting plane: re-run today it changes rail_free's r12 |
| mark_gate_rules.py | marking every track record with its gate rule (third review, item 4) | — |
