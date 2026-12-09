> **Reading this file.** This is the pre-registration log: every run, written down before it ran, and its result
> after. Nothing below the line has been edited since it was written. The repository was reorganised in 0.8.1 (layout only;
> no number changed), so the paths and problem-set names the entries cite are the old ones. The tables here map them to
> where they are now. The codes the entries use (R9, T8, G4, ...) are explained in [glossary.md](glossary.md).

## Paths since the 0.8.1 layout

Problem-set names (in results files, folders and the CLI; the old names still work as `--sets` aliases):

| before 0.8.1 | now |
|---|---|
| `mbm_panda` | `panda_mbm` |
| `mbm_ur5` | `ur5_mbm` |
| `rail_pillars` | `ur5e_rail_pillars` |
| `rail_free` | `ur5e_rail_free` |
| `panda_mbm` | `panda_6` (the six-query example) |

Paths (a folder renames everything below it; inside the runs/ folders, the set folders and `results/<set>.json`
files follow the names above; runs/ is not in git, see `runs/MANIFEST.json`):

| before 0.8.1 | now |
|---|---|
| `scripts/build_cartesian.sh` | `scripts/build/build_cartesian.sh` |
| `scripts/build_chomp.sh` | `scripts/build/build_chomp.sh` |
| `scripts/build_descartes.sh` | `scripts/build/build_descartes.sh` |
| `scripts/build_ompl_driver.sh` | `scripts/build/build_ompl_driver.sh` |
| `scripts/build_stomp.sh` | `scripts/build/build_stomp.sh` |
| `scripts/build_trajopt.sh` | `scripts/build/build_trajopt.sh` |
| `scripts/build_vamp.sh` | `scripts/build/build_vamp.sh` |
| `scripts/build_vamp_offline.sh` | `scripts/build/build_vamp_offline.sh` |
| `scripts/make_vamp_modules.sh` | `scripts/build/make_vamp_modules.sh` |
| `scripts/cartesian_driver/` | `scripts/build/cartesian_driver/` |
| `scripts/chomp_driver/` | `scripts/build/chomp_driver/` |
| `scripts/descartes_driver/` | `scripts/build/descartes_driver/` |
| `scripts/ompl_driver/` | `scripts/build/ompl_driver/` |
| `scripts/stomp_driver/` | `scripts/build/stomp_driver/` |
| `scripts/trajopt_driver/` | `scripts/build/trajopt_driver/` |
| `scripts/vamp_modules/` | `scripts/build/vamp_modules/` |
| `scripts/import_vamp_bench_sets.py` | `scripts/sets/import_vamp_bench_sets.py` |
| `scripts/make_panda_example.py` | `scripts/sets/make_panda_example.py` |
| `scripts/make_ur5e_example.py` | `scripts/sets/make_ur5e_example.py` |
| `scripts/make_subsample.py` | `scripts/sets/make_subsample.py` |
| `scripts/make_ur5e_spheres.py` | `scripts/sets/make_ur5e_spheres.py` |
| `scripts/make_ur5e_set_spheres.py` | `scripts/sets/make_ur5e_set_spheres.py` |
| `scripts/add_ur5e_base_spheres.py` | `scripts/sets/add_ur5e_base_spheres.py` |
| `scripts/add_rail_free_plane.py` | `scripts/sets/add_rail_free_plane.py` |
| `scripts/recover_rail_pillars_ik.py` | `scripts/sets/recover_rail_pillars_ik.py` |
| `scripts/spherize_urdf.py` | `scripts/sets/spherize_urdf.py` |
| `scripts/make_dynamics_models.py` | `scripts/sets/make_dynamics_models.py` |
| `scripts/make_cartesian_problems.py` | `scripts/sets/make_cartesian_problems.py` |
| `scripts/make_cycle_problems.py` | `scripts/sets/make_cycle_problems.py` |
| `scripts/make_scene_error_problems.py` | `scripts/sets/make_scene_error_problems.py` |
| `scripts/ur5e_never_pairs.py` | `scripts/sets/ur5e_never_pairs.py` |
| `scripts/audit_spheres.py` | `scripts/sets/audit_spheres.py` |
| `scripts/make_r12_subset.py` | `scripts/history/make_r12_subset.py` |
| `scripts/run_r11.sh` | `scripts/run/plan.sh` |
| `scripts/merge_r13.py` | `scripts/run/merge.py` |
| `scripts/gpu_idle.py` | `scripts/run/gpu_idle.py` |
| `scripts/torque_then_drop.py` | `scripts/run/torque_then_drop.py` |
| `scripts/torque_t8.py` | `scripts/run/torque_from_runs.py` |
| `scripts/relative_paths.py` | `scripts/run/relative_paths.py` |
| `scripts/ursim_controller.sh` | `scripts/run/ursim_controller.sh` |
| `scripts/ursim/` | `scripts/run/ursim/` |
| `scripts/regate_g4.py` | `scripts/rejudge/rejudge.py` |
| `scripts/figs.py` | `scripts/figures/figs.py` |
| `scripts/fig_system.py` | `scripts/figures/fig_system.py` |
| `scripts/curobo_interpolation.py` | `scripts/diagnostics/curobo_interpolation.py` |
| `scripts/curobo_quintic.py` | `scripts/diagnostics/curobo_quintic.py` |
| `scripts/ompl_overhead.py` | `scripts/diagnostics/ompl_overhead.py` |
| `scripts/panda_foam_trial.py` | `scripts/diagnostics/panda_foam_trial.py` |
| `scripts/run_full.sh` | `scripts/history/run_full.sh` |
| `scripts/run_r10.sh` | `scripts/history/run_r10.sh` |
| `scripts/run_r12.sh` | `scripts/history/run_r12.sh` |
| `scripts/run_r13.sh` | `scripts/history/run_r13.sh` |
| `scripts/run_t4b.sh` | `scripts/history/run_t4b.sh` |
| `scripts/run_t6.sh` | `scripts/history/run_t6.sh` |
| `scripts/run_t7.sh` | `scripts/history/run_t7.sh` |
| `scripts/run_t7_resume.sh` | `scripts/history/run_t7_resume.sh` |
| `scripts/run_t8.sh` | `scripts/history/run_t8.sh` |
| `scripts/regate_g2.py` | `scripts/history/regate_g2.py` |
| `scripts/regate_g3.py` | `scripts/history/regate_g3.py` |
| `scripts/regate_s3.py` | `scripts/history/regate_s3.py` |
| `scripts/regate_spheres.py` | `scripts/history/regate_spheres.py` |
| `scripts/regate_spheres_s2.py` | `scripts/history/regate_spheres_s2.py` |
| `scripts/merge_g2.py` | `scripts/history/merge_g2.py` |
| `scripts/make_r11_subset.py` | `scripts/history/make_r11_subset.py` |
| `scripts/mark_gate_rules.py` | `scripts/history/mark_gate_rules.py` |
| `scripts/torque_t7.py` | `scripts/history/torque_t7.py` |
| `scripts/pb_floor8.py` | `scripts/history/pb_floor8.py` |
| `src/planner_bench/planners/industrial.py` | `src/planner_bench/planners/industrial_planner.py` |
| `src/planner_bench/planners/line.py` | `src/planner_bench/planners/line_planner.py` |
| `src/planner_bench/tracks/cartesian.py` | `src/planner_bench/tracks/cartesian/__init__.py` |
| `src/planner_bench/tracks/cartesian_curobo.py` | `src/planner_bench/tracks/cartesian/curobo.py` |
| `src/planner_bench/tracks/cartesian_descartes.py` | `src/planner_bench/tracks/cartesian/descartes.py` |
| `src/planner_bench/tracks/cartesian_planners.py` | `src/planner_bench/tracks/cartesian/planners.py` |
| `src/planner_bench/tracks/cartesian_worker.py` | `src/planner_bench/tracks/cartesian/worker.py` |
| `src/planner_bench/tracks/cartesian_problems.json` | `src/planner_bench/tracks/cartesian/problems.json` |
| `src/planner_bench/tracks/controller.py` | `src/planner_bench/tracks/controller/__init__.py` |
| `src/planner_bench/tracks/controller_link.py` | `src/planner_bench/tracks/controller/link.py` |
| `src/planner_bench/tracks/cycle.py` | `src/planner_bench/tracks/cycle/__init__.py` |
| `src/planner_bench/tracks/scene_error.py` | `src/planner_bench/tracks/scene_error/__init__.py` |
| `src/planner_bench/tracks/cycle/mbm_panda/` | `src/planner_bench/tracks/cycle/problems/panda_mbm/` |
| `src/planner_bench/tracks/cycle/rail_pillars/` | `src/planner_bench/tracks/cycle/problems/ur5e_rail_pillars/` |
| `src/planner_bench/tracks/cycle/ur5e_pillars/` | `src/planner_bench/tracks/cycle/problems/ur5e_pillars/` |
| `src/planner_bench/tracks/scene_error/mbm_panda/` | `src/planner_bench/tracks/scene_error/problems/panda_mbm/` |
| `src/planner_bench/tracks/scene_error/mbm_ur5/` | `src/planner_bench/tracks/scene_error/problems/ur5_mbm/` |
| `src/planner_bench/tracks/scene_error/ur5e_pillars/` | `src/planner_bench/tracks/scene_error/problems/ur5e_pillars/` |
| `src/planner_bench/sets/mbm_panda/` | `src/planner_bench/sets/panda_mbm/` |
| `src/planner_bench/sets/mbm_ur5/` | `src/planner_bench/sets/ur5_mbm/` |
| `src/planner_bench/sets/rail_pillars/` | `src/planner_bench/sets/ur5e_rail_pillars/` |
| `src/planner_bench/sets/rail_free/` | `src/planner_bench/sets/ur5e_rail_free/` |
| `src/planner_bench/examples/panda_mbm/` | `src/planner_bench/examples/panda_6/` |
| `tests/test_new_planners.py` | `tests/test_adapters.py` |
| `results/mbm_panda.json` | `results/panda_mbm.json` |
| `results/mbm_ur5.json` | `results/ur5_mbm.json` |
| `results/rail_pillars.json` | `results/ur5e_rail_pillars.json` |
| `results/rail_free.json` | `results/ur5e_rail_free.json` |
| `results/panda_mbm.json` | `results/examples/panda_6.json` |
| `results/ur5e_cell.json` | `results/examples/ur5e_cell.json` |
| `results/sensitivity_acc12/rail_free.json` | `results/sensitivity_acc12/ur5e_rail_free.json` |
| `results/sensitivity_acc12/rail_pillars.json` | `results/sensitivity_acc12/ur5e_rail_pillars.json` |
| `results/diagnostics/g4_rejudge.json` | `results/diagnostics/rejudge_current_rule.json` |
| `results/diagnostics/g3_rejudge.json` | `results/diagnostics/rejudge_rest_to_rest_rule.json` |
| `results/diagnostics/g2_position_rule.json` | `results/diagnostics/rejudge_position_rule.json` |
| `results/diagnostics/g2_amendment_r11.json` | `results/diagnostics/rejudge_position_rule_ur5e.json` |
| `results/diagnostics/g2_amendment_r11s.json` | `results/diagnostics/rejudge_position_rule_ur5e_acc12.json` |
| `results/diagnostics/ur5e_base_s3.json` | `results/diagnostics/ur5e_base_spheres_effect.json` |
| `results/diagnostics/ur5e_base_s3_all_pairs.json` | `results/diagnostics/ur5e_base_spheres_effect_all_pairs.json` |
| `results/diagnostics/ur5e_spheres_s2.json` | `results/diagnostics/ur5e_spheres_foam_effect.json` |
| `docs/gate.md` | `docs/method/gate.md` |
| `docs/measures.md` | `docs/method/measures.md` |
| `docs/planners.md` | `docs/method/planners.md` |
| `docs/adding.md` | `docs/method/adding.md` |
| `docs/running.md` | `docs/method/running.md` |
| `docs/curobo_newton_fix.md` | `docs/method/curobo_newton_fix.md` |
| `docs/jetson_gpu_setup.md` | `docs/method/jetson_gpu_setup.md` |
| `docs/LIMITATIONS.md` | `docs/results/limitations.md` |
| `docs/runs.md` | `docs/record/runs.md` |
| `docs/decisions.md` | `docs/record/decisions.md` |
| `docs/history.md` | `docs/record/history.md` |
| `docs/figure_cpu.png` | `docs/record/early/figure_cpu.png` |
| `docs/figure_gpu.png` | `docs/record/early/figure_gpu.png` |
| `docs/figure_ur5e.png` | `docs/record/early/figure_ur5e.png` |
| `docs/figure_ur5e_v02.png` | `docs/record/early/figure_ur5e_v02.png` |
| `docs/results_cpu.json` | `docs/record/early/results_cpu.json` |
| `docs/results_gpu.json` | `docs/record/early/results_gpu.json` |
| `docs/results_ur5e.json` | `docs/record/early/results_ur5e.json` |
| `docs/results_ur5e_curobo_dt05.json` | `docs/record/early/results_ur5e_curobo_dt05.json` |
| `docs/results_ur5e_curobo_fixed.json` | `docs/record/early/results_ur5e_curobo_fixed.json` |
| `docs/results_ur5e_v02.json` | `docs/record/early/results_ur5e_v02.json` |
| `docs/table_cpu.md` | `docs/record/early/table_cpu.md` |
| `docs/table_gpu.md` | `docs/record/early/table_gpu.md` |
| `docs/table_ur5e.md` | `docs/record/early/table_ur5e.md` |
| `docs/table_ur5e_v02.md` | `docs/record/early/table_ur5e_v02.md` |
| `runs/r13/` | `runs/planning/2026-12-06/` |
| `runs/r12/` | `runs/planning/2026-12-02/` |
| `runs/g2/` | `runs/planning/2026-11-26_panda_ur5/` |
| `runs/r10/` | `runs/planning/2026-11-25/` |
| `runs/mbm_panda/` | `runs/planning/2026-11-24/panda_mbm/` |
| `runs/mbm_ur5/` | `runs/planning/2026-11-24/ur5_mbm/` |
| `runs/panda_mbm/` | `runs/planning/2026-11-23_panda_6/panda_6/` |
| `runs/r13/mbm_panda/` | `runs/planning/2026-12-06/panda_mbm/` |
| `runs/r13/mbm_ur5/` | `runs/planning/2026-12-06/ur5_mbm/` |
| `runs/r13/rail_pillars/` | `runs/planning/2026-12-06/ur5e_rail_pillars/` |
| `runs/r13/rail_free/` | `runs/planning/2026-12-06/ur5e_rail_free/` |
| `runs/r13/ur5e_pillars/` | `runs/planning/2026-12-06/ur5e_pillars/` |
| `runs/r13/panda_mbm/` | `runs/planning/2026-12-06/panda_6/` |
| `runs/r13/ur5e_cell/` | `runs/planning/2026-12-06/ur5e_cell/` |
| `runs/r12/mbm_panda/` | `runs/planning/2026-12-02/panda_mbm/` |
| `runs/r12/mbm_ur5/` | `runs/planning/2026-12-02/ur5_mbm/` |
| `runs/r12/rail_pillars/` | `runs/planning/2026-12-02/ur5e_rail_pillars/` |
| `runs/r12/rail_free/` | `runs/planning/2026-12-02/ur5e_rail_free/` |
| `runs/r12/ur5e_pillars/` | `runs/planning/2026-12-02/ur5e_pillars/` |
| `runs/r12/panda_mbm/` | `runs/planning/2026-12-02/panda_6/` |
| `runs/r12/ur5e_cell/` | `runs/planning/2026-12-02/ur5e_cell/` |
| `runs/g2/mbm_panda/` | `runs/planning/2026-11-26_panda_ur5/panda_mbm/` |
| `runs/g2/mbm_ur5/` | `runs/planning/2026-11-26_panda_ur5/ur5_mbm/` |
| `runs/g2/rail_pillars/` | `runs/planning/2026-11-26_panda_ur5/ur5e_rail_pillars/` |
| `runs/g2/rail_free/` | `runs/planning/2026-11-26_panda_ur5/ur5e_rail_free/` |
| `runs/g2/ur5e_pillars/` | `runs/planning/2026-11-26_panda_ur5/ur5e_pillars/` |
| `runs/g2/panda_mbm/` | `runs/planning/2026-11-26_panda_ur5/panda_6/` |
| `runs/g2/ur5e_cell/` | `runs/planning/2026-11-26_panda_ur5/ur5e_cell/` |
| `runs/r10/mbm_panda/` | `runs/planning/2026-11-25/panda_mbm/` |
| `runs/r10/mbm_ur5/` | `runs/planning/2026-11-25/ur5_mbm/` |
| `runs/r10/rail_pillars/` | `runs/superseded/r10_ur5e/rail_pillars/` |
| `runs/r10/rail_free/` | `runs/superseded/r10_ur5e/rail_free/` |
| `runs/r10/ur5e_pillars/` | `runs/superseded/r10_ur5e/ur5e_pillars/` |
| `runs/r10/panda_mbm/` | `runs/planning/2026-11-25/panda_6/` |
| `runs/r10/ur5e_cell/` | `runs/planning/2026-11-25/ur5e_cell/` |
| `runs/r13/results/mbm_panda.json` | `runs/planning/2026-12-06/results/panda_mbm.json` |
| `runs/r13/results/mbm_ur5.json` | `runs/planning/2026-12-06/results/ur5_mbm.json` |
| `runs/r13/results/rail_pillars.json` | `runs/planning/2026-12-06/results/ur5e_rail_pillars.json` |
| `runs/r13/results/rail_free.json` | `runs/planning/2026-12-06/results/ur5e_rail_free.json` |
| `runs/r13/results/ur5e_pillars.json` | `runs/planning/2026-12-06/results/ur5e_pillars.json` |
| `runs/r13/results/panda_mbm.json` | `runs/planning/2026-12-06/results/panda_6.json` |
| `runs/r13/results/ur5e_cell.json` | `runs/planning/2026-12-06/results/ur5e_cell.json` |
| `runs/r12/results/mbm_panda.json` | `runs/planning/2026-12-02/results/panda_mbm.json` |
| `runs/r12/results/mbm_ur5.json` | `runs/planning/2026-12-02/results/ur5_mbm.json` |
| `runs/r12/results/rail_pillars.json` | `runs/planning/2026-12-02/results/ur5e_rail_pillars.json` |
| `runs/r12/results/rail_free.json` | `runs/planning/2026-12-02/results/ur5e_rail_free.json` |
| `runs/r12/results/ur5e_pillars.json` | `runs/planning/2026-12-02/results/ur5e_pillars.json` |
| `runs/r12/results/panda_mbm.json` | `runs/planning/2026-12-02/results/panda_6.json` |
| `runs/r12/results/ur5e_cell.json` | `runs/planning/2026-12-02/results/ur5e_cell.json` |
| `runs/g2/results/mbm_panda.json` | `runs/planning/2026-11-26_panda_ur5/results/panda_mbm.json` |
| `runs/g2/results/mbm_ur5.json` | `runs/planning/2026-11-26_panda_ur5/results/ur5_mbm.json` |
| `runs/g2/results/rail_pillars.json` | `runs/planning/2026-11-26_panda_ur5/results/ur5e_rail_pillars.json` |
| `runs/g2/results/rail_free.json` | `runs/planning/2026-11-26_panda_ur5/results/ur5e_rail_free.json` |
| `runs/g2/results/ur5e_pillars.json` | `runs/planning/2026-11-26_panda_ur5/results/ur5e_pillars.json` |
| `runs/g2/results/panda_mbm.json` | `runs/planning/2026-11-26_panda_ur5/results/panda_6.json` |
| `runs/g2/results/ur5e_cell.json` | `runs/planning/2026-11-26_panda_ur5/results/ur5e_cell.json` |
| `runs/r10/results/mbm_panda.json` | `runs/planning/2026-11-25/results/panda_mbm.json` |
| `runs/r10/results/mbm_ur5.json` | `runs/planning/2026-11-25/results/ur5_mbm.json` |
| `runs/r10/results/rail_pillars.json` | `runs/planning/2026-11-25/results/ur5e_rail_pillars.json` |
| `runs/r10/results/rail_free.json` | `runs/planning/2026-11-25/results/ur5e_rail_free.json` |
| `runs/r10/results/ur5e_pillars.json` | `runs/planning/2026-11-25/results/ur5e_pillars.json` |
| `runs/r10/results/panda_mbm.json` | `runs/planning/2026-11-25/results/panda_6.json` |
| `runs/r10/results/ur5e_cell.json` | `runs/planning/2026-11-25/results/ur5e_cell.json` |
| `runs/r13/before_restart/` | `runs/superseded/r13_before_restart/` |
| `runs/t7_r9/` | `runs/tracks/torque/` |
| `runs/t7_r9/mbm_panda/` | `runs/tracks/torque/panda_mbm/` |
| `runs/t7_r9/mbm_ur5/` | `runs/tracks/torque/ur5_mbm/` |
| `runs/t7_r9/results/mbm_panda.json` | `runs/tracks/torque/results/panda_mbm.json` |
| `runs/t7_r9/results/mbm_ur5.json` | `runs/tracks/torque/results/ur5_mbm.json` |
| `runs/cycle/` | `runs/tracks/cycle/` |
| `runs/scene_error/` | `runs/tracks/scene_error/` |
| `runs/cartesian/` | `runs/tracks/cartesian/` |
| `runs/controller/` | `runs/tracks/controller/` |
| `runs/cycle/before_g3/` | `runs/superseded/cycle_before_g3/` |
| `runs/cycle/before_g4/` | `runs/superseded/cycle_before_g4/` |
| `runs/cycle/before_r11/` | `runs/superseded/cycle_before_r11/` |
| `runs/cycle/lowmem_2026-11-24/` | `runs/superseded/cycle_lowmem_2026-11-24/` |
| `runs/scene_error/before_g3/` | `runs/superseded/scene_error_before_g3/` |
| `runs/scene_error/before_g4/` | `runs/superseded/scene_error_before_g4/` |
| `runs/scene_error/before_r11/` | `runs/superseded/scene_error_before_r11/` |
| `runs/cartesian/before_r11/` | `runs/superseded/cartesian_before_r11/` |
| `runs/controller/aborted_first_attempt/` | `runs/superseded/controller_aborted_first_attempt/` |
| `runs/controller/second_attempt_stuck.log` | `runs/superseded/controller_second_attempt_stuck.log` |
| `runs/d3/` | `runs/diagnostics/curobo_interpolation/` |
| `runs/r11s/` | `runs/diagnostics/ur5e_acc12_sensitivity/` |
| `runs/r11/` | `runs/diagnostics/ur5e_model_2026-11-26/` |
| `runs/rail_free/` | `runs/superseded/r9_ur5e/rail_free/` |
| `runs/rail_pillars/` | `runs/superseded/r9_ur5e/rail_pillars/` |
| `runs/ur5e_pillars/` | `runs/superseded/r9_ur5e/ur5e_pillars/` |
| `runs/ur5e_cell/` | `runs/superseded/r9_ur5e/ur5e_cell/` |
| `runs/panda_mbm_unused/` | `runs/superseded/panda_6_unused/` |
| `runs/logs/R13.log` | `runs/planning/2026-12-06/log/R13.log` |
| `runs/logs/R13.nohup` | `runs/planning/2026-12-06/log/R13.nohup` |
| `runs/logs/R13b_chain.out` | `runs/planning/2026-12-06/log/R13b_chain.out` |
| `runs/logs/R12.log` | `runs/planning/2026-12-02/log/R12.log` |
| `runs/logs/R12.nohup` | `runs/planning/2026-12-02/log/R12.nohup` |
| `runs/logs/G2.log` | `runs/planning/2026-11-26_panda_ur5/log/G2.log` |
| `runs/logs/R10.log` | `runs/planning/2026-11-25/log/R10.log` |
| `runs/logs/R9.log` | `runs/planning/2026-11-24/log/R9.log` |
| `runs/logs/D3.log` | `runs/diagnostics/curobo_interpolation/log/D3.log` |
| `runs/logs/R11.log` | `runs/diagnostics/ur5e_model_2026-11-26/log/R11.log` |
| `runs/logs/R11s.log` | `runs/diagnostics/ur5e_acc12_sensitivity/log/R11s.log` |
| `runs/logs/T4.log` | `runs/tracks/cycle/log/T4.log` |
| `runs/logs/T4_completion.out` | `runs/tracks/cycle/log/T4_completion.out` |
| `runs/logs/T4b.out` | `runs/tracks/cycle/log/T4b.out` |
| `runs/logs/T4b_board.log` | `runs/tracks/cycle/log/T4b_board.log` |
| `runs/logs/T5.log` | `runs/tracks/scene_error/log/T5.log` |
| `runs/logs/T5_completion.out` | `runs/tracks/scene_error/log/T5_completion.out` |
| `runs/logs/T6.log` | `runs/tracks/torque/log/T6.log` |
| `runs/logs/T6_board.log` | `runs/tracks/torque/log/T6_board.log` |
| `runs/logs/T7.log` | `runs/tracks/torque/log/T7.log` |
| `runs/logs/T7_board.log` | `runs/tracks/torque/log/T7_board.log` |
| `runs/logs/T7.nohup` | `runs/tracks/torque/log/T7.nohup` |
| `runs/logs/T7_resume.nohup` | `runs/tracks/torque/log/T7_resume.nohup` |
| `runs/logs/T8.log` | `runs/tracks/torque/log/T8.log` |
| `runs/logs/T8_board.log` | `runs/tracks/torque/log/T8_board.log` |
| `runs/logs/R5.log` | `runs/superseded/logs/R5.log` |
| `runs/logs/R6.log` | `runs/superseded/logs/R6.log` |
| `runs/logs/R7.log` | `runs/superseded/logs/R7.log` |
| `runs/logs/R8.log` | `runs/superseded/logs/R8.log` |
| `runs/logs/D4.log` | `runs/superseded/logs/D4.log` |
| `runs/logs/G1.log` | `runs/superseded/logs/G1.log` |
| `scripts/merge_r12.py` | `scripts/history/merge_r12.py` |
| `docs/results.md` | docs/results/ (one page per problem set and track; index.md lists them) |
| `.scratch/wt_r12` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/wt_r13` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/wt_r13b` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/results_before_r13_merge` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/err.txt` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/smoke` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/smoke_res` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/all.patch` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/items.patch` | deleted (a build tree or scratch copy nothing reads) |
| `.scratch/__pycache__` | deleted (a build tree or scratch copy nothing reads) |
| `.vamp_build` | deleted (a build tree or scratch copy nothing reads) |
| `.vamp_build_full` | deleted (a build tree or scratch copy nothing reads) |
| `.vamp_build_r11` | deleted (a build tree or scratch copy nothing reads) |

---

# Runs

Each run behind a figure or table in this repository, written down before it was run. Changes to a plan are logged under it before they are applied. (2026-11-24: wording that named a person or a working session was made neutral throughout this file; no number, plan or decision was changed.)

## R1: CPU run (2026-10-20), the v0.1.0 README figure

`planner-bench demo --planners straight-line,vamp,pyroki` on a Jetson Orin NX 16 GB, everything on the CPU. Output: `docs/results_cpu.json` (first committed as `docs/demo_results.json`).

## R2: GPU run (planned 2026-10-21)

- **Machine:** the same Jetson Orin NX 16 GB, with no other benchmark or training job running.
- **Setup:** the bundled example (`src/planner_bench/examples/panda_mbm/setup.yaml`): Panda, six MotionBenchMaker queries, libfranka limits, 30 s budget. The only change is the `planners:` section (the interpreter and environment for each planner), given in `docs/jetson_gpu_setup.md`.
- **Planners:**
  - straight line and VAMP, on the CPU as before;
  - PyRoki, on the GPU (JAX 0.6.2, CUDA 12);
  - cuRobo v0.7.7, `MotionGen.plan_single_js`, on the GPU, with the adapter's default options.
- **One run**, one seed, every query timed after one untimed warm-up, as in R1.
- **A run that crashes** before writing results, for a reason outside the planner (out of memory, a driver error), is rerun once, and the crash is logged here. A planner that fails a query is a result, not a crash.
- **README:** the figure and table become R2's, whatever they show. R1 stays in `docs/` as the CPU result.

### R2 amendment 1 (2026-10-21, logged before applying)

- **What happened:** in R2, VAMP did not run ("No module named 'vamp'"). The run's `planners:` section did not put the VAMP build on VAMP's path, a setup error rather than a planner failure.
- **Change:** VAMP is rerun once, alone, with the VAMP build on its path and nothing else changed.
- **Merging:** its worker output joins R2's other three planners' worker output. All four are gated together from the saved trajectories; gating is deterministic.
- **Not rerun:** the other three planners.
- **Context:** before R2, cuRobo (1 query) and PyRoki (2 queries) ran as smoke tests. So PyRoki's JAX compile cache was already warm for R2's warm-up. The warm-up is untimed, and every timed query in R1 also followed a warm-up.

### R2 result (2026-10-21)

- **Output:** `docs/results_gpu.json`, `docs/table_gpu.md` and `docs/figure_gpu.png`, which are now the README's figure and table.
- **Change to the demo:** it now leaves PyRoki out on every machine, not only without a GPU. PyRoki took up to 35 s per query on the GPU, and the demo must run in under a minute.

## R3: UR5e example (planned 2026-10-22)

- **Machine:** the same Jetson Orin NX 16 GB, with no other benchmark or training job running.
- **Setup:** `src/planner_bench/examples/ur5e_cell/setup.yaml`, as generated by `scripts/make_ur5e_example.py` and committed before any planner ran on it: three scenes, six queries, 30 s budget. The only change is the `planners:` section, as in R2.
- **How the queries were made:** start and goal come from seeded random sampling. They were not chosen by any planner's result, and no query changes after this commit. A query that no planner solves stays in, and is reported.
- **Planners:**
  - the straight line, on the CPU;
  - VAMP, on the CPU, built by `scripts/build_vamp.sh` with the `ur5e` module;
  - PyRoki and cuRobo v0.7.7, on the GPU.
- **Before R3, model checks only, no planning:** VAMP's spheres against the URDF's on random configurations, and VAMP's collision verdicts against planner-bench's.
- **One run**, one seed, with every query timed after one untimed warm-up. Crashes are handled as in R2.
- **README:** a UR5e section with R3's table and figure, whatever they show.

### R3 amendment 1 (2026-10-22, logged before applying; no planner had run on the UR5e example)

- **Problem:** `--flat-bottom` clamped the base's radii after the coverage step. That reopened gaps of up to 2.4 mm in the committed model, on the base's side wall just above its bottom face.
- **Fix:** the spherizer now adds spheres wherever the clamp reopens a gap.
- **Regenerated with the same commands and seeds:** the URDF, the SRDF, the VAMP module and the queries. The queries change, because they are sampled with the model, but they are still not chosen by any planner's result.
- **Done again before R3:** the model checks.

### R3 result (2026-10-23 00:01)

R3 ran on a quiet board: load 0.60 at the start, MemAvailable never below 8.8 GB, and no crashes. Results:
- straight line 0/6;
- VAMP 5/6;
- PyRoki 0/6;
- cuRobo 0/6: five `DT_EXCEPTION` ("dt exceeded maximum allowed trajectory dt") and one `TRAJOPT_FAIL`.

### D1: cuRobo diagnostic (post hoc, logged before running; not part of R3, and R3's table stays as run)

- **Question:** is cuRobo's default `maximum_trajectory_dt` (0.15 s) what fails it on the UR5e queries?
- **Context:** the queries need only 1.3–2.2 s along the straight line, and VAMP's trajectories run 2.2–3.2 s. With 32 trajectory-optimisation steps, the cap allows about 4.65 s.
- **Run:** cuRobo alone on the same six queries and the same setup, once with `maximum_trajectory_dt: 0.5` (new adapter option; the default is unchanged).
- **Reporting:** the README reports D1 next to R3, as a diagnostic.

## D2: why cuRobo fails the UR5e queries (diagnostic, 2026-10-23; logged before running)

- **Method:** standalone scripts in cuRobo's environment, with the same robot and world configs as the adapter.
  - Record cuRobo's internal optimised time step and limit ratios for each query.
  - Change one input at a time (jerk limit, acceleration limit, joint range, trajectory-optimisation settings), to find which one decides success.
- **Also:** whether `shelf_mid_to_side` has a solution at all, from long-budget VAMP runs (RRT-Connect and other planners), many seeds.
- **Scope:** findings go in the README and the CHANGELOG. R3's table stays as run.

### D2 results

- **cuRobo.** The cause is an optimizer bug, described in `docs/curobo_newton_fix.md`. The fix makes cuRobo solve 4/6 UR5e queries, all passing the gate (`docs/results_ur5e_curobo_fixed.json`), and leaves the Panda result unchanged at 5/6.
  - The investigation found a planner-bench adapter bug: sphere obstacles were passed to cuRobo in a form its PRIMITIVE checker ignores. It is fixed and recorded in the CHANGELOG.
- **`shelf_mid_to_side` has no solution.**
  - For shoulder lift in [0.1735, 2.9605] rad, the upper arm's spheres, which depend only on shoulder pan and lift, penetrate the mount at every pan angle. This was checked on a 721 × 6283 grid of pan and lift values.
  - The start's lift (−1.666) and goal's (3.083) lie on opposite sides of that band, and the joint is revolute with limits ±2π.
  - Consistent with this: VAMP RRT-Connect connected the start to an arm-up pose in 0.04 s, but failed to connect that pose to the goal in 20 million iterations. Trees grown from the goal and from the arm-up pose covered the same tool workspace, but disjoint shoulder-lift ranges.
- **R3's table stays as run.**

## R4: UR5e example v0.2 (planned 2026-10-23; logged before generating v0.2)

- **Generator change (example v0.2).**
  - For every revolute joint, the sampled goal is replaced by its 2π-equivalent (same pose, joint value shifted by a whole number of turns, within limits) nearest to the start's value.
  - Everything else stays as in v0.1: scenes, regions, clearance, seeds, and the rule that the straight line must collide.
  - Which queries change is recorded after generation. R3 stays as the v0.1 result.
- **Validation before R4** (`tests/test_solvable.py`).
  - Each query must be solved by VAMP RRT-Connect within 2,000,000 iterations, on at least one of 4 Halton sampler offsets.
  - If a query fails, the generator takes the next sampled start/goal pair in its order, and this is logged here.
  - That rule makes the query set VAMP-solvable by construction, a bias in VAMP's favour, so validation times and outcomes are not reported as results.
- **Run:** the same Jetson on a quiet board, one run, one seed, an untimed warm-up, with the same crash rule as R2.
  - The straight line and VAMP on the CPU;
  - PyRoki on the GPU;
  - cuRobo v0.7.7 (`ebb7170`) as released, on the GPU;
  - cuRobo v0.7.7 with the `best_cost` fix (`docs/curobo_newton_fix.md`; the same library source otherwise), on the GPU, labelled "cuRobo (patched)".
  - Both cuRobo rows use the corrected adapter, which passes spheres as boxes.
- **README:** the UR5e table and figure become R4's, whatever they show.

### R4 amendment 1 (logged before applying; no planner has run on v0.2)

- **Problem:** shifting goals while searching for the first valid start/goal pair changed which pair came first. `shelf_mid_to_side` got a different start and goal, not v0.1's goal shifted.
- **Change:** pairs are selected exactly as in v0.1 (first pair whose unshifted straight line collides). Then the goal is shifted to its nearest 2π-equivalent, and kept if the shifted straight line still collides; otherwise the next pair is taken.
- **Effect:** every v0.2 query has the same start pose and goal pose as v0.1. Only the goals' joint values change.

### R4 validation (before the run)

- **Example v0.2 generated:**
  - All six queries keep v0.1's start and goal poses (tool poses within 7e-7).
  - Goal joint values moved by whole turns: `shelf_mid_to_side` −1 turn in shoulder pan and lift, the others in wrist joints only.
- **`tests/test_solvable.py`** passed for all six UR5e and all six Panda queries, so no pair was replaced.
- **Band check:** a new test checks that no UR5e query must cross the shoulder-lift band where the upper arm hits the mount. It fails on v0.1, as it should, on `shelf_mid_to_side`.

### R4 result (2026-10-23 02:00–02:04)

- **Conditions:** R4 started on a quiet GPU with no training job, load 2.09 and MemAvailable 8.9 GB. MemAvailable never went below 8.0 GB, and there were no crashes.
- **Results:**
  - straight line 0/6;
  - VAMP 6/6;
  - PyRoki 0/6;
  - cuRobo 0/6: `DT_EXCEPTION` ×3, `TRAJOPT_FAIL` ×2, and `GRAPH_FAIL` ×1, the goal inside the lamp's bounding box;
  - cuRobo (patched) 3/6: `TRAJOPT_FAIL` on `bin_pick_to_place` and `bin_approach`, `GRAPH_FAIL` on `pillars_left_to_right`.
- **Output:** `docs/results_ur5e_v02.json`, `docs/table_ur5e_v02.md` and `docs/figure_ur5e_v02.png`, which are now the README's UR5e table and figure.

## R5: the existing planners again, with the new measures (planned 2026-11-23; logged before running)

- **Why a re-run:** R1–R4 kept only the gate's verdicts, not the trajectories, so path length, clearance, jerk, the re-check and repeatability cannot be computed from them. R1–R4 stay as run.
- **Machine:** the same Jetson Orin NX 16 GB. Before each GPU planner starts: GPU load 0% for 60 s and no other GPU job. Other sessions are logged in on this board and are not stopped, so the load average at the start is recorded.
- **Problem sets:** the two bundled ones, unchanged: `panda_mbm` (6 queries) and `ur5e_cell` v0.2 (6 queries). 30 s budget.
- **Planners** (`benchmark/planners.yaml`): straight line, VAMP (RRT-Connect + simplification), PyRoki, cuRobo v0.7.7, cuRobo v0.7.7 patched. Both cuRobo rows run on both sets; in R2 only the unpatched one ran on the Panda.
- **Seeds:** every query is planned 5 times (seed index 0–4), PyRoki 3 times because it takes up to 35 s per query. Only VAMP uses the seed: run k starts its Halton sequence 100,003 × k samples in. The other four are deterministic, so their repeats measure time spread only.
- **Change to VAMP's timing:** the Halton skip now happens before the timed plan, not inside it (it is a loop of up to 400,012 steps).
- **Measures:** as defined in `src/planner_bench/metrics.py` at this commit, computed by the harness from each stored 1 kHz trajectory. "Best known" path length for a query is the shortest among all gate-passing runs in the results file, so it can only get shorter as planners are added.
- **Energy:** board input power (tegrastats VDD_IN, 0.1 s samples). A planner whose timed plans last under 5 s in total plans the queries again, back to back, for 5 s, and energy per plan comes from that loop. Each number carries a `reliable` flag (at least 20 samples while planning, and a rise over idle of at least 3 standard deviations of the idle reading).
- **Crashes:** as in R2: a crash outside the planner is rerun once and logged here.
- **Output:** `results/panda_mbm.json` and `results/ur5e_cell.json`, whatever they show. Trajectories stay in `runs/` on this machine (not committed: about 0.3 MB each).

### R5 result (2026-11-23 14:10–14:37)

- **Conditions:** GPU load 0% for the 60 s before the start, load average 0.17 at the start and 1.02 at the end, no crashes. Three other interactive sessions were logged in and idle.
- **Deviation:** while R5 was running, the VAMP adapter file was edited to add its other planners (run R6). The RRT-Connect path through it is unchanged except for three extra fields in its per-run info, and it was checked on one query before the UR5e set reached VAMP. The Panda set's VAMP runs used the file as committed.
- **Solved runs (gate-passing / runs):**
  - Panda: straight line 5/30, VAMP 27/30, PyRoki 5/18, cuRobo 24/30, cuRobo (patched) 24/30.
  - UR5e: straight line 0/30, VAMP 29/30, PyRoki 3/18, cuRobo 0/30, cuRobo (patched) 15/30.
- **Two things the new measures show** (numbers in `docs/results.md`):
  - **VAMP:** 4 of its 60 runs fail the gate for collision, by 0.01 to 4.1 mm, between waypoints. VAMP's own state checker also rejects them on the one run checked by hand (`table_under_pick_1`, seed 4: all 40 flagged samples), so this is its edge check between waypoints, not a model difference. With one seed (R2, R4) none of these appeared.
  - **cuRobo:** every run that passes the gate fails the positions-only re-check on acceleration and jerk. Its 1 ms positions are linear between optimisation knots, so they imply velocity steps, while the velocity and acceleration it reports alongside are smooth. The gate uses the reported ones.
- **PyRoki** is not repeatable in outcome on some queries (for example `bookshelf_small_1`: one of three runs returned a trajectory): its retries stop on wall-clock time.
- **Output:** `results/panda_mbm.json`, `results/ur5e_cell.json`; tables in `docs/results.md`.

## R6: the new planners (planned 2026-11-23; logged before running)

- **Machine and sets:** as R5. CPU only: no GPU planner runs in R6, and nothing else is started on the board meanwhile. Load average at the start is recorded.
- **Planners** (`benchmark/planners.yaml`), 5 runs per query unless noted:
  - **Industrial baselines:** `ptp` (trapezoidal point-to-point) and `lin` (trapezoidal Cartesian line). Neither checks collisions. Expected before running: both fail the jerk limit as returned, because a trapezoid's acceleration jumps, and `lin` can end in another joint configuration than the goal's.
  - **VAMP's other planners:** `vamp-prm`, and the improving ones `vamp-fcit`, `vamp-aorrtc`, `vamp-grrtstar` at 10,000 iterations each (the middle of the ladder in VAMP's own `convergence_benchmark.py`). VAMP's settings are otherwise its defaults. All use VAMP's simplification and then Ruckig, as the RRT-Connect entry does.
  - **OMPL 2.0.1** through its Python bindings: `ompl-rrtconnect`, `ompl-prm`, `ompl-kpiece` (stop at the first solution, 30 s limit), and the improving `ompl-rrtstar`, `ompl-bitstar` for 1 s each. OMPL's defaults otherwise. Collision checker: VAMP's compiled module for the same spheres, called from Python once per state; motions checked every 0.02 rad. Then OMPL's `simplifySolution` and Ruckig.
  - **CHOMP** from MoveIt 2.5.8 (`chomp_motion_planner`) through a C++ driver, 3 runs per query. Two entries:
    - `chomp`: the parameters of MoveIt's CHOMP tutorial (200 iterations, stochastic descent on, failure recovery on, 10 s limit per attempt).
    - `chomp-det`: the same with stochastic descent off.
    - **Why two:** in the smoke test (two Panda queries, before this entry) the tutorial setting returned a path with jumps of 0.5 rad between its first and last waypoints on `bookshelf_small_1`, and the setting without stochastic descent did not. Both are run so that the choice is not made by result. No other parameter was tried.
    - CHOMP returns about 100 positions; they are timed with a cubic spline at the shortest duration within the shared limits.
- **Smoke tests before this entry:** each adapter planned the first three queries of each set once (CHOMP: all six), to check that it runs. Nothing was tuned on them except what is said above for CHOMP.
- **TrajOpt and STOMP are not run.** No aarch64 wheel exists (`tesseract-robotics`: none; `trajopt` on PyPI is an empty placeholder; no STOMP package), and this ROS install has no STOMP. CHOMP is the one of the three that was already installed here, through ROS.
- **Cost against time:** OMPL's improving planners record their best cost after time slices of one run. VAMP's are run again from scratch at 500 to 50,000 iterations, outside the timed plan, stopping the ladder after the first run longer than 0.5 s.
- **Best known lengths** are recomputed over R5 and R6 together, so R5's length ratios can rise.
- **Output:** added to `results/panda_mbm.json` and `results/ur5e_cell.json`. R5's planners are not run again; their measures are recomputed from their stored trajectories.

### R6 amendment 1 (2026-11-23 15:00, logged before applying)

- **What happened:** R6 started at 14:47. `ptp` and `lin` finished on the Panda set. `vamp-prm` then planned `cage_1` for 53 s on its first run and was still planning its second run after 10 minutes. VAMP's PRM has no time limit, only an iteration cap, and VAMP's default cap is 1,000,000. R6 was stopped by hand at 14:59; nothing after `vamp-prm` had started.
- **Change:** `vamp-prm` gets an iteration and sample cap, chosen by a rule on time, not on success: the largest power of ten for which no `cage_1` run exceeds the 30 s budget. Tried in order: 100,000 (first run 53 s, solved, over budget) and 10,000 (five runs, 6.5 s each, none solved). So the cap is 10,000, the same as the other VAMP entries added in R6, and `vamp-prm` is expected to fail `cage_1`.
- **Restart:** R6 is run again from the beginning with that one change. The partial output of the first start is overwritten.

### R6 result (2026-11-23 15:01–16:02)

- **Conditions:** load average 0.92 at the start (the PRM cap had just been timed) and 1.21 at the end; no GPU planner ran; no crashes. Planning finished at 15:43; the rest was the harness measuring the trajectories.
- **Solved runs (gate-passing / runs), Panda · UR5e:**
  - PTP 5/30 · 0/30; LIN 0/30 · 0/30.
  - VAMP PRM 24/30 · 30/30; FCIT\* 25/30 · 29/30; AORRTC 22/30 · 25/30; RRT\* 27/30 · 28/30.
  - OMPL RRT-Connect 23/30 · 29/30; PRM 19/30 · 30/30; KPIECE 19/30 · 29/30; RRT\* 7/30 · 22/30; BIT\* 15/30 · 29/30.
  - CHOMP 3/18 · 0/18; CHOMP without stochastic descent 15/18 · 12/18.
- **As expected before running:** PTP fails the jerk limit as returned on every run and passes after the slow-down only where the straight line is free; LIN solves nothing (no trajectory, or the goal's tool pose in another joint configuration, with collisions on the UR5e).
- **Not expected:** the sampling planners' most common failure is a collision between waypoints, not "no path": up to 32 mm deep for VAMP FCIT\* and 15 mm for OMPL PRM on the Panda. VAMP's own state checker rejects every flagged configuration of the 19 runs checked by hand (VAMP FCIT\*, VAMP AORRTC, OMPL RRT-Connect on the Panda), so the misses are in the edge checks. For OMPL the edge-check step (0.02 rad) was this benchmark's choice.
- **Output:** `results/panda_mbm.json`, `results/ur5e_cell.json`, 18 planner entries each.

## R7: cuRoboV2, and OMPL with a finer edge check (planned 2026-11-23; logged before running)

- **`curobo-v2`:** cuRoboV2 v0.8.0.post1.dev33 (`ac5f931`, the existing build in `~/projects/clean_env/venv`, not rebuilt), `MotionPlanner.plan_cspace`, on the GPU. Settings as vamp-bench ran it: NVIDIA's `motion_plan_benchmark.py` settings, `max_attempts` 20 (NVIDIA's benchmark uses 100, so its success is a lower bound), tried one attempt at a time under the 30 s budget. Robot and obstacles as for cuRobo v0.7 (shared spheres; every obstacle as a box). 3 runs per query. It was in vamp-bench but had no adapter here until now.
- **`ompl-rrtconnect-fine`:** `ompl-rrtconnect` with motions checked every 0.005 rad, not 0.02. One entry, to show how much of OMPL's between-waypoint collisions in R6 comes from the step this benchmark chose. 5 runs per query. The R6 entries stay as run.
- **Smoke test before this entry:** cuRoboV2 planned the first two Panda queries once.
- **GPU:** idle check for 60 s before the start, as in R5.
- **Output:** added to the two results files; nothing else is run again.

### R7 result (2026-11-23 16:06–16:13)

- **Conditions:** GPU load 0% for the 60 s before the start; load average 0.51 at the start; no crashes.
- **cuRoboV2:** Panda 15/18, UR5e 9/18. On the UR5e it rejects `pillars_left_to_right` as "start or end state in collision" (the goal is inside the lamp's bounding box, as for cuRobo v0.7) and fails both bin queries.
- **`ompl-rrtconnect-fine`:** the same paths, run for run, as `ompl-rrtconnect`, and the same seven Panda collisions. So the 0.02 rad edge-check step was not their cause. That led to the correction below.

## Correction (2026-11-23): the harness bent some segments; R5 and R6 collision counts for waypoint planners are wrong

- **The bug** (in planner-bench since v0.1, `traj.ruckig_through`): waypoint paths were timed by calling Ruckig on all joints at once with phase synchronisation, meant to keep each segment on the straight joint-space line the planner checked. When joints have different limits, as on the Panda, Ruckig cannot always phase-synchronise and silently falls back to time synchronisation, which leaves the line.
- **Size:** up to 0.06 rad off the line in the nine gate-rejected Panda runs examined (three each of VAMP, VAMP FCIT\*, OMPL RRT-Connect). In five of the nine the straight segment itself was collision-free at 1 mrad spacing in VAMP's checker and only the bent trajectory collided, by 1.3 to 24 mm. In the other four the trajectory was on the line and the line itself had a few colliding states (0.01 to 3 mm): those are the planner's.
- **What is wrong in the notes above:** R5's statement that VAMP's 4.1 mm collision on `table_under_pick_1` seed 4 was VAMP's edge check, and R6's "up to 32 mm for VAMP FCIT\* and 15 mm for OMPL PRM". Those depths include the harness's bend. The UR5e runs are not affected: its joints share one set of limits, so Ruckig could always phase-synchronise.
- **Earlier runs:** R1, R2 and the Panda part of R5 used the same code. VAMP passed 6/6 in R2 with one seed; its trajectories may still have left the line without hitting anything.
- **Fix:** each segment is now one Ruckig profile along the line itself (a scalar from 0 to 1), with the largest speed, acceleration and jerk that keep every joint within its limits. A test checks that every sample lies on its segment under the Panda's limits.

## R8: the waypoint planners again, with the corrected timing (planned 2026-11-23; logged before running)

- **Planners:** every entry whose trajectory comes from `ruckig_through`: straight line, the five VAMP entries, the six OMPL entries. Settings, seeds and sets exactly as in R5, R6 and R7. CPU only.
- **Not run again:** PTP, LIN, CHOMP, PyRoki, the three cuRobo entries: none uses that function for its trajectory. (PyRoki uses it only to guess a first duration.)
- **Output:** replaces those twelve entries in the two results files. The R5–R7 results for them are superseded and remain in git history (commits `9aa78c1` and the R6/R7 commits).

### R8 result (2026-11-23 16:15–16:51)

- **Conditions:** load average 0.41 at the start and 1.04 at the end; CPU only; no crashes. Planning ended at about 16:45; the rest was measurement.
- **Solved runs, Panda · UR5e** (R5–R7 value in brackets where it changed):
  - straight line 5/30 · 0/30.
  - VAMP 28/30 (27) · 29/30; PRM 24/30 · 30/30; FCIT\* 26/30 (25) · 29/30; AORRTC 24/30 (22) · 25/30; RRT\* 28/30 (27) · 28/30.
  - OMPL RRT-Connect 29/30 (23) · 29/30; with the fine edge check 29/30 (23) · 29/30; PRM 23/30 (19) · 30/30; KPIECE 22/30 (19) · 29/30; RRT\* 7/30 · 22/30; BIT\* 18/30 (15) · 29/30.
- **Collisions that remain are the planners':** the deepest is 3.0 mm (VAMP FCIT\*); most are under 1.5 mm. The UR5e counts did not change, as predicted in the correction.
- **The fine edge check** now differs from the coarse one only in time and in the depth of its one remaining collision (0.1 mm against 1.3 mm).
- **Output:** the twelve entries replaced in `results/panda_mbm.json` and `results/ur5e_cell.json`; 20 planner entries in each.

## Correction (2026-11-23, second): spline trajectories could end up to 1 ms early and fail the rest check

- **The bug** (in planner-bench since `spline_through` was added, `traj.py`): a spline through timed knots was sampled every millisecond from its start, so its last sample fell up to 1 ms before its end, where it is still moving. At the UR5e's 12 rad/s² that is up to 0.012 rad/s, and the gate's rest check allows 0.01. Whether a run failed depended on the fraction of a millisecond in its duration. Waypoint paths (`ruckig_through`) always got a last sample at the end; splines did not.
- **Who it touched:** the entries that go through that spline: CHOMP (both entries) and PyRoki, and it would have touched STOMP and TrajOpt. In run R6 all six "not at rest" failures of `chomp` on the UR5e example are this: their last sample is 0.85 ms and 1.00 ms short of the end, with end speeds of 0.0102 and 0.0119 rad/s (measured from the stored trajectories). One PyRoki run on the UR5e example lists "not at rest" next to collisions.
- **Found by** the STOMP smoke test: one UR5e run failed as "not at rest" with 0.0118 rad/s, and another seed of the same query passed.
- **Fix:** the knot times are stretched, by at most one millisecond over the whole trajectory, so that the duration is a whole number of milliseconds and the last sample is the last knot, at rest. A test checks it for several durations.
- **Re-run:** `chomp`, `chomp-det` and `pyroki` on the two examples, as part of R9 below. Their R5 and R6 results are superseded and stay in git history (commit `a2eda68`).

## R9: every planner on the full problem sets, with TrajOpt and STOMP (planned 2026-11-23; logged before running)

- **Problem sets, new in this run** (`src/planner_bench/sets/`, imported unchanged from the files vamp-bench ran by `scripts/import_vamp_bench_sets.py`; every start and goal is collision-free on the shared model, `tests/test_sets.py`):

  | Set | Robot | Problems | Scene families |
  |---|---|---|---|
  | `mbm_panda` | Panda, 7 joints | 699 | 7 MotionBenchMaker scenes, 99 or 100 problems each |
  | `mbm_ur5` | UR5 with a gripper, 6 joints | 689 | the same 7 scenes, 95 to 100 each |
  | `rail_pillars` | UR5e on a linear rail, 7 joints | 103 | floor and two pillars: 3 exact queries of the paper, 100 randomised |
  | `rail_free` | UR5e on a linear rail, 7 joints | 103 | no obstacles: 3 exact, 100 randomised |
  | `ur5e_pillars` | UR5e, 6 joints | 103 | table and two pillars: 3 exact, 100 randomised |

  That is 1,697 problems. (The figure of 699 is the Panda set alone.) Each MotionBenchMaker problem has its own obstacle poses. In the `box` scene the cylinder is its bounding box for every planner and for the gate, as in VAMP's own loader. The UR5e sets use the sphere model vamp-bench used (from cuRobo's robot config), not the UR5e example's.
- **Why a subsample.** The whole of it does not fit this board. With the benchmark's usual 5 runs per query (3 for the slow entries) it is about 166,000 runs. At the rates seen on the example sets and in the smoke tests (0.1 to 0.3 MB of stored trajectory per run for most entries and 2 to 5 MB for CHOMP, whose slow trajectories last up to two minutes; about 1.8 s of measuring per ordinary trajectory; a planning time from milliseconds to the 30 s budget) that is on the order of 60 GB and well over 100 hours, against about 6 GB of disk that may be used and a limit of about 20 hours. Both figures are inferred from those rates, not measured on the full sets. The subsample below is expected to need about 3.5 GB and about 10 hours.
- **The subsample (`r9`), fixed before any planner ran on it:** stratified by scene family, drawn by `scripts/make_subsample.py r9 --per-scene 10 --random 27` with seed 20261123 and written to each set's `subsets.json`.
  - MotionBenchMaker sets: 10 problems from each of the 7 scenes, 70 per set.
  - Paper sets: all 3 exact queries and 27 of the 100 randomised ones, 30 per set.
  - 230 problems in all. The draw uses only the problem lists, never a planner's result.
- **Planners:** all 23 entries of `benchmark/planners.yaml`: the 20 of R5 to R8 with their settings unchanged, and three new ones, described in `docs/planners.md`:
  - `stomp`: the ros-industrial stomp library with stomp_moveit's task and default parameters, on the shared collision model.
  - `trajopt`: TrajOpt 0.35.0 with tesseract_planning's default profiles (11 states, no safety margin, collisions checked at the states only).
  - `trajopt-margin`: the same with the collision and solver settings of tesseract_planning's car seat example (5 mm margin, continuous checking between states, 200 iterations).
  - **Why two TrajOpt entries:** in the smoke test the defaults converged on all six queries and four of the six results passed through an obstacle between two states. The second entry's values were copied from the one upstream example that configures TrajOpt for joint-to-joint free-space moves, chosen by that description and before it planned anything; it then planned one query once, to check that it runs. Both are run so that the choice is not made by result.
- **Runs per query:** 2 for the entries whose output varies from run to run (the five VAMP and six OMPL entries, `chomp`, `stomp`), 1 for the others (`straight-line`, `ptp`, `lin`, `chomp-det`, `trajopt`, `trajopt-margin`, `pyroki`, the three cuRobo entries). 8,280 runs. More problems were preferred to more repeats; with 2 runs the repeatability columns rest on pairs.
- **Budget:** 30 s per query, as before.
- **Order and conditions** (`scripts/run_full.sh`, log in `runs/logs/R9.log`):
  - One planner is timed at a time. Trajectories are measured only between planners' runs, never during one.
  - The load average and free disk are logged before and after every planner. Other sessions are logged in on this board and are not stopped.
  - CPU planners first, set by set. Then the GPU planners (`curobo`, `curobo-patched`, `curobo-v2`, `pyroki`), each started only after the GPU has read idle for 60 s. If it is busy the script waits, checking every 10 minutes for up to 6 hours, then skips that planner on that set and reports it. No other job is interrupted.
  - The run stops if less than 9 GB of disk is free.
  - A worker that crashes without output is run once more and logged; a second crash is reported as not run.
- **TrajOpt and STOMP run in Docker containers** (built on this board; the host install is untouched). Their timed plan includes the pipe to the container, as CHOMP's includes the pipe to its driver. Container start-up is in the untimed build.
- **On the two six-query examples:** `stomp`, `trajopt` and `trajopt-margin` are added, and `chomp`, `chomp-det` and `pyroki` are run again after the correction above, with the examples' usual 3 runs per query. The other 17 entries are not run again there. Measuring runs two planners at once, between timed runs.
- **Smoke tests before this entry:** each new piece planned a few queries to check that it runs: VAMP and OMPL RRT-Connect on the first three problems of each new set; seven CPU entries on a 26-problem plumbing subsample (`smoke`, one problem per family) in a scratch directory; STOMP and TrajOpt on the first three queries of each example. Nothing was tuned on them. The `smoke` and `r9` subsamples were drawn independently and may share problems.
- **Best known lengths** are per results file, over the runs of this run.
- **Output:** `results/<set>.json` for the five sets, the two example files updated for the five entries above, then `planner-bench report`: `docs/results.md`, `results/figures/`, the README table. The README table and figures become the full sets', whatever they show.

### R9 result (2026-11-23 23:37 to 2026-11-24 08:38, 9 h 01 min)

- **Completed as planned:** all 23 entries on all five sets, 8,280 runs, of which 6,870 returned a trajectory. No crash, no second attempt, no planner skipped. The GPU read 0% in all 22 idle checks, so no GPU planner waited.
- **Conditions:** load average between 0.22 and 1.89 at the 254 points logged before and after each planner. Free disk went from 15 GB to 12 GB; the stored trajectories take 4.0 GB.
- **Deviation, not planned:** a separate job working on this repository committed to it during the run (five commits, 23:37 to 23:57: a figure script, figures, a roadmap, the README). None of the files a planner process imports was touched. Its figure drawing ran on this board while the first CPU entries were being timed on the Panda set (`straight-line` to `ompl-kpiece`); the highest load average logged in that window was within the range above. Those times were not re-run.
- **Solved runs, all five sets together** (gate-passing / runs): VAMP 441/460; VAMP RRT\* 443/460; VAMP FCIT\* 440/460; VAMP AORRTC 401/460; VAMP PRM 391/460; OMPL RRT-Connect 445/460, with the fine edge check 458/460; OMPL PRM 421/460; OMPL KPIECE 373/460; OMPL BIT\* 362/460; OMPL RRT\* 216/460; cuRoboV2 184/230; cuRobo 165/230, patched 166/230; CHOMP without stochastic descent 159/230; TrajOpt with the example settings 151/230; STOMP 211/460; CHOMP 124/460; PyRoki 62/230; TrajOpt with defaults 54/230; straight line and PTP 54/230; LIN 0/230. Per set: `docs/results.md`.
- **What the new entries show:**
  - **TrajOpt with its defaults passes exactly where the straight line passes** (54 runs, the same counts in every set). Of its 176 other runs, 150 converged to a trajectory that goes through an obstacle between its 11 states (median depth 46 mm). With the example settings 5 runs collide, by at most 3.5 mm, and 71 return nothing.
  - **STOMP** returns nothing on 202 of 460 runs (the 10 s limit or the iteration cap) and 42 of its trajectories collide between waypoints, by a median of 1.5 mm and at most 9 mm.
- **Waypoint planners' rejections are sub-millimetre to 2.3 mm collisions between waypoints** (VAMP RRT-Connect: 19 runs, median 0.1 mm, at most 0.8 mm). OMPL with the fine edge check has 2.
- **cuRobo v0.7:** every one of its 331 gate-passing runs (both entries) fails the positions-only re-check; none of cuRoboV2's 184 does. The unpatched entry solves the UR5e sets here (29/30 on `ur5e_pillars`), unlike on the UR5e example, which uses another sphere model and other queries.
- **On the two examples** after the spline correction: `chomp` on the UR5e example solves 6 of 18 runs (0 of 18 before; its six "not at rest" failures are gone). `chomp-det` and `pyroki` counts are in `docs/results.md`.
- **Output:** `results/mbm_panda.json`, `mbm_ur5.json`, `rail_pillars.json`, `rail_free.json`, `ur5e_pillars.json`; `results/panda_mbm.json` and `ur5e_cell.json` updated for five entries; `docs/results.md`; `results/figures/`; `docs/figs/`.

## T1: payload and torque feasibility of the R9 trajectories (planned 2026-11-24 09:10; logged before running)

The first of five tracks from `docs/ROADMAP.md`. No planner runs: this is a computation on the trajectories R9 stored.

- **Input:** every run of R9 that passed the gate, on the five full problem sets (the same 230-problem subsample), all 23 planner entries. The trajectory is the one that would be executed: slowed down where the gate slowed it.
- **Computation:** joint torques at every 1 ms sample by the recursive Newton-Euler algorithm of Pinocchio 4.1.0 (`src/planner_bench/tracks/torque.py`), with a point mass of 0, 1, 3 and 5 kg at the origin of the set's end-effector link. Velocity and acceleration are the ones the gate used (the planner's own where it supplies them).
- **Inertial parameters and torque limits:** from the manufacturers' description files, not identified on a robot (`src/planner_bench/dynamics_models/`, written by `scripts/make_dynamics_models.py`):
  - UR5e and UR5: Universal Robots' `ur_description` 2.5.0 (masses and centres of mass from its `physical_parameters.yaml`; its inertia tensors are cylinder approximations; limits 150, 150, 150, 28, 28, 28 N m from its `joint_limits.yaml`). The benchmark's own UR5e files carry UR5 masses, so they are used for kinematics only.
  - Panda: `franka_description` (frankaemika/franka_ros, develop, commit ddd2fff), `inertial.yaml` and `joint_limits.yaml` (87, 87, 87, 87, 12, 12, 12 N m). That file says its inertials are not official: they are the identification of Gaz et al. (RA-L 2019).
  - Grippers: the UR5 set's force sensor and Robotiq gripper (1.06 kg) keep the inertials of VAMP's UR5 file; the Panda's hand (0.76 kg) is Franka's.
  - The rail of the two rail sets has no manufacturer's force limit: its force is computed and not judged.
- **Within the rated payload:** a payload is reported for a robot only when gripper plus payload is at most the rated payload (UR5e 5 kg, UR5 5 kg, Panda 3 kg; datasheet values, typed in). So: UR5e sets 0, 1, 3, 5 kg; UR5 set 0, 1, 3 kg; Panda set 0 and 1 kg.
- **Reported per planner:** the share of its solved runs whose torques stay within the limits at each payload (peak |torque| ÷ limit at most 1.0, no tolerance), and the median and largest peak ratio. Shares are over that planner's own solved runs, so they are not comparable across planners that solve different queries.
- **Not modelled:** joint friction, motor and gear inertia. Real torques are higher than these.
- **Output:** `results/tracks/torque.json`; a table in `docs/results.md`; `docs/figs/fig_torque.png`.

### T1 result (2026-11-24 09:25; 37 s of computation, no planner run)

- **Computed:** 5,775 solved runs of 22 planner entries (LIN solved none in R9, so it has no row). `results/tracks/torque.json`; tables in `docs/results.md`; `docs/figs/fig_torque.png`.
- **Without a payload** every entry keeps at least 98% of its solved runs within the torque limits; 20 of the 22 keep all or all but three.
- **With the UR5e's rated 5 kg** (the three UR5e sets) the waypoint planners keep about half to two thirds: VAMP RRT-Connect 86/175, OMPL RRT-Connect 110/179. The entries that move more slowly keep most: PTP 48/48, CHOMP 96/106, cuRobo v0.7 70/81. cuRobo V2 keeps 59/89.
- **Why (inferred, not tested):** the benchmark's acceleration limit for the UR5e, 12 rad/s², is cuRobo's value, not Universal Robots'; trajectories timed to sit on that limit ask for more shoulder and elbow torque than the description file allows once a load is added. The table names the joint that peaks.
- **Found on the way:** the UR5e files of the three UR5e sets (from cuRobo's configs, by way of vamp-bench) carry the UR5's link masses, not the UR5e's. They are used for kinematics only here; the torque track takes the UR5e's from `ur_description`.
- **cuRobo v0.7:** its torques use the accelerations it reports, as the gate does; its 1 ms positions imply larger ones (the re-check columns of the main tables).

## T2: Cartesian industrial track (planned 2026-11-24 09:39; logged before running)

The second track of `docs/ROADMAP.md`: tool paths at a commanded constant tool speed. The measures are named after ISO 9283 clause 8 and computed on the planned trajectory: they are properties of the plan, not measured robot accuracy.

- **Correction to T1 above:** its headings give 09:10 and 09:25; the commits were made at 08:51 (plan) and 08:57 (result). The times were typed from memory, not read from the clock. Times from here on are read from `date`.
- **Problems:** `src/planner_bench/tracks/cartesian_problems.json`, 42 tool paths for the fixed UR5e of the `ur5e_pillars` set (tool frame `tool0`), written by `scripts/make_cartesian_problems.py` from seed 20261124 before any entry ran on them.
  - 30 that can be held: lines, arcs and blended waypoint sequences, each 6 in free space and 4 with a box 8 to 30 mm from the robot at the closest. Followed exactly, each needs at most half the joint velocity and acceleration limits at its commanded speed (0.05, 0.1, 0.25 or 0.5 m/s). Four of the ten lines also turn the tool by 15 to 35 degrees.
  - 12 that cannot, where the right answer is to refuse: 4 too fast (the exact path needs at least 1.5 times a joint's velocity limit at the commanded speed, because it passes close to the base axis), 4 blocked (a box on the path), 4 unreachable (the path leaves the workspace).
  - Every path is long enough for the commanded speed to be reached within its first quarter at 1 m/s² tool acceleration.
- **Entries** (`benchmark/cartesian.yaml`, `src/planner_bench/tracks/cartesian_planners.py`):
  - `lin`: the benchmark's trapezoidal LIN baseline, extended to arcs and sequences. No collision check, stops at every corner, slows down when a joint limit is in the way and says so in what it returns.
  - `pilz`: MoveIt 2.5.8's Pilz industrial planner (LIN, CIRC, a sequence of LIN items with blend radii) through `scripts/cartesian_driver`, by the planning pipeline and `CommandListManager` a user's move_group would use. Commanded speed as velocity scaling = speed ÷ `max_trans_vel` (1.0 m/s, MoveIt's default). `max_rot_vel` 1.57 rad/s (default). Tool acceleration and deceleration 1.0 m/s² (the defaults are 2.25 and 5.0; 1.0 is this track's value for every entry that takes one), acceleration scaling 1.
  - `moveit-cartesian`: MoveIt's `computeCartesianPath` (eef step 0.01 m, jump threshold 0, the tutorial's values; arcs given as waypoints 10 mm apart), timed with the iterative parabolic time parameterisation that this MoveIt version's move_group applies. It has no tool-speed input in MoveIt 2.5 (the header that later versions use to limit Cartesian speed is not in this install), so its speed is reported and not held against it. A fraction below 1 is its refusal.
  - `curobo`: cuRobo v0.7 (the patched build) `plan_single` with its partial-pose constraint: straight lines with a fixed orientation only (11 of the 16 lines); everything else is "not supported". No tool-speed input. Its planner is rebuilt for each line with a tool frame along the line; the rebuild is not timed.
  - Descartes plus TrajOpt: attempted after this run, only if it builds in the existing TrajOpt Docker image. If it runs, it runs alone on the same problems and is added as an amendment.
  - cuRobo V2 is not entered: its planner has pose, joint and grasp goals and no path or partial-pose input that was found (`motion_planner.py`: `plan_pose`, `plan_cspace`, `plan_grasp`).
- **To 1 kHz:** Pilz (0.1 s samples) and MoveIt return waypoints with velocities and accelerations. They become the 1 kHz trajectory by quintic Hermite segments, as ros2_control's joint trajectory controller interpolates such points.
- **Measures** (definitions in `src/planner_bench/tracks/cartesian.py`): path deviation from the commanded tool path, maximum and RMS; orientation deviation; per corner the round-off, the overshoot and the lowest tool speed; tool-speed accuracy and fluctuation over the middle half of the path length.
- **Verdict per run:** *held* = path within 1 mm and 0.5°, end reached within 1 mm, mean tool speed within 5% of commanded, no collision and joint position limits kept at every 1 ms sample, joint velocity and acceleration within 1.01 times the limits. *Refused* = no trajectory, with a reason. Otherwise *warned* if what the planner returned says so, else *silent*.
  - Joint velocity and acceleration are judged on the planner's own values (its waypoints for Pilz and MoveIt). The peaks of the interpolated 1 kHz stream are reported beside them and not judged: a smoke test showed they depend on the interpolation of Pilz's short last step more than on the planner.
  - Jerk is reported, not judged (trapezoids).
  - Fixed before the run, after smoke tests on an earlier draft of the problem set: the tolerances above, the tool acceleration of 1.0 m/s², and the rule that every path reaches its speed in the first quarter. The draft problems were discarded and regenerated; no result of the smoke tests is reported.
- **Run:** each entry plans every problem 3 times after one untimed warm-up; time to a 1 kHz trajectory is the median of the three; whether the three are identical bit for bit is recorded. One entry at a time; load average logged; GPU checked idle before cuRobo.
- **Output:** `results/tracks/cartesian.json`; tables in `docs/results.md`; `docs/figs/fig_cartesian.png`.

### T2 amendment 1 (2026-11-24 09:46, after the run, logged before any table or figure was made)

Three changes to how the stored trajectories are scored. No entry is run again; the trajectories and the tolerances are unchanged.

- **Two of the four "too fast" problems are withdrawn** (`arc_too_fast_0`, `sequence_too_fast_0`). The generator labelled a path too fast when the exact path needs 1.5 times a joint velocity limit anywhere at the commanded speed. In these two the fast section is outside the middle half of the path (in the middle half they need 0.36 and 0.25 of the limit), where the tool is still speeding up or already slowing down, so the speed as this track measures it can be held: refusing is not the only right answer. Found because the baseline and MoveIt's function returned trajectories for them that pass every check. They are excluded from both tallies and listed with each entry's outcome. The other two (both lines: 1.85 and 2.17 times the limit in the middle half) stand. A generator that tests the middle half is the fix for a next version of the problem set.
- **"Warned" must cover the fault.** A returned trajectory with a fault counts as warned only if the planner's warning is about that fault. The baseline's warnings are about speed only; on a blocked path it also collides, which it does not announce, so that run is silent, not warned.
- **Entries with no tool-speed input are not scored on the "too fast" problems** (reported as not applicable), since they were never told the speed.
- **One reported number added:** the peak tool speed over the middle half ÷ commanded, because the speed fluctuation of Pilz's blended sequences turned out to be dominated by speed above the commanded value, which the pre-registered corner measure (lowest speed in the blend) does not show.

### T2 result (2026-11-24 09:39 to 09:44; scored 09:50 under amendment 1)

- **Conditions:** load average 0.33 at the start, at most 0.90 during the run; GPU idle (0%) before cuRobo; no crash. 4 entries × 42 problems × 3 repeats. `results/tracks/cartesian.json`; tables in `docs/results.md`; `docs/figs/fig_cartesian.png`.
- **Pilz** holds all 20 lines and arcs (largest path deviation 0.62 mm) and refuses all 10 paths that cannot be held, each with a reason (a joint limit, an invalid state, no inverse kinematics). On blended sequences it holds 2 of 10: in the other 8 the mean tool speed over the middle half is off by between −18% and +16% (median over the ten: +8%), and nothing in what it returns says so. Its own 0.1 s waypoints show the same (median +7%), so this is not the interpolation. In the 1 kHz stream the tool reaches 1.6 times the commanded speed in the median sequence (2.3 at most). Corners are rounded by 4.5 mm in the median (10.4 mm at most, for blend radii of 20 to 40 mm), with up to 1.4 mm of overshoot.
- **The baseline** holds the 20 lines and arcs and stops at every corner of a sequence, which it announces. It slows down on the two too-fast paths and says so. It runs into the box on all four blocked paths without a word, as built: it checks no collisions.
- **MoveIt's computeCartesianPath** holds the path on all 30 (largest deviation 0.25 mm) and refuses the 8 blocked or unreachable ones through its fraction. It has no tool-speed input in MoveIt 2.5: the tool moves at 4 to 17 times the commanded speed (medians by path kind). Its waypoints sit on the joint acceleration limit (1.00); the quintic 1 kHz stream through them implies 2.9 times the limit in the median run (4.2 at most).
- **cuRobo v0.7** can be given only a straight line with a fixed orientation (11 of the 42 paths). On the 6 such lines that can be held it stays within 0.42 mm, but the tool orientation drifts by 0.9° in the median (1.3° at most), over the 0.5° tolerance, so none counts as held. It refuses the blocked and unreachable lines (3 of 3). Only 4 of its 11 runs gave the same trajectory three times.
- **Pilz's short last step:** interpolated to 1 kHz the way a joint trajectory controller would, Pilz's output implies up to 11 times the joint acceleration limit (median 1.05), at steps much shorter than its 0.1 s sampling (the last step of a move; steps as short as 7 ms inside a blended sequence); its own waypoint accelerations never pass 0.64 of the limit. Reported, not judged, and not tested on a controller here.
- **Not entered:** cuRobo V2 (no path input found). Descartes plus TrajOpt: see the amendment below.

### T2 amendment 2 (2026-11-24 10:04, logged before the entry ran on any of the 42 problems): Descartes plus TrajOpt

It builds in the existing Docker image, so it is entered, as the plan said.

- **What was built:** image `planner-bench/descartes:latest` = the TrajOpt image plus descartes_light 0.4.9 (4ee600c) and `scripts/descartes_driver` (358 kB on top). One build change: descartes_light's CMake passes `-mno-avx` unconditionally, which GCC on aarch64 rejects; the flag is removed when not on x86_64. tesseract_planning, which normally joins the two libraries, is not in the image, so the driver joins them itself.
- **The pipeline:** the commanded path sampled every 5 mm; per sample, inverse-kinematics solutions from tesseract's KDL solver (up to 32 seeds from the previous sample's solutions, the start, and 16 random ones from a fixed stream), those in collision dropped; descartes_light's ladder-graph search for the chain with the least joint motion from the task's start configuration; then TrajOpt seeded with that chain, a tool-pose constraint at every sample, the collision terms of the `trajopt-margin` entry, and velocity, acceleration and jerk smoothing costs. The driver refuses if no collision-free chain exists, if TrajOpt does not converge, or if the result collides or is off the path by more than 0.1 mm.
- **Departures from the usual recipe, known before the run:** the inverse kinematics is numerical, not analytic, and does not enumerate every solution; edges of the graph are not collision-checked. On a 6-joint arm with the full tool pose constrained, TrajOpt has nothing left to change (in the build's own check it moved the joints by at most 2e-7 rad), so collisions are decided in the Descartes stage.
- **Timing:** neither library takes a tool speed. The joint path is timed exactly as the baseline's (one trapezoid per leg at the commanded speed and 1 m/s²; it stops at every corner and says so), so the entry counts as taking a tool speed, and its speed results are the benchmark's timing, not the pipeline's.
- **Run:** this entry alone, same problems, 3 repeats, same scoring (amendment 1 included). The other entries are not run again.

### T2 amendment 2 result (2026-11-24 10:05 to 10:07)

- **Conditions:** load average 0.63 at the start, 1.00 at the end; nothing else of this job running; no crash.
- **Descartes plus TrajOpt** follows all 30 holdable paths exactly (deviation below 0.001 mm at every sample) and refuses the 4 blocked and 4 unreachable ones, naming the sample at which no collision-free solution was left. Its verdicts are otherwise the baseline's, because its timing is the baseline's: 22 held, 8 sequences warned (it stops at corners), and the two too-fast lines slowed to 0.40 and 0.31 of the commanded speed, with a warning. Median 0.64 s per path, the same output on every repeat.
- **What this entry does and does not show:** the collision-aware path stage works and refuses honestly; it says nothing about blending or about timing by tesseract's own tools, which are not in the image.

## T3: controller in the loop, "can the controller realise the plan" (planned 2026-11-24 10:12; logged before running)

The third track of `docs/ROADMAP.md`. **The simulator runs Universal Robots' controller software against a simulated arm with no real physics. This track measures what the controller commands, not how accurately a robot would move.**

- **Simulator, and what had to be done to run it here** (`scripts/ursim_controller.sh`):
  - Image `universalrobots/ursim_polyscopex:10.14.0`, already on the machine. The outer image is arm64, but it is Docker-in-Docker and every image inside it (controller, user interface, services) is amd64. On this aarch64 board they run under QEMU user emulation.
  - Tried first, as shipped: the inner Docker daemon did not start (it needs the legacy iptables backend on this kernel), and the host's Docker cannot publish ports here (no iptables `raw` table). With those two worked around, the full stack loaded 4.2 GB of images and **took free disk to 6.1 GB, under the 8 GB floor of this job, for about a minute**; it was removed at once. Two smaller attempts were stopped by a watchdog at 8.08 and 8.18 GB.
  - What runs: the controller container alone (no PolyScope X user interface or services), with the inner image store in RAM (1.5 GB) instead of on disk. Free disk while it runs: 9.4 GB.
  - Consequences: there is no dashboard or Robot API, so the robot is powered on with the controller's legacy primary-interface commands (`power on`, `brake release`, `set robotmode run`). The safety configuration is the controller's default and was never confirmed by a user interface (the controller says so at connection). Robot type UR5e.
  - Checked before this plan was written, on one stored trajectory: the controller reports version 10.255, reaches mode RUNNING, runs a `movej`, and follows a servo stream with every controller cycle 2 ms apart in its own time, at about 0.4 of wall-clock speed.
- **Interface: RTDE servo streaming**, one joint target per 2 ms controller cycle to `servoj(q, t=0.002, lookahead_time=0.03, gain=2000)`, the call and parameters of the UR ROS driver's own control script. Chosen over the ROS driver's trajectory interface because RTDE gives the controller's commanded joint stream (`target_q`) directly, with the controller's timestamps, and because the driver installed here (ur_robot_driver 2.7.0) predates this controller release. The client is clocked by the controller's cycles, so the simulator running slower than wall time does not distort the comparison. `src/planner_bench/tracks/controller_link.py`.
- **Subsample (66 trajectories, fixed by rule before any was sent):**
  - Point-to-point benchmark, fixed UR5e with two pillars (`ur5e_pillars`, run R9): for each of VAMP RRT-Connect, OMPL RRT-Connect, CHOMP (deterministic), STOMP, TrajOpt (example settings), PyRoki, cuRobo v0.7 (patched) and cuRobo V2, its first 5 solved runs in the set's order: 40. Each is the trajectory that passed the gate (slowed down where the gate slowed it).
  - Cartesian track (T2): for each of the baseline, Pilz, MoveIt's Cartesian function and Descartes plus TrajOpt, its first 2 returned trajectories of each kind (line, arc, sequence) on problems that can be held: 24; and cuRobo's first 2 lines: 2.
- **Each trajectory:** `movej` to its start, then the stream, then 1 s of holding the end. Recorded per controller cycle: `target_q`, `actual_q`, safety status, program state, speed scaling.
- **Measures** (`src/planner_bench/tracks/controller.py`): largest and RMS difference between the commanded stream and the plan at the same controller time, in joint space and at the tool; the constant lag that best explains it and what is left after removing that lag; start latency; added duration; and whether the run completed (no safety event, the program ran, the stream settled at the plan's end).
- **A protective stop or other safety event** is recorded, unlocked with the legacy command, and the run goes on with the next trajectory. A trajectory whose `movej` to the start fails is recorded as an error.
- **Not measured:** tracking accuracy (the simulated arm follows its target exactly), anything about payload or torque, and behaviour under PolyScope's own safety configuration.
- **Output:** `results/tracks/controller.json`; a table in `docs/results.md`; `docs/figs/fig_controller.png`.

## T4: whole-cycle measures (planned 2026-11-24 10:19; logged before running)

The fourth track of `docs/ROADMAP.md`.

- **Problems:** 18 pick-and-place cycles of five point-to-point legs (approach, pick, transfer, place, return): 6 each for the Panda in MotionBenchMaker scenes (`mbm_panda`), the fixed UR5e with pillars (`ur5e_pillars`) and the UR5e on a rail with pillars (`rail_pillars`); 90 legs. Written by `scripts/make_cycle_problems.py` from seed 20261124 into `src/planner_bench/tracks/cycle/` before any planner ran on them.
  - Each cycle is built from three existing queries: the pick leg is existing query A as it is and the scene is A's; the place leg is existing query B; home is the start of existing query C. The approach, transfer and return legs join them. A is drawn from the set's R9 subsample; B and C from the queries whose configurations clear A's scene by at least 5 mm (in the Panda set, from A's scene family).
- **Planners:** all 23 entries of `benchmark/planners.yaml` with their R9 options, through the benchmark's own worker and gate; one run per leg, seed index 0, 30 s budget per leg. Legs are planned independently: no planner is told about the cycle.
- **Two passes:** every leg is planned twice, in two fresh processes, with the same input and seed index.
- **Reported per planner:** legs solved; cycles completed (all five legs solved in the first pass); whole-cycle time = planning plus motion over the five legs (median and largest over completed cycles) and the planning share of it; time until the planner answered, over every answer of both passes, solved or not: median, 95th and 99th percentile and the largest (with about 180 answers per planner the 99th percentile is close to the second largest value); determinism: of the legs returned in both passes, how many are identical bit for bit, how many are the same within 1e-6 rad and 1e-6 s, the largest difference between the two paths, and how often the two passes differ in outcome.
- **Trajectories are measured as each planner finishes and then deleted** (they would not fit the disk next to R9's); one record file per planner and set is kept in `runs/cycle/records/`.
- **Run:** one planner at a time; load average logged before and after each; GPU checked idle before each GPU planner (skipped, and logged, if busy for an hour); stops if free disk falls under 8.5 GB. Log: `runs/logs/T4.log`.
- **Output:** `results/tracks/cycle.json`; a table in `docs/results.md`; `docs/figs/fig_cycle.png`.

## T5: scene-error sweep (planned 2026-11-24 10:19; logged before running)

The fifth track of `docs/ROADMAP.md`.

- **Problems:** 35 queries of the R9 subsample (the first 2 of each of the 7 scene families of `mbm_panda` and of `mbm_ur5`, and the first 4 of each family of `ur5e_pillars`, of which one family has only 3), each at four error sizes: 140 problems, written by `scripts/make_scene_error_problems.py` from seed 20261124 into `src/planner_bench/tracks/scene_error/` before any planner ran on them.
  - The planner is given a scene in which every obstacle is translated by 2, 5, 10 or 20 mm along a direction drawn once per obstacle (uniform on the sphere), the same direction at every size. Start and goal are unchanged. No rotation, no size error.
  - In 9 of the 140 (3 Panda, 6 UR5) the start or goal ends up inside a shifted obstacle, so no planner can solve them; they are counted, not removed.
- **Planners:** all 23 entries with their R9 options, one run per problem, seed index 0.
- **Check:** each trajectory is gated against the scene the planner was given, as always. One that passes is then checked at every 1 ms sample against the true scene.
- **Reported per planner and error size:** runs solved in the given scene; of those, how many collide with the true scene and how deep; and, beside it, the planner's closest approach to an obstacle on the same 35 queries with no error (from R9), and how many of those runs come closer than the error size. Expectation written down beforehand: a planner collides at an error size about as often as its error-free runs come closer than that size.
- **Trajectories deleted after measuring**, as in T4; records in `runs/scene_error/records/`. Same run rules. Log: `runs/logs/T5.log`.
- **Output:** `results/tracks/scene_error.json`; a table in `docs/results.md`; `docs/figs/fig_scene_error.png`.

### T3 amendment 1 (2026-11-24 10:43; the first attempt was stopped and is not used; logged before the second)

- **What happened:** the first attempt started at 10:12 and was stopped by hand at 10:40 with 21 of the 66 trajectories sent. Two STOMP trajectories ended in a protective stop (controller error code C403A0), which cleared; a third protective stop, just after the fifth STOMP trajectory, did not, because the harness sent the unlock command once, immediately, and never again. Every later `movej` to a start then timed out. That is a fault of the harness, not a result.
- **Change to the harness:** before every trajectory it waits for the safety status to be normal, sending the unlock command every 3 s for up to 90 s, and it records what it saw; a failed move to the start is retried once after that. Nothing else in how a trajectory is sent changes.
- **Restart:** the run starts again from the first trajectory on a freshly started controller. The 20 streams recorded in the first attempt are kept in `runs/controller/aborted_first_attempt/` and are not in any result.
- **What the first attempt showed, and what is added because of it** (all computed from the recorded streams; the registered measures stay):
  - Same-time deviations of up to 0.7 m at the tool with lags of 30 to 200 ms. A look at four recorded streams showed the commanded stream arriving on time at the end but running behind by a varying amount in between, cutting off a waypoint by up to 87 mrad. That pattern fits the client's targets reaching the emulated controller late at times, so it may say more about streaming from this client than about the controller.
  - **Added measure, "off the path":** the largest distance of the commanded stream from the planned path as a curve, whatever the time, to separate being late from leaving the path.
  - **Added second mode, "in a program":** after the registered streamed run, the same subsample is sent again with the same per-cycle `servoj` targets written into one controller program, so that no client is in the timing loop. Trajectories longer than 30 s (two of CHOMP's, 67 s and 80 s) are not sent this way: the program would be over 15,000 lines. The two modes are reported side by side; the difference between them is the client's timing.
  - **Added count:** the controller writes a warning to its log when the torque it computes for its target exceeds a joint's limit ("Target torque level exceeds limit"). These are counted per trajectory from the controller's log.

### T3 amendment 2 (2026-11-24 11:16, written two minutes after the third attempt started; nothing of it had been looked at)

- **The second attempt stuck at the same place as the first** (after the fifth STOMP trajectory, 21 of 66 sent) and was stopped at 11:03. With the corrected harness the protective stop did clear each time, but the controller then answered every `movej` with a new protective stop (C403A0), from any configuration, slowly or fast, also after powering the simulated arm off and on. A freshly started controller reached the same start configurations at once. So the state is inside the controller, set off by something in or after those STOMP trajectories; what C403A0 means could not be looked up here (no user interface, no error text in the image, no web search in this session). My first guess, a self-collision of the folded wrist that the benchmark's sphere model does not check, was wrong: the configuration is reachable and leavable on a fresh controller.
- **Harness change:** the run is now resumable. A start is reached directly or, if that move is stopped, by way of a home pose; if both are stopped the controller is restarted and the run goes on with the same trajectory. Restarts are counted, and the first trajectory after each is marked. A trajectory that is itself stopped by the controller is a result, as before.
- **Third attempt:** started 11:16, streamed mode, from the first trajectory. The in-program mode follows on a fresh controller. Its recordings do not depend on a client's timing, so the scene-error sweep (T5), whose results do not depend on timing either, is allowed to run beside it; the whole-cycle run (T4), which measures planning time, starts only when both are finished.
- **A check that came out of the diagnosis:** at rest, the controller's own target joint torques (RTDE `target_moment`) were 0, 53.97, 16.47, −1.88, −0.21, 0 N m; the torque track's model gives 0, 53.91, 16.45, −1.87, −0.21, 0 for the same configuration with no payload. The controller reported a payload of 0 kg.

### T4 and T5 amendment 1 (2026-11-24 11:55, logged before either run starts)

- **Memory guard, new:** a planner starts only if the board has enough memory available: 1.2 GB for a CPU planner, 5 GB for a GPU planner (cuRobo, cuRobo V2 and PyRoki use several GB of the Jetson's unified memory). Otherwise it is skipped on that set and the log says so.
- **Why now:** the controller track (T3) left about 14 GB of the board's memory and compressed swap pinned in the kernel (see T3 amendment 3 below); 1.5 GB is available at this moment. Starting a GPU planner in that state could get another job's process killed. So unless the board is rebooted first, **the four GPU entries (cuRobo v0.7 as released and patched, cuRobo V2, PyRoki) will not run in T4 and T5**, and the tables will cover the 19 CPU entries.
- **Order:** T5 runs first, T4 second. T5's results do not depend on timing; T4's planning-time percentiles do, and T4 gets the machine after the controller work and the T3 report are out of the way.

### T4 and T5 amendment 2 (2026-11-24 11:59, logged before the runs restart)

- **The first start ran almost nothing.** With 1.1 to 1.4 GB of memory available, the 1.2 GB threshold of amendment 1 skipped every planner after the first two baselines; both runs "ended" within two minutes (11:55 to 11:57). What they wrote was deleted; nothing of it is used.
- **Thresholds now follow what each planner was measured to need in R9** (the rise in board memory while it ran) plus about 0.4 GB: 0.5 GB for most CPU planners (they took under 0.1 GB), 1.1 GB for VAMP FCIT* (0.6 GB), 1.2 GB for the two CHOMP entries (0.7 to 0.8 GB), 2.5 GB for the GPU entries (1.1 to 2.0 GB). A planner skipped for memory or a busy GPU is tried once more at the end of the run.
- **Expected:** the GPU entries are skipped unless the board's memory comes back; VAMP FCIT* and CHOMP may be.
- **To note with T4's times:** the run takes place with the board's swap full and little memory free, which can add stalls that have nothing to do with the planners.

### T3 amendment 3 (2026-11-24 12:01): the in-program mode was not run; a memory fault on the board caused by this track

- **Found at 11:48,** four minutes into the in-program run: 1.3 GB of the board's 15.6 GB of memory available and its 8 GB of compressed swap full. Nothing visible was holding it.
- **Cause, reproduced in miniature:** on this kernel (5.15.148-tegra), when a program for another processor (amd64, run through QEMU by the kernel's binfmt_misc) is executed from an overlay filesystem, the overlay stays pinned in the kernel after the program and its container are gone, and with it whatever is underneath. Under the simulator's controller that was the 1.5 GB in-memory image store, once per controller start: ten starts by then, about 14 GB. Test: a container with 20 MB on a tmpfs, an overlay on it, one amd64 `busybox sleep 2` run from the overlay, container removed: the 20 MB stay (`Shmem` in /proc/meminfo). The same with an arm64 program, or with the amd64 program run straight from the tmpfs: they are freed. `.scratch/leak_inner.sh` is the test.
- **It cannot be undone from here.** No mount, process or file handle refers to the pinned memory; a reboot frees it. Rebooting a shared board is not mine to do.
- **Consequences:** the simulator is not started again in this job. The in-program mode of amendment 1 was stopped after 4 minutes and is **not run**; its question (is the lag the client's or the controller's) is answered only as far as the streamed data can (below). T4 and T5 run without the GPU planners (their amendment 1 and 2).
- **Also for whoever runs emulated containers on this board:** the same pin presumably happens to overlays on disk, where it costs little; it is the in-memory store that made it expensive. `scripts/ursim_controller.sh` now says so at its top.
- **Added after seeing the results:** the table that splits the trajectories by the plan's own peak joint speed (at 2.8 rad/s; the benchmark holds this robot to 3.14). The split was chosen from the data, not registered.

### T3 result (third attempt, streamed mode, 2026-11-24 11:16 to 11:46)

- **Conditions:** controller version 10.255 under emulation, controller cycle 2 ms in its own time in every recording (three recordings have one or two gaps of 16 to 24 ms); one controller restart, before the first TrajOpt trajectory, after the controller began to stop every move (as in the first two attempts, after the STOMP trajectories). All 66 trajectories were sent. The simulated arm followed the commanded stream exactly (largest difference 0), so everything below is about what the controller commands. The controller's tool position and the benchmark's model agreed to rounding at every start.
- **Plans that stay below 2.8 rad/s (43 trajectories):** the controller commands them as planned, 30 ms later: lag 30 ms on every one (the look-ahead of `servoj`), 42 of 43 within 1.1 mm of the planned path at the tool (the one exception peaks at 2.80 rad/s), start latency 10 to 21 ms, 32 to 79 ms added at the end. That is every trajectory of TrajOpt, PyRoki, STOMP and all five Cartesian entries.
- **Plans that reach 2.8 rad/s or more (23 trajectories: VAMP, OMPL, cuRobo v0.7, cuRobo V2, three of CHOMP's):** 4 of 23 stay within 1.5 mm of their path. The others leave it by 90 mm in the median and by up to 1.15 m *(correction of 2026-11-25: 90 mm is the median over all 23; over the 19 that leave the path it is 217 mm)*, the lag grows to between 40 and 200 ms, and 8 of the 10 cuRobo trajectories had not reached their end one second after the plan was over. The commanded stream reached 3.34 rad/s, above the 3.14 the plans were held to.
- **Is that the controller or the client?** The numbers were the same to the millimetre in all three attempts (VAMP's third trajectory: 219.24 mm each time) and the affected recordings have no gaps in the controller's cycles, so it is not random lateness of the client. The run that would have settled it could not be made (amendment 3). **Inferred, not shown:** a plan that sits on the joint speed limit leaves no room for the servo filter, the commanded speed overshoots the limit, and the controller's own limiting takes over. A real controller with PolyScope's safety configuration may behave differently.
- **Protective stops:** two STOMP trajectories were stopped by the controller 2.1 and 2.4 s into plans of 13.5 and 15.5 s (code C403A0, meaning not found). After them the controller stopped every further move until it was restarted.
- **The controller's own torque warning** ("target torque level exceeds limit") appeared on 3 of the 66 trajectories, all in the fast group, up to 1.28 times the limit. Its target torques at rest match the torque track's model to 0.1 N m.
- **Output:** `results/tracks/controller.json`, recordings in `runs/controller/stream/`, the controller's log in `runs/controller/controller_stream.log`.

### T5 amendment 3 (2026-11-24 12:20, logged before the run goes on)

- **Stopped by hand at 12:20** while VAMP FCIT* was planning the UR5 set: its process grew to 1.1 GB, not the 0.6 GB measured in R9, and the board's available memory fell to 230 MB. Nothing was killed by the system. The six entries measured before it (straight line, PTP, LIN, VAMP RRT-Connect, VAMP PRM on all three sets; VAMP FCIT* on the Panda set) are kept.
- **Change:** VAMP FCIT* now needs 1.7 GB available to start and the CHOMP entries 1.3 GB, so with the board as it is VAMP FCIT* will be skipped on the remaining sets and CHOMP may be. The run resumes with the next entry; entries already measured are not run again. The same thresholds apply to T4.

### T4 result (2026-11-24 13:53 to 14:47, after T5; 16 of the 23 entries)

- **Conditions:** load average between 1.1 and 1.8; one planner at a time; the board had 0.9 to 1.2 GB of memory available and a full swap throughout (T3 amendment 3), which may have added stalls. No crash; the memory watchdog never had to act.
- **Not run, for memory** (T4 and T5 amendments 1 to 3): VAMP FCIT*, CHOMP (both entries), PyRoki, cuRobo v0.7 (both entries), cuRobo V2. Their rows are empty. `planner-bench track cycle --planners vamp-fcit,chomp,chomp-det,pyroki,curobo,curobo-patched,curobo-v2` runs them once the board has its memory back; entries already measured are kept.
- **Cycles completed (of 18):** OMPL RRT-Connect 18 (both edge-check settings), VAMP RRT-Connect and VAMP PRM 16, OMPL PRM 15, VAMP RRT*, OMPL KPIECE and OMPL BIT* 14, VAMP AORRTC 13, OMPL RRT* 10, TrajOpt with the example settings 7, STOMP 4, the straight line, PTP and TrajOpt with defaults 2, LIN 0. One failed leg loses the cycle: VAMP RRT-Connect solved 87 of 90 legs.
- **Cycle time** (median over each planner's own completed cycles): 10 to 14 s for the sampling planners, almost all of it motion. Planning is 0.3% of the cycle for VAMP RRT-Connect, 1.5% for OMPL RRT-Connect, 28% and 36% for OMPL BIT* and RRT* (which plan for their full second on every leg) and 16% for TrajOpt with the example settings.
- **Tail of the planning time** (median / 95th / 99th percentile over 180 answers): VAMP RRT-Connect 6.7 / 10.9 / 15.2 ms; OMPL RRT-Connect 32 ms / 0.69 s / 1.9 s (0.10 / 2.4 / 6.7 s with the fine edge check); VAMP PRM 6.3 ms / 6.5 s / 6.6 s (the legs it fails run to its iteration cap); OMPL PRM and KPIECE 44 and 82 ms at the median and 25 s / 30 s at the 95th and 99th percentile (failed legs use the whole budget); STOMP 0.22 / 10 / 10 s.
- **Determinism:** 15 of the 16 entries returned the same trajectory, bit for bit, on every leg they returned twice. OMPL PRM did on 80 of 85; the other 5 differ by up to 6.9 rad between the two passes, and one leg was solved in one pass and not the other.

### T5 result (2026-11-24 12:00 to 13:53, before T4; 16 of the 23 entries, and VAMP FCIT* on the Panda set only)

- **Conditions:** one planner at a time, load average 1.1 to 1.5, about 1.1 GB of memory available and a full swap. Stopped once by hand and resumed (amendment 3). Three starts in all; only the measurements of the last two are used (the first ran nothing).
- **Not run, for memory:** CHOMP (both entries), PyRoki, cuRobo v0.7 (both entries), cuRobo V2, and VAMP FCIT* on two of the three sets. `planner-bench track scene-error --planners vamp-fcit,chomp,chomp-det,pyroki,curobo,curobo-patched,curobo-v2` runs them once the board has its memory back.
- **Problems that nobody can solve** because a start or goal lies inside a shifted obstacle: none at 2 and 5 mm, 1 of 35 at 10 mm, 8 of 35 at 20 mm.
- **Collision with the true scene rises with the error for every planner that plans around obstacles.** VAMP RRT-Connect: 2 of 30 solved runs at 2 mm, 5 of 32 at 5 mm, 13 of 33 at 10 mm, 9 of 23 at 20 mm. OMPL RRT-Connect: 6 of 32, 11 of 34, 15 of 34, 11 of 26. Deepest penetration 18 mm.
- **A planner that keeps a margin is protected up to about that margin.** TrajOpt with the example settings (5 mm cost margin; closest approach 4.8 mm in the median without error): 0 of 22 at 2 mm, 1 of 17 at 5 mm, then 7 of 20 at 10 mm. The planners that touch obstacles (closest approach 1 to 2 mm in the median) already collide in 7% to 24% of runs at 2 mm.
- **The expectation written down beforehand was wrong by a factor of two or more.** A planner does not collide as often as its error-free runs come closer than the error size: VAMP RRT-Connect comes closer than 2 mm in 17 of 35 error-free runs and collides in 2 of 30 at a 2 mm error; closer than 10 mm in 30 of 35 and collides in 13 of 33. The same holds for every entry with at least ten solved runs, except OMPL RRT* at 5 mm, where the two shares are equal. Inferred reasons, not tested: an obstacle shifted in a random direction moves towards the robot by only part of the shift, and often away from it; and the planner plans again around the shifted obstacle.
- **The baselines and TrajOpt with defaults** solve only the 3 queries without an obstacle in the way and never collide.

### T4 and T5 completion (2026-11-24 15:51, logged before running)

- **Board:** rebooted (up 1 minute at 15:50); 13.6 GB of memory available, 30 MB of shared memory held, swap empty; GPU 0% over 20 s; load average 1.06 and falling (boot). 10.9 GB of disk free. The controller simulator is not started in this job.
- **Run, as the T4 and T5 results say:** `planner-bench track cycle --planners vamp-fcit,chomp,chomp-det,pyroki,curobo,curobo-patched,curobo-v2`, then the same with `scene-error`. One at a time, the cycle track first (it is the one that measures time). Entries already measured are kept and not run again. Nothing else in either plan changes.
- **To note:** the 16 entries measured earlier ran with about 1 GB of memory available and a full swap; these 7 run on a board with its memory back. The tables say which is which.

### T4 and T5 completion result (2026-11-24: T4 15:51 to 17:41, T5 17:42 to 20:06)

- **All seven entries ran on both tracks; nothing was skipped.** The tracks now cover all 23 entries. Conditions: load average 0.3 to 1.4 at the points logged, at least 11 GB of memory available throughout, GPU idle before every GPU entry, no crash. One run at a time. Between the two runs (17:41 to 17:42) this job's unit tests ran for 35 s; nothing else of this job ran on the board during either run except edits to files.
- **Mixed conditions, to keep in mind:** the 16 entries measured earlier ran with about 1 GB of memory available and a full swap; these 7 on a board with its memory back. Planning-time percentiles of the two groups are not from the same board state.
- **Whole cycles (T4), of 18:** cuRobo V2 17, VAMP FCIT\* 17, cuRobo v0.7 patched 10, cuRobo v0.7 as released 9, CHOMP without stochastic descent 4, CHOMP 2, PyRoki 2. Legs solved of 90: cuRobo V2 88, VAMP FCIT\* 89, cuRobo v0.7 76 (patched 78), CHOMP without stochastic descent 54, PyRoki 38, CHOMP 36.
- **Cycle time and planning share** (median over completed cycles): cuRobo v0.7 8.9 s with 10% of it planning, cuRobo V2 13.4 s with 21%, VAMP FCIT\* 10.6 s with 1.6%, PyRoki 31.8 s with 21%.
- **Tail of the planning time** (median / 95th / 99th percentile over 180 answers): cuRobo v0.7 0.18 / 4.1 / 5.7 s; cuRobo V2 0.60 / 2.1 / 13 s; VAMP FCIT\* 32 ms / 0.21 / 6.5 s; CHOMP 3.0 / 12.8 / 13.1 s; PyRoki 10 / 32 / 41 s (it overruns the 30 s budget).
- **Determinism:** cuRobo V2, VAMP FCIT\* and both CHOMP entries return the same trajectory bit for bit on every leg returned twice. cuRobo v0.7 does on 27 of 76 legs (patched: 38 of 76) and PyRoki on 6 of 44. So 19 of the 23 entries are bit-for-bit repeatable across two fresh processes, OMPL PRM, cuRobo v0.7 (both builds) and PyRoki are not.
- **Scene-error sweep (T5), collisions with the true scene among runs solved in the shifted scene, at 2 / 5 / 10 / 20 mm:** cuRobo v0.7 0 of 22, 0 of 22, 1 of 21, 5 of 21 (it keeps 11 mm clear in the median without error); cuRobo V2 4 of 25, 9 of 23, 12 of 22, 12 of 19 (2.2 mm clear without error); VAMP FCIT\* 3 of 32, 4 of 31, 3 of 32, 6 of 26; CHOMP without stochastic descent 0, 0, 0 and 1 of 15 (17.6 mm clear); CHOMP 0 of at most 4; PyRoki 1 of 4, 0 of 3, 1 of 4, 2 of 4.
- **The pattern of the first 16 entries holds:** an entry that keeps a margin is protected up to about that margin (cuRobo v0.7, CHOMP), one that passes close to obstacles is not (cuRobo V2, the sampling planners), and every entry collides less often than its closest-approach distances alone would suggest.
- **Output:** `results/tracks/cycle.json`, `results/tracks/scene_error.json`, the two track sections of `docs/results.md`, `docs/figs/fig_cycle.png`, `docs/figs/fig_scene_error.png`.

## D3: cuRobo v0.7's output interpolation and the positions-only re-check (planned 2026-11-24 20:14; logged before running)

Item 1b of the review of 2026-11-24. The results say that cuRobo v0.7's 1 ms positions imply many times the acceleration limit on every run. That rests on two choices of this benchmark, and neither was varied:

- **The adapter never set cuRobo's interpolation type.** cuRobo optimises a few dozen knots and interpolates them to the 1 ms output. `MotionGenConfig.load_from_robot_config(interpolation_type=...)` lists five values (`curobo.util.trajectory.InterpolateType`): `linear_cuda` (its default, so what every cuRobo v0.7 result so far used), `linear`, `cubic`, `quintic`, `kunz_stilman_optimal`.
- **The re-check differences positions over a 4 ms window** for acceleration (`metrics._fd` with a stride of 2 samples: q(t−2 ms) − 2 q(t) + q(t+2 ms), over (2 ms)²), 2 ms for velocity and 8 ms for jerk. A velocity step between two samples reads as a larger acceleration the shorter the window.

**Smoke test before this entry** (the first two problems of `ur5e_pillars`, once per option, to see that each runs; no count was taken from it):
- `quintic` does not run: cuRobo v0.7.7's interpolation function raises "Unknown interpolation type" for it, although `InterpolateType` lists it.
- `linear` and `cubic` run on the CPU through SciPy and fill in positions only: the velocity and acceleration of the plan cuRobo returns are all zero. Passing those zeros to the gate as the planner's own derivatives would let any trajectory through its limit checks. The adapter now passes no derivatives when cuRobo supplies none, and the gate then differences the positions over 1 ms, as it does for any planner without derivatives.
- `linear_cuda` fills in positions, velocity and acceleration, as before; nothing changes for the benchmark's cuRobo v0.7 entries.

**Run.**
- Stock cuRobo v0.7.7 (the `curobo` entry: the release, not the patched build), every other option as in R9, on the same 230 problems (subsample `r9` of the five full sets), one run per query, once per interpolation option that runs: `linear_cuda` (run again, to compare like with like and with R9), `linear`, `cubic`.
- Not run: `quintic` (above), and `kunz_stilman_optimal`, which needs the `trajectory_smoothing` package; it is not in cuRobo's environment on this board, and installing into that environment is outside what this job may change. Both are reported as not available here.
- The adapter gets one new option, `interpolation_type`, and records per run the spacing of cuRobo's optimised knots (`optimized_dt`) and whether cuRobo supplied derivatives. Entries: `benchmark/diagnostics/curobo_interpolation.yaml`.
- GPU checked idle before each; one at a time; load average logged. Trajectories are kept (`runs/d3/`, about 50 MB per option, expected).

**Measured for each option,** on every trajectory cuRobo returns, exactly as returned (not slowed down): the positions-only re-check as registered (acceleration over 4 ms), and the peak acceleration ÷ limit implied by the positions at windows of 2, 4, 10, 20, 50 and 100 ms. Tables and the figure show 4 ms (the registered window), 20 ms and 100 ms; the other three are in the result file. The knot spacing is reported beside them, because a window longer than the knot spacing averages a step away and a window shorter than it does not. The gate's verdict is reported too (as returned, and after its uniform slow-down), by the same code as every other result.

**How it will be worded, fixed now.**
- If, at the registered 4 ms window, at least 95% of the trajectories an option returns fail the re-check on acceleration, that option "fails"; if at most 5% do, it "passes"; in between, the share is given. (The population is every returned trajectory, not only those the gate passes: with `linear` and `cubic` the gate's verdict depends on differencing noise, and the question here is what the positions imply.)
- All options that run fail: the statement stays for cuRobo v0.7's output as a whole, with the options named. Some pass: the statement becomes a property of the named options that fail (the default among them or not, as the data says), and the docs name an option that passes.
- Whatever the outcome, the size of the implied acceleration is stated together with its window, at all three windows, and "many times the limit" is not used without one.
- Solved counts per option are reported: an interpolation that changes what the gate passes is part of the answer.

**Output:** `results/diagnostics/curobo_interpolation.json` (written by `scripts/curobo_interpolation.py` from the runs), a table in `docs/results.md`, `docs/figs/fig_recheck.png` redrawn from it.

## G1: one penetration rule for every planner (planned 2026-11-24 20:14; logged before anything was computed)

Item 2 of the review of 2026-11-24. The gate rejects a trajectory if any robot sphere is inside an obstacle at any 1 ms sample, by any amount. Every rejection of the VAMP and OMPL RRT-Connect entries in R9 is such a penetration of under 1 mm, while `docs/planners.md` describes a 0.1 mm penetration of TrajOpt's own states as that solver's tolerance. One rule, the same for every planner:

- **Depth is reported for every run that returned a trajectory:** the deepest any robot sphere is inside an obstacle at any 1 ms sample (`penetration_m`), and the deepest overlap of any sphere pair checked for self-collision (`self_penetration_m`). 0 when there is none.
- **Two verdicts for every run.** *Zero tolerance*: as until now. *Stated tolerance*: a penetration, of an obstacle or of a sphere pair, of at most **0.1 mm** does not fail the trajectory. Everything else in the gate is unchanged (limits, joint range, start, goal, rest), and so is the slow-down: a trajectory whose only remaining failures are velocity, acceleration or jerk is played slower and checked again, under either verdict.
- **Why 0.1 mm.** It is the pose repeatability of the least repeatable arm in the benchmark (manufacturers' figures after ISO 9283, typed in: Panda ±0.1 mm, UR5 ±0.1 mm, UR5e ±0.03 mm). A commanded penetration smaller than what the arm repeats to cannot be told from contact on the robot. It is not taken from the sphere models, which overshoot the links by millimetres (that would wave through real grazes), nor from any planner's settings; that TrajOpt's constraint tolerance is about the same size is a coincidence, noted.
- **What was known when the value was chosen.** R9's result note: VAMP RRT-Connect's 19 rejections have a median depth of 0.1 mm and a largest of 0.8 mm; the review gives medians of 0.09 mm (VAMP) and 0.03 mm (OMPL). So about half of VAMP's rejections and more of OMPL's are expected to pass at the tolerance. No count at any tolerance had been computed when this was written, and the value is not adjusted afterwards.
- **Which number goes where.** Figures show the stated-tolerance count and say so. Tables show both counts side by side. Every other measure (time, length, clearance, the re-check, best known length) is taken over the runs solved at the stated tolerance. A table gives, per planner, the depth of every rejected run that touched something: how many, the median and the largest depth, and how many are within 0.1 mm and within 1 mm.
- **Computed from the stored trajectories of R9 and of the two examples; nothing is planned again.** The gate is applied again to all of them; the slower path measures are taken from the existing measurement wherever the executed trajectory is the same, and measured afresh for the runs that the tolerance now lets through a slow-down.
- **Check before any table is made:** the zero-tolerance counts must reproduce R9's counts exactly, entry by entry and set by set. If they do not, that is a bug and it is fixed before anything is reported.
- **The tracks** keep the verdict they were registered with. Torque (T1) and the controller track (T3) used runs that passed at zero tolerance. The whole-cycle and scene-error tracks (T4, T5) deleted their trajectories after measuring and kept the obstacle depth but not the sphere-pair depth, so they stay at zero tolerance and their tables say so.
- **Output:** `results/*.json` (new fields `solved_r1_zero`, `solved_r2_zero`, `penetration_m`, `self_penetration_m`; `solved_r1` and `solved_r2` are from now on the stated-tolerance verdicts, which the file's `gate` block says), `docs/results.md`, the figures.

### G1 result (2026-11-24 21:45 to 22:31; no planner run)

- **Check passed:** at zero tolerance the re-gated results give exactly R9's counts, as returned and after slow-down, for all 23 entries on all five sets and on both examples (0 mismatches of 161).
- **Solved runs over the five sets, zero tolerance → 0.1 mm:** VAMP RRT-Connect 441 → 451 of 460; VAMP PRM 391 → 396; VAMP FCIT\* 440 → 445; VAMP AORRTC 401 → 413; VAMP RRT\* 443 → 449; OMPL RRT-Connect 445 → 454, with the fine edge check 458 → 460; OMPL PRM 421 → 425; OMPL KPIECE 373 → 378; OMPL RRT\* 216 → 219; OMPL BIT\* 362 → 369; STOMP 211 → 215; PyRoki 62 → 69 of 230; CHOMP with stochastic descent off 159 → 160 of 230. Unchanged: CHOMP 124, both TrajOpt entries (54 and 151), the three cuRobo entries (165, 166, 184), the baselines.
- **Depths of the rejected runs that touch something** (median; how many within 0.1 mm; within 1 mm): VAMP RRT-Connect 19 runs, 0.09 mm, 10, 19. OMPL RRT-Connect 15 runs, 0.03 mm, 9, 14. VAMP AORRTC 56 runs, 0.33 mm, 12, 48. OMPL BIT\* 22 runs, 0.16 mm, 7, 17. STOMP 42 runs, 1.5 mm, 4, 16. PyRoki 24 runs, 0.25 mm, 7, 17. TrajOpt with defaults 151 runs, 46 mm, 0, 1; with the example settings 5 runs, 3.3 mm, none. No cuRobo trajectory touches anything.
- **What it changes:** about half of the sampling planners' rejections were grazes within the arms' repeatability, and they are now counted as solved in the figures; the rest are still rejections. The order of the entries by solved share does not change. TrajOpt's own 0.1 mm tolerance never mattered to its count: none of its rejections is that shallow.
- **Output:** `results/*.json` (seven files, re-gated; they also no longer carry machine paths), `docs/results.md`, figures.

## R10: five repeats per query on the same 230 problems (planned 2026-11-24 21:55; logged before running)

Items 3 and 4 of the review of 2026-11-24. R9's numbers rest on one or two runs per query, its first twelve CPU entries on the Panda set were timed while figures were being drawn on the board (R9 result, deviation), and its spread measures rest on pairs.

- **Problems:** the same 230 (subsample `r9` of the five full sets, unchanged).
- **Planners and settings:** all 23 entries of `benchmark/planners.yaml`, every option as in R9. Only the number of runs per query changes.
- **Runs per query: 5 for every CPU entry, 3 for every GPU entry.**
  - The review asks for five for every entry whose output varies, if that fits in about 20 hours of board time. Estimated from R9's log (planning time scaled by the number of runs, plus measuring): the 13 seeded CPU entries about 9 hours, the 6 other CPU entries about 2 hours, measuring about 2 hours, the four GPU entries about 9 hours at five runs or about 6 at three (PyRoki alone is 86 minutes per run of the 230 problems). Five everywhere is about 23 hours; five on the CPU and three on the GPU is about 19. So, as the review allows: **five on the CPU, three on the GPU.** The estimate is inferred from R9's rates, not measured.
  - The six CPU entries that do not use the seed (straight line, PTP, LIN, CHOMP with stochastic descent off, both TrajOpt entries) are run five times as well: their time spread needs five repeats like everyone's, and it re-times them on an idle board (next point). Their repeats return the same trajectory, which the intervals below account for.
  - The GPU entries (cuRobo v0.7 as released and patched, cuRobo V2, PyRoki) do not take a seed, but their output varies from run to run (R5: PyRoki; T2: cuRobo), so three runs measure something. With three, their spread cells stay empty (rule below).
- **This replaces R9's results for every entry** in `results/<set>.json` of the five full sets; R9's stay in git history and its trajectories stay on the disk. It also is the re-timing asked for in item 4e: the first twelve CPU entries on the Panda set are timed again here with the board otherwise idle.
- **Conditions** (`scripts/run_r10.sh`, log `runs/logs/R10.log`): one planner timed at a time; load average, free disk and available memory logged before and after each; GPU idle for 60 s before each GPU entry (waits up to 6 hours, never interrupts anyone, then skips and says so); stops under 9 GB of free disk; a worker that crashes without output is run once more. No figure is drawn and no test is run while a planner is being timed: the script can be told to wait between two planners (a file `runs/r10/PAUSE`), every such wait is in the log, and other work of this job happens only then or while it measures.
- **Disk: trajectories are measured and deleted.** Five runs would need about 10 GB; 12 GB are free and 8 GB must stay free. Each planner's trajectories are measured as soon as it has finished on a set (six at once; nothing is being timed then) and deleted, **except those of every tenth problem of the subsample, in the set's order (problems 1, 11, 21, …: 7 + 7 + 3 + 3 + 3 = 23 of the 230, all runs of every entry)**, which are kept in `runs/r10/`. The measures of the deleted ones cannot be taken again; what is measured is therefore fixed here:
  - the gate at both tolerances (G1) and every measure of `metrics.py` as of this commit, including the positions-only re-check at 4 ms and the implied acceleration at 2, 4, 10, 20, 50 and 100 ms (D3);
  - per run, where the planner's own work ends and the harness's begins (item 4a): `t_plan_s` is the time from receiving the query to the planner's own output (its path, or its timed trajectory for the planners that time their own), and the rest of the time to trajectory is the harness turning that output into 1 kHz samples (Ruckig or a spline, sampled in Python), plus the rescaling when the gate slows a trajectory down. The three GPU adapters did not record `t_plan_s` until now; they do from this run on. Nothing else in any adapter changes.
- **Statistics, fixed before the run** (`src/planner_bench/stats.py`, with known-answer tests):
  - **Solved share:** k of n runs with a 95% Wilson interval on runs. Runs of one problem are not independent (a planner that fails a problem on one seed tends to fail it on the others; an entry that ignores the seed repeats itself exactly), so a second interval is computed by resampling problems (percentile bootstrap, 2,000 resamples, fixed seed). Tables give both. **The figure draws, and the ring rule uses, the wider of the two.**
  - **Medians** (times, path length, closest approach, duration): percentile bootstrap over problems, the same way.
  - **The ring** around the best value of a column: drawn only if the best entry's interval and the runner-up's do not overlap, among entries that solve at least half their runs (as before). No ring otherwise. For the time-spread column, entries that always run to a fixed time or iteration count (OMPL RRT* and BIT* at 1 s; VAMP FCIT*, AORRTC and RRT* at 10,000 iterations) are never ringed: their spread is small because they run out their clock.
  - **Spread measures** (time spread, path spread) are given only for entries with five runs per query, over the queries solved on all five; otherwise the cell is empty.
- **Best known lengths** are per results file, over the runs of this run solved at the stated tolerance.
- **The two six-query examples are not run again.**
- **Output:** `results/<set>.json` for the five sets; `docs/results.md`; figures.
- **Frozen code.** The run uses a copy of the code at the commit that registers this plan (a git worktree), so that work on the repository during the run cannot change what is run. The machine paths, the Python environment and the output directory are the repository's.
- **Not changed by this run:** the five tracks (T1 to T5) and the diagnostic D3 keep the R9 or own runs they were registered with; their tables say which run they rest on.
- **If the run cannot finish** (a planner skipped for a busy GPU, the disk floor, a crash twice): what did not run is listed in the result, R9's numbers are not mixed in for it, and the figures leave that entry out on that set.

## D4: what the Python call per collision check costs the OMPL entries (planned 2026-11-24 21:55; logged before running)

Item 4b of the review of 2026-11-24. The benchmark's OMPL entries drive OMPL through its Python bindings, and every state OMPL wants checked is a call from C++ into Python and from there into VAMP's compiled checker. The review asks either to move the checker to compiled code or to measure the overhead. A compiled driver can be built with what is installed (`scripts/ompl_driver`, `scripts/build_ompl_driver.sh`: the OMPL C++ library of the ROS install with VAMP's checker called directly), but that library is OMPL 1.6 and the bindings the entries use are OMPL 2.0.1 (`pip`), so replacing the entries with it would change the planner version as well as the call path. So the entries stay as they are, and the overhead is measured:

- **What is compared:** OMPL RRT-Connect with OMPL's defaults, motions checked every 0.02 rad, followed by `simplifySolution()`, on the 230 problems of subsample `r9`, five runs per problem, (a) through the benchmark's own adapter and (b) through the compiled driver. Same checker (VAMP's module for the same spheres), same resolution, same span timed (from receiving the query, building the collision environment included, to the simplified path). One process at a time, board otherwise idle, load average recorded. `scripts/ompl_overhead.py`.
- **Reported:** median planning time of each with a 95% interval (bootstrap over problems), the time per collision check of each (total planning time ÷ total checks) and the two ratios, over all sets and per set; solved counts of both.
- **How it will be worded, fixed now.** The figure caption and `docs/planners.md` say that OMPL's times are an upper bound for OMPL with this checker, and give the ratio of the median planning times as "about N times" with its range over the five sets. The ratio is measured for RRT-Connect only; for the other OMPL entries it is stated as inferred, not measured (their time is also mostly collision checks, but the share differs). The version difference is stated beside the number: part of the ratio may be the library version, not the call.
- **If the compiled driver solves markedly fewer or more problems than the adapter** (more than 5 points of solved share apart), the two are not doing the same work and the ratio is reported with that caveat, or not at all if the cause is found to be a difference in set-up.
- **Not an entry:** the driver's paths are not timed to a trajectory, gated or measured, and it appears in no figure or results table.
- **Output:** `results/diagnostics/ompl_overhead.json`; one sentence in `docs/planners.md`, the README's read-with-care line and the gallery.

## S1: UR5e sphere models from Universal Robots' meshes, and how many gate verdicts they change (planned 2026-11-24 21:55; logged before running)

Item 8 of the review of 2026-11-24 (licence). The three UR5e problem sets (`ur5e_pillars`, `rail_pillars`, `rail_free`) carry a sphere model derived from cuRobo's robot configs, which are under NVIDIA's non-commercial licence.

- **Replacement:** `scripts/make_ur5e_set_spheres.py` fits spheres to the UR5e collision meshes of Universal Robots' `ur_description` (BSD-3-Clause) with `scripts/spherize_urdf.py`, margin 0.03 m, seed 0, the same method and margin as the UR5e example's model. Fit error is reported per link: how far the spheres reach past the mesh (median and largest) and the largest uncovered part of the mesh. Made before this entry, to see that the script runs: 40 spheres, reaching at most 33.5 mm past the mesh, nothing uncovered. No trajectory had been checked against it when this was written.
- **Test:** every stored trajectory of R9 on the three sets (all 23 entries) goes through the gate twice, once per sphere model, at the stated 0.1 mm tolerance (`scripts/regate_spheres.py`). Nothing is planned again. Also counted: problems whose start or goal collides on the new model.
- **Rule, as the review states it:** if fewer than 1% of the verdicts change, the sets switch to the new model, the cuRobo-derived files and the NOTICE entry are removed, and R10 runs on the new model. If 1% or more change, both models stay in the repository, the results stay on the model they were planned with, and the decision is left to the owner in `docs/dev/STATUS.md`.
- **What a change of verdict means here:** the trajectories were planned against the old model, so it measures how different the two models are along paths planners take, not how planners would do on the new one.
- **Expected** (inferred, before the test): more than 1%. The cuRobo-derived spheres hug the links; a 0.03 m margin does not, and the sampling planners pass obstacles at millimetres.
- **Output:** `results/diagnostics/ur5e_spheres_fit.json`, `results/diagnostics/ur5e_spheres.json`.
- **Order, to be exact:** this plan was written at 21:55; its computation (no planning, the gate on stored trajectories) was started at 22:31, and the plan was committed at 22:32 while it ran, before any of its output had been looked at.

### D4 result (2026-11-24, about 22:40 to 22:46; ran before R10 started)

- **Conditions:** one process at a time, nothing else of this job running; load average 0.47 at the start and 0.9 to 1.0 after each set. Both sides solved every run they were given (1,150 of 1,150 each), so the two are doing the same work and the ratio is reported without the caveat registered for a gap.
- **Median planning time, all 230 problems × 5 runs:** 41.4 ms through the benchmark's Python adapter, 12.3 ms through the compiled driver: **about 3.4 times**. Per set: Panda 3.1, UR5 2.7, UR5e on a rail with pillars 5.8, on a rail without obstacles 6.0, UR5e with pillars 6.0. The ratio is largest where the problems are easy (a few milliseconds compiled), where a fixed per-query cost of the Python side (building the environment, the call into OMPL) would weigh most (inferred, not tested).
- **Per collision check** (planning time ÷ checks): 7.5 µs against 2.7 µs, about 2.7 times (2.4 to 6.0 over the sets).
- **As registered,** the docs say OMPL's times are an upper bound for OMPL with this checker, give "about 3.4 times (2.7 to 6.0 over the five sets)", say that it is measured for RRT-Connect and inferred for the other OMPL entries, and that the driver links OMPL 1.6 while the bindings are 2.0.1, so part of the ratio may be the version.
- **Output:** `results/diagnostics/ompl_overhead.json`.

### S1 result (2026-11-24 22:31 to 22:35; no planner run)

- **Fit:** 40 spheres on the six moving UR5e links (27 in the cuRobo-derived model). They reach past Universal Robots' collision meshes by 13 to 21 mm in the median per link and at most 33.5 mm, and leave no part of a mesh uncovered (`results/diagnostics/ur5e_spheres_fit.json`).
- **Verdicts changed, at the stated 0.1 mm tolerance: 1,073 of 3,024 stored trajectories (35%)** on the three sets (ur5e_pillars 427 of 973, rail_pillars 541 of 985, rail_free 105 of 1,066); at zero tolerance 1,094. Every change is from pass to fail; none from fail to pass. The start or goal of 14 of the 90 problems collides on the new model (3, 8 and 3).
- **So, by the registered rule (1% or more): both models stay in the repository, the results stay on the cuRobo-derived model they were planned with, R10 runs on it, and the decision is left to the owner** (`docs/dev/STATUS.md`). The new model is fatter (a 30 mm margin over the mesh, where the cuRobo-derived spheres hug the links), so on it fewer of these problems are solvable at all and the sampling planners, which pass obstacles at millimetres, lose most. A model fitted with a smaller margin would change fewer verdicts; that would be a new plan, not this one.
- **Output:** `results/diagnostics/ur5e_spheres.json`, `scripts/make_ur5e_set_spheres.py`, `scripts/regate_spheres.py`, the six model files beside the old ones in `src/planner_bench/sets/`.

### R10 result (2026-11-24 22:47 to 2026-11-25 16:37, 17 h 50 min)

- **Completed as planned:** all 23 entries on all five sets, 115 planner-and-set runs, five runs per problem for the 19 CPU entries and three for the 4 GPU entries: 25,300 runs. No crash, no second attempt, no planner skipped; the GPU was idle before every GPU entry. Free disk stayed between 10.2 and 11.8 GB; the kept tenth (every tenth problem, all runs) takes 1.24 GB in `runs/r10/`.
- **Conditions:** one planner timed at a time. The 1-minute load average logged at the start of a planner was 0.43 to 5.05 and at its end 0.49 to 4.41; the high readings at a start are what the six-process measuring step just before leaves in the 1-minute average (the measuring step has ended when the next planner starts; the script does not wait for the average to decay). Three pauses, all logged (22:54 to 22:59, 23:26 to 23:31, 23:41 to 23:45 on 2026-11-24), between two planners: this job ran its tests and drew figures during the second and third, and nothing of this job ran on the board while a planner was being timed.
- **Deviation found after the run, not fixable for these runs:** the STOMP and TrajOpt adapters stopped their planning clock after the harness's spline through their positions, not before, so their "planning time" in R10 includes harness time and their "harness time" shows only the rescaling. The spline takes about 2 ms for TrajOpt's 11 positions and 5 ms for STOMP's 40 (measured afterwards on synthetic paths of those lengths, 30 each; median). CHOMP's adapter does it right. The two adapters are fixed for later runs; R10's numbers stay as measured, and `docs/planners.md` says so.
- **Solved, five sets together, at 0.1 mm (zero tolerance), with the wider 95% interval:** VAMP RRT-Connect 1,120 of 1,150 (1,101), 96 to 98%; OMPL RRT-Connect 1,134 (1,114), 98 to 99%, with the fine edge check 1,150 (1,148); VAMP FCIT\* 1,100; VAMP RRT\* 1,099; VAMP AORRTC 1,059; OMPL PRM 1,050; VAMP PRM 1,010; OMPL KPIECE 936; OMPL BIT\* 908; CHOMP, deterministic 800; TrajOpt, example settings 755; OMPL RRT\* 546; STOMP 538; CHOMP 310; TrajOpt, defaults 270 (the straight line's count, as in R9). GPU entries, of 690: cuRobo V2 552, cuRobo v0.7 486 (patched 488), PyRoki 218 (186 at zero tolerance). Every share is within a few points of R9's, and the order of the entries does not change.
- **Planning time against time to trajectory** (medians over solved runs): VAMP RRT-Connect 2.1 ms of 7.2 ms; VAMP PRM 2.2 of 8.5; OMPL RRT-Connect 41 of 46 ms; cuRobo v0.7 175 of 176 ms; cuRobo V2 682 of 684 ms. For VAMP's RRT-Connect and PRM most of the time to trajectory is the harness's Python time-parameterisation, not the planner.
- **Re-timing of the first twelve CPU entries on the Panda set (item 4e):** medians of time to trajectory move by −23% to +12% against R9 (OMPL PRM 463 → 358 ms, KPIECE 393 → 341 ms, VAMP AORRTC 54 → 61 ms; the rest within 10%). With five runs per problem in place of two, R9's busy board cannot be told apart from seed-to-seed variation; R10's numbers replace R9's.
- **The ring, by the registered rule:** in the main figure only VAMP RRT-Connect's time to trajectory is clear of the runner-up; in the cost figure only CHOMP, deterministic's time spread. Every other column has no ring.
- **Spreads** are given for the 19 CPU entries (five runs) and left empty for the 4 GPU entries (three runs).
- **Output:** `results/<set>.json` for the five sets (R9's are in git history), `docs/results.md`, the figures.

## T4b: the cycle track's 16 entries timed again on the idle board (planned 2026-11-25 20:34; logged before running)

Item 2 of the second review of 2026-11-25. In T4, 16 of the 23 entries were timed with about 1 GB of memory available and a full swap (T4 result), and the other 7 after the reboot with the board's memory back (T4 and T5 completion). The planning-time percentiles of the two groups are not from the same board state.

- **What runs:** `planner-bench track cycle` for the 16 entries timed before the reboot: straight line, PTP, LIN, VAMP RRT-Connect, PRM, AORRTC and RRT\*, OMPL RRT-Connect (both edge-check settings), PRM, KPIECE, RRT\* and BIT\*, STOMP, TrajOpt (both settings). The same 18 cycles and 90 legs, the same two passes in fresh processes, seed index 0, 30 s per leg, and the same options: the planners file has changed since T4 only in its runs per problem and its `about:` block, which the track does not read. The adapters of STOMP and TrajOpt now stop their planning clock before the harness's spline (R10 result); the cycle track uses the time until the planner answered, which includes the spline either way.
- **Not run again:** the 7 entries timed after the reboot (VAMP FCIT\*, both CHOMP entries, PyRoki, both cuRobo v0.7 builds, cuRobo V2). Their records are kept as they are.
- **Board, required before the start** (`scripts/run_t4b.sh` refuses to start otherwise): at least 10 GB of memory available, at most 256 MB of swap in use, the GPU idle. At 20:33: 11.4 GB available, 1 MB of swap in use, 29 MB of shared memory, GPU at 0% over 20 s, load average 0.54, 11 GB of disk free.
- **Conditions:** one planner at a time, as in T4; the track logs load, disk and memory before and after every planner (`runs/logs/T4.log`), and the script logs available memory, swap in use and load every minute (`runs/logs/T4b_board.log`). It stops under 8.5 GB of free disk. No figure is drawn and no test is run while it runs. It runs from a frozen copy of the code at the commit that registers this plan (a git worktree), as R10 did.
- **The earlier records are kept, not deleted:** the 16 entries' T4 records and pass outputs are moved to `runs/cycle/lowmem_2026-11-24/` before the run. The result compares, for each of the 16, the median and the 95th and 99th percentiles of planning time and the cycles completed, before and after, to show how much the board state mattered.
- **This replaces the 16 entries' rows** of `results/tracks/cycle.json`, the cycle table in `docs/results.md` and `docs/figs/fig_cycle.png`. T4's earlier numbers stay in git history and in the T4 result above.
- **If an entry starts with less than 10 GB available or more than 256 MB of swap in use** (the board log shows it), the result says so and that entry is run again once the board is back; if it cannot be, its row is marked.
- **Expected duration:** about an hour (the 16 entries took 54 minutes in T4).

### T4b result (2026-11-25 20:34 to 21:29, 55 min)

- **Conditions, as registered:** all 16 entries ran, nothing skipped, no crash. From the minute-by-minute board log: memory available never below 10.9 GB, swap in use 1 MB throughout, load average (one minute) at most 1.38. One planner at a time; nothing else of this work ran on the board but file edits. All 23 entries of the cycle track are now timed on a board with its memory back.
- **The board state of T4 barely mattered.** For the 16 entries, the median planning time moved by −6% to +2% (median ratio 1.00), the 95th and 99th percentiles by similar amounts, except OMPL PRM's 95th percentile (25.1 s → 27.3 s, a tail made of runs that use the whole 30 s budget). Cycles completed are the same for all 16, and legs solved are the same for 15.
- **OMPL PRM is the one entry whose output changed between runs, as expected of it:** 87 legs solved of 90 (85 in T4), and 71 of 86 legs returned twice are identical bit for bit (80 of 85 in T4). The other 15 entries returned the same trajectories bit for bit as in T4 on every leg.
- **Output:** `results/tracks/cycle.json`, the cycle table in `docs/results.md`, `docs/figs/fig_cycle.png`. T4's records for these 16 entries are kept in `runs/cycle/lowmem_2026-11-24/`; the comparison above is computed from them.

## S2: the new UR5e model against the stored trajectories, and the problems it rules out (planned 2026-11-26; logged before running)

Decision 1 (docs/decisions.md): the UR5e sphere models derived from cuRobo are replaced by one made from Universal
Robots' meshes with foam and Universal Robots' own self-collision pairs (plus one pair shown never to touch). Run S1
found that a covering model changes many verdicts; this measures the model actually adopted, before anything is
planned on it.

- **Verdicts** (`scripts/regate_spheres_s2.py`, output `results/diagnostics/ur5e_spheres_s2.json`): every stored
  trajectory of the three UR5e sets (R9's, all of them, in `runs/<set>/`, and R10's kept tenth in `runs/r10/<set>/`;
  every entry; nothing planned) is judged by the gate as of the commit before decision 2 (so that only the model
  changes), on three models: the replaced one (`old`), the new one (`new`), and the new spheres with Universal Robots'
  pairs only (`new_ur`, to show what the added pair does). Counted per set and per entry: verdicts that change at the
  stated tolerance, in which direction, and for each change from pass to fail whether the new model fails it on an
  obstacle, on self-collision or on both. As in S1, the trajectories were planned on the old model: this says how
  different the models are along the paths planners took, not how planners do on the new one.
- **Problems ruled out** (`scripts/make_r11_subset.py`): every problem of the three sets whose start or goal collides on
  the new model at zero tolerance (the rule `tests/test_sets.py` has always applied to every start and goal) is listed
  in the set's `problems.json` (`collide_on_model`, with the reason); the queries are not changed. Subsample **`r11`** is
  `r9`, in its order, without those problems; nothing is drawn anew. The UR5e runs that follow use `r11`. Expected,
  from the fits tried while choosing the model: tens of problems per set, more on `rail_pillars` (its floor is 4 cm
  below the mounting plane and its pick poses are near it).
- **The six-query UR5e example** is checked the same way; its queries are not changed. If a start or goal collides,
  that query stays in, fails for every planner, and the result says so.
- **Afterwards, for disk:** the stored trajectories this run reads (R9's in `runs/rail_pillars`, `runs/rail_free`,
  `runs/ur5e_pillars`, 1.4 GB; R10's kept tenth of the three sets in `runs/r10/`, 0.4 GB) and `runs/ur5e_cell` (0.26 GB,
  the example's runs up to R9) were planned on the replaced model and are not used by anything after S2; they are
  deleted, so that the UR5e runs keep 8 GB of disk free. R9's and R10's results files stay in git history.

## D5: cuRobo v0.7's QUINTIC output, tried once (planned 2026-11-26; logged before running)

Decision 2 (docs/decisions.md): try QUINTIC once and record what happens. `scripts/curobo_quintic.py` builds the
benchmark's cuRobo adapter (cuRobo v0.7 as released) with `interpolation_type: quintic` and plans the first query of
`ur5e_pillars` once, after the GPU has been idle for 60 s. Recorded: whether it raises, and where (type, message,
file and line), or what it returns. Output `results/diagnostics/curobo_quintic.json`. Expected from D3's smoke test:
"Unknown interpolation type" from `get_batch_interpolated_trajectory`. Whatever happens, QUINTIC is not added as an
entry in this round.

### S2 result (2026-11-26 13:01 to 13:09; no planner run)

- **Verdicts changed by the new model, at the stated tolerance: 874 of 3,891 stored trajectories (22%)**, every one from
  pass to fail: 730 on an obstacle only, 59 on self-collision only, 85 on both. Per set: `ur5e_pillars` 359 of 1,240,
  `rail_pillars` 515 of 1,269, `rail_free` 0 of 1,382 (S1's 30 mm model changed 105 there, all through
  self-collision). Per entry from 0 (LIN) to 81 (OMPL BIT\*) (`results/diagnostics/ur5e_spheres_s2.json`).
- **With Universal Robots' pairs alone** (`new_ur`, without the pair shown never to touch): 1,785 (46%), 970 of them on
  self-collision only, `rail_free` 382. Universal Robots' own test goal `pos1` self-collides there by 7.6 mm; with the
  added pair it is 86 mm clear. So the added pair removes most of the self-collision changes, as intended, and what
  is left is mostly the covering model being fatter than the one it replaces near obstacles.
- **Problems ruled out** (`collide_on_model`, zero tolerance): `rail_pillars` 40 of 103, all on an obstacle (the floor,
  4 cm below the mounting plane, near the pick poses); `ur5e_pillars` 1; `rail_free` 0; none in self-collision. In the
  subsample: 9 of `rail_pillars`' 30, none of the others. So **`r11` has 21 + 30 + 30 = 81 problems**. With Universal
  Robots' pairs alone the subsample would also have lost 12, 7 and 7 problems to self-collision. The example's six
  queries are all free. The cycle track's `rail_pillars` legs: 18 of 30 now less than 5 mm clear (14 colliding);
  `ur5e_pillars`' none (`below_clearance_on_model`).
- **Deviations:** the first start computed everything but failed writing its result file (a NumPy integer in the JSON);
  the second failed at once (worker processes sharing one temporary file). Both fixed in the script, which then ran
  as registered; nothing else changed.
- **Disk, as registered:** the trajectories S2 read on the replaced model are deleted after this result is written
  (below, R11).

### D5 result (2026-11-26 13:00; one query)

- cuRobo v0.7.7 with `interpolation_type: quintic` raises while the planner is being built, before any query:
  `ValueError: Unknown interpolation type`, from `get_batch_interpolated_trajectory` (`trajectory.py`, line 224), the
  same as D3's smoke test (`results/diagnostics/curobo_quintic.json`). QUINTIC stays out.

## R11: the UR5e sets and the UR5e example again, on the new model, the position rule and the new limits (planned 2026-11-26; logged before running)

Decisions 1 to 3 (docs/decisions.md) change every UR5e number: the sphere model (1), how the gate judges a trajectory
(2) and the acceleration limit (3). This plans the UR5e problems again with every entry, as R10 did.

- **Problems:** subsample `r11` of `rail_pillars`, `rail_free` and `ur5e_pillars` (R9's `r9` without the problems the new
  model rules out: 21 + 30 + 30 = 81 problems, S2), and the six queries of the UR5e example (`ur5e_cell`), which have
  no subsample.
- **Model:** the files of decision 1 for every planner: VAMP and the OMPL entries through VAMP modules regenerated from
  them (`scripts/make_vamp_modules.sh`, then `scripts/build_vamp.sh` into a new build directory named in `local/env.sh`,
  which also holds VAMP's own Panda and UR5 modules, unchanged; the old build is kept), the other entries through their
  adapters from the setup's URDF and SRDF. VAMP's modules were checked against the setup's model on 20 random
  configurations per set: largest sphere mismatch 0.0003 mm.
- **Limits:** 180°/s, 5 rad/s², 500 rad/s³ (the rail: 1 m/s, 5 m/s², 500 m/s³): `setup.yaml` of each set.
- **Gate:** positions only, central differences at 2 ms (decision 2); tolerances 1.01 (velocity), 1.05 (acceleration,
  jerk); penetration rule as G1.
- **Entries: all 24** of `benchmark/planners.yaml`: the 23 of R10 with their options unchanged, except that cuRobo v0.7
  as released (`curobo`) and the patched build now output CUBIC positions, plus `curobo-default` (cuRobo v0.7 as
  released with its default LINEAR_CUDA output, which `curobo` was in R10).
- **Runs per query and seeds as R10:** 5 for every CPU entry, 3 for every GPU entry, seed indices from 0; on the
  example too (it had 3 for some entries before).
- **Expected for cuRobo v0.7, written down now:** in D3 every trajectory cuRobo returned with CUBIC failed the gate on
  "not at rest" (its positions end moving: 0.14 rad/s at the last sample in the median of D3's stored trajectories,
  where the gate accepts 0.01). The rest condition is not a limit, so the slow-down does not apply to it, and the
  position rule does not change it. So the main cuRobo v0.7 row and the patched row are expected to solve few or no
  queries. The rule is applied unchanged; the tables give, for every cuRobo row, how many runs fail on the rest
  condition alone, so that the effect of that one condition is visible.
- **Smoke test before this entry** (scratch directory, nothing kept, no count taken from it): VAMP and CHOMP,
  deterministic, on the first two problems of `ur5e_pillars`, through planning, measuring, the torque step and the
  deletion; cuRobo v0.7 with CUBIC and with its default output on the first problem, three runs each. CUBIC returned
  trajectories rejected on "not at rest" and acceleration (1.16 times the limit); the default output on acceleration
  (about 30 times) and jerk (about 75 times), still after its slow-down (factor 5.5): a position stream made of
  straight segments does not become smooth by being played slower, so the slow-down's scaling does not hold for it.
  **So both cuRobo v0.7 rows are expected to solve few or no queries**, for different reasons, both visible in the
  positions. The rule is not adjusted for that.
- **Conditions** (`scripts/run_r11.sh`, log `runs/logs/R11.log`): one planner timed at a time; before each, at least 8 GB
  of disk (else the run stops) and at least 10 GB of memory available (else it waits up to an hour, then goes on and
  logs it), load average logged at its start and end, GPU idle for 60 s before every GPU entry (it waits, never
  interrupts anyone). No figure is drawn and no test run while a planner is timed (`runs/r11/PAUSE`). Runs from a frozen
  copy of the code at the commit that registers this plan (a git worktree).
- **Measured, then deleted:** each planner's trajectories are measured as soon as it has finished on a set (six at
  once, nothing timed then), then the torque track's records are computed from them (`scripts/torque_then_drop.py`,
  decision 2's differences), then they are deleted except every tenth problem's in the set's order (all runs), kept in
  `runs/r11/`. Every measure of R10 is taken (`metrics.py` as of the registering commit).
- **Statistics, rings and best known lengths:** as R10.
- **Output:** `results/rail_pillars.json`, `rail_free.json`, `ur5e_pillars.json` and `ur5e_cell.json`, replacing R10's
  (and, for the example, R9's and earlier) for every entry; `docs/results.md`; the figures. R10's files stay in git
  history; their rows are not mixed with R11's.
- **If it cannot finish** (a planner skipped for a busy GPU, the disk floor, a crash twice): what did not run is listed,
  and no R10 number is put in its place.
- **Order of the runs of this round:** R11, then R11s, then G2's planning, then T6, one at a time; G2's re-gating of
  stored trajectories (no planning) runs while nothing is timed.
- **Disk before R11** (registered in S2): the trajectories S2 read are deleted (`.npz` files only; the timing and
  measurement files stay).

## R11s: the same at 12 rad/s² (sensitivity; planned 2026-11-26; logged before running)

Decision 3: 12 rad/s², the acceleration used up to v0.5 (from cuRobo's config), as a sensitivity run on the same
problems, reported in docs/results.md only.

- Exactly R11 (problems, model, gate, entries, runs per query, conditions), with `setup_acc12.yaml` in place of
  `setup.yaml` in each set's directory and in the example's (acceleration 12 rad/s² and 12 m/s² for the rail; nothing
  else differs). `SETUP=setup_acc12.yaml TAG=R11s RUNS=runs/r11s scripts/run_r11.sh`; log `runs/logs/R11s.log`.
- Runs after R11. No torque records are used from it (the torque track rests on R11).
- **Output:** `results/sensitivity_acc12/<set>.json`; one table in docs/results.md per set: solved share, median
  trajectory duration and median planning time per entry at 5 and at 12 rad/s². It is in no figure and not in the
  README.

## G2: the Panda and UR5 sets under the position rule (planned 2026-11-26; logged before running)

Decision 2 applies to every set. R10's Panda and UR5 trajectories were deleted after measuring, except every tenth
problem's (`runs/r10/mbm_panda`, `runs/r10/mbm_ur5`: 7 problems each, all runs of every entry).

- **Re-gated from the kept tenth:** every kept trajectory goes through the gate twice, R10's rule (the code of the
  commit before decision 2) and the position rule, with the same model and limits (`scripts/regate_g2.py`; output
  `results/diagnostics/g2_position_rule.json`). Counted per entry and set: verdict changes at both tolerances, and
  changes of trajectory duration (after slow-down).
- **Planned again, on the 70 + 70 problems of `r9`:** the entries whose trajectories carried velocity and acceleration
  of their own, the ones the position rule judges differently: `curobo`, `curobo-default`, `curobo-patched`, `curobo-v2`
  (3 runs per query) and `ptp`, `lin` (5). Same conditions and script as R11 (`SETS="mbm_panda mbm_ur5" SUB=r9`,
  log `runs/logs/G2.log`, `runs/g2/`). Their rows replace R10's in `results/mbm_panda.json` and `mbm_ur5.json`.
- **Kept from R10:** every other entry (the harness times their output with Ruckig or a C2 spline, whose exact samples
  differenced at 2 ms never exceed the analytic peaks the old rule checked). Their records are marked with the rule
  they were judged under. **Rule fixed now:** if the kept tenth shows any change of verdict for one of these entries on
  a set, that entry is planned again on that set too, in the same way, and the result says so.
- The Panda and UR5 rows of the torque track stay T1's (R9's trajectories, the old rule); their table says so.

## T6: the tracks for the UR5e again (planned 2026-11-26; logged before running)

After R11 and R11s, on the new model, the position rule and 5 rad/s² (the tracks' UR5e setups,
`src/planner_bench/tracks/*/ur5e_pillars` and `rail_pillars`, carry the same robot files and limits):

- **Torque:** from R11's runs (computed before their trajectories were deleted): every solved run of every entry on the
  three UR5e sets, at 0, 1, 3 and 5 kg, against Universal Robots' torque limits (150, 150, 150, 28, 28, 28 N·m).
  `planner-bench track torque --sets rail_pillars,rail_free,ur5e_pillars --runs runs/r11 --results <R11 results>`; the
  Panda and UR5 rows stay T1's.
- **Cartesian:** the 42 UR5e tool-path problems, every entry of `benchmark/cartesian.yaml`, options as in T2 (cuRobo
  v0.7 there is the patched build with its default output). Judged as T2 registered: Pilz and MoveIt's waypoint
  planners on their own waypoints' velocity and acceleration, every other entry by the gate, which now judges
  positions (decision 2). Problems whose start collides on the new model are counted and reported.
- **Whole cycles:** the cycles of `ur5e_pillars` and `rail_pillars` (two of the three sets of T4), every entry of
  `benchmark/planners.yaml` (24), two passes, as T4. The Panda cycles stay T4b's. Legs whose start or goal collides on
  the new model are counted and reported; no leg is removed.
- **Scene-error sweep:** the `ur5e_pillars` part of T5, every entry, as T5. The Panda and UR5 parts stay T5's.
- **Conditions:** one planner at a time; memory, load, disk and GPU checked and logged as in R11
  (`scripts/run_t6.sh`, log `runs/logs/T6.log`); the earlier UR5e records are moved to `runs/<track>/before_r11/`, not
  deleted.
- **The controller track is not run** (decision 4); its UR5e rows rest on the replaced model and the old limits, and its
  section says so.

### R11 result (2026-11-26 13:15 to 17:06, 3 h 51 min)

- **Completed as planned:** all 24 entries on the three UR5e sets (`r11`, 81 problems) and the six-query example: 96
  planner-and-set runs, five runs per problem for the 19 CPU entries and three for the 5 GPU entries. No crash, no
  second attempt, no planner skipped, no wait for memory; the GPU was idle before every GPU entry.
- **Conditions:** one planner timed at a time; 1-minute load average 0.17 to 3.83 at a planner's start (the high values
  just after a measuring step) and 0.43 to 2.98 at its end; free disk 10.0 to 11.6 GB; memory available 11.3 to 11.4 GB.
  Nothing else of this work ran on the board while a planner was timed (file edits only). Kept tenth: 764 MB in
  `runs/r11/`. Torque records for every solved run were computed before the deletions (`results/tracks/torque.json`).
- **Solved, three sets together, at the stated tolerance (R10 on the replaced model and limits, 90 problems, beside it):**
  the sampling planners 94 to 100% (R10: 93 to 100%), e.g. VAMP RRT-Connect 403 of 405 runs (445 of 450), OMPL RRT-Connect
  405 of 405; CHOMP, deterministic 83% (81%); STOMP 71% (71%); TrajOpt, example settings 69% (69%); PyRoki 168 of 243
  (69%; 64%); cuRobo V2 240 of 243 (99%; 99%). **cuRobo v0.7 as released, patched, and with its default output: 0 of 243
  each** (R10: 236 and 237 of 270, judged then on the acceleration cuRobo reports). CUBIC (the main and patched rows):
  every returned trajectory ends still moving; 57 and 54 of the runs fail on that alone, the rest also on acceleration.
  Default output: acceleration and jerk on 229 runs, after the slow-down. **PTP: 0 of 405** (240 of 450): its trapezoid's
  jerk, judged on positions, is not brought within the limit by the slow-down (decision 2's known-answer test). LIN: 0, as
  before.
- **On the example** (6 queries): the sampling planners 26 to 30 of 30; cuRobo V2 12 of 18; CHOMP, deterministic 25 of 30;
  PyRoki 0 of 18 (1 of 18 before); every cuRobo v0.7 row 0.
- **Trajectory durations are longer at 5 rad/s²:** median 3.7 s against 2.6 s for VAMP RRT-Connect on `ur5e_pillars`, 3.0
  against 2.0 s for cuRobo V2 (R10's model and limits for the second number).
- **As registered,** both cuRobo v0.7 rows solve nothing, for different reasons visible in the positions; the rule was
  not adjusted. Output: `results/rail_pillars.json`, `rail_free.json`, `ur5e_pillars.json`, `ur5e_cell.json`.

### R11s result (2026-11-26 17:06 to 20:44, 3 h 38 min)

- Completed as planned: the same 96 planner-and-set runs at 12 rad/s² (`setup_acc12.yaml`), no crash, no second attempt,
  no skip, no wait for memory; GPU idle before every GPU entry. Free disk 9.6 to 10.8 GB (lowest while CHOMP's long
  trajectories were being measured), memory available 11.2 to 11.4 GB; load average 0.20 to 3.75 at a planner's start. Output `results/sensitivity_acc12/<set>.json`; the
  comparison table is in docs/results.md (its only place, as registered).

### G2 amendment 1 (2026-11-26 20:50; logged before G2 plans anything)

- **Found by G2's re-gating of R10's kept tenth** (no planning): under decision 2's gate as committed, 25 Panda runs of
  entries timed by the harness's Ruckig (VAMP RRT-Connect, PRM and RRT\*, OMPL RRT-Connect in both settings, PRM, KPIECE and
  BIT\*) failed "not at rest" alone. They end at rest. The rest condition read the last sample's velocity with a
  second-order backward difference of the positions, which is exact only for a parabola; a Ruckig profile ends in a
  constant-jerk phase, and at the Panda's jerk limits (up to 10,000 rad/s³) the difference reads that phase as about
  0.01 rad/s, the threshold. For the UR5e (500 rad/s³) the same error is under 0.001 rad/s.
- **Amendment:** the rest condition uses the third-order backward difference at the same 2 ms step,
  [11 q(T) − 18 q(T−h) + 9 q(T−2h) − 2 q(T−3h)] / 6h, exact for a constant-jerk end (`gate.end_velocity`).
  Nothing else in the gate changes.
- **Checked on stored trajectories before going on:** with the amended condition, R10's kept tenth changes verdict only
  for the two cuRobo v0.7 rows, which G2 plans again anyway; none of the carried entries changes, on either set, in
  verdict or in duration (`results/diagnostics/g2_position_rule.json`). R11's kept tenth (993 runs) and R11s's (994):
  no verdict and no duration changes (`results/diagnostics/g2_amendment_r11.json`, `g2_amendment_r11s.json`), so R11's
  and R11s's results stand as run. cuRobo's CUBIC trajectories still end moving under it.
- **So, by G2's registered rule, no carried entry is planned again**; G2 plans the six entries registered, from the
  commit that logs this amendment.

### G2 result (re-gating 2026-11-26 20:45 to 20:55; planning 20:58 to 22:45)

- **Kept tenth, after amendment 1** (`results/diagnostics/g2_position_rule.json`): of the 18 entries carried from R10 on
  each set, none changes verdict or executed duration by more than 0.5% under the position rule (Panda 479 and UR5 505
  kept runs of those entries). So none is planned again, and their rows in `results/mbm_panda.json` and `mbm_ur5.json` are
  R10's, marked `gate_rule` (scripts/merge_g2.py); the tables say so.
- **Planned again** (12 planner-and-set runs, no crash or skip, GPU idle before each GPU entry; load average 0.26 to 4.82 at
  a planner's start, the high values just after a measuring step, as in R10; the first, PTP on the Panda, started while
  the re-gating had just ended): solved, R10 → G2. Panda: PTP 25 → 25 of 350; LIN 0 → 0; cuRobo v0.7 201 → 0 of 210
  (patched 201 → 0); cuRobo v0.7, default output 0 of 210 (new row); cuRobo V2 189 → 189. UR5: PTP 5 → 0 of 350; LIN 0;
  cuRobo v0.7 49 → 0 (patched 50 → 0); default output 0; cuRobo V2 96 → 96.
- **Why cuRobo v0.7 solves nothing:** on the Panda, CUBIC trajectories end still moving (154 runs fail on that alone, 47
  also on acceleration); the default output fails acceleration and jerk on its positions after the slow-down (201 runs).
  On the UR5, with CUBIC cuRobo rejects its own result in its last optimisation step (`FINETUNE_TRAJOPT_FAIL`) in the 46
  runs where the default output returns a trajectory; those 54 default-output trajectories fail acceleration and jerk.
  cuRobo V2's counts are R10's exactly, now judged on its positions.

### T6 result (2026-11-26 22:46 to 2026-11-27 03:03, 4 h 17 min)

- **Completed as planned,** one entry at a time, nothing skipped; memory available 11.3 to 11.6 GB at the start of every
  entry; in the minute-by-minute log 34 minutes below 10 GB (lowest 8.05 GB), all while the entry being timed held the
  memory itself (VAMP FCIT\*'s cycles on `rail_pillars`, 23:00 to 23:59, and the GPU entries); swap in use 228 MB
  throughout; about 10 GB of disk free (`runs/logs/T6.log`, `T6_board.log`). VAMP FCIT\* took an hour on the
  `rail_pillars` cycles (30 minutes per pass), most of it on legs whose start or goal collides: it has an iteration cap
  and no time limit. The earlier UR5e records are in
  `runs/cycle/before_r11/`, `runs/scene_error/before_r11/` and `runs/cartesian/before_r11/`.
- **Deviation, not planned:** the cycle and scene-error tracks run every entry of the planners file on every one of
  their sets that has no record for it. The new entry `curobo-default` had none on the Panda cycles and on the Panda and
  UR5 scene-error sets, so it was run there too, under decision 2's gate; every other Panda and UR5 row of those tracks
  is T4b's or T5's, judged under the gate of its time. The tables say which rows rest on which run.
- **Torque (UR5e, from R11's runs):** with 5 kg at the tool, 99 to 100% of each entry's solved runs stay within Universal
  Robots' torque limits (VAMP RRT-Connect 398 of 403, OMPL RRT-Connect 399 of 405, cuRobo V2 240 of 240), against 49 to
  66% of those entries in T1 (VAMP 86 of 175, OMPL 110 of 179, cuRobo V2 59 of 89; R9's trajectories at 12 rad/s² on the
  replaced model).
- **Whole cycles (UR5e, pass 1):** cycles completed of 12: VAMP RRT-Connect 8 (11 before), OMPL RRT-Connect 8 (12), cuRobo
  V2 7 (12), CHOMP, deterministic 3 (4), STOMP 2 (3), PyRoki 2 (2), every cuRobo v0.7 row 0 (5). 14 of `rail_pillars`' 30
  legs start or end in collision on the new model (S2), so several of its cycles cannot be completed by any entry.
- **Scene error (`ur5e_pillars`):** among solved runs, those that collide with the true scene at 20 mm of error: VAMP
  RRT-Connect 0 of 6, OMPL RRT-Connect 1 of 7, cuRobo V2 4 of 7.
- **Cartesian (42 UR5e tool paths):** paths held: MoveIt's Cartesian path 33, LIN baseline 21, Descartes with TrajOpt 21,
  Pilz 18, cuRobo v0.7 (patched, line constraint) 0 (31 not supported, 8 returned and failing the position rule, 3
  refused).
- Output: `results/tracks/torque.json`, `cycle.json`, `scene_error.json`, `cartesian.json`; the tables in docs/results.md.

### G2 amendment 2 (2026-11-27 03:20; logged before running): the Panda example, re-gated from its stored trajectories

The six-query Panda example (`panda_mbm`) was not in the registered plan, but every trajectory its entries returned up
to R9 is stored (`runs/panda_mbm/`), so it is re-gated under the position rule (`bench --sets panda_mbm --collect-only`;
nothing planned). Its cuRobo v0.7 trajectories were made with cuRobo's default output (the setting before decision 2),
so they become the `curobo-default` row; the patched build's, also default output, match no current row and are moved
to `runs/panda_mbm_unused/curobo-patched` and left out. The main and patched cuRobo v0.7 rows (CUBIC) are not run on
this example.
- **Result (03:22):** every entry keeps its solved count except cuRobo v0.7's default output, 24 → 0 of 30 (acceleration
  and jerk from the positions); nothing else changes. `results/panda_mbm.json`.

## Third review (2026-12-01): G3, one rest-to-rest rule and a slow-down search (planned 2026-12-01 23:40; logged before applying)

A third independent review (2026-12-01) found that the gate never saw the first and last samples' acceleration (its
differences are taken inside the trajectory only), never checked that a trajectory starts at rest, accepted the
harness's own clamped spline although it stops with up to the acceleration limit left (`tests/test_gate.py` asserted
that), and scaled the slow-down by a factor that assumes jerk falls as 1/s³. This plan changes the gate to rule **G3**,
in three commits (third review items 1, 2 and 7a), and nothing is planned under it before all three are applied.

**G3, the rule** (`src/planner_bench/gate.py`; every value fixed here):
- **Padding (item 1).** Every trajectory is judged with its first position held for 20 ms before it and its last held
  for 20 ms after it, then differenced at the gate's step (2 ms, central, positions only, as decision 2). A trajectory
  that starts or ends moving steps in velocity where the padding begins, which the acceleration difference sees; one that
  stops with acceleration left steps in acceleration, which the jerk difference sees. The same mechanism for every
  planner, at both ends.
- **Rest (item 1).** At the first and at the last sample, read on the unpadded positions by one-sided differences at the
  gate's step that are exact for a cubic end (G2 amendment 1's velocity difference, mirrored for the start, and
  [2q(T) − 5q(T−h) + 4q(T−2h) − q(T−3h)]/h² for acceleration): |velocity| under 0.01 rad/s ("start not at rest", "not at
  rest") and |acceleration| under a quarter of the joint's acceleration limit ("start acceleration", "end acceleration").
  Where the jerk limit is judged (next point) the acceleration tolerance is the larger of that and the change of
  acceleration the jerk limit allows over the difference's 6 ms span, because at the Panda's jerk limits a jerk-limited
  stop changes its acceleration within one step (measured on R10's kept tenth before writing this: a Ruckig stop reads
  up to 0.67 of the limit there, against at most 0.09 on the UR5 and UR5e); the padded jerk then judges the stop.
  An end that moves is never slowed away. An end-acceleration reading beside a limit failure is judged again after the
  slow-down (the cubic-exact difference reads a smooth stop that is far beyond its limits as a step); on its own it fails.
- **Harness time law (item 1).** `traj.spline_through`, which times the knots of CHOMP, STOMP, TrajOpt, PyRoki (and,
  item 3, cuRobo v0.7's main row), becomes the interpolating quintic spline with zero velocity and acceleration at both
  ends (it was a clamped cubic: zero velocity, but up to the acceleration limit, at the ends). Ruckig's time law is
  unchanged (it already starts and stops at zero acceleration). `traj.slow_down` ends on the last position (its last
  sample could fall up to 1 ms early). Every trajectory the harness times now carries the planner's own output (its
  waypoints or timed knots) in its file, so it can be timed again without planning.
- **Jerk (item 2).** Jerk is pass/fail only where a published jerk limit exists: the Panda (Franka's limits as libfranka
  encodes them, `kMaxJointJerk`, decision 3's table). On the UR5 and UR5e (500 rad/s³, no published source) jerk is
  reported (`max_jerk_ratio`) and does not fail; setups say so with `limits.jerk_judged: false`. The harness's own time
  laws (Ruckig, the spline's duration for CHOMP, STOMP and TrajOpt) still use 500 rad/s³ to shape their trajectories.
- **Slow-down (item 2).** A trajectory that fails only on judged limits (plus, at most, end-acceleration readings) is
  played uniformly slower by the smallest factor in [1, 10] whose padded positions pass the judged limits, found by
  bisection (geometric midpoints) until the bracket is narrower than 0.5%; then the full gate judges it again. The cap of
  10: a trajectory that must run ten times longer than returned is no longer the planner's trajectory in any useful
  sense; the largest factor the one-shot rule gave in the current results is 6.4 (cuRobo v0.7's default output). The
  factor and the number of trials are recorded per run (`R2.scale`, `R2.trials`); a run that fails even at 10 says
  "slow-down cap".
- **Short trajectories (item 7a).** A trajectory with fewer than 7 samples (the span of the one-sided rest differences)
  fails ("too short"); `position_derivatives` raises on input too short to difference instead of returning zeros.

**G3 re-judge (no planning; after the three commits, before anything is planned).** Every stored trajectory goes
through the gate twice, as recorded (the rule it was judged under) and under G3, with the model and limits it was
judged on: R10's kept tenth (`runs/r10/mbm_panda`, `mbm_ur5`), R11's and R11s's kept tenths, G2's kept tenth
(`runs/g2`), R9's trajectories of the Panda and UR5 sets (`runs/mbm_panda`, `runs/mbm_ur5`), the Panda example
(`runs/panda_mbm`), the UR5e example (`runs/r11/ur5e_cell`), D3's (`runs/d3`) and the Cartesian track's
(`runs/cartesian`). Counted per set and entry: verdicts at the stated tolerance as recorded and under G3, changes in
each direction with their reasons, the slow-down factor under each rule. Script `scripts/regate_g3.py`, output
`results/diagnostics/g3_rejudge.json`. The trajectories stay as they are; the harness spline's trajectories are
judged as they were made (clamped cubic), which is what they are.

**What is planned again, fixed now** (run R12, registered in full before it runs):
- every entry timed by the harness spline (CHOMP, CHOMP deterministic, STOMP, TrajOpt in both settings, PyRoki): their
  trajectories change with the time law, so their stored verdicts say nothing about G3;
- cuRobo v0.7's rows (item 3);
- any other entry for which the G3 re-judge shows a change of verdict on a set: on that set (G2's rule);
- every other entry keeps its records, marked with the rule they were judged under and with the re-judge's result
  ("G3 applied to the kept tenth changes no verdict"); figure captions and tables say which rows are carried.

### Third review, item 3: cuRobo v0.7's main row from its own knots (planned 2026-12-02; logged before running)

Under decision 2 every cuRobo v0.7 row solved nothing. The review traced the main row's zero to cuRobo's CPU CUBIC
interpolation utility, which cuts its spline at the last step so that the positions end moving; the optimiser's own
knots end at rest. So:
- **`curobo` (the main row) is cuRobo's own timed knots** (`optimized_plan`, `optimized_dt`) through the harness spline
  (G3's quintic), exactly as PyRoki's knots are timed (`output: knots` in `benchmark/planners.yaml`); `curobo-patched`
  likewise, so that it differs from the main row in the optimiser fix only.
- **Diagnostic rows:** `curobo-cubic` (CUBIC, the main row of R11 and G2) and `curobo-default` (LINEAR_CUDA). They are
  named "(diagnostic)" wherever they appear, are in docs/results.md, and appear in a figure only under that name.
- **The knots were not stored** by R11 or G2 (the trajectory files hold the 1 ms output only), so cuRobo v0.7 is
  planned again: all four rows, on every set, the same problems (`r9` for the Panda and UR5, the UR5e subsample of
  R12), the same seeds and 3 repeats, as part of run R12 (registered in full before it runs).
- **Smoke test before writing this** (`.scratch/smoke3`, nothing kept, no count taken from it): the first three problems
  of `r9` on `ur5e_pillars` and `mbm_panda`, one run each. The knots start and end within 5·10⁻⁷ rad of the start and
  goal, 32 knots 58 to 82 ms apart; on the Panda every run passed as returned, on the UR5e every run needed a slow-down
  of 1.09 to 1.17 (the quintic between knots exceeds 5 rad/s² by up to 42%).

### Third review, item 4: T7, the tracks under G3 (planned 2026-12-02; logged before running)

The figures of the torque, cycle and scene-error tracks showed cuRobo v0.7 rows from runs under earlier rules (the
cycle row from T4b, the torque row from R9, the scene-error row from T5), and most of their other rows are also from
before G3. From now on every track record carries `gate_rule` (`scripts/mark_gate_rules.py` marks the stored ones:
`v0.5` before decision 2, `D2` under decision 2; the track code writes `G3`), and **a figure draws only rows whose every
record is under G3, or carried by the rule below; any other row is left out and the caption names it.**

- **Which entries run again on a track, fixed now:** on each track set, every entry that R12 plans again on the
  corresponding problem set (the spline-timed entries, the four cuRobo v0.7 rows, and any entry the G3 re-judge
  shows changing; on the UR5e sets, every entry if the UR5e model changes before R12). The other entries' records are
  carried and marked `carried: <rule>; G3 changes no verdict of this entry's stored trajectories (G3 re-judge)`: their
  time law is Ruckig's, which G3 does not change, and the re-judge shows whether their verdicts change. If it shows a
  change for an entry on a set, that entry runs again there instead.
- **Cycle** (`planner-bench track cycle`, two passes, seed index 0, 30 s per leg, as T4): the entries above on the
  Panda and UR5e cycles. **Cycles with a leg whose start or goal collides on the current model** at zero tolerance
  (`tracks/cycle.blocked_cycles`, computed from the model, not from any result) are reported and left out of the
  denominator of "cycles completed"; today that is 4 of `rail_pillars`' 6 cycles (16 leg ends) and none elsewhere.
  The caption gives the number and states the runs (it said "18 cycles ... run T4", which was stale).
- **Scene error** (`planner-bench track scene-error`, as T5): the entries above on its three sets.
- **Torque:** UR5e rows from R12's runs (computed before their trajectories are deleted, as R11 did), carried UR5e
  entries keep R11's records (marked); Panda and UR5 rows: the entries R12 plans again from R12's runs, the others from
  R9's stored trajectories (`runs/mbm_panda`, `runs/mbm_ur5`, every problem of `r9`, 1 or 2 runs) judged under G3, so
  every row counts the runs G3 passes.
- **Cartesian:** every stored trajectory (`runs/cartesian`) judged again under G3 (no planning).
- **Conditions:** as T6 (`scripts/run_t7.sh`, log `runs/logs/T7.log`): one entry at a time, memory, load, disk and GPU
  checked and logged; runs after R12; the earlier records are moved to `runs/<track>/before_g3/`, not deleted.
- **The controller track is not run** (decision 4); its records are marked `v0.5` and it has no figure.

### G3 amendment 1 (2026-12-02 00:10; logged before applying, before anything is planned under G3)

- **Found by the G3 re-judge** (`results/diagnostics/g3_rejudge.json`, first pass): 4 stored cuRobo trajectories with
  LINEAR_CUDA output (R9 and D3, UR5 set) that pass the limits after the slow-down search fail on **joint limits** after
  it, by more than the 10⁻⁵ rad tolerance. Their positions are straight segments that reach a joint limit; `traj.slow_down`
  resamples the slowed trajectory with a not-a-knot cubic spline through the 1 kHz samples, which overshoots at the
  kinks. The overshoot is the harness's, not the planner's.
- **Amendment:** `traj.slow_down` resamples with a shape-preserving piecewise cubic (PCHIP), which never leaves the range
  of the two samples it interpolates between, so slowing a trajectory down cannot carry it past a joint limit or a
  sample it did not already reach. On smooth positions at 1 kHz the two interpolations differ by far less than the
  gate's tolerances (checked by `tests/test_gate.py::test_slow_down_scales_derivatives`). Nothing else changes.
- **Also found:** with the search, cuRobo v0.7's LINEAR_CUDA positions pass the judged limits at slow-downs of 5.7 to
  9.9 (median about 6 to 9 by set), within the registered cap of 10; on the UR5 and UR5e jerk is no longer judged. The
  cap stays as registered. The spline-timed entries' stored trajectories (the clamped cubic) fail the new rest
  condition on acceleration at both ends, as expected; they are planned again in R12. No Ruckig-timed entry and no
  cuRobo V2 trajectory changes verdict on any stored set. The Cartesian track's stored trajectories: most "held"
  outcomes of Descartes with TrajOpt, the LIN baseline, MoveIt's Cartesian path and 4 of Pilz's become failures on
  start or end acceleration (their profiles start and stop with acceleration steps).
- The re-judge runs again after the amendment and its second pass is the one reported.

### G3 re-judge result (2026-12-02 00:15 to 00:33, after amendment 1; no planning)

Every stored trajectory listed in the plan, 7,871 in all, judged as recorded and under G3 at the stated tolerance
(`results/diagnostics/g3_rejudge.json`; the first pass, before amendment 1, differs only where noted there).
G3 part 3 (item 7a) was committed while the re-judge was running; it changes nothing here: **no stored trajectory has
fewer than 7 samples.**
- **Ruckig-timed entries** (the straight line, every VAMP and OMPL entry): 4,968 trajectories, **no verdict changes**
  on any set or source. **cuRobo V2:** 227, no changes. So by the rule fixed in G3 these entries are carried, marked.
- **Spline-timed entries** (CHOMP, CHOMP deterministic, STOMP, TrajOpt in both settings, PyRoki), on the old clamped
  spline: 782 of 1,404 passed as recorded, 389 under G3; every change fails on start or end acceleration (the clamped
  spline's ends). They are planned again in R12 with the new time law, as registered.
- **PTP:** one change (R9, UR5 set: its trapezoid stops with acceleration left); **LIN:** none (0 before and after).
  Both are planned again in R12 anyway (registered rule: any change on a set; both are cheap).
- **cuRobo v0.7, by output:** CUBIC (R11 and G2's main row) passes nothing either way (it ends moving). LINEAR_CUDA:
  the rows judged under decision 2 (R11, G2, the Panda example, D3's `linear`) go from 0 to 67 of 102 and 68 of 85
  passing after the slow-down search (factors up to the cap of 10); the rows judged under v0.5 (R9, R10, D3's
  `linear_cuda`, on cuRobo's reported derivatives) go down, 108 to 92 and 84 to 72, on runs that exceed the cap. All
  cuRobo v0.7 rows are planned again in R12 (item 3).
- **Cartesian track** (stored trajectories, the track's own judge): outcomes change for four of five entries, all on
  start or end acceleration: Descartes with TrajOpt held 21 → 0, the LIN baseline 21 → 0, MoveIt's Cartesian path 33 → 0,
  Pilz 18 → 14; cuRobo v0.7 (patched) unchanged (none held). Their profiles start and stop with acceleration steps (a
  trapezoid in path length, or time-optimal parameterisation), which the rest condition fails on the UR5e, whose jerk is
  not judged. These are the Cartesian track's results under G3 (T7 writes them).

## S3: the UR5e base, a mounting plane for `rail_free`, and what they change (third review, item 7c)

**What was measured, before this entry was written** (2026-12-02 00:00 to 00:58; nothing planned; a scratch copy of the
model files, `.scratch/m7c`; `scripts/add_ur5e_base_spheres.py --out`, `scripts/regate_s3.py`):
- **Base spheres.** foam's cover of Universal Robots' base mesh (2 to 6 spheres) reaches 28 to 41 mm below the mounting
  plane; the UR5e example's base stands on a support 2 mm below it, so a cover would collide with the support in every
  query. Instead: 6 spheres (a ring of 5 and one on the axis) covering the base above its 20 mm mounting flange to
  within 0.46 mm, none below the plane (`results/diagnostics/ur5e_base_spheres.json`). The flange (up to 15 mm
  outside the cover) is below anything the arm can reach without passing the plane.
- **The base against the upper arm cannot be checked with covering spheres.** With every pair of Universal Robots'
  SRDF checked, the base's cover and the upper arm's overlap in every one of Universal Robots' named configurations
  (by 5 to 12 mm) and every stored UR5e trajectory (640 of 993) would fail on self-collision. Dense sampling of
  shoulder pan and lift on the meshes (`scripts/ur5e_never_pairs.py --sample-only`, 2° grid and 0.25° around the 50
  closest cells) finds them **0.02 mm apart** at pan 28°, lift 82° (`results/diagnostics/ur5e_base_upper_arm_pair.json`):
  the upper arm's housing passes just over the base at the shoulder by design. So that pair is not checked (it was
  not checked before either: the base had no spheres); the base is checked against the forearm, the three wrists and
  anything beyond. This is a modelling choice with no source to cite, recorded for the owner (docs/LIMITATIONS.md).
- **With that pair skipped:** Universal Robots' named configurations are 61 to 109 mm clear; no problem of any UR5e set,
  the example or the UR5e track sets becomes blocked; none of the 993 stored UR5e trajectories (R11's kept tenth and
  the example) changes verdict because of the base.
- **A mounting plane in `rail_free`** (the floor of `rail_pillars`, top 40 mm below the plane): **91 of `rail_free`'s 103
  problems would have a start or goal in collision with it**, and 149 of the 993 stored trajectories would fail (all on
  `rail_free`, on the plane). The set's starts and goals (from vamp-bench) put the arm below its mounting plane, so the
  set describes an arm with nothing below its base, not one on a floor-standing rail.
- **The rail mount** has no geometry in any source (Universal Robots' description has none; nor does the rail model
  the files follow). The base spheres ride on the rail joint, so the base as mounted on the carriage is covered.

**Decision, fixed now, before anything is changed:**
- **Adopted:** the 6 base spheres, with the base/upper-arm pair not checked (SRDF reason states why), in the four UR5e
  model files; VAMP's UR5e modules regenerated with Cricket (fb2d081, the local build) and VAMP rebuilt without network
  (`scripts/build_vamp_offline.sh`, from the local VAMP checkout at 27cb9b6; checked to plan identically to the
  existing build on 32 trajectories before any change). Every UR5e entry is planned again on it in R12.
- **Not adopted:** the mounting plane in `rail_free`. Adding it would remove 91 of 103 problems, i.e. replace the set,
  which is the owner's decision (docs/LIMITATIONS.md); the set is described as it is ("no obstacles; starts and goals
  below the mounting plane, so the arm may pass below it").

## Third review, item 7d: the `rail_pillars` problems that collide, recomputed by IK (2026-12-02; logged before writing them)

Since S2, 40 of `rail_pillars`' 103 problems were left out because their start or goal (computed by vamp-bench against
the replaced model) collides with the floor on the current model; 9 of them are in the subsample. Instead:
- **Procedure** (`scripts/recover_rail_pillars_ik.py`, rule in its docstring): for each colliding end, the tool pose of
  the original configuration; IK on all seven joints (rail and arm) within their limits, from the original
  configuration and 60 random ones (seed 0); a solution must reach the pose within 0.01 mm and 10⁻⁴ rad and be free at
  zero tolerance; the one closest to the original (largest joint change) is taken. An end that does not collide is kept.
- **Dry run** (2026-12-02 00:31 to 01:10, writing nothing but `results/diagnostics/rail_pillars_ik.json`): **40 of 40
  recovered**, each colliding end (all starts or goals near the floor) by 8 to 33 free solutions; the solution taken
  changes the largest joint by 1.4 to 6.0 rad (often a different IK branch, e.g. a wrist or elbow flipped).
- **Then:** every solution is checked again on the current model (with the base spheres of S3, adopted after the dry run
  started) and written into `problems.json` with the originals kept beside it (`original_start` / `original_goal`,
  `recomputed_by_ik`); the recovered problems leave `collide_on_model`. Subsample `r12` is `r9` without whatever still
  collides (`scripts/make_r12_subset.py`). They are new problems for every planner (a different configuration of the
  same task), so every UR5e entry plans them in R12, which plans every UR5e entry anyway.

## R12: planning again under G3, on the UR5e model with base spheres (planned 2026-12-02; logged before running)

Third review, items 1, 3, 7c and 7d. Registered after every code change of the review (G3 with amendment 1; cuRobo's
knots; the base spheres; the recovered problems) and before anything is planned under them.

- **Code:** the commit that registers this plan, run from a frozen copy (a git worktree in `.scratch/wt_r12`), as R11.
  Gate G3 (docs/runs.md, "Third review", amendment 1). VAMP: `.vamp_build_r12` (S3).
- **Group 1, the UR5e: every entry (25: R11's 24 and `curobo-cubic`),** because the model changed (S3) and the
  recovered problems are new to every entry. Problems: **subsample `r12`** of `rail_pillars`, `rail_free` and
  `ur5e_pillars`: R9's `r9` in its order; on `rail_pillars` the problems of `r9` whose start or goal collides on the
  current model take their IK-recovered start and goal (item 7d: all 9 were recovered, so `r12` is `r9` whole, 30 + 30
  + 30 = 90 problems); and the UR5e example's six queries. Runs per query: 5 for CPU entries, 3 for GPU entries, seed
  indices from 0, as R10 and R11.
- **Group 2, the Panda and UR5 (`r9`, 70 + 70) and the Panda example:** the entries R12 plans again by G3's rule: the
  spline-timed entries (CHOMP, CHOMP deterministic, STOMP, TrajOpt in both settings, PyRoki), PTP and LIN (the re-judge
  changed PTP on the UR5 set; LIN is cheap), and the four cuRobo v0.7 rows (`curobo`, its knots; `curobo-cubic` and
  `curobo-default`, diagnostic; `curobo-patched`). The other entries (every VAMP and OMPL entry, the straight line and
  cuRobo V2) are carried, marked (G3 re-judge: no verdict of theirs changes).
- **Conditions** (`scripts/run_r12.sh`, through `scripts/run_r11.sh`; log `runs/logs/R12.log`; output `runs/r12/`): one
  planner timed at a time; before each, at least 8 GB of disk (else stop) and 10 GB of memory available (else wait up to
  an hour, then go on and log it); load average logged at each start and end; GPU idle for 60 s before every GPU entry
  (waits, never interrupts anyone). No figure is drawn and no test is run while a planner is timed.
- **Measured, then deleted:** as R11: measured as soon as a planner finishes on a set, torque records computed, then
  trajectories deleted except **every tenth problem's in the set's order (problems 1, 11, 21, ...), all runs,** kept in
  `runs/r12/`. Every trajectory the harness times now carries the planner's own knots or waypoints, so a future change
  of time law can be applied to the kept tenth without planning.
- **Output:** `runs/r12/results/<set>.json`, merged by `scripts/merge_r12.py` into `results/<set>.json`: R12's rows
  replace the earlier ones; carried rows are marked with the rule they were judged under. Statistics, rings and best
  known lengths as R10.
- **Expected,** written now: Ruckig-timed entries on the UR5e within a few points of R11 (the base spheres changed none
  of R11's kept verdicts); the spline-timed entries at least as often solved as under decision 2 on the Panda and UR5
  (their ends are now at rest) and judged without jerk on the UR robots; cuRobo v0.7's main row solving most of what
  its optimiser returns (the smoke test passed every run after a slow-down of at most 1.17); its CUBIC row nothing; its
  LINEAR_CUDA row some runs at slow-downs of 6 to 10. These are expectations, not rules; nothing is adjusted to meet them.
- **Not run again:** R11s (12 rad/s² sensitivity): its table stays in docs/results.md, marked as judged under decision 2,
  not G3. The controller track (decision 4). D3 and the other diagnostics.
- **If it cannot finish:** what did not run is listed in the result, and no earlier number is put in its place unless
  the entry is carried by G3's rule.
- **T7** (the tracks, item 4) runs after R12, as registered.
- **Smoke test before this entry** (`.scratch/smoke12`, nothing kept, no count taken from it): VAMP, CHOMP deterministic,
  STOMP, TrajOpt and PTP on the first four problems of `r12` on `rail_pillars` (one of them recovered by IK), through
  planning, the new time law, G3 and measuring: the four planners' trajectories through the quintic passed as returned
  on the three unrecovered problems; PTP failed on start and end acceleration everywhere (its trapezoid), as G3 says.

### R12 result (2026-12-02 01:25 to 17:54, 16 h 29 min)

- **Completed as registered:** both groups, 136 planner-and-set runs; no crash, no second attempt, no planner skipped,
  no wait for memory; the GPU was idle before every GPU entry. 1-minute load average 0.14 to 4.61 at a planner's start
  (the high values just after a measuring step) and 0.27 to 3.56 at its end; memory available 10.9 to 12.2 GB.
  **Deviation:** free disk went down to 7.9 GB (7,887 MB) while CHOMP's Panda trajectories were being measured
  (08:16, before they were deleted), below the 8 GB floor; the floor is checked before each planner, where it never
  was below 9 GB. The kept tenth takes 1.3 GB in `runs/r12/`. Merged into `results/` by `scripts/merge_r12.py`.
- **Solved, at the stated tolerance (before, from the files R12 replaces):**
  - **cuRobo v0.7 (its own knots through the harness spline): UR5e 232 of 270 (0 of 243 with CUBIC), Panda 201 of 210
    (0), UR5 39 of 210 (0).** The patched build: 232, 201, 40. On the Panda every passing run was ready as returned or
    after a slow-down of at most 1.09; on the UR5e at most 1.17 (the quintic between knots exceeds 5 rad/s² a little).
    On the UR5, cuRobo returns no trajectory in 161 of 210 runs (its own failure, as before).
  - **Diagnostic rows:** CUBIC solves 0 everywhere (its end moves); LINEAR_CUDA 31 of 270 (UR5e), 168 of 210 (Panda),
    41 of 210 (UR5), all after slow-downs of up to the cap of 10; 33 Panda and 13 UR5 runs need more than 10.
  - **UR5e, every entry** (90 problems now, 81 before; the 9 new ones are the IK-recovered `rail_pillars` problems):
    the sampling planners 412 to 440 of 450 (was 380 to 405 of 405): they fail some recovered problems; CHOMP 260,
    deterministic 355, STOMP 302, TrajOpt 235 and 295, PyRoki 180 of 270, cuRobo V2 258 of 270 (240 of 243); PTP and LIN
    0 (PTP's trapezoid now fails the rest condition rather than jerk, which is no longer judged on the UR5e).
  - **Panda and UR5, entries planned again:** CHOMP and STOMP within 2 runs of before; TrajOpt with the example settings
    230 (was 255) and 170 (190): the quintic through its 11 states swings wider than the clamped cubic did, and the
    extra runs fail on collision or joint limits; PyRoki 34 (43) and 4 (2), more runs with no trajectory of its own.
    The carried entries are unchanged by construction.
- **As expected in the registration** for cuRobo's main row and CUBIC row; LINEAR_CUDA passes more often than the smoke
  of D3 suggested because jerk is no longer judged on the UR robots and the search finds factors below the cap.

### T7 resumption (registered 2026-12-05 23:50, commit 1929a0e, before anything is planned again; the heading first said 23:55, a time typed ahead of the clock)

- **What happened:** T7 started 2026-12-02 18:04 as registered. The Cartesian re-judge finished (18:05). The cycle
  track finished and measured 20 of its 26 entries (straight line to TrajOpt with margin). A power loss at about 21:21 stopped
  it during cuRobo v0.7's first pass on `rail_pillars`. cuRobo v0.7 had been measured on `mbm_panda` and `ur5e_pillars`.
  Scene error and torque never started. The empty output folder of the cut pass was removed; nothing else was touched.
- **Resumed as registered, nothing re-planned that was measured** (`scripts/run_t7_resume.sh`, from the same frozen copy
  `.scratch/wt_r12`, whose code is the same as `main`'s for every file the run imports): cycle for cuRobo v0.7
  (`rail_pillars` only; the track code keeps measured sets), `curobo-cubic`, `curobo-default`, `curobo-patched`,
  cuRobo V2 and PyRoki; then scene error and torque by `scripts/run_t7.sh` unchanged (`TRACKS="scene_error torque"`).
  The first start had already moved the earlier records to `before_g3/`, so the resumption moves no cycle records.
- **One deviation, stated now:** free disk is 8.44 GiB, under the tracks' own floor of 8.5 GiB (`tracks/common.py`),
  which would stop every entry. For this start the floor is the job's 8 GB (`scripts/pb_floor8.py` sets it; no other
  change). The tracks keep no trajectories after measuring (each set is a few MB), so this costs no margin in practice.
- **Conditions** as T7: one entry at a time, GPU idle before GPU entries, memory and load logged, log `runs/logs/T7.log`.
  No figure is drawn and no test is run while it plans.

### T7 result (2026-12-02 18:04 to 21:21, then, after the power loss, 2026-12-05 23:50 to 2026-12-06 04:52)

- **Completed as registered**, with the resumption above: Cartesian judged again; cycle and scene error planned again
  for the registered entries (no entry skipped, no second attempt, `not run: []` in both track logs); torque from R12's
  runs and from R9's stored Panda and UR5 trajectories judged under G3. The carried entries on the Panda (cycle) and on the
  Panda and UR5 (scene error), straight line, VAMP, OMPL and cuRobo V2, were marked by
  `scripts/mark_gate_rules.py --carry` (390 cycle and 1,456 scene-error records). Every record of the four tracks with a
  figure is now under G3 or carried. 1-minute load average 0.06 to 1.67 at an entry's start, about 4.5 during torque (nothing timed);
  memory available 10.6 to 13.1 GB. The GPU was idle before every GPU entry.
- **Disk:** 8.4 GiB free at the resumption. Another process outside the repo freed space during scene error, so it ended
  at 17 GB. Nothing in the repo was deleted.
- **Cycle** (legs solved of 90; cycles completed over the 14 cycles no leg end of which collides, before over all 18):
  cuRobo v0.7, its own knots, **65 legs, 8 cycles** (before, its earlier records under the rule of their time: 27, 4 of 18); its patched build
  the same; LINEAR_CUDA (diagnostic) 31, 3 (6, 0); CUBIC (diagnostic, new here) 6, 0. PTP 4 (10) and LIN 0 (6): their
  trapezoids fail G3's rest condition. CHOMP deterministic 44 (47), TrajOpt with margin 51 (52), PyRoki 30 (34); every
  other entry within one leg of before. The 4 `rail_pillars` cycles with a colliding leg end (0, 1, 2 and 5) are left out
  of the share completed in the figure and in the table.
- **Scene error:** cuRobo v0.7 solves more runs than before (19 to 21 of 35 per error size, was 14 or 15) and collides
  with the true scene only at 20 mm (5 of 19); LINEAR_CUDA now solves 12 to 14 (none before); CUBIC solves none.
  CHOMP deterministic and TrajOpt with margin change by one or two runs per error size; every other entry is the same as
  before at every error size, except OMPL RRT\* at 20 mm (3 of 12 collide, was 4).

## Fourth review (2026-12-06): G4, `rail_free` with its mounting plane, and the carried track rows (planned 2026-12-06 06:25; logged before applying)

A fourth, closed-checklist review (2026-12-06) found: the Panda's rest tolerance (G3: the larger of a quarter of the
acceleration limit and the jerk limit times 6 ms) is above every Panda acceleration limit, so a clamped stop with 0.69
of the limit left passes, and the 2 ms jerk difference reads an acceleration step at half what Franka's 1 kHz
controller reads (PTP's trapezoid passed at 0.50); the harness's quintic overshoots joint limits between knots that
respect them (by 0.1 to 8.6 mrad), failing optimiser runs on "joint limits"; `rail_free` has no obstacle and lifts the
pooled "Solved" column; the Panda and UR5 cycle and scene-error rows of the straight line, VAMP, OMPL and cuRobo V2 are
v0.5 records carried by inference. The owner decided: add the mounting plane to `rail_free`.

**G4, the rule** (`src/planner_bench/gate.py`, `traj.py`; every value fixed here). It differs from G3 only in:
- **Rest (item C).** The end-acceleration tolerance is a quarter of the limit on every robot (G3's jerk-based raise is
  removed). Where jerk is judged (the Panda) the end acceleration is read at h = 1 ms by [8d₁ − d₂]/2h², d_k = q(T−kh) −
  q(T), exact when the last 2 ms is a cubic ending at zero velocity; the UR robots keep G3's 6 ms difference. Measured
  before writing this (stored Panda trajectories, `.scratch/g4`): G3's 6 ms difference reads Ruckig's stops, which end
  at zero acceleration within 2 ms at the Panda's limits, as up to 2.67 times a quarter of the limit (1.33 at 1 ms), so
  the plain quarter with G3's difference would fail every Ruckig-timed Panda run on a reading error; the 2 ms form
  reads them as at rest and a clamped stop exactly.
- **Jerk (item C).** Where judged, the third backward difference at 1 ms, [q(t) − 3q(t−1) + 3q(t−2) − q(t−3)]/(1 ms)³, the
  difference libfranka takes of commanded positions; elsewhere reported as before (central, 2 ms).
- **Harness spline (item B).** `traj.spline_through` takes the joint limits: a joint whose quintic leaves its limits by
  more than 10⁻⁵ rad (the gate's tolerance) while its knots do not is interpolated by a bounded C2 piecewise quintic
  (PCHIP slopes cut to 2 times the smaller adjacent segment slope, zero acceleration at the knots: monotone segments,
  so within the knots' range). Every other joint keeps the quintic. All harness-timed entries pass their robot's limits.
- **Slow-down where jerk is judged.** A knot-timed trajectory is slowed by scaling its knot times (the same motion,
  slower); PCHIP resampling, kept elsewhere, has acceleration steps between samples that a 1 ms jerk reads as up to
  about 16 times the trajectory's jerk.
- Cache version 5. Tests: a clamped stop at 0.69 of the limit fails on the Panda (real limits); the rest tolerance is
  the same fraction everywhere; Ruckig's Panda stops pass; the jerk is libfranka's; a trapezoid fails jerk on the Panda;
  the spline stays within limits its knots respect and is unchanged otherwise. One test changes openly (CHANGELOG 0.8.0):
  `test_jerk_is_not_pass_fail_where_no_published_limit_exists` asserted equal judged and reported jerk readings.

**What G4 can change, by construction.** On the UR robots (no judged jerk) G4 equals G3 except for a knot-timed
trajectory (CHOMP, CHOMP deterministic, STOMP, TrajOpt both settings, PyRoki, cuRobo v0.7 `curobo`/`curobo-patched`)
whose quintic left its limits, i.e. a run that failed on "joint limits". Every other UR record is judged identically
and is marked `G3, identical under G4` (not re-planned). On the Panda every record can change.

**G4 re-judge of the stored trajectories** (`scripts/regate_g4.py`, before writing this; the final file is written again
after the code is committed, `results/diagnostics/g4_rejudge.json`): 6,894 stored trajectories (R12's kept tenth of
every set, R10's kept tenth and R9's stored Panda and UR5 trajectories, the Panda example's carried entries), G3 as
recorded at 9a9029e against G4 with knot-timed trajectories timed again from their stored knots (which reproduce the
stored positions exactly). **No verdict changes for any Ruckig-timed entry or cuRobo V2 on the Panda, nor for any
spline-timed entry's R12 trajectories on the Panda.** Changes: PTP on the Panda example (5 of 5 fail, stopping with
acceleration left), LINEAR_CUDA (diagnostic) 2 of 20 on the Panda set (jerk, beyond the slow-down cap); on the UR5,
PyRoki 0 → 6 of 9, TrajOpt example settings 20 → 25 of 30, cuRobo v0.7 and its patched build 3 → 4 of 4 (B: their
spline now stays within the limits). The older clamped-cubic trajectories of R9 and R10 change too, but no current
row rests on them except the torque track's carried entries (Ruckig-timed, unchanged).

**`rail_free`'s mounting plane (item A).** `rail_pillars`' floor (top 40 mm below the arm's mounting plane), added to
every problem (`scripts/add_rail_free_plane.py --write`). Dry run before writing this: 91 of 103 problems have a start
or goal in collision; the IK recovery of item 7d (same procedure, seeded per problem) finds a collision-free solution for
**6; 85 are dropped** (77 of their colliding ends put tool0 itself below the plane's top). The set keeps 18 problems,
too few for a subsample: **subsample `r13` is all 18** (7 of r9's 30 remain, 2 of them recovered).

**R13, planning again under G4** (`scripts/run_r13.sh`, through `scripts/run_r11.sh`, from a frozen worktree of the
commit that registers this; log `runs/logs/R13.log`; output `runs/r13/`; conditions as R12: one planner timed at a time,
8 GB disk floor, memory, load and GPU logged, kept tenth):
- **A:** `rail_free`, subsample `r13`, every entry (25), 5 runs per CPU entry, 3 per GPU entry.
- **B (UR):** the knot-timed entries with runs that failed on joint limits: on `mbm_ur5` (`r9`) CHOMP deterministic,
  STOMP, TrajOpt both settings, PyRoki, `curobo`, `curobo-patched`; on `rail_pillars` (`r12`) CHOMP deterministic.
- **C (Panda, `mbm_panda` r9 and the Panda example):** PTP and LIN (the re-judge changes PTP; both cheap), CHOMP
  deterministic and STOMP (runs failing on joint limits there), the four cuRobo v0.7 rows (LINEAR_CUDA changes; the
  others take minutes). Every other Panda entry is carried, marked `carried: <rule>; G4 changes no verdict of this
  entry's stored trajectories (G4 re-judge)`.
- Merged by `scripts/merge_r13.py` (as `merge_r12.py`).

**T8, the tracks under G4** (`scripts/run_t8.sh`, after R13; log `runs/logs/T8.log`):
- **Item D:** the Panda cycle (`mbm_panda`) and the Panda and UR5 scene-error sets: the straight line, every VAMP and
  OMPL entry and cuRobo V2 are planned again (their v0.5 records are moved to `runs/<track>/before_g4/`). With C, every
  other entry on the Panda track sets too; on the UR5 scene-error set the knot-timed entries with joint-limit failures.
  On `rail_pillars`' cycle, CHOMP deterministic (two legs failed on joint limits).
- Every other track record (UR5e cycle and scene error, UR5 scene error of the other entries) is a G3 record that G4
  judges identically, marked so. Cartesian: judged again (no planning; UR5e, no spline: identical). Torque: R13's runs
  where R13 planned, else as T7 (R12's runs; R9's stored trajectories for the carried Panda/UR5 entries, judged under G4).
- **If time or disk runs out**, the rows not planned are left out of the figures and the README, and LIMITATIONS says so.
- **Figures:** the pooled figures (fig_quality, fig_cost) pool the four sets with obstacles; `rail_free` gets its own
  Solved column and is last, after a separator, in fig_scenes and fig_time, with the reason in the captions.

**Expected,** written now: `rail_free` becomes harder only near the plane (18 problems; most sampling planners near
all); B lifts the UR5 rows of PyRoki and TrajOpt (example settings) by several points; on the Panda, PTP solves nothing
and the rest moves by at most a few runs. Expectations, not rules.

### R13/T8 resumption (registered 2026-12-06 11:16, before anything is planned again)

The board restarted at about 11:08 on 2026-12-06, during R13. **Measured before the restart** (`runs/logs/R13.log`,
`runs/r13/`): every `rail_free` entry (25, group A, 06:40 to 08:18); on `mbm_ur5` CHOMP deterministic, STOMP, TrajOpt
and TrajOpt-margin (group B, 08:18 to 09:49). These are kept as they are and not run again. **Not measured:** `mbm_ur5`
PyRoki (started 09:50; its partial output, 7 trajectory files and no measurement, is moved unmeasured to
`runs/r13/before_restart/` and the entry is planned again from its first query), `curobo` and `curobo-patched` on
`mbm_ur5`, CHOMP deterministic on `rail_pillars`, and group C (the Panda). T8 had not started; it runs whole, as
registered, after R13.

**Resumed** with the same scripts (`run_r13.sh`, which skips every entry whose measurement is durable) from a frozen
worktree of the commit that registers this. The only change: because the owner may be using the board, before every
timed planner (R13) and every track step (T8) the scripts wait while the 1-minute load average is above 2 or the GPU is
busy (`scripts/gpu_idle.py`), checking every 5 minutes and logging each wait (`LOAD_MAX=2`; `board_ok` in
`scripts/run_r11.sh` and `scripts/run_t8.sh`). T8's torque step uses `scripts/torque_t8.py` (R13's runs where R13
planned, as registered above). No rule, entry, subsample, seed count or measure changes.

### R13 result (2026-12-06 06:40 to 11:08, then, after the restart, 11:16 to 15:47; merged 15:47)

From `runs/r13/results/*.json` merged into `results/` by `scripts/merge_r13.py`; log `runs/logs/R13.log`. After the
restart four load waits were logged (13:27, 13:33, 13:44, 15:02; each cleared at the next 5-minute check), each just
after R13's own measuring step; no planner was timed above a load of 2. Solved (R2) under G4, against the row it
replaces (G3):
- **A, `rail_free` (18 problems with the mounting plane, subsample `r13`):** every entry that plans solves 16 of the 18
  (80/90 CPU, 48/54 cuRobo V2, 42/54 cuRobo v0.7 and its patched build, 43/54 PyRoki); before, on 30 problems without
  the plane, 150/150. The two problems no entry solves are both IK-recovered ones (`random_82`, `random_86`): VAMP,
  OMPL and cuRobo return no path and the straight line collides. Not investigated further. PTP, LIN and the CUBIC
  diagnostic solve none, as before.
- **B, `mbm_ur5` (r9):** CHOMP deterministic 195 → 220/350, STOMP 64 → 72/350, TrajOpt example settings 170 → 190/350,
  TrajOpt defaults 5 → 5/350, PyRoki 4 → 15/210, `curobo` 39 → 56/210, `curobo-patched` 40 → 49/210. **`rail_pillars`
  (r12):** CHOMP deterministic 105 → 110/150. No run of these rows fails on joint limits any more.
- **C, `mbm_panda` (r9):** PTP 25 → 0/350 (start and end acceleration, and jerk); LIN 0 → 0; CHOMP deterministic
  240 → 245/350; STOMP 154 → 155/350; `curobo` and `curobo-patched` 201 → 201/210; `curobo-default` (diagnostic)
  168 → 140/210 (61 runs beyond the slow-down cap on acceleration and jerk); CUBIC (diagnostic) 0 → 0. **Panda
  example:** PTP 5 → 0/30, `curobo-default` 20 → 17/30, the others unchanged.

### T8 amendment 1: legs that are no motion (registered 2026-12-06 21:58, after T8's planning, before any figure uses it); the heading first said 22:20, a time typed ahead of the clock

T8 finished at 21:56 (result below). Reading its Panda cycle records showed that each of the Panda cycle set's six
"approach" legs starts exactly where it ends (largest joint difference 0.0 rad; the UR5e cycle sets have none). An
entry that answers such a query with a single sample (the straight line, PTP, LIN, every VAMP and OMPL entry: Ruckig
over zero distance) fails it as "too short" (third review, item 7a: fewer than 7 samples), and so completes no Panda
cycle; entries that return a fixed-length trajectory pass it. Before T8 these rows were v0.5 records, judged before the
"too short" rule, so this did not show. It measures the time law's answer to a non-question, not planning. **Amendment:**
in the cycle track's summary (`tracks/cycle.py`, `summarize`) a leg whose start equals its goal (largest joint
difference ≤ 10⁻⁹ rad, listed per set as `legs_no_motion` in `results/tracks/cycle.json`) is not part of its cycle, for
every entry alike: it counts neither for completion nor in cycle time, planning time or determinism. The records keep
every leg as measured; the gate is unchanged (a real trajectory under 7 samples still fails). Nothing is planned again.
The caption of fig_cycle says so.

### T8 result (2026-12-06 15:47 to 21:56; marked, re-judged and drawn 21:56 to 22:45)

Log `runs/logs/T8.log` (board log `T8_board.log`); no load wait was needed (load ≤ 2 and GPU idle before every step).
Records replaced are in `runs/<track>/before_g4/`. After T8, `scripts/mark_gate_rules.py --g4` marked 1,470 cycle and
1,036 scene-error records `G3, identical under G4` (UR robots, no joint-limit failure) and left no G3 record unmarked.
**No v0.5 record remains in the cycle or scene-error track (item D).**
- **Cycle, Panda (every entry, G4), with amendment 1:** cycles completed out of 6 are unchanged for every entry but
  cuRobo v0.7's LINEAR_CUDA diagnostic (3 → 0, acceleration beyond the slow-down cap): VAMP 5, 4, 5, 5, 6; OMPL
  RRT-Connect 6, fine 6, PRM 3, KPIECE 2, RRT\* 2, BIT\* 2; cuRobo v0.7 4, patched 4; cuRobo V2 5; CHOMP deterministic 2;
  STOMP 1; TrajOpt example settings 3; the straight line, PTP, LIN, CHOMP, TrajOpt defaults and PyRoki 0. Without the
  amendment every entry that answers a zero-length query with a single sample completes none (above). Over the 14
  cycles of the figure: VAMP RRT-Connect 13, OMPL RRT-Connect 14, cuRobo v0.7 8, cuRobo V2 12, PyRoki 2, as in T7.
  **Correction (fifth review):** "unchanged for every entry but LINEAR_CUDA" was wrong for CHOMP deterministic. Its
  Panda cycles were 0 of 6 as recorded and 2 of 6 only because amendment 1 as first written dropped its six approach
  legs, which it failed with its own error (CHOMP error code −2), in T8 and before it. Under the revised amendment
  (below) CHOMP deterministic completes 0 of 6 Panda cycles and 2 of the figure's 14, as before T8; every other number
  in this paragraph stands.
  **`rail_pillars` CHOMP deterministic** (B): 0 of 2 open cycles before and after; its legs solved 22 → 24 of 30.
- **Scene error, solved runs (of 56) and of them colliding with the true scene, before → after:** Panda: PTP 7 → 0;
  OMPL PRM 46 (14) → 40 (15); CHOMP deterministic 38 (0) → 42 (3); PyRoki 7 (0) → 9 (1); LINEAR_CUDA (diagnostic)
  39 → 28; every other Panda entry the same counts as its v0.5 record. UR5: CHOMP deterministic 13 (0) → 27 (1),
  STOMP 18 (3) → 19 (4), TrajOpt example settings 30 (9) → 31 (9), PyRoki 0 → 3 (0), cuRobo v0.7 10 (1) → 15 (1), patched
  11 (1) → 15 (1), OMPL PRM 39 (9) → 41 (14); the straight line, VAMP, the other OMPL entries and cuRobo V2 the same counts.
- **Torque:** R13's records where R13 planned (every `rail_free` entry; the B and C entries), R12's elsewhere on the
  UR5e sets, R9's stored Panda and UR5 trajectories judged under G4 for the entries planned in neither; R12's Panda rows
  of CHOMP, TrajOpt both settings and PyRoki carried (G4 changes none of their stored verdicts). **Cartesian:** judged
  again under G4, no planning.
- **G4 re-judge, final file** (`results/diagnostics/g4_rejudge.json`, 22:28, from the committed code): identical to the
  dry run registered above (6,894 trajectories, 340 changes: R12's tenth as stated there; the rest are R9's and R10's
  clamped-cubic trajectories of the spline-timed entries and the Panda example's oldest files, which no current row rests
  on). Every carried row's own source: 1,607 trajectories, 0 changes (fig_quality caption; this replaces the earlier
  caption's 4,007, which counted G3's sources).

### T8 amendment 1, revised after the fifth review (2026-12-07; no planning, records unchanged)

The fifth review (`~/review/pb5/REVIEW5.md`, `cycle_amend.log`) found that amendment 1 as first written was not
neutral. It dropped every no-motion leg, whatever the entry did with it. For the entries that answer such a leg with
a single sample (failed only as "too short") that is the fair treatment. But CHOMP deterministic does not answer it:
MoveIt CHOMP reports "did not find a collision-free trajectory (error code −2)" on all six Panda approach legs, in T8
and in the records before it. Dropping those legs removed six genuine planner failures and raised CHOMP
deterministic's cycles completed from 2 of 14 to 4 of 14 in fig_cycle (Panda 0 → 2 of 6), in its favour, after T8's
data were in. **Revised rule** (`tracks/cycle.py`, `no_motion_failed` and `summarize`; `scripts/figs.py`, fig_cycle): a leg
whose start equals its goal counts as passed, at no time, only when the planner answered it (returned a trajectory,
even a single sample); a leg the planner failed with its own error (nothing returned) stays failed, and its cycle is
not completed. Cycle time, planning time and determinism still leave every no-motion leg out, for every entry. Result:
CHOMP deterministic 0 of 6 Panda cycles, 2 of 14 in the figure; every other entry as under amendment 1 as first written,
which is what the review's "fix" column gives. A test covers the rule
(`tests/test_cycle.py`, `test_a_zero_length_leg_the_planner_failed_with_its_own_error_counts_as_failed`).
