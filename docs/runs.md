# Runs

Each run behind a figure or table in this repository, written down before it was run. Changes to a plan are logged under it before they are applied.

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
