# Running the benchmark

## The short version

```bash
pip install -e ".[vamp,ompl]"                 # the CPU planners with wheels or a short build
planner-bench demo                            # the Panda problem set, every planner that works here, about a minute
planner-bench bench --planners straight-line,ptp,lin,vamp,ompl-rrtconnect --seeds 5
planner-bench report                          # docs/results/ and results/figures/
```

- `planner-bench demo` and `planner-bench run SETUP.yaml` plan, gate and write `table.md`, `figure.png` and `results.json` into `planner_bench_out/`.
- `planner-bench bench` runs the planners of `benchmark/planners.yaml` on the two six-query examples (`--sets demo`, the default), on the five full problem sets (`--sets full`), or on the sets you name. `--subset r9` runs the pre-registered stratified subsample of each full set; the whole of them is about 1,700 problems and days of board time. `scripts/history/run_full.sh` is the full run as it was done here (one planner at a time, GPU idle checks, disk checks). Worker output (the 1 kHz trajectories) goes to `runs/<set>/<planner>/`; every measure goes to `results/<set>.json` (an example's to `results/examples/<name>.json`). Planners that already ran are kept, so you can add one at a time. `--collect-only` recomputes the measures from the stored trajectories without planning.
- `planner-bench report` writes every table and figure from `results/*.json`.

Each planner runs in its own process, with the interpreter and environment its entry names, so cuRobo can stay in its own CUDA environment.

## What needs runs/

`runs/` holds the trajectories and worker output behind the results (about 7 GB). It is **not in git**; it is kept
beside the repository and archived separately. `runs/MANIFEST.json` lists, for every results file and figure, the
`runs/` folders it was computed from, and marks which folders a current number rests on.

- **Need only `results/` (work in a fresh clone):** `planner-bench report` (docs/results/, results/summary.json,
  results/figures/, the generated blocks of README.md and docs/method/planners.md), `python scripts/figures/figs.py` and
  `python scripts/figures/fig_system.py` (docs/figs/), and the test suite.
- **Need `runs/`:** `planner-bench bench --collect-only` (a results file, again from the stored trajectories),
  `planner-bench track NAME --collect-only` (a track's results file), `python scripts/rejudge/rejudge.py`
  (results/diagnostics/rejudge_current_rule.json), `python scripts/run/torque_from_runs.py` (results/tracks/torque.json),
  `python scripts/run/merge.py` (a run's rows into results/) and `python scripts/diagnostics/curobo_interpolation.py`.
  Planning itself writes `runs/`: `planner-bench bench` and `scripts/run/plan.sh`.

## What each planner needs

| Planner entries | Needs | On the Jetson Orin NX (aarch64) |
|---|---|---|
| `straight-line`, `ptp`, `lin` | nothing | – |
| `vamp`, `vamp-prm`, `vamp-fcit`, `vamp-aorrtc`, `vamp-grrtstar` | `vamp-planner`, and a module for the robot | no wheel: `scripts/build/build_vamp.sh .vamp_build` compiles it with the modules of every bundled robot in about 3.5 minutes |
| `ompl-*` | `ompl` (PyPI) | wheel, installs in seconds |
| `chomp`, `chomp-det` | a ROS 2 install with MoveIt's CHOMP, and the driver: `scripts/build/build_chomp.sh` | Humble packages; the driver builds in about a minute |
| Cartesian track: `pilz`, `moveit-cartesian` | a ROS 2 install with MoveIt's Pilz planner and KDL kinematics plugin, and the driver: `scripts/build/build_cartesian.sh` | Humble packages (`ros-humble-pilz-industrial-motion-planner`); the driver builds in about two minutes |
| `stomp` | Docker; `scripts/build/build_stomp.sh` builds the image from source | under a minute on top of `ros:humble-ros-base` |
| `trajopt`, `trajopt-margin` | Docker; `scripts/build/build_trajopt.sh` builds tesseract's core and trajopt from source | about 8 minutes with three compile jobs; the image adds 21 MB to the base |
| Cartesian track: `descartes-trajopt` | Docker; `scripts/build/build_descartes.sh` adds descartes_light and a driver to the TrajOpt image | about 3 minutes; 0.4 MB on top of the TrajOpt image |
| Cartesian track: `curobo` | the cuRobo v0.7 environment above | lines with a fixed orientation only |
| `pyroki` | `pyroki`, JAX, a GPU for useful speed | three fixes, below |
| `curobo`, `curobo-patched` | `nvidia-curobo` v0.7 and CUDA | its own venv with NVIDIA's Jetson PyTorch |
| `curobo-v2` | cuRoboV2 (v0.8, from source) and CUDA | a second venv: it shares the import name `curobo` with v0.7 |

`benchmark/planners.yaml` refers to machine paths through environment variables:

```bash
export VAMP_BUILD=$PWD/.vamp_build
export CHOMP_DRIVER=$PWD/.chomp_build/chomp_driver
export CARTESIAN_DRIVER=$PWD/.cartesian_build/cartesian_driver   # Pilz and computeCartesianPath, for `planner-bench track cartesian`
export PYROKI_PYTHON=/path/to/pyroki-venv/bin/python
export PYROKI_SITE=/path/to/pyroki_site                     # the sm_87 shim, below
export PYROKI_CUDNN=/path/to/pyroki-venv/lib/python3.10/site-packages/nvidia/cudnn/lib
export CUROBO_PYTHON=/path/to/curobo-venv/bin/python
export CUROBO_SRC=/path/to/curobo/src                       # v0.7.7 as released
export CUROBO_PATCHED_SRC=/path/to/patched/curobo/src       # with docs/method/curobo_newton_fix.md applied
export CUROBO_V2_PYTHON=/path/to/curobo-v2-venv/bin/python  # cuRoboV2 (v0.8), its own environment
```

## GPU planners on a Jetson

**Check the GPU is idle first:** `python scripts/run/gpu_idle.py` watches the GPU load for a minute and exits non-zero if anything is using it.

**PyRoki needs three Jetson-specific fixes.** The PyPI JAX CUDA plugin ships no sm_87 (Orin) kernels for a few hand-written ops, and JetPack 6.2's cuDNN is older than the plugin requires.
- `pyroki_site/sitecustomize.py` routes LU and the batched triangular solves to JAX's pure-XLA lowerings. It is in [vamp-bench](https://github.com/luaiabuelsamen/vamp-bench/tree/master/bench/pyroki_site).
- cuDNN 9.8 comes from the `nvidia-cudnn-cu12` wheel, installed in the venv only.
- XLA autotuning is off (`XLA_FLAGS=--xla_gpu_autotune_level=0`). Its redzone kernel has no sm_87 image; turning it off changes speed, not results.
- `XLA_PYTHON_CLIENT_PREALLOCATE=false` matters on a Jetson. Without it, JAX takes about 75% of the memory that the CPU shares.

On a desktop GPU with a current JAX, the `pyroki` entry needs only `python:`. The older single-setup recipe is in [jetson_gpu_setup.md](jetson_gpu_setup.md).

## Tests

```bash
pip install -e ".[test]"
pytest -q        # CPU only; the VAMP, OMPL and CHOMP tests run when those are installed
```

## Tracks

Each track writes `results/tracks/NAME.json`; `planner-bench report` then adds its page to `docs/results/`, and `python scripts/figures/figs.py` draws its figure. What each measures: [measures.md](measures.md). What was run: [runs.md](../record/runs.md), T1 to T5.

| Track | Command | Needs | Time on the Jetson |
|---|---|---|---|
| Payload and torque | `planner-bench track torque --jobs 4` | `pip install pin` (Pinocchio; aarch64 wheel), and the stored trajectories of a `bench` run in `runs/` | under a minute |
| Cartesian tool paths | `planner-bench track cartesian` | per entry of `benchmark/cartesian.yaml`: the MoveIt driver (`scripts/build/build_cartesian.sh`), the Descartes image (`scripts/build/build_descartes.sh`, after `scripts/build/build_trajopt.sh`), cuRobo's environment | about 5 minutes |
| Controller in the loop | `scripts/run/ursim_controller.sh start`, then `URSIM_HOST=... planner-bench track controller` | Docker, the image `universalrobots/ursim_polyscopex`, QEMU for amd64 on an arm64 host, about 3 GB of free memory, and Universal Robots' RTDE client: `pip install git+https://github.com/UniversalRobots/RTDE_Python_Client_Library.git` | about 30 minutes per mode (`CONTROLLER_MODE=stream` or `program`) |
| Whole cycles | `planner-bench track cycle` | the planners of `benchmark/planners.yaml`, as for `bench` | hours: every planner, 90 legs, twice |
| Scene-error sweep | `planner-bench track scene-error` | the same | hours: every planner, 140 problems |

- `--planners a,b` runs some entries only; `--collect-only` rebuilds the results file from what is in `runs/`.
- The cycle and scene-error tracks delete each planner's trajectories once they are measured and keep one record file per planner (`runs/tracks/cycle/records/`, `runs/tracks/scene_error/records/`).
- The problems of the Cartesian, cycle and scene-error tracks are generated once, from fixed seeds, by `scripts/sets/make_cartesian_problems.py`, `scripts/sets/make_cycle_problems.py` and `scripts/sets/make_scene_error_problems.py`; they are committed, so there is no need to run these.
- The controller simulator here runs only the controller container, under emulation, with its images in memory: `scripts/run/ursim_controller.sh` says why and what that leaves out.

### Controller track on an x86 machine

The controller track is preliminary (docs/record/decisions.md, decision 4): on the Jetson it ran under processor emulation,
in one of its two modes, and it is not run there again. Universal Robots' simulator image is amd64 only and runs
natively on an x86-64 Linux machine with Docker; Universal Robots runs it in the CI of its own client library on
GitHub's `ubuntu-24.04` runners. Pull the image when you run the track; do not store it with the benchmark or pass it on
(its licence is not stated).

```bash
pip install -e ".[ompl,torque]"
pip install git+https://github.com/UniversalRobots/RTDE_Python_Client_Library.git
scripts/build/build_vamp.sh .vamp_build && export VAMP_BUILD=$PWD/.vamp_build          # VAMP with the UR5e modules
# 1. trajectories to send: the UR5e set with pillars (add the GPU, ROS and Docker entries you have installed)
planner-bench bench --sets ur5e_pillars --subset r11 --planners vamp,ompl-rrtconnect --seeds 1
planner-bench track cartesian --planners lin
# 2. the simulator, pulled now
docker pull universalrobots/ursim_polyscopex:10.14.0
scripts/run/ursim_controller.sh start UR5e                  # prints URSIM_HOST=...
# 3. both modes, then the controller's own log, then stop it
URSIM_HOST=<address> CONTROLLER_MODE=stream planner-bench track controller
URSIM_HOST=<address> CONTROLLER_MODE=program planner-bench track controller
scripts/run/ursim_controller.sh log > runs/tracks/controller/controller.log
scripts/run/ursim_controller.sh stop
```

On an x86 host the inner images run natively, so the emulation and memory warnings in `scripts/run/ursim_controller.sh`
do not apply; its other settings were written for the Jetson's kernel and have not been tried on x86. The same steps
run on GitHub's runner with `.github/workflows/controller.yml`, which starts only when someone starts it by hand
(workflow_dispatch), so it uses no minutes otherwise; its results come back as an artifact. Planners that a CPU-only
runner cannot run are left out of the track's subsample there.

## Other tools

```bash
planner-bench export-ompl --out results/ompl      # one OMPL benchmark log per problem set
ompl_benchmark_statistics.py results/ompl/*.log -d benchmark.db   # OMPL's script: the database Planner Arena loads
planner-bench import-mbm problems.pkl --urdf robot_spherized.urdf --srdf robot.srdf --acceleration 12 --jerk 500 --out my_set
```

- The OMPL logs were read back with the log reader of OMPL 1.6.0 into its SQLite database; uploading that to Planner Arena was not tried. In these logs `time` is the time to an executable trajectory and one "planner" covers many queries: see `src/planner_bench/ompl_log.py`.
- `import-mbm` reads MotionBenchMaker problem sets in the form VAMP ships them (`resources/<robot>/problems.pkl`). It reproduces the bundled Panda set from VAMP's file (`tests/test_mbm.py`). A pickle runs code when loaded: only import files you trust.
