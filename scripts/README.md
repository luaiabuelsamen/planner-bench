# scripts/

Run from the repository root.

| folder | what is in it |
|---|---|
| build/ | building the planners that are not pip packages: VAMP modules, the OMPL, CHOMP and Cartesian drivers (C++), and the STOMP, TrajOpt and Descartes Docker images |
| sets/ | making the problem sets and their robot models: importing the MotionBenchMaker sets, the UR5e sphere models, subsamples, the track problem files, the torque track's dynamics models |
| run/ | running and collecting: `plan.sh` (plan entries on sets, one timed at a time), `merge.py` (a run's rows into `results/`), `torque_from_runs.py` (the torque track from stored runs), the GPU-idle check, the URSim controller |
| rejudge/ | `rejudge.py`: every stored trajectory the results rest on, judged again by the current gate (no planning) |
| figures/ | `figs.py` and `fig_system.py`: every figure in docs/figs/ from `results/` |
| diagnostics/ | re-running a stated diagnostic (cuRobo interpolation, cuRobo QUINTIC, OMPL overhead, Panda foam spheres); these plan, so they need the planners |
| history/ | scripts that reproduce one past step only; see its README |
