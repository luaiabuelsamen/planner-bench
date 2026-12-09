# Roadmap

What planner-bench covers today, what a survey of existing benchmarks says is missing, and the order the gaps were to be closed in. Written 2026-11-23; "Today" updated 2026-11-27 (after the four decisions of [decisions.md](record/decisions.md)).

## Today

Point-to-point planning in static, exactly known scenes: 16 planners in 22 planner entries beside 3 baselines, three arms (one of them also on a rail) on five problem sets, one 1 kHz check applied to every planner's timed trajectory, on a Jetson Orin NX.

The five tracks of the order of work below are built and have results ([results.md](results/index.md); `planner-bench track NAME`): payload and torque feasibility on every entry's stored trajectories; Cartesian tool paths with the track's own entries (Pilz, MoveIt's Cartesian path, cuRobo, Descartes with TrajOpt, and a baseline); controller in the loop on a subsample of UR5e trajectories; whole pick-and-place cycles and a scene-error sweep with every entry. The controller track is preliminary: it ran on an emulated controller simulator in one of its two modes ([LIMITATIONS.md](results/limitations.md)). What remains open is in [LIMITATIONS.md](results/limitations.md).

## What a survey of the field found

Claims here come from a literature and issue-tracker survey. Items marked (abstract only) were not read in full.

- **No neutral benchmark of timed trajectories exists.** MotionBenchMaker, OMPL's benchmarking and Planner Arena score geometric paths. The numbers for cuRobo, cuRobo V2 and VAMP are reported by their own authors on desktop GPUs.
- **Nothing public covers industrial motion.** No benchmark was found for Cartesian process paths, blending, robots on rails or positioners, or bin-picking cycle time.
- **Users are asking for an execution-level check.** MoveIt 2 issue 3849 shows a plan that passes its own check and then exceeds the acceleration limit by up to 1.36 times in the stream sent to the controller. Pilz issues 2909, 3292 and 3161 report linear moves drifting off the commanded speed and speed collapsing inside blended sequences.
- **Payload matters and nobody neutral measures it.** cuRobo V2's own paper reports planners that ignore torque limits dropping to 72 to 77% success with a 3 kg payload.
- **Robustness has no accepted protocol.** Perception noise, calibration error and execution on a real controller are each tested ad hoc, one paper at a time.
- **A vocabulary already exists.** ISO 9283 clause 8 names path accuracy, path repeatability, cornering deviations and path velocity characteristics. Those are measured-robot criteria, so they are borrowed here as definitions for planned and commanded paths, not claimed as measured accuracy.

## Order of work (all five done; the third is preliminary)

1. **Payload and torque feasibility** on the existing problems: inverse dynamics on stored trajectories, at several payloads.
2. **Cartesian industrial track:** lines, arcs and blended waypoint sequences, scored for path deviation, corner rounding and overshoot, and tool-speed accuracy and fluctuation.
3. **Controller in the loop** with the UR controller simulator: the commanded stream against the plan, and start latency. This measures whether a controller can realise the plan. The simulator has no real physics, so it is not an accuracy measurement.
4. **Whole-cycle measures:** planning plus motion time over pick-and-place sequences, worst-case latency, and determinism.
5. **Scene-error sweep:** obstacles shifted or inflated by a calibration error, scored against the true scene.

Not planned: moving obstacles and replanning (a different benchmark). Later: external axes.

## Compatibility targets

MotionBenchMaker problem sets in the form VAMP ships them, URDF and SRDF, MoveIt planning-scene YAML, and OMPL benchmark logs for Planner Arena.

## Sources

- MotionBenchMaker: https://github.com/KavrakiLab/motion_bench_maker
- OMPL benchmarking: https://ompl.kavrakilab.org/core/benchmark.html
- VAMP: https://github.com/KavrakiLab/vamp
- cuRobo report: https://nvlabs.github.io/curobo/v0.7.6/reports/curobo_report.pdf
- cuRobo V2: https://arxiv.org/html/2603.05493v2
- Motion Policy Networks: https://ar5iv.labs.arxiv.org/html/2210.12209
- MoveIt 2 issue 3849: https://github.com/moveit/moveit2/issues/3849
- Pilz issues: https://github.com/moveit/moveit2/issues/2909 , https://github.com/moveit/moveit2/issues/3292 , https://github.com/moveit/moveit2/issues/3161
- ISO 9283 contents: https://www.din.de/de/mitwirken/normenausschuesse/nam/veroeffentlichungen/wdc-beuth:din21:7658056/toc-7533002/download
- UR blends: https://www.universal-robots.com/articles/ur/circular-path-using-movepmovec/
- Tesseract planning: https://github.com/tesseract-robotics/tesseract_planning
