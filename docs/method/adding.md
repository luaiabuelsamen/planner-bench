# Adding a planner, a robot or a problem set

## A planner

1. **Write an adapter**: a class in `src/planner_bench/planners/` with one method that matters.

   ```python
   from ..traj import ruckig_through          # or build a Trajectory(q, qd, qdd) at 1 kHz yourself
   from . import Planner

   class Mine(Planner):
       label = "My planner"                   # its name in tables and plots
       seeded = True                          # reseed(k) changes the result (a sampling planner)

       def __init__(self, setup, options):    # build once; options come from the planners file
           super().__init__(setup, options)
           ...                                # setup.robot (spheres, limits, self-collision pairs), setup.limits

       def plan(self, query):                 # query.start, query.goal, query.scene (boxes, spheres, cylinders)
           path = ...                         # waypoints, or None
           if path is None:
               return None, {"status": "why"}
           L = self.setup.limits
           return ruckig_through(path, L["velocity"], L["acceleration"], L["jerk"]), {"t_plan_s": ...}
   ```

   - **Use the shared model.** Build your collision model from `setup.robot` and `query.scene`, with zero padding, so that a failure is the planner's and not the model's. `model_check()` can report how your model compares.
   - **Return what you would send to the robot.** `plan()` is timed as a whole, and its trajectory goes through the gate untouched.
   - **An improving planner** sets `anytime = True` and either puts `cost_trace: [(seconds, cost), ...]` in the info it returns or implements `trace(query)`.
2. **Register it** in `REGISTRY` in `src/planner_bench/planners/__init__.py`.
3. **List it** in `benchmark/planners.yaml`, with the interpreter it needs (`python:`) if it lives in its own environment. Give it a colour family and marker in `STYLE` in `src/planner_bench/plots.py`.
4. **Write the run down** in `docs/record/runs.md` before running it, then:

   ```bash
   planner-bench bench --planners mine     # runs it on every problem set, keeps the other planners' runs
   planner-bench report                    # regenerates docs/results/ and the figures
   ```

A test with a two-joint robot (`tests/data/`) is enough to check an adapter end to end: see `tests/test_adapters.py`.

## A robot

A robot is a URDF whose collision geometry is spheres, an optional SRDF, and limits.

1. **Spheres.** If your URDF has meshes, `scripts/sets/spherize_urdf.py` fits spheres that cover each link's collision mesh. [foam](https://github.com/CoMMALab/foam) and cuRobo's sphere-fitting tools are alternatives.
2. **A setup file**: robot, limits, scenes, queries, planners. `src/planner_bench/examples/ur5e_cell/setup.yaml` is a complete example, and `src/planner_bench/config.py` documents the format. Check it with `planner-bench check my_setup.yaml`.

   ```yaml
   robot:
     urdf: my_robot_spherized.urdf     # collision geometry as <sphere> elements (scripts/sets/spherize_urdf.py makes them)
     srdf: my_robot.srdf               # optional: <disable_collisions> pairs are not checked
   limits: {velocity: 3.14, acceleration: 12.0, jerk: 500.0}   # per joint, or one value for all
   budget_s: 30
   scenes:
     cell: {box: [{position: [0.6, 0, 0.3], half_extents: [0.2, 0.4, 0.02]}]}
   queries:
     - {name: over_the_table, scene: cell, start: [0, -1.57, 1.57, 0, 0, 0], goal: [1.2, -1.0, 1.2, 0, 1.0, 0]}
   planners:
     ptp: {}
     ompl-rrtconnect: {planner: ompl, algorithm: rrtconnect}
     curobo: {python: /path/to/curobo/env/bin/python}
   ```
3. **Per-planner needs.**
   - **VAMP** compiles each robot into the planner. Generate a module with [Cricket](https://github.com/CoMMALab/cricket) from the same URDF and SRDF and build VAMP with it: `scripts/build/build_vamp.sh DIR path/to/robot.hh` (about 2 minutes on the Jetson). The OMPL entries use the same module as their collision checker when it exists, and the slower NumPy model when it does not.
   - **cuRobo, PyRoki, CHOMP, PTP, LIN** build their models from the setup at run time.
4. **Run it:** `planner-bench run my_setup.yaml --seeds 5`.

## A problem set

A problem set is a directory with a `setup.yaml`. `planner-bench bench --sets <name>` then writes `results/<name>.json`.

- **Two tiers.** `src/planner_bench/examples/<name>/` holds the six-query examples behind `planner-bench demo` (`--sets demo`). `src/planner_bench/sets/<name>/` holds the full sets (`--sets full`), which the README table and the figures are about.
- **Many queries, each with its own scene:** put them in a JSON file next to the setup and name it with `problems: problems.json`. Each query has `name`, `start`, `goal`, an inline `scene`, and a `family`: the scene family it is reported under. `scripts/sets/import_vamp_bench_sets.py` writes this format.
- **A subsample** of a set is a named list of query names in `subsets.json` next to the setup, drawn by `scripts/sets/make_subsample.py` (stratified by family, seeded, never overwritten) and run with `--subset NAME`. Results record the subsample and the size of the whole set.

- **Generate queries by rule, not by hand,** and commit the generator (`scripts/sets/make_ur5e_example.py`). Do not pick queries by any planner's result.
- **Check that every query has a solution** (`tests/test_solvable.py` does this with a long VAMP run), and say so if that check favours a planner.
