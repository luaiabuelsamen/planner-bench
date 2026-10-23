# cuRobo v0.7: joint-space planning fails when a fixed base sits just above a table

On the UR5e example, cuRobo v0.7.7 failed five of six queries with `DT_EXCEPTION` ("dt exceeded maximum allowed trajectory dt"). Raising `maximum_trajectory_dt` did not help. The cause is in cuRobo's Newton/L-BFGS optimizer. It is present at the v0.7.7 commit used here (`ebb7170`) and in the last v0.7 release, `v0.7.8`.

## Mechanism

1. **A constant cost.** The UR5e's base is fixed and covered by 21 collision spheres reaching down to its mounting face, 2 mm above the `mount` box. Those spheres stay inside the collision activation distance (25 mm) for the whole trajectory. They add a cost that no change of joint values can reduce.
2. **Over the initial best cost.** In the finetune stage, collision is weighted 1e6, and the total cost stays above 5e6. `NewtonOptBase` starts each solve with `best_cost = 5e6` and keeps `best_q` from a zero-initialized buffer. A solution replaces `best_q` only if its cost beats `best_cost`. On the UR5e query `bin_approach`, the finetune optimizer's `best_cost` was still exactly 5,000,000 after the solve.
3. **Zeros returned.** No iterate is ever accepted, and the optimizer returns the zero buffer: a trajectory that holds the start for two steps, then jumps to q = 0 and stays there.
4. **Retries reseeded with zeros.** `MotionGen`'s finetune retries reseed from that output (`optimized_seeds`), so every retry starts from zeros too.
5. **A misleading status.** The final status, `DT_EXCEPTION`, comes from retiming the jump to q = 0. Timed to the limits, it would need a time step above 0.5 s.

The main trajectory-optimization stage, with collision weighted 1e5, had succeeded on the same query, with cost 7.0e5.

## Evidence

- **Remove the `mount` box,** or lower it so the gap to the base spheres is 7 mm or more: cuRobo solves the queries.
- **Gaps of 2–5 mm** fail. Changing the jerk limit (500 → 5000), the acceleration limit (12 → 50) or the joint ranges (±2π → ±π) does not help.
- **The same failure on stock assets:** cuRobo's own `franka.yml`, with the base `panda_link0` covered by 16 spheres (instead of 2) 6 mm above a table, fails a 0.5 rad joint move with `DT_EXCEPTION`. With 8 base spheres, or at a 20 mm gap, it succeeds.

## Fix

In `src/curobo/opt/newton/newton_base.py`, start `best_cost` at +inf instead of 5e6, so the first iterate is always accepted. The CUDA `update_best` kernel accepts a new solution when `(best - cost) > delta_threshold && cost < best * relative_threshold`. Both comparisons are well defined with `best = +inf`.

```diff
--- a/src/curobo/opt/newton/newton_base.py
+++ b/src/curobo/opt/newton/newton_base.py
@@ -126,7 +126,7 @@ class NewtonOptBase(Optimizer, NewtonOptConfig):
 
     def _shift(self, shift_steps=1):
         # TODO: shift best q?:
-        self.best_cost[:] = 5000000.0
+        self.best_cost[:] = float("inf")
         self.best_iteration[:] = 0
         self.current_iteration[:] = 0
         return True
@@ -160,7 +160,10 @@ class NewtonOptBase(Optimizer, NewtonOptConfig):
         with profiler.record_function("newton/reset"):
             self.i = -1
             self._opt_finished = False
-            self.best_cost[:] = 5000000.0
+            # +inf, not a fixed large value: if every cost stayed above that value (e.g. a large
+            # constant collision cost from fixed base spheres near an obstacle), no iterate would be
+            # accepted and the zero-initialized best_q would be returned as the solution.
+            self.best_cost[:] = float("inf")
             self.best_iteration[:] = 0
             self.current_iteration[:] = 0
 
@@ -472,10 +475,9 @@ class NewtonOptBase(Optimizer, NewtonOptConfig):
             dtype=self.tensor_args.dtype,
         )
         self.best_cost = (
-            torch.ones(
-                (n_problems, 1), device=self.tensor_args.device, dtype=self.tensor_args.dtype
+            torch.full(
+                (n_problems, 1), float("inf"), device=self.tensor_args.device, dtype=self.tensor_args.dtype
             )
-            * 5000000.0
         )
         self.best_q = torch.zeros(
             (n_problems, self.d_opt), device=self.tensor_args.device, dtype=self.tensor_args.dtype
```

**Results with the fix:**
- **UR5e example:** cuRobo solves 4 of 6 queries, all passing the gate (`docs/results_ur5e_curobo_fixed.json`). The other two:
  - `shelf_mid_to_side` has no solution (see the README).
  - In `pillars_left_to_right`, the goal lies inside the lamp's bounding box, which is how cuRobo receives sphere obstacles.
- **Panda example:** unchanged, 5 of 6.
- **cuRobo's tests:** 46 pass with the fix, covering joint-space motion generation, trajectory optimization, IK, MPC, CUDA graphs, pose reaching and a new fixed-base test. Without the fix, the new test fails.

**Left out of the fix.** Also starting `best_q` at the seed, so that an optimizer accepting no iterate returns its seed, made two of cuRobo's collision-free IK tests fail (8 of 10 solved, 9 required).
