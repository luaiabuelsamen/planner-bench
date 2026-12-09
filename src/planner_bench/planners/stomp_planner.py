"""STOMP: the ros-industrial `stomp` library, with a task modelled on MoveIt 2's stomp_moveit, in a Docker container.

Build the image with scripts/build/build_stomp.sh (nothing is installed on the host) and add the entry:  stomp: {seeds: 3}
The adapter starts one container per planner instance (`docker run --rm -i IMAGE`) and talks to the driver in it
(scripts/build/stomp_driver/main.cpp) over stdin/stdout; closing stdin ends the driver and removes the container.

What is the stomp library (github.com/ros-industrial/stomp 0.1.2, commit d6d2ed8, built from source, unmodified):
  the optimiser `stomp::Stomp`: the straight joint-space line as the initial trajectory, the rollout bookkeeping
  (reuse of the best old rollouts), the control (acceleration) cost, the probability weighting, the update, the
  iteration cap and the stop at the first valid trajectory; and `stomp::generateSmoothingMatrix`, used by the filter.

What re-implements stomp_moveit's task (MoveIt 2 main at 8c99e52, moveit_planners/stomp; it is not built here, see
below), written in scripts/build/stomp_driver/main.cpp as one `stomp::Task`:
  - noise (noise_generators.hpp): per joint, a Gaussian with covariance (A^T A)^-1 of the five-point acceleration
    stencil scaled to a largest entry of 1, times the joint's stddev, zero at the first and last timestep;
  - cost (cost_functions.hpp): penalty 1.0 at a colliding waypoint; a valid waypoint's straight segment to the next
    one is checked every 0.05 rad (joint-space L2 norm, at least at its middle), and the first colliding sample puts
    the penalty on the two waypoints in proportion; each run of invalid waypoints then has its total cost spread
    over its neighbourhood with a Gaussian. A trajectory is valid when no state checked this way collides;
  - update filter (filter_functions.hpp): the update is multiplied by the library's smoothing matrix (dt = 1), then
    joint position bounds are enforced;
  - the time limit (stomp_moveit_planning_context.cpp): a second thread calls `Stomp::cancel()`.

Where this task differs from stomp_moveit's:
  1. Collision model. stomp_moveit asks MoveIt's planning scene (`isStateColliding`: FCL on the robot's collision
     geometry, with the SRDF's allowed pairs). Here a state collides iff a sphere of the shared model penetrates an
     obstacle (exact signed distance to boxes, spheres and cylinders: scene.py's formulas) or a checked sphere pair
     overlaps: the gate's rule, with FK from the shared URDF's joints. No padding, no clearance cost.
  2. Fixed end points. stomp_moveit's smoothed update is not zero at the first and last timestep, so its start and
     goal drift a little each iteration. Here the update is set to zero at both, so the trajectory starts at the
     query's start and ends at its goal exactly.
  3. Joint limits. stomp_moveit's filter chain hands the smoothed *update* to `enforcePositionBounds`, so it clamps
     the update itself to the joint's position bounds and not the positions (for a joint whose range excludes zero,
     such as panda_joint4, that pushes the whole joint row, end points included, by at least the bound every
     iteration). Here the updated positions are clamped: update = clamp(positions + update) - positions. Noisy
     rollouts are not clamped or penalised for limits (as in stomp_moveit); the optimised trajectory, which is the
     only thing returned, is always within limits.
     `params: {literal_update_filter: 1}` switches differences 2 and 3 off: stomp_moveit's filter as written.
  4. Noise seed. stomp_moveit draws from `rsl::rng()` (one generator per thread, seeded from the system). Here each
     plan has its own std::mt19937 seeded with the run's seed index, so run k is reproducible.
  5. Not used: path constraints (stomp_moveit adds a constraint cost when the request has them), seed trajectories
     from the request, and the visualisation callbacks.
  6. After STOMP: stomp_moveit returns the waypoints to MoveIt's pipeline, whose response adapters time them. Here
     the num_timesteps positions go through the same step as CHOMP's (`spline_timed`: the harness spline, a quintic (C2 cubic up to v0.6), at the
     shortest duration within the shared limits). STOMP checked the straight segments between its waypoints, not the
     spline; the gate checks the spline at 1 kHz like everyone else's trajectory.

Parameters are stomp_moveit's defaults (DEFAULT_PARAMS) unless the entry sets them under `params:`; `stddev:` in the
entry is one value or one per joint.
"""
import subprocess
import time

import numpy as np

from . import Planner
from .chomp_planner import scene_lines, spline_timed

STOMP_COMMIT = "d6d2ed866d34f173017d775e523d9b289d80f843"    # ros-industrial/stomp tag 0.1.2 (scripts/build/stomp_driver/Dockerfile)

# moveit2 main (8c99e52), moveit_planners/stomp/res/stomp_moveit.yaml: the default_value of each parameter
DEFAULT_PARAMS = {"num_iterations": 1000, "num_iterations_after_valid": 0, "num_rollouts": 15, "max_rollouts": 25,
                  "num_timesteps": 40, "exponentiated_cost_sensitivity": 0.5, "control_cost_weight": 0.1, "delta_t": 0.1}
# moveit_planners/stomp/src/stomp_moveit_planning_context.cpp (createStompTask): hard-coded there, not parameters
DEFAULT_PARAMS.update({"collision_penalty": 1.0})            # getCollisionCostFunction(planning_scene, group, 1.0)
DEFAULT_STDDEV = 0.1                                         # const std::vector<double> stddev(n_joints, 0.1)
# moveit_planners/stomp/include/stomp_moveit/cost_functions.hpp: COL_CHECK_DISTANCE
DEFAULT_PARAMS.update({"interpolation_step_size": 0.05})
# ours: the time limit (MoveIt takes it from the request's allowed_planning_time; 10 s as for the CHOMP entry), and
# the switch back to stomp_moveit's update filter as written (differences 2 and 3 in the module docstring)
DEFAULT_PARAMS.update({"planning_time_limit": 10.0, "literal_update_filter": 0})

BIG = 1e30    # stands for an unlimited joint in the driver's model


def model_lines(setup):
    """The shared robot model as the driver reads it: the joint tree, the spheres, the checked pairs, the limits."""
    rob = setup.robot
    f = lambda a: " ".join(repr(float(x)) for x in np.ravel(a))
    frame = {rob.root: 0}
    col = {n: i for i, n in enumerate(rob.dof_names)}
    kind = {"revolute": 1, "continuous": 1, "prismatic": 2}
    lines = [f"dof {rob.dof}"]
    for j in rob.joints:                                     # parent before child; joint k's child is frame k + 1
        frame[j.child] = len(frame)
        lines.append(f"joint {frame[j.parent]} {kind.get(j.type, 0)} {col.get(j.name, -1)} "
                     f"{float(rob.fixed_values.get(j.name, 0.0))!r} {f(j.axis)} {f(j.origin[:3, :])}")
    for s in range(len(rob.sphere_radius)):
        lines.append(f"sphere {frame[rob.links[rob.sphere_link[s]]]} {f(rob.sphere_center[s])} {float(rob.sphere_radius[s])!r}")
    lines += [f"pair {int(a)} {int(b)}" for a, b in rob.self_pairs]
    lo, hi = np.clip(rob.lower, -BIG, BIG), np.clip(rob.upper, -BIG, BIG)
    lines += [f"limit {i} {float(lo[i])!r} {float(hi[i])!r}" for i in range(rob.dof)]
    return lines


def image_present(image):
    try:
        return subprocess.run(["docker", "image", "inspect", image], capture_output=True, timeout=30).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


class Stomp(Planner):
    label = "STOMP"
    seeded = True

    def __init__(self, setup, options):
        super().__init__(setup, options)
        self.image = self.options.get("image", "planner-bench/stomp:latest")
        if not image_present(self.image):
            raise RuntimeError(f"STOMP needs the Docker image {self.image}: build it with scripts/build/build_stomp.sh")
        self.proc = subprocess.Popen(["docker", "run", "--rm", "-i", "--network", "none", self.image],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        first = self._read_reply()
        if not first.startswith("ready"):
            raise RuntimeError(f"STOMP driver did not start: {first!r}")
        lines = model_lines(setup)
        if self._ask("\n".join([f"model {len(lines)}"] + lines)) != "ok":
            raise RuntimeError("STOMP driver rejected the robot model")
        self.params = dict(DEFAULT_PARAMS); self.params.update(self.options.get("params") or {})
        self.params["planning_time_limit"] = min(float(self.params["planning_time_limit"]), setup.budget_s)
        for k, v in self.params.items():
            if self._ask(f"param {k} {float(v)!r}") != "ok":
                raise RuntimeError(f"STOMP driver rejected parameter {k}")
        self.stddev = np.broadcast_to(np.asarray(self.options.get("stddev", DEFAULT_STDDEV), float), (setup.robot.dof,))
        if self._ask("stddev " + " ".join(repr(float(x)) for x in self.stddev)) != "ok":
            raise RuntimeError("STOMP driver rejected the noise stddev")

    def _read_reply(self):
        """The driver's next protocol line (anything else on stdout is skipped)."""
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("STOMP driver exited")
            line = line.strip()
            if line.split(" ")[0] in ("ready", "ok", "fail"):
                return line

    def _ask(self, text):
        self.proc.stdin.write(text + "\n"); self.proc.stdin.flush()
        return self._read_reply()

    def _rows(self, n):
        return np.array([[float(x) for x in self.proc.stdout.readline().split()] for _ in range(n)])

    def version(self):
        p = self.params
        return (f"stomp 0.1.2 ({STOMP_COMMIT[:7]}), stomp_moveit's task on the shared model, {int(p['num_timesteps'])} timesteps, "
                f"{int(p['num_rollouts'])} rollouts, at most {int(p['num_iterations'])} iterations, "
                f"noise stddev {float(self.stddev.max()):g}, limit {p['planning_time_limit']:g} s")

    def set_scene(self, scene):
        lines = scene_lines(scene)
        return self._ask("\n".join([f"scene {len(lines)}"] + lines)) == "ok"

    def check(self, scene, Q):
        """The driver's verdict on configurations Q (n, dof) in a scene: (valid (n,), scene distance, self distance)."""
        Q = np.atleast_2d(np.asarray(Q, float))
        if not self.set_scene(scene):
            raise RuntimeError("the driver rejected the scene")
        f = lambda a: " ".join(repr(float(x)) for x in a)
        reply = self._ask("\n".join([f"check {len(Q)}"] + [f(q) for q in Q]))
        if not reply.startswith("ok"):
            raise RuntimeError(reply)
        R = self._rows(len(Q))
        return R[:, 0] > 0.5, R[:, 1], R[:, 2]

    def plan(self, query):
        t0 = time.perf_counter()
        if not self.set_scene(query.scene):
            return None, {"status": "the driver rejected the scene"}
        f = lambda a: " ".join(repr(float(x)) for x in a)
        reply = self._ask(f"plan {int(self.seed)} {f(query.start)} {f(query.goal)}")
        w = reply.split()
        if w[0] != "ok":
            info = {"status": " ".join(w[4:]) or "failed", "t_plan_s": time.perf_counter() - t0}
            try:
                info.update(stomp_solve_s=float(w[1]), iterations=int(w[2]), final_cost=float(w[3]))
            except (IndexError, ValueError):
                info["status"] = reply[5:] or "failed"
            return None, info
        n = int(w[1])
        q = self._rows(n)
        info = {"stomp_solve_s": float(w[2]), "iterations": int(w[3]), "waypoints": n, "final_cost": float(w[4]),
                "valid_by_driver": bool(int(w[5]))}
        if not info["valid_by_driver"]:
            info.update(status="STOMP's result failed the driver's own check", t_plan_s=time.perf_counter() - t0)
            return None, info
        info["t_plan_s"] = time.perf_counter() - t0          # the planner's own output ends here; the spline is the harness's
        tr = spline_timed(q, self.setup.limits, self.setup.robot.lower, self.setup.robot.upper)
        return tr, info

    def close(self):
        proc = getattr(self, "proc", None)
        if proc is None or proc.poll() is not None:
            return
        try:
            proc.stdin.close()                 # EOF on stdin ends the driver, and --rm removes the container
            proc.wait(timeout=10)
        except Exception:
            proc.kill()

    def __del__(self):
        self.close()
