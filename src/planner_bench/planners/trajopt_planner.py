"""TrajOpt (tesseract-robotics/trajopt: sequential convex optimisation, trajopt_sco's trust-region SQP with OSQP),
through a small C++ driver that runs in a Docker image.

The image (scripts/build/build_trajopt.sh -> planner-bench/trajopt:latest) holds tesseract's core libraries and trajopt,
built from source, and the driver (scripts/build/trajopt_driver). One container is started per planner instance, in the
constructor, and spoken to over stdin/stdout; it ends when its stdin closes. No ROS node runs and tesseract_planning
is not built: the driver builds the problem the way tesseract_planning's TrajOptMotionPlanner does for one
joint-to-joint freespace move with its default profiles. Entry:  trajopt: {}   (options: image, params, model_check_samples)

Problem: N states (default 11) from start to goal. Start and goal are fixed timesteps with a joint position
constraint; the seed is the straight joint-space line; one collision term as a cost and one as a constraint over the
free states; joint velocity, acceleration and jerk costs with target 0; joint limits from the URDF as variable
bounds. TrajOpt is a local optimiser with one seed: where the straight line is deep inside an obstacle it is expected
to fail, and that is reported as it comes. A result counts as planned only when the optimiser reports OPT_CONVERGED
(TrajOptMotionPlanner's own rule); anything else returns no trajectory, with the status.

The N states become a 1 kHz trajectory exactly as CHOMP's do: the harness spline (quintic; C2 cubic up to v0.6) at even time steps, at the smallest
duration within the shared velocity, acceleration and jerk limits (chomp_planner.spline_timed).

Where TrajOpt's collision handling differs from the shared model (the gate checks every 1 ms sample of the returned
trajectory against the shared spheres and exact obstacle shapes, with no margin):

  1. Geometry is the same. The driver loads the shared spherized URDF into a tesseract Environment (visuals and any
     non-sphere collision geometry removed, as the shared model ignores them), with an SRDF that disables exactly the
     link pairs the shared model does not check; obstacles are tesseract Box, Sphere and Cylinder primitives.
     model_check() measures the agreement of tesseract's zero-margin contact test with the shared model on random
     configurations and reports it in the run's metadata.
  2. Checker: Bullet, through tesseract's BulletDiscreteBVHManager. Sphere-to-primitive distances come from Bullet's
     GJK/EPA, an iterative convex solver, not from closed-form distances, so verdicts could differ at touching
     distance. Measured on the two examples (300 random configurations in each of their 9 scenes): every verdict
     agreed, and the smallest distances differed by at most 3e-6 m. model_check() repeats this for each run's first
     scene. That any remaining difference comes from GJK/EPA's tolerances is inferred, not traced.
  3. Safety margin: none. tesseract_planning's default TrajOptCollisionConfig sets no margin of its own, so the
     environment's applies, and a tesseract Environment built from a URDF and SRDF without <collision_margins> has
     margin 0 (measured: the driver's `info` reports default_margin=0). The collision cost and constraint are a hinge
     on (margin - distance), so with margin 0 they are zero until a sphere penetrates: TrajOpt is content with a
     trajectory that touches an obstacle. `collision_margin_buffer` (0.01 m) only widens the contact query so that
     nearby pairs get a gradient; it adds no clearance.
  4. Discrete in time: with the default evaluator (DISCRETE) the collision terms see the N optimised states only,
     nothing between them. The gate checks the whole motion. So a converged result can pass between two states
     through an obstacle. The driver reports this itself (info["lvs_check_passed"]): tesseract's LVS_DISCRETE check
     along the straight joint-space lines between the states, the check tesseract_planning runs after a planner.
     Other evaluators (LVS_DISCRETE, CONTINUOUS, LVS_CONTINUOUS) are available through `params:` and are not the
     default profile.
  5. The gate checks the spline through the N states, TrajOpt the states (and, in its LVS check, straight lines
     between them). A cubic spline through 11 states leaves the straight lines between them, so the two can differ
     either way: in the UR5e smoke test one result's straight lines went 0.8 mm into a shelf board while its spline
     cleared it by 0.3 mm. How far the spline departs from the lines in general was not measured.
  6. Convergence tolerance: the collision constraint counts as met within cnt_tolerance (1e-4), so a converged state
     may penetrate by up to about 0.1 mm (info["states_min_distance_m"] gives the measured value per plan).
  7. Fixed start and goal states are excluded from the collision terms (tesseract_planning passes them as
     fixed_steps), and the robot's static links (the base) are never tested against obstacles, since tesseract tests
     only pairs with a moving link. The shared model tests every sphere. model_check()'s comparison includes the
     static links so that it compares the same pairs.
  8. Self-collision uses the same link pairs as the shared model, through the SRDF.

Parameters are the defaults of tesseract_planning 0.35.0 and trajopt 0.35.0 (DEFAULT_PARAMS names the source of each)
unless the entry sets them under `params:`. Nothing was tuned on which queries succeed.
"""
import os
import shutil
import subprocess
import tempfile
import time
import weakref
import xml.etree.ElementTree as ET

import numpy as np

from . import Planner
from .chomp_planner import moveit_srdf, moveit_urdf, scene_lines, spline_timed

IMAGE = "planner-bench/trajopt:latest"

DEFAULT_PARAMS = {
    # Number of states. tesseract_planning seeds TrajOpt with its simple planner; SimplePlannerFixedSizeMoveProfile's
    # default is freespace_steps = 10, i.e. 10 segments, 11 states
    # (motion_planners/simple/.../profile/simple_planner_fixed_size_move_profile.h). A stated choice, not tuned.
    "n_states": 11,
    # tesseract_planning motion_planners/trajopt/.../profile/trajopt_default_composite_profile.h (default members) and
    # trajopt_common/collision_types.h (TrajOptCollisionConfig's defaults): both collision terms enabled, no margin of
    # their own ("default": the environment's, which is 0), coefficient 1, buffer 0.01 m, evaluator DISCRETE.
    "collision_cost": 1, "collision_constraint": 1,
    "collision_margin": "default", "collision_coeff": 1.0, "collision_margin_buffer": 0.01,
    "collision_evaluator": "DISCRETE",
    # The profile holds one TrajOptCollisionConfig for the cost and one for the constraint. `collision_X` above sets
    # X for both; `collision_cost_X` / `collision_constraint_X` (X: margin, coeff, margin_buffer, evaluator,
    # longest_valid_segment_length) set one, as tesseract's examples do.
    "longest_valid_segment_length": 0.005,     # tesseract::collision::CollisionCheckConfig; unused by DISCRETE
    # smooth_velocities/accelerations/jerks = true in the composite profile; coefficients are the default arguments
    # of createSmoothVelocity/Acceleration/JerkTermInfo in motion_planners/trajopt/.../trajopt_utils.h
    "smooth_velocities": 1, "velocity_coeff": 5.0,
    "smooth_accelerations": 1, "acceleration_coeff": 1.0,
    "smooth_jerks": 1, "jerk_coeff": 1.0,
    # TrajOptDefaultMoveProfile: joint_constraint_config enabled, coeff 5 (trajopt_waypoint_config.h); the constrained
    # joint waypoints are also fixed timesteps (trajopt_default_move_profile.cpp)
    "joint_waypoint_coeff": 5.0,
    # trajopt_sco/include/trajopt_sco/optimizers.hpp, struct BasicTrustRegionSQPParameters. max_time there is
    # unlimited (double max); the adapter passes min(max_time, the setup's budget). num_threads 0: single-threaded.
    "improve_ratio_threshold": 0.25, "min_trust_box_size": 1e-4, "min_approx_improve": 1e-4, "max_iter": 50,
    "trust_shrink_ratio": 0.1, "trust_expand_ratio": 1.5, "cnt_tolerance": 1e-4, "max_merit_coeff_increases": 5,
    "max_qp_solver_failures": 3, "merit_coeff_increase_ratio": 10, "max_time": float("inf"),
    "initial_merit_error_coeff": 10, "inflate_constraints_individually": 1, "trust_box_size": 0.1, "num_threads": 0,
    # trajopt_sco/src/osqp_interface.cpp, OSQPModelConfig::setDefaultOSQPSettings (OSQP's own defaults otherwise);
    # OSQP is TrajOptMotionPlanner's default solver profile (TrajOptOSQPSolverProfile)
    "osqp_eps_abs": 1e-4, "osqp_eps_rel": 1e-6, "osqp_max_iter": 8192, "osqp_polishing": 1, "osqp_adaptive_rho": 1,
    # The driver's own after-the-fact check between states, reported in info and not used by the optimiser:
    # LVS_DISCRETE at ContactCheckProfile's fallback length (task_composer/planning/src/profiles/contact_check_profile.cpp)
    "check_longest_valid_segment_length": 0.05,
}


def tesseract_urdf(setup):
    """The shared URDF as tesseract's parser needs it: an effort on every limit, the `tesseract:make_convex` flag,
    and only what the shared model has (no visuals or inertials, sphere collision geometry only)."""
    root = ET.fromstring(moveit_urdf(setup))
    root.set("tesseract:make_convex", "false")
    for el in list(root):
        if el.tag in ("material", "transmission", "gazebo"):
            root.remove(el)
    for link in root.findall("link"):
        for child in list(link):
            if child.tag != "collision" or child.find("geometry/sphere") is None or float(child.find("geometry/sphere").get("radius")) <= 0:
                link.remove(child)
    return ET.tostring(root, encoding="unicode")


def tesseract_srdf(setup, group="arm"):
    """chomp_planner.moveit_srdf (a joint group and every link pair the shared model does not check, disabled) with
    the version attribute tesseract's SRDF parser asks for."""
    return moveit_srdf(setup, group).replace("<robot ", '<robot version="1.0.0" ', 1)


def _end(proc, d):
    """Close the driver's stdin (its read loop ends, `docker run --rm` removes the container) and delete the temp dir."""
    try:
        proc.stdin.write("quit\n"); proc.stdin.flush()
    except Exception:
        pass
    try:
        proc.stdin.close(); proc.wait(timeout=10)
    except Exception:
        proc.kill()
    shutil.rmtree(d, ignore_errors=True)


def image_present(image=IMAGE):
    if not shutil.which("docker"):
        return False
    return subprocess.run(["docker", "image", "inspect", image], capture_output=True).returncode == 0


class TrajOpt(Planner):
    label = "TrajOpt"
    seeded = False     # deterministic: one seed trajectory (the straight line), no sampling

    def __init__(self, setup, options):
        super().__init__(setup, options)
        self.proc, self.dir, self._finalizer = None, None, None
        image = self.options.get("image", IMAGE)
        if not image_present(image):
            raise RuntimeError(f"TrajOpt needs the Docker image {image}: build it with scripts/build/build_trajopt.sh")
        self.dir = tempfile.mkdtemp(prefix="pb_trajopt_")
        os.chmod(self.dir, 0o755)
        open(os.path.join(self.dir, "robot.urdf"), "w").write(tesseract_urdf(setup))
        open(os.path.join(self.dir, "robot.srdf"), "w").write(tesseract_srdf(setup))
        # -i: the container's stdin is this pipe; when it closes (quit, this object deleted, or this process dead)
        # the driver's read loop ends and --rm removes the container
        self.proc = subprocess.Popen(["docker", "run", "--rm", "-i", "--network", "none", "-v", f"{self.dir}:/data:ro", image,
                                      "/data/robot.urdf", "/data/robot.srdf", "arm"],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        # runs when this object is collected, on close(), and at interpreter exit (not after a kill -9: then the
        # container still ends, on stdin EOF, but the temp dir stays)
        self._finalizer = weakref.finalize(self, _end, self.proc, self.dir)
        first = self._read_reply()
        if not first.startswith("ready"):
            raise RuntimeError(f"TrajOpt driver did not start: {first!r}")
        names = first.split()[1:]
        if sorted(names) != sorted(setup.robot.dof_names):
            raise RuntimeError(f"tesseract group joints {names} != planned joints {setup.robot.dof_names}")
        self.perm = np.array([setup.robot.dof_names.index(n) for n in names])   # driver order -> setup order index
        self.params = dict(DEFAULT_PARAMS); self.params.update(self.options.get("params") or {})
        self.params["max_time"] = min(float(self.params["max_time"]), float(setup.budget_s))
        for k, v in self.params.items():
            if self._ask(f"param {k} {v if isinstance(v, str) else repr(float(v))}") != "ok":
                raise RuntimeError(f"TrajOpt driver rejected parameter {k}={v}")
        self._version = self._ask("version")[3:].strip().rstrip(";").replace(";", ", ")
        self.driver_info = dict(kv.split("=", 1) for kv in self._ask("info").split()[1:])
        lo, hi = (np.array([float(x) for x in self.driver_info[k].split(",")]) for k in ("lower", "upper"))
        self.limit_mismatch = float(max(np.abs(lo - setup.robot.lower[self.perm]).max(), np.abs(hi - setup.robot.upper[self.perm]).max()))

    def _read_reply(self):
        """The driver's next protocol line."""
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("TrajOpt driver exited (is Docker running, and the image built for this machine?)")
            line = line.strip()
            if line.split(" ")[0] in ("ready", "ok", "fail"):
                return line

    def _ask(self, text):
        self.proc.stdin.write(text + "\n"); self.proc.stdin.flush()
        return self._read_reply()

    def _scene(self, scene):
        lines = scene_lines(scene)
        return self._ask("\n".join([f"scene {len(lines)}"] + lines))

    def version(self):
        p = self.params

        def term(kind):
            get = lambda x: p.get(f"collision_{kind}_{x}", p[f"collision_{x}" if x != "longest_valid_segment_length" else x])
            m = get("margin")
            return (f"{kind} {get('evaluator')} margin {'0 (environment)' if m == 'default' else float(m)} m coeff {float(get('coeff')):g}"
                    if int(p[f"collision_{kind}"]) else f"no {kind}")
        return f"{self._version}; {int(p['n_states'])} states, collision {term('cost')}, {term('constraint')}, OSQP"

    def check(self, Q, margin=0.0):
        """tesseract's contact test on the driver's current scene: (contacts, smallest distance or inf) per row of Q."""
        out = []
        for q in np.atleast_2d(Q):
            r = self._ask(f"check {float(margin)!r} " + " ".join(repr(float(x)) for x in q[self.perm])).split()
            if r[0] != "ok":
                raise RuntimeError("TrajOpt driver: " + " ".join(r))
            out.append((int(r[1]), float(r[2]) if float(r[2]) < 1e29 else np.inf))
        return out

    def model_check(self):
        """Collision verdicts of tesseract (zero margin) against the shared model, on random configurations within
        the joint limits in the first query's scene; and the distance difference where both see a contact within 5 cm."""
        rob, scene = self.setup.robot, self.setup.queries[0].scene
        n = int(self.options.get("model_check_samples", 300))
        Q = np.random.default_rng(0).uniform(rob.lower, rob.upper, (n, rob.dof))
        ours = np.minimum((scene.distance(rob.spheres(Q)) - rob.sphere_radius).min(axis=1), rob.self_distance(Q))
        if self._scene(scene) != "ok":
            return {"same_model": False, "error": "the driver rejected the scene"}
        theirs = self.check(Q, 0.0)
        hit = np.array([c > 0 for c, _ in theirs])
        differ = np.nonzero(hit != (ours < 0))[0]
        near = self.check(Q, 0.05)
        dd = [abs(d - o) for (c, d), o in zip(near, ours) if c > 0 and o < 0.05]
        out = {"collision_samples": n, "collision_agree": int(n - len(differ)), "in_collision_shared": int((ours < 0).sum()),
               "in_collision_tesseract": int(hit.sum()), "max_distance_difference_m": float(max(dd)) if dd else None,
               "distance_compared": len(dd), "max_bound_mismatch": self.limit_mismatch,
               "tesseract_default_margin_m": float(self.driver_info["default_margin"]),
               "same_model": len(differ) == 0 and self.limit_mismatch < 1e-6}
        if len(differ):
            out["disagreements"] = [{"shared_distance_m": float(ours[i]), "tesseract_contacts": theirs[i][0],
                                     "tesseract_distance_m": None if not np.isfinite(near[i][1]) else near[i][1]} for i in differ[:10]]
        return out

    def plan(self, query):
        t0 = time.perf_counter()
        if self._scene(query.scene) != "ok":
            return None, {"status": "the driver rejected the scene"}
        f = lambda a: " ".join(repr(float(x)) for x in a)
        reply = self._ask(f"plan {f(query.start[self.perm])} {f(query.goal[self.perm])}")
        if not reply.startswith("ok"):
            return None, {"status": reply[5:] or "failed", "t_plan_s": time.perf_counter() - t0}
        head = reply.split()
        n, kv = int(head[1]), dict(x.split("=", 1) for x in head[2:])
        P = np.array([[float(x) for x in self._row().split()[1:]] for _ in range(n)])
        q = np.empty_like(P); q[:, self.perm] = P
        dmin = float(kv["states_min_distance"])
        info = {"optimizer_status": kv["status"], "trajopt_solve_s": float(kv["optimize_s"]), "trajopt_construct_s": float(kv["construct_s"]),
                "own_check_s": float(kv["check_s"]), "waypoints": n, "qp_solves": int(kv["qp_solves"]), "cost": float(kv["cost"]),
                "max_constraint_violation": float(kv["max_cnt_viol"]),
                # TrajOpt's own final check, by tesseract's contact test at the margin its collision terms used:
                "states_collision_free": int(kv["states_in_contact"]) == 0,          # the N states
                "states_min_distance_m": dmin if dmin < 1e29 else None,              # smallest distance among contacts found
                "lvs_check_passed": int(kv["lvs_contacts"]) == 0,                    # straight lines between the states
                "own_collision_check_passed": int(kv["states_in_contact"]) == 0 and int(kv["lvs_contacts"]) == 0}
        if kv["status"] != "OPT_CONVERGED":
            info["status"] = f"TrajOpt did not converge: {kv['status']}"
            info["t_plan_s"] = time.perf_counter() - t0
            return None, info
        info["t_plan_s"] = time.perf_counter() - t0          # the planner's own output ends here; the spline is the harness's
        tr = spline_timed(q, self.setup.limits, self.setup.robot.lower, self.setup.robot.upper)
        return tr, info

    def _row(self):
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("TrajOpt driver exited")
            if line.startswith("q "):
                return line

    def close(self):
        if self._finalizer is not None:
            self._finalizer()
        self.proc = None
