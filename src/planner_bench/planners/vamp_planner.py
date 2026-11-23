"""VAMP (KavrakiLab/vamp): one of its planners + its simplification on the CPU, then Ruckig under the shared limits.

`algorithm:` picks the planner; each is a separate benchmark entry (benchmark/planners.yaml):
  rrtc      RRT-Connect (VAMP's default)            prm       PRM
  fcit      FCIT* (improving)                       aorrtc    AORRTC (improving)       grrtstar  RRT* variant (improving)
The improving planners stop at an iteration budget (`max_iterations`, default 10,000), not at the first solution.
Their cost against time is measured the way VAMP's own scripts/convergence_benchmark.py does it: the planner is run
again from scratch at a ladder of iteration budgets, and each run gives one (planning time, path cost) point.

VAMP needs a compiled robot module (`module:` option). Panda, UR5, Fetch and Baxter ship with it; any other robot
needs one generated with Cricket from the same spherized URDF and SRDF. model_check() compares the module's spheres
with the URDF's, so a module built from a different model shows up in the report.
"""
import time

import numpy as np

from ..scene import matrix_to_euler_xyz, quat_to_matrix
from ..traj import ruckig_through
from . import Planner


def to_vamp_env(vamp, scene):
    env = vamp.Environment()
    for b in scene.boxes:
        env.add_cuboid(vamp.Cuboid(b.position.tolist(), matrix_to_euler_xyz(quat_to_matrix(b.quat_xyzw)).tolist(), b.half_extents.tolist()))
    for s in scene.spheres:
        env.add_sphere(vamp.Sphere(s.position.tolist(), float(s.radius)))
    for c in scene.cylinders:  # VAMP checks cylinders as capsules (conservative)
        env.add_capsule(vamp.Cylinder(c.position.tolist(), matrix_to_euler_xyz(quat_to_matrix(c.quat_xyzw)).tolist(), float(c.radius), float(c.length)))
    return env


ALGORITHMS = {"rrtc": ("VAMP RRT-Connect", False), "prm": ("VAMP PRM", False), "fcit": ("VAMP FCIT*", True),
              "aorrtc": ("VAMP AORRTC", True), "grrtstar": ("VAMP RRT*", True)}
TRACE_BUDGETS = [500, 1000, 2000, 5000, 10000, 20000, 50000]
TRACE_MAX_S = 0.5      # the ladder stops after the first run that plans for longer than this


class Vamp(Planner):
    label = "VAMP"
    seeded = True

    def __init__(self, setup, options):
        super().__init__(setup, options)
        import vamp
        self.vamp = vamp
        self.module = self.options.get("module") or setup.robot_cfg.get("vamp_module")
        if not self.module or not hasattr(vamp, self.module):
            raise RuntimeError(f"VAMP has no robot module {self.module!r}; built-in: panda, ur5, fetch, baxter. "
                               "Generate one with Cricket from the same URDF/SRDF and rebuild VAMP.")
        self.vmod = getattr(vamp, self.module)
        if self.vmod.dimension() != setup.robot.dof:
            raise RuntimeError(f"VAMP module {self.module} has {self.vmod.dimension()} joints, the setup plans {setup.robot.dof}")
        self.algorithm = name = self.options.get("algorithm", "rrtc")
        if name not in ALGORITHMS:
            raise RuntimeError(f"VAMP algorithm {name!r} not one of {sorted(ALGORITHMS)}")
        self.label, self.anytime = ALGORITHMS[name]
        if name == "rrtc":
            self.label = "VAMP"                              # the entry earlier runs and tables call VAMP
        self.vmod, self.planner, self.ps, self.ss = vamp.configure_robot_and_planner_with_kwargs(self.module, name, **self.options.get("settings", {}))
        if self.anytime:
            self.budget = int(self.options.get("max_iterations", 10_000))
            self.ps.max_iterations = self.ps.max_samples = self.budget
            if hasattr(self.ps, "optimize"):
                self.ps.optimize = True
        self.sampler = self.vmod.halton()
        self.base_seed = int(self.options.get("seed", 0)); self.reseed(0)

    def version(self):
        from importlib.metadata import version
        try:
            v = version("vamp-planner")
        except Exception:
            v = ""
        return f"vamp {v} {self.module} {self.algorithm}" + (f" {self.budget} iterations" if self.anytime else "")

    def model_check(self):
        rng = np.random.default_rng(0)
        lo, hi = np.array(self.vmod.lower_bounds()), np.array(self.vmod.upper_bounds())
        Q = rng.uniform(lo, hi, (20, len(lo)))
        C = self.setup.robot.spheres(Q); R = self.setup.robot.sphere_radius; worst = 0.0
        for i, q in enumerate(Q):
            sp = self.vmod.fk(q.astype(np.float32).tolist())
            V = np.array([[s.x, s.y, s.z] for s in sp]); r = np.array([s.r for s in sp])
            if len(V) != len(R):
                return {"vamp_spheres": len(V), "urdf_spheres": len(R), "same_model": False}
            D = np.linalg.norm(V[:, None] - C[i][None], axis=-1) + np.abs(r[:, None] - R[None])
            worst = max(worst, float(D.min(axis=1).max()))
        bounds = float(max(np.abs(lo - self.setup.robot.lower).max(), np.abs(hi - self.setup.robot.upper).max()))
        return {"max_sphere_mismatch_m": worst, "max_bound_mismatch": bounds, "same_model": worst < 1e-4 and bounds < 1e-4}

    def reseed(self, seed):
        """Run k uses its own stretch of the Halton sequence. Done here, outside the timed plan: skipping is a loop."""
        self.seed = int(seed)
        self.sampler.reset(); self.sampler.skip(self.base_seed + 100_003 * self.seed)

    def plan(self, query):
        t0 = time.perf_counter()
        env = to_vamp_env(self.vamp, query.scene)
        res = self.planner(query.start.tolist(), [query.goal.tolist()], env, self.ps, self.sampler)
        if not res.solved:
            return None, {"status": "not solved"}
        simple = self.vmod.simplify(res.path, env, self.ss, self.sampler)
        path = np.asarray(simple.path.numpy(), float)
        t_plan = time.perf_counter() - t0
        L = self.setup.limits
        info = {"waypoints": int(len(path)), "t_plan_s": t_plan, "iterations": int(res.iterations), "raw_cost_rad": float(res.path.cost())}
        return ruckig_through(path, L["velocity"], L["acceleration"], L["jerk"]), info

    def trace(self, query):
        """Cost against time for an improving planner: one fresh run per iteration budget (not timed as planning)."""
        env = to_vamp_env(self.vamp, query.scene); out = []
        keep = self.ps.max_iterations
        try:
            for b in TRACE_BUDGETS:
                self.ps.max_iterations = self.ps.max_samples = b
                self.reseed(self.seed)
                res = self.planner(query.start.tolist(), [query.goal.tolist()], env, self.ps, self.sampler)
                t = res.nanoseconds / 1e9
                if res.solved:
                    out.append((t, float(res.path.cost())))
                if t > TRACE_MAX_S:
                    break
        finally:
            self.ps.max_iterations = self.ps.max_samples = keep
        return out
