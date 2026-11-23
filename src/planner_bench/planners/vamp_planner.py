"""VAMP (KavrakiLab/vamp): RRT-Connect + simplification on the CPU, then Ruckig under the shared limits.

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
        name = self.options.get("planner", "rrtc")
        self.vmod, self.planner, self.ps, self.ss = vamp.configure_robot_and_planner_with_kwargs(self.module, name, **self.options.get("settings", {}))
        self.sampler = self.vmod.halton()
        self.base_seed = int(self.options.get("seed", 0)); self.reseed(0)

    def version(self):
        return f"vamp {getattr(self.vamp, '__version__', '')} {self.module} {self.options.get('planner', 'rrtc')}".strip()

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
        return ruckig_through(path, L["velocity"], L["acceleration"], L["jerk"]), {"waypoints": int(len(path)), "t_plan_s": t_plan}
