"""cuRobo (NVlabs/curobo, v0.7 MotionGen API): GPU IK + graph seeds + trajectory optimisation, plan_single_js.

Needs CUDA. Usually run in cuRobo's own environment (`python:` option). The robot config is generated from the
shared spherized URDF: the same spheres, zero sphere buffer, and the shared self-collision pairs (everything else
ignored). Its acceleration and jerk limits are the shared ones; velocity comes from the URDF copy, which carries the
shared velocity limits. Obstacles: boxes as cuboids; spheres and cylinders as their bounding boxes
(conservative), because cuRobo's PRIMITIVE checker loads cuboids only. Output is interpolated at 1 ms (interpolation_dt 0.001).

`output: knots` (the main row, `curobo`, since the third review, item 3): the trajectory is cuRobo's own optimised knots
(`optimized_plan`, spaced `optimized_dt` apart) through the harness's spline (traj.spline_through: a quintic that starts
and ends at rest), exactly as PyRoki's knots are; cuRobo's own 1 ms interpolation is then not used, and `t_plan_s` ends
when cuRobo returns, before the harness's spline. Otherwise the output is cuRobo's 1 ms interpolation, and
`interpolation_type:` picks how cuRobo makes it from the knots: linear_cuda, linear, cubic, quintic or
kunz_stilman_optimal (curobo.util.trajectory.InterpolateType); left out, cuRobo's own default (linear_cuda in v0.7.7).
The diagnostic rows `curobo-cubic` (CUBIC; the main row from decision 2 until the third review) and `curobo-default`
(LINEAR_CUDA) use it. docs/record/runs.md, D3, compares the options.

Tested with cuRobo v0.7.7 (ebb7170) on a Jetson Orin NX (docs/record/early/results_gpu.json).
"""
import os
import tempfile
import time

import numpy as np

from .pyroki_planner import shared_urdf_text
from . import Planner


def robot_cfg(setup, urdf_path):
    rob = setup.robot
    spheres = {}
    for li, link in enumerate(rob.links):
        idx = np.nonzero(rob.sphere_link == li)[0]
        spheres[link] = [{"center": rob.sphere_center[i].tolist(), "radius": float(rob.sphere_radius[i])} for i in idx]
    checked = {frozenset((rob.links[rob.sphere_link[a]], rob.links[rob.sphere_link[b]])) for a, b in rob.self_pairs}
    ignore = {a: [b for b in rob.links if b != a and frozenset((a, b)) not in checked] for a in rob.links}
    ee = setup.robot_cfg.get("end_effector") or rob.joints[-1].child
    n = rob.dof
    return {"kinematics": {
        "urdf_path": urdf_path, "asset_root_path": os.path.dirname(urdf_path), "base_link": rob.root, "ee_link": ee,
        "collision_link_names": list(rob.links), "collision_spheres": spheres, "collision_sphere_buffer": 0.0,
        "self_collision_ignore": ignore, "self_collision_buffer": {k: 0.0 for k in rob.links},
        "use_global_cumul": True, "mesh_link_names": [], "lock_joints": None, "extra_links": None,
        "cspace": {"joint_names": list(rob.dof_names), "retract_config": (0.5 * (rob.lower + rob.upper)).tolist(),
                   "null_space_weight": [1.0] * n, "cspace_distance_weight": [1.0] * n,
                   "max_acceleration": setup.limits["acceleration"].tolist(), "max_jerk": setup.limits["jerk"].tolist(),
                   "position_limit_clip": 0.0}}}


def world_cfg(scene):
    wxyz = lambda q: [float(q[3]), float(q[0]), float(q[1]), float(q[2])]
    cub = {f"box{i}": {"dims": (2 * b.half_extents).tolist(), "pose": [*b.position.tolist(), *wxyz(b.quat_xyzw)]}
           for i, b in enumerate(scene.boxes)}
    for i, c in enumerate(scene.cylinders):
        cub[f"cyl{i}"] = {"dims": [2 * c.radius, 2 * c.radius, c.length], "pose": [*c.position.tolist(), *wxyz(c.quat_xyzw)]}
    # cuRobo's PRIMITIVE checker loads cuboids only and would silently ignore spheres: pass each as its bounding box
    for i, s in enumerate(scene.spheres):
        cub[f"sphere{i}"] = {"dims": [2 * float(s.radius)] * 3, "pose": [*s.position.tolist(), 1.0, 0.0, 0.0, 0.0]}
    if not cub:
        cub["far"] = {"dims": [0.01] * 3, "pose": [100.0, 100.0, 100.0, 1.0, 0, 0, 0]}
    return {"cuboid": cub}


class CuRobo(Planner):
    label = "cuRobo"

    def __init__(self, setup, options):
        super().__init__(setup, options)
        import torch
        from curobo.geom.sdf.world import CollisionCheckerType
        from curobo.geom.types import WorldConfig
        from curobo.types.robot import JointState
        from curobo.wrap.reacher.motion_gen import MotionGen, MotionGenConfig, MotionGenPlanConfig
        if not torch.cuda.is_available():
            raise RuntimeError("cuRobo needs a CUDA GPU")
        self.torch, self.JointState, self.WorldConfig = torch, JointState, WorldConfig
        fd, self.urdf = tempfile.mkstemp(suffix=".urdf"); os.write(fd, shared_urdf_text(setup).encode()); os.close(fd)
        n_obb = max(1, max(len(q.scene.boxes) + len(q.scene.cylinders) + len(q.scene.spheres) for q in setup.queries))
        extra = {}
        self.interpolation = self.options.get("interpolation_type")
        self.output = self.options.get("output", "interpolated")
        if self.output not in ("interpolated", "knots"):
            raise ValueError(f"output: {self.output!r} (interpolated or knots)")
        if self.interpolation:
            from curobo.util.trajectory import InterpolateType
            extra["interpolation_type"] = InterpolateType(self.interpolation)
        cfg = MotionGenConfig.load_from_robot_config(
            robot_cfg(setup, self.urdf), WorldConfig.from_dict(world_cfg(setup.queries[0].scene)),
            collision_checker_type=CollisionCheckerType.PRIMITIVE, collision_cache={"obb": n_obb},
            use_cuda_graph=bool(self.options.get("use_cuda_graph", True)), interpolation_dt=0.001,
            interpolation_steps=int(self.options.get("interpolation_steps", 20000)),
            num_trajopt_seeds=int(self.options.get("num_trajopt_seeds", 12)), num_graph_seeds=int(self.options.get("num_graph_seeds", 12)),
            maximum_trajectory_dt=self.options.get("maximum_trajectory_dt"), **extra)  # None: cuRobo's default (0.15 s)
        self.mg = MotionGen(cfg); self.mg.warmup(enable_graph=True, warmup_js_trajopt=True)
        self.pc = MotionGenPlanConfig(max_attempts=int(self.options.get("max_attempts", 20)), enable_graph_attempt=1,
                                      enable_finetune_trajopt=True, timeout=setup.budget_s)

    def version(self):
        import curobo
        return f"curobo {getattr(curobo, '__version__', '')} MotionGen.plan_single_js"

    def plan(self, query):
        torch = self.torch; t0 = time.perf_counter()
        self.mg.world_coll_checker.clear_cache()
        self.mg.update_world(self.WorldConfig.from_dict(world_cfg(query.scene)))
        dev = self.mg.tensor_args.to_device
        st = self.JointState.from_position(dev([query.start.tolist()]), joint_names=self.setup.robot.dof_names)
        gl = self.JointState.from_position(dev([query.goal.tolist()]), joint_names=self.setup.robot.dof_names)
        res = self.mg.plan_single_js(st, gl, self.pc.clone()); torch.cuda.synchronize()
        t_plan = time.perf_counter() - t0                  # cuRobo's own work, its interpolation to 1 ms included
        if not bool(res.success.item()):
            return None, {"status": str(res.status), "t_plan_s": t_plan}
        info = {"status": "ok", "t_plan_s": t_plan, "interpolation": self.interpolation or "default", "output": self.output}
        try:                                                 # the spacing of the optimiser's knots, which the output is interpolated between
            info["optimized_dt_s"] = float(res.optimized_dt.view(-1)[0].item()); info["knots"] = int(res.optimized_plan.position.shape[-2])
        except Exception:
            pass
        from ..traj import Trajectory, spline_through
        if self.output == "knots":
            kp = res.optimized_plan
            names = list(getattr(kp, "joint_names", None) or self.setup.robot.dof_names)
            order = [names.index(j) for j in self.setup.robot.dof_names]
            K = kp.position.reshape(-1, len(names)).cpu().numpy().astype(float)[:, order]
            dt = float(res.optimized_dt.view(-1)[0].item())
            info["knot_start_err"] = float(np.abs(K[0] - query.start).max()); info["knot_goal_err"] = float(np.abs(K[-1] - query.goal).max())
            return spline_through(np.arange(len(K)) * dt, K, self.setup.robot.lower, self.setup.robot.upper), info
        tr = res.get_interpolated_plan()
        if abs(float(res.interpolation_dt) - 0.001) > 1e-9:
            raise RuntimeError(f"cuRobo interpolation dt {res.interpolation_dt} != 0.001")
        q, qd, qdd = (x.cpu().numpy().astype(float) for x in (tr.position, tr.velocity, tr.acceleration))
        # cuRobo's CPU interpolations (linear, cubic) fill positions only and leave velocity and acceleration at zero.
        # Zeros are not derivatives: they are then not passed on, and the gate differences the positions instead.
        info["supplies_derivatives"] = bool(np.abs(qd).max() > 0 or np.abs(q[-1] - q[0]).max() < 1e-9)
        if not info["supplies_derivatives"]:
            qd = qdd = None
        return Trajectory(q, qd, qdd), info
