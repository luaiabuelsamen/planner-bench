"""cuRoboV2 (NVlabs/curobo main, v0.8: `curobo.motion_planner.MotionPlanner.plan_cspace`).

A different library from cuRobo v0.7 (the `curobo` entry) under the same import name, so it needs its own
environment (`python:`). Settings follow NVIDIA's own benchmark/motion_plan_benchmark.py, as vamp-bench used them:
particle + L-BFGS optimisers for IK and trajectory optimisation, 4 trajectory seeds, collision activation distance
0.0025, CUDA graphs, warm-up with the graph planner, reset_seed() before every query, graph seeding from attempt 1.
`max_attempts` defaults to 20 (NVIDIA's benchmark uses 100), tried one at a time so the budget can stop them.

The robot config is the v0.7 adapter's (shared spheres, zero buffer, shared self-collision pairs, shared
acceleration and jerk limits), translated to V2's schema. Obstacles: every shape as a cuboid, as for v0.7.
Output is requested at 1 ms.
"""
import os
import tempfile
import time

import numpy as np

from . import Planner
from .curobo_planner import robot_cfg, world_cfg
from .pyroki_planner import shared_urdf_text

SETTINGS = dict(ik_optimizer_configs=["ik/particle_ik.yml", "ik/lbfgs_ik.yml"],
                trajopt_optimizer_configs=["trajopt/particle_trajopt.yml", "trajopt/lbfgs_bspline_trajopt.yml"],
                num_trajopt_seeds=4, optimizer_collision_activation_distance=0.0025, use_cuda_graph=True)


def robot_cfg_v2(setup, urdf_path):
    """The v0.7 config in V2's schema: ee_link -> tool_frames, retract_config -> default_joint_position."""
    cfg = robot_cfg(setup, urdf_path); k = cfg["kinematics"]
    k["format_version"] = 2.0
    k["tool_frames"] = [k.pop("ee_link")]
    k["cspace"]["default_joint_position"] = k["cspace"].pop("retract_config")
    k.pop("use_global_cumul", None)
    return cfg


class CuRoboV2(Planner):
    label = "cuRoboV2"

    def __init__(self, setup, options):
        super().__init__(setup, options)
        import torch
        from curobo.motion_planner import MotionPlanner, MotionPlannerCfg
        from curobo.types import JointState
        from curobo._src.geom.types import Cuboid, SceneCfg
        if not torch.cuda.is_available():
            raise RuntimeError("cuRoboV2 needs a CUDA GPU")
        self.torch, self.JointState, self.Cuboid, self.SceneCfg = torch, JointState, Cuboid, SceneCfg
        fd, self.urdf = tempfile.mkstemp(suffix=".urdf"); os.write(fd, shared_urdf_text(setup).encode()); os.close(fd)
        n_obb = max(1, max(len(q.scene.shapes) for q in setup.queries)) + 2
        self.n = 0
        self.mp = MotionPlanner(MotionPlannerCfg.create(robot=robot_cfg_v2(setup, self.urdf), scene_model=self.world(setup.queries[0].scene),
                                                        collision_cache={"obb": n_obb, "mesh": 2}, **SETTINGS))
        ts = self.mp.trajopt_solver; ts.config.interpolation_dt = 0.001; ts.config.interpolation_buffer_size = 20000
        ts._interpolation_dt_buffer = None; ts._interpolated_traj_buffer = None
        self.mp.warmup(enable_graph=True)
        self.max_attempts = int(self.options.get("max_attempts", 20))

    def world(self, scene):
        """Unique names per call: V2 caches geometry by name."""
        self.n += 1
        return self.SceneCfg(cuboid=[self.Cuboid(name=f"w{self.n}_{k}", pose=v["pose"], dims=v["dims"]) for k, v in world_cfg(scene)["cuboid"].items()])

    def version(self):
        import curobo._version as cv
        return f"curobo {cv.__version__} MotionPlanner.plan_cspace, max_attempts {self.max_attempts}"

    def plan(self, query):
        torch = self.torch; t0 = time.perf_counter()
        self.mp.clear_scene_cache(); self.mp.update_world(self.world(query.scene)); self.mp.reset_seed()
        dev = lambda x: torch.as_tensor(np.asarray(x, np.float32), device="cuda:0")
        goal = self.JointState.from_position(dev([query.goal]), joint_names=self.mp.joint_names)
        start = self.JointState.from_position(dev([query.start]), joint_names=self.mp.joint_names)
        res, att = None, 0
        for att in range(self.max_attempts):
            if time.perf_counter() - t0 > self.setup.budget_s:
                break
            res = self.mp.plan_cspace(goal, start, max_attempts=1, enable_graph_attempt=0 if att >= 1 else 1)
            if res is not None and bool(res.success.view(-1)[0].item()):
                break
        torch.cuda.synchronize(); t_plan = time.perf_counter() - t0      # cuRoboV2's own work, its interpolation included
        if res is None or not bool(res.success.view(-1)[0].item()):
            return None, {"status": "no result" if res is None else "failed", "attempts": att + 1, "t_plan_s": t_plan}
        tr = res.get_interpolated_plan(); n = self.setup.robot.dof
        dt = getattr(tr, "dt", None)
        dt = float(dt.view(-1)[0].item()) if dt is not None and hasattr(dt, "view") else float(self.mp.trajopt_solver.config.interpolation_dt)
        if abs(dt - 0.001) > 1e-9:
            raise RuntimeError(f"cuRoboV2 interpolation dt {dt} != 0.001")
        order = [list(self.mp.joint_names).index(j) for j in self.setup.robot.dof_names]
        f = lambda x: x.view(-1, n).cpu().numpy().astype(float)[:, order]
        from ..traj import Trajectory
        return Trajectory(f(tr.position), f(tr.velocity), f(tr.acceleration)), {"status": "ok", "attempts": att + 1, "t_plan_s": t_plan}
