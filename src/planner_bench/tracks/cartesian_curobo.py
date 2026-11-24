"""cuRobo v0.7 on the Cartesian track: what its API offers towards a tool path, and no more.

cuRobo has no tool-path or tool-speed input. What it has is a partial-pose constraint for MotionGen.plan_single
(PoseCostMetric(hold_partial_pose=True, hold_vec_weight=...), cuRobo's "constrained planning"): chosen components of
the tool pose, in the goal frame, are held at their goal value for the whole motion. Holding the three rotations and
two translations leaves one free axis, so the tool moves on a straight line with a fixed orientation, provided the
line is along an axis of the tool frame. Here the planner is built again for each line (untimed, in `prepare`) with
an extra tool frame whose z axis is the line.

So: lines with a fixed orientation only. Lines that turn, arcs and sequences are "not supported". The constraint is
a cost in an optimiser, not a hard constraint, and there is no way to command the tool speed (speed_input = False).
"""
from __future__ import annotations

import os
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np

from ..planners.curobo_planner import robot_cfg, world_cfg
from ..planners.pyroki_planner import shared_urdf_text
from ..scene import matrix_to_euler_xyz
from ..traj import Trajectory
from .cartesian import quat_xyzw
from .cartesian_planners import Entry

FRAME = "pb_line_frame"


class CuRoboLine(Entry):
    label = "cuRobo v0.7, line constraint (no tool-speed input)"
    speed_input = False
    kinds = ("line",)

    def __init__(self, setup, options=None):
        super().__init__(setup, options)
        import torch
        if not torch.cuda.is_available():
            raise RuntimeError("cuRobo needs a CUDA GPU")
        self.torch = torch; self.mg = None; self.task = None

    def version(self):
        import curobo
        return f"curobo {getattr(curobo, '__version__', '')} MotionGen.plan_single with PoseCostMetric(hold_partial_pose)"

    def supports(self, task):
        return task.kind == "line" and task.goal_quat_xyzw is None

    def prepare(self, task):
        """Build MotionGen with a tool frame whose z axis is this task's line (untimed)."""
        if not self.supports(task) or self.task == task.name:
            return
        from curobo.geom.sdf.world import CollisionCheckerType
        from curobo.geom.types import WorldConfig
        from curobo.wrap.reacher.motion_gen import MotionGen, MotionGenConfig
        ref = task.reference(self.setup.robot, self.link)
        z = ref.R0.T @ (ref.end - ref.p0) / ref.length                   # the line's direction in the tool frame
        x = np.cross(z, [1.0, 0, 0] if abs(z[0]) < 0.9 else [0, 1.0, 0]); x /= np.linalg.norm(x)
        self.Rf = np.stack([x, np.cross(z, x), z], axis=1)
        root = ET.fromstring(shared_urdf_text(self.setup))
        ET.SubElement(root, "link", name=FRAME)
        j = ET.SubElement(root, "joint", name=FRAME + "_joint", type="fixed")
        ET.SubElement(j, "parent", link=self.link); ET.SubElement(j, "child", link=FRAME)
        ET.SubElement(j, "origin", xyz="0 0 0", rpy=" ".join(repr(float(a)) for a in matrix_to_euler_xyz(self.Rf)))
        fd, urdf = tempfile.mkstemp(suffix=".urdf"); os.write(fd, ET.tostring(root)); os.close(fd)
        rc = robot_cfg(self.setup, urdf); rc["kinematics"]["ee_link"] = FRAME
        cfg = MotionGenConfig.load_from_robot_config(
            rc, WorldConfig.from_dict(world_cfg(task.scene)), collision_checker_type=CollisionCheckerType.PRIMITIVE,
            collision_cache={"obb": 4}, use_cuda_graph=bool(self.options.get("use_cuda_graph", True)), interpolation_dt=0.001,
            interpolation_steps=int(self.options.get("interpolation_steps", 20000)))
        self.mg = MotionGen(cfg); self.mg.warmup(enable_graph=True)
        self.task = task.name

    def plan(self, task):
        if not self.supports(task):
            return None, {"status": "not supported: cuRobo's partial-pose constraint gives a straight line with a fixed orientation only",
                          "unsupported": True}
        from curobo.geom.types import WorldConfig
        from curobo.rollout.cost.pose_cost import PoseCostMetric
        from curobo.types.math import Pose
        from curobo.types.robot import JointState
        from curobo.wrap.reacher.motion_gen import MotionGenPlanConfig
        self.prepare(task)
        t0 = time.perf_counter(); torch = self.torch; dev = self.mg.tensor_args.to_device
        self.mg.world_coll_checker.clear_cache(); self.mg.update_world(WorldConfig.from_dict(world_cfg(task.scene)))
        ref = task.reference(self.setup.robot, self.link)
        q = quat_xyzw(ref.R0 @ self.Rf)
        goal = Pose(dev([ref.end.tolist()]), dev([[q[3], q[0], q[1], q[2]]]))
        st = JointState.from_position(dev([np.asarray(task.start, float).tolist()]), joint_names=self.setup.robot.dof_names)
        pc = MotionGenPlanConfig(max_attempts=int(self.options.get("max_attempts", 10)), enable_graph=False, enable_finetune_trajopt=True,
                                 timeout=self.setup.budget_s,
                                 pose_cost_metric=PoseCostMetric(hold_partial_pose=True, hold_vec_weight=dev([1.0, 1, 1, 1, 1, 0])))
        res = self.mg.plan_single(st, goal, pc); torch.cuda.synchronize()
        if not bool(res.success.item()):
            return None, {"status": str(res.status)}
        tr = res.get_interpolated_plan()
        return Trajectory(tr.position.cpu().numpy().astype(float), tr.velocity.cpu().numpy().astype(float),
                          tr.acceleration.cpu().numpy().astype(float)), {"status": "ok", "t_plan_s": time.perf_counter() - t0}
