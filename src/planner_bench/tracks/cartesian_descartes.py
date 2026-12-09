"""Descartes + TrajOpt on the Cartesian track: the usual industrial recipe for a process path, built directly on the
two libraries (tesseract_planning, which normally joins them, is not in the image).

  1. descartes_light (ladder-graph search): the commanded path is sampled every STEP_M; for each sample the driver
     finds several inverse-kinematics solutions (tesseract's KDL solver from several seeds), drops those in collision,
     and picks the chain of solutions with the least joint motion, starting from the task's start configuration.
  2. TrajOpt: that chain is the seed of an optimisation with a tool-pose constraint at every sample, the collision
     terms of the benchmark's `trajopt-margin` entry, and joint smoothing costs.
The driver (scripts/build/descartes_driver, image built by scripts/build/build_descartes.sh on top of the TrajOpt image) refuses
when no collision-free solution chain exists, when TrajOpt does not converge, or when the result collides or misses
the path.

What comes back is a joint path, one configuration per sample, with no timing: neither library has a tool-speed
input. It is timed here exactly as the baseline is (cartesian_planners.time_legs): one trapezoid per leg at the
commanded tool speed, so it stops at every corner of a sequence and says so. With a 6-joint arm and a full pose
constraint at every sample TrajOpt has nothing left to optimise on these paths; the collision outcome is decided in
the Descartes stage.
"""
from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
import time
import weakref

import numpy as np

from ..planners.chomp_planner import scene_lines
from ..planners.trajopt_planner import _end, image_present, tesseract_srdf, tesseract_urdf
from .cartesian import quat_xyzw
from .cartesian_planners import Entry, time_legs

IMAGE = "planner-bench/descartes:latest"


class DescartesTrajOpt(Entry):
    label = "Descartes + TrajOpt (joint path timed like the baseline)"
    STEP_M = 0.005

    def __init__(self, setup, options=None):
        super().__init__(setup, options)
        image = self.options.get("image", IMAGE)
        if not image_present(image):
            raise RuntimeError(f"needs the Docker image {image}: build it with scripts/build/build_descartes.sh")
        self.dir = tempfile.mkdtemp(prefix="pb_descartes_"); os.chmod(self.dir, 0o755)
        open(os.path.join(self.dir, "robot.urdf"), "w").write(tesseract_urdf(setup))
        open(os.path.join(self.dir, "robot.srdf"), "w").write(tesseract_srdf(setup))
        self.proc = subprocess.Popen(["docker", "run", "--rm", "-i", "--network", "none", "-v", f"{self.dir}:/data:ro", image,
                                      "/data/robot.urdf", "/data/robot.srdf", "arm", self.link],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self._finalizer = weakref.finalize(self, _end, self.proc, self.dir)
        first = self._reply()
        if not first.startswith("ready"):
            raise RuntimeError(f"descartes driver did not start: {first!r}")
        names = first.split()[1:]
        if sorted(names) != sorted(setup.robot.dof_names):
            raise RuntimeError(f"tesseract group joints {names} != planned joints {setup.robot.dof_names}")
        self.perm = np.array([setup.robot.dof_names.index(n) for n in names])
        self._version = self._ask("version")[3:].strip()
        self.scene_key = None

    def _reply(self):
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("descartes driver exited (is Docker running, and the image built for this machine?)")
            line = line.strip()
            if line.split(" ")[0] in ("ready", "ok", "fail"):
                return line

    def _ask(self, text):
        self.proc.stdin.write(text + "\n"); self.proc.stdin.flush()
        return self._reply()

    def version(self):
        return self._version

    def close(self):
        self._finalizer()

    def plan(self, task):
        t0 = time.perf_counter()
        lines = scene_lines(task.scene)
        if lines != self.scene_key:
            if self._ask("\n".join([f"scene {len(lines)}"] + lines)) != "ok":
                return None, {"status": "the driver rejected the scene"}
            self.scene_key = lines
        ref = task.reference(self.setup.robot, self.link)
        P, R, s = ref.poses(self.STEP_M)
        f = lambda a: " ".join(repr(float(x)) for x in a)
        head = self._ask("\n".join([f"path {f(np.asarray(task.start, float)[self.perm])} {len(P)}"] + [f"{f(p)} {f(quat_xyzw(r))}" for p, r in zip(P, R)]))
        if not head.startswith("ok"):
            return None, {"status": head[5:] or "failed"}
        parts = head.split(); n = int(parts[1])
        info = dict(p.split("=", 1) for p in parts[2:] if "=" in p)
        rows = np.array([[float(x) for x in self.proc.stdout.readline().split()] for _ in range(n)])
        Q = np.empty_like(rows); Q[:, self.perm] = rows
        cuts = [0.0] + ([float(c) for c in ref.cum[1:-1]] if ref.kind == "sequence" else []) + [ref.length]
        legs = [(s[(s >= a - 1e-12) & (s <= b + 1e-12)], Q[(s >= a - 1e-12) & (s <= b + 1e-12)]) for a, b in zip(cuts[:-1], cuts[1:])]
        tr, tinfo = time_legs(legs, task, self.setup.limits)
        info = {k: info[k] for k in ("status", "descartes_s", "trajopt_s", "max_pos_err", "max_rot_err", "vertices", "max_joint_step", "trajopt_max_joint_change") if k in info}
        info.update(tinfo); info["t_plan_s"] = time.perf_counter() - t0; info["samples"] = int(n)
        return tr, info
