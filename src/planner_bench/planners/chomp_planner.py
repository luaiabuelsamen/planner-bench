"""CHOMP, as shipped in MoveIt 2 (the chomp_motion_planner library), through a small C++ driver.

The driver (scripts/build/chomp_driver) links MoveIt's libraries from a ROS 2 install but runs no ROS node. Build it with
scripts/build/build_chomp.sh and name it in the entry:  chomp: {driver: .chomp_build/chomp_driver, ros_setup: /opt/ros/humble/setup.bash}

The robot is the shared spherized URDF; the SRDF given to MoveIt disables exactly the link pairs the shared model
does not check. Obstacles go in with their exact shapes. CHOMP optimises against MoveIt's distance field (2 cm
voxels) with a clearance cost, so its own collision model is coarser than the shared one; the gate checks the result
on the shared model like everyone else's.

CHOMP returns positions only: about 100 points, evenly spaced over a nominal 3 s. They are put through the harness spline (traj.spline_through: a quintic, rest to rest; a C2 cubic up to v0.6)
spline at even time steps, and the duration is the smallest for which every joint meets the shared velocity,
acceleration and jerk limits (`spline_timed`). Parameters are MoveIt's documented CHOMP defaults unless the entry
sets them under `params:`.
"""
import os
import subprocess
import tempfile
import time

import numpy as np

from ..traj import spline_through
from . import Planner
from .pyroki_planner import shared_urdf_text

# MoveIt's chomp_planning.yaml as documented in its CHOMP tutorial
DEFAULT_PARAMS = {"planning_time_limit": 10.0, "max_iterations": 200, "max_iterations_after_collision_free": 5,
                  "smoothness_cost_weight": 0.1, "obstacle_cost_weight": 1.0, "learning_rate": 0.01,
                  "smoothness_cost_velocity": 0.0, "smoothness_cost_acceleration": 1.0, "smoothness_cost_jerk": 0.0,
                  "ridge_factor": 0.0, "use_pseudo_inverse": 0, "pseudo_inverse_ridge_factor": 1e-4,
                  "joint_update_limit": 0.1, "collision_clearance": 0.2, "collision_threshold": 0.07,
                  "use_stochastic_descent": 1, "enable_failure_recovery": 1, "max_recovery_attempts": 5}


def spline_timed(points, limits, lower=None, upper=None):
    """Evenly timed points -> the harness spline (quintic, rest to rest; joints that would leave their limits
    `lower`/`upper` bounded, traj.spline_through) at 1 kHz, as fast as the shared limits allow."""
    P = np.asarray(points, float)
    unit = spline_through(np.linspace(0, 1, len(P)), P, lower, upper)       # over one second
    from ..gate import derivatives
    qd, qdd, jerk = derivatives(unit)
    T = max(float((np.abs(qd) / limits["velocity"]).max()), float(np.sqrt((np.abs(qdd) / limits["acceleration"]).max())),
            float(np.cbrt((np.abs(jerk) / limits["jerk"]).max())), 1e-2)
    return spline_through(np.linspace(0, T, len(P)), P, lower, upper)


def moveit_urdf(setup):
    """The shared URDF with what MoveIt's URDF parser insists on: an effort value on every joint limit."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(shared_urdf_text(setup))
    for lim in root.iter("limit"):
        if lim.get("effort") is None:
            lim.set("effort", "1000")
    return ET.tostring(root, encoding="unicode")


def moveit_srdf(setup, group="arm"):
    rob = setup.robot
    checked = {frozenset((rob.links[rob.sphere_link[a]], rob.links[rob.sphere_link[b]])) for a, b in rob.self_pairs}
    import xml.etree.ElementTree as ET
    name = ET.fromstring(shared_urdf_text(setup)).get("name", "robot")
    lines = [f'<robot name="{name}">', f'  <group name="{group}">'] + [f'    <joint name="{j}"/>' for j in rob.dof_names] + ["  </group>"]
    for i, a in enumerate(rob.links):
        for b in rob.links[i + 1:]:
            if frozenset((a, b)) not in checked:
                lines.append(f'  <disable_collisions link1="{a}" link2="{b}" reason="not checked in the shared model"/>')
    return "\n".join(lines + ["</robot>"])


def scene_lines(scene):
    f = lambda a: " ".join(repr(float(x)) for x in a)
    out = [f"box {f(b.position)} {f(b.quat_xyzw)} {f(2 * b.half_extents)}" for b in scene.boxes]
    out += [f"sphere {f(s.position)} {float(s.radius)!r}" for s in scene.spheres]
    out += [f"cylinder {f(c.position)} {f(c.quat_xyzw)} {float(c.radius)!r} {float(c.length)!r}" for c in scene.cylinders]
    return out


class Chomp(Planner):
    label = "CHOMP (MoveIt)"
    seeded = False     # MoveIt's CHOMP seeds its stochastic descent itself; repeats differ, but not under our control

    def __init__(self, setup, options):
        super().__init__(setup, options)
        driver = self.options.get("driver") or os.environ.get("CHOMP_DRIVER")
        if not driver or not os.path.exists(driver):
            raise RuntimeError("CHOMP needs its driver: build it with scripts/build/build_chomp.sh and set `driver:`")
        d = tempfile.mkdtemp(prefix="pb_chomp_")
        urdf, srdf = os.path.join(d, "robot.urdf"), os.path.join(d, "robot.srdf")
        open(urdf, "w").write(moveit_urdf(setup)); open(srdf, "w").write(moveit_srdf(setup))
        ros = self.options.get("ros_setup", "/opt/ros/humble/setup.bash")
        self.proc = subprocess.Popen(["bash", "-c", f"source {ros} && exec {os.path.abspath(driver)} {urdf} {srdf} arm"],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        first = self._read_reply()
        if not first.startswith("ready"):
            raise RuntimeError(f"CHOMP driver did not start: {first!r}")
        names = first.split()[1:]
        if sorted(names) != sorted(setup.robot.dof_names):
            raise RuntimeError(f"MoveIt group joints {names} != planned joints {setup.robot.dof_names}")
        self.perm = np.array([setup.robot.dof_names.index(n) for n in names])   # driver order -> setup order index
        self.params = dict(DEFAULT_PARAMS); self.params.update(self.options.get("params") or {})
        self.params["planning_time_limit"] = min(float(self.params["planning_time_limit"]), setup.budget_s)
        for k, v in self.params.items():
            if self._ask(f"param {k} {float(v)!r}") != "ok":
                raise RuntimeError(f"CHOMP driver rejected parameter {k}")

    def _read_reply(self):
        """The driver's next protocol line (MoveIt's own log lines on stdout are skipped)."""
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("CHOMP driver exited")
            line = line.strip()
            if line.split(" ")[0] in ("ready", "ok", "fail"):
                return line

    def _ask(self, text):
        self.proc.stdin.write(text + "\n"); self.proc.stdin.flush()
        return self._read_reply()

    def version(self):
        v = subprocess.run("dpkg-query -W -f='${Version}' ros-humble-moveit-planners-chomp 2>/dev/null", shell=True,
                           capture_output=True, text=True).stdout.split("-")[0]
        return f"MoveIt chomp_motion_planner {v}, {int(self.params['max_iterations'])} iterations, recovery {'on' if self.params['enable_failure_recovery'] else 'off'}"

    def plan(self, query):
        t0 = time.perf_counter()
        lines = scene_lines(query.scene)
        if self._ask("\n".join([f"scene {len(lines)}"] + lines)) != "ok":
            return None, {"status": "the driver rejected the scene"}
        f = lambda a: " ".join(repr(float(x)) for x in a)
        reply = self._ask(f"plan {f(query.start[self.perm])} {f(query.goal[self.perm])}")
        if not reply.startswith("ok"):
            return None, {"status": reply[5:] or "failed", "t_plan_s": time.perf_counter() - t0}
        n = int(reply.split()[1])
        P = np.array([[float(x) for x in self.proc.stdout.readline().split()] for _ in range(n)])
        q = np.empty_like(P); q[:, self.perm] = P
        info = {"t_plan_s": time.perf_counter() - t0, "chomp_solve_s": float(reply.split()[2]), "waypoints": n}
        return spline_timed(q, self.setup.limits, self.setup.robot.lower, self.setup.robot.upper), info

    def __del__(self):
        try:
            self.proc.stdin.write("quit\n"); self.proc.stdin.flush(); self.proc.wait(timeout=2)
        except Exception:
            pass
