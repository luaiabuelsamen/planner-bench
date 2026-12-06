"""PyRoki (chungmin99/pyroki): trajectory optimisation in JAX, after its 07_trajopt example.

Per query: N knots (default 50) from start to goal, held at rest on two knots at each end; smoothness and
acceleration costs; joint position, velocity, acceleration and jerk limits as constraints (the shared limits);
self-collision as a cost and world collision on swept capsules between knots as a hard constraint. The first
duration is 1.5 times Ruckig's straight-line time; if PyRoki's own check (knot collisions, end points) fails, the
duration grows by 1.5x and it tries again, until `attempts` or the time budget runs out. The knots become a 1 kHz
trajectory through the harness spline (traj.spline_through: a quintic that starts and ends at rest; a clamped cubic up to v0.6).

Robot: the shared spherized URDF, with the spheres as PyRoki's sphere decomposition and the shared self-collision
pairs. Obstacles: boxes, spheres, and cylinders as capsules (conservative). JAX compiles once per obstacle count;
counts are padded to the largest scene in the setup so the compile happens once, during warm-up.
"""
import os
import re
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np

from ..robot import MOVABLE
from ..traj import ruckig_through, spline_through
from . import Planner


def shared_urdf_text(setup):
    """The setup's URDF for PyRoki: no <mimic>, unplanned movable joints fixed, the shared velocity limits."""
    root = ET.fromstring(open(setup.robot.urdf_path).read())
    vel = dict(zip(setup.robot.dof_names, setup.limits["velocity"]))
    for j in root.findall("joint"):
        for m in j.findall("mimic"):
            j.remove(m)
        if j.get("type") in MOVABLE and j.get("name") not in vel:
            if setup.robot.fixed_values.get(j.get("name"), 0.0) != 0.0:
                raise NotImplementedError("PyRoki adapter: unplanned joints must be held at 0")
            j.set("type", "fixed")
        lim = j.find("limit")
        if j.get("name") in vel and lim is not None:
            lim.set("velocity", repr(float(vel[j.get("name")])))
    return ET.tostring(root, encoding="unicode")


class PyRoki(Planner):
    label = "PyRoki"

    def __init__(self, setup, options):
        super().__init__(setup, options)
        cache = os.path.expanduser(self.options.get("jax_cache", "~/.cache/planner-bench/jax"))
        import jax
        jax.config.update("jax_compilation_cache_dir", cache)
        jax.config.update("jax_persistent_cache_min_compile_time_secs", 1.0)
        import jax.numpy as jnp, jax_dataclasses as jdc, jaxls, pyroki as pk, yourdfpy
        from jaxls import Cost
        from pyroki._residuals._residuals import limit_acceleration_residual, limit_jerk_residual
        self.jax, self.jnp, self.pk = jax, jnp, pk
        rob = setup.robot
        with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as f:
            f.write(shared_urdf_text(setup)); tmp = f.name
        urdf = yourdfpy.URDF.load(tmp, load_meshes=False, build_collision_scene_graph=False, load_collision_meshes=False)
        os.unlink(tmp)
        self.robot = pk.Robot.from_urdf(urdf)
        names = list(self.robot.joints.actuated_names)
        if sorted(names) != sorted(rob.dof_names):
            raise RuntimeError(f"PyRoki actuated joints {names} != planned joints {rob.dof_names}")
        self.perm = np.array([rob.dof_names.index(n) for n in names])     # pyroki order -> setup order index
        sph = {}
        for li, link in enumerate(rob.links):
            idx = np.nonzero(rob.sphere_link == li)[0]
            sph[link] = {"centers": rob.sphere_center[idx].tolist(), "radii": rob.sphere_radius[idx].tolist()}
        checked = {frozenset((rob.links[rob.sphere_link[a]], rob.links[rob.sphere_link[b]])) for a, b in rob.self_pairs}
        ignore = tuple((a, b) for i, a in enumerate(rob.links) for b in rob.links[i + 1:] if frozenset((a, b)) not in checked)
        self.coll = pk.collision.RobotCollision.from_sphere_decomposition(sph, urdf, user_ignore_pairs=ignore, ignore_immediate_adjacents=False)
        self.T = int(self.options.get("knots", 50))
        self.attempts = int(self.options.get("attempts", 4))
        L = setup.limits
        self.amax, self.jmax = jnp.asarray(L["acceleration"][self.perm]), jnp.asarray(L["jerk"][self.perm])
        self.counts = {k: max(1, max(len(getattr(q.scene, k)) for q in setup.queries)) for k in ("boxes", "spheres", "cylinders")}
        acc_c = Cost.factory(kind="constraint_leq_zero")(limit_acceleration_residual)
        jerk_c = Cost.factory(kind="constraint_leq_zero")(limit_jerk_residual)
        T = self.T
        linear_solver = self.options.get("linear_solver", "conjugate_gradient")

        def world_res(vals, robot, coll, w, pa, pb):
            caps = coll.get_swept_capsules(robot, vals[pa], vals[pb])
            return pk.collision.collide(caps.reshape((-1, 1)), w.reshape((1, -1))).flatten()

        @jdc.jit
        def solve(robot, coll, worlds, q0, q1, init, dt, amax, jmax):
            V = robot.joint_var_cls; a = jnp.arange; tv = V(a(T))
            rb, cb = jax.tree.map(lambda x: x[None], robot), jax.tree.map(lambda x: x[None], coll)

            @Cost.factory(kind="constraint_eq_zero", name="start")
            def start(vals, var):
                return (vals[var] - q0).flatten()

            @Cost.factory(kind="constraint_eq_zero", name="goal")
            def goal(vals, var):
                return (vals[var] - q1).flatten()
            costs = [pk.costs.smoothness_cost(V(a(1, T)), V(a(0, T - 1)), jnp.array([1.0])[None]),
                     pk.costs.five_point_acceleration_cost(V(a(2, T - 2)), V(a(4, T)), V(a(3, T - 1)), V(a(1, T - 3)), V(a(0, T - 4)), dt, jnp.array([0.1])[None]),
                     pk.costs.self_collision_cost(rb, cb, tv, 0.02, 5.0),
                     pk.costs.limit_constraint(rb, tv),
                     pk.costs.limit_velocity_constraint(rb, V(a(1, T)), V(a(0, T - 1)), dt),
                     acc_c(V(a(2, T - 2)), V(a(4, T)), V(a(3, T - 1)), V(a(1, T - 3)), V(a(0, T - 4)), dt, amax[None]),
                     jerk_c(V(a(6, T)), V(a(5, T - 1)), V(a(4, T - 2)), V(a(2, T - 4)), V(a(1, T - 5)), V(a(0, T - 6)), dt, jmax[None]),
                     start(V(a(0, 2))), goal(V(a(T - 2, T)))]
            for k, w in enumerate(worlds):
                costs.append(Cost(world_res, (rb, cb, jax.tree.map(lambda x: x[None], w), V(a(0, T - 1)), V(a(1, T))),
                                  kind="constraint_geq_zero", name=f"world{k}"))
            sol = jaxls.LeastSquaresProblem(costs=costs, variables=[tv]).analyze().solve(
                verbose=False, linear_solver=linear_solver, initial_vals=jaxls.VarValues.make((tv.with_value(init),)))
            knots = sol[tv]
            caps = coll.get_swept_capsules(robot, knots[:-1], knots[1:])
            dmin = jnp.min(jnp.stack([jnp.min(pk.collision.collide(caps.reshape((-1, 1)), w.reshape((1, -1)))) for w in worlds]))
            return knots, dmin
        self.solve = solve

    def version(self):
        return f"pyroki (jax {self.jax.__version__}, {self.jax.default_backend()}), {self.T} knots"

    def worlds(self, scene):
        pk, n = self.pk, self.counts
        far = lambda i: [100.0, 100.0, 100.0 + i]
        B = scene.boxes; S = scene.spheres; C = scene.cylinders
        wxyz = lambda q: [q[3], q[0], q[1], q[2]]
        boxes = pk.collision.Box.from_extent(
            np.array([2 * b.half_extents for b in B] + [[0.01] * 3] * (n["boxes"] - len(B))),
            np.array([b.position for b in B] + [far(i) for i in range(n["boxes"] - len(B))]),
            np.array([wxyz(b.quat_xyzw) for b in B] + [[1.0, 0, 0, 0]] * (n["boxes"] - len(B))))
        spheres = pk.collision.Sphere.from_center_and_radius(
            np.array([s.position for s in S] + [far(50 + i) for i in range(n["spheres"] - len(S))]),
            np.array([s.radius for s in S] + [0.005] * (n["spheres"] - len(S))))
        caps = pk.collision.Capsule.from_radius_height(
            np.array([c.radius for c in C] + [0.005] * (n["cylinders"] - len(C))),
            np.array([c.length for c in C] + [0.01] * (n["cylinders"] - len(C))),
            np.array([c.position for c in C] + [far(100 + i) for i in range(n["cylinders"] - len(C))]),
            np.array([wxyz(c.quat_xyzw) for c in C] + [[1.0, 0, 0, 0]] * (n["cylinders"] - len(C))))
        return (boxes, spheres, caps)

    def plan(self, query):
        jnp, L = self.jnp, self.setup.limits
        t0 = time.perf_counter()
        q0, q1 = query.start[self.perm], query.goal[self.perm]
        worlds = self.worlds(query.scene)
        D = 1.5 * max(ruckig_through([query.start, query.goal], L["velocity"], L["acceleration"], L["jerk"]).duration, 0.05)
        init = jnp.asarray(np.linspace(q0, q1, self.T))
        info = {"attempts": 0}
        for k in range(self.attempts):
            if time.perf_counter() - t0 > self.setup.budget_s:
                break
            dt = D / (self.T - 1)
            knots, dmin = self.solve(self.robot, self.coll, worlds, jnp.asarray(q0), jnp.asarray(q1), init, dt, self.amax, self.jmax)
            knots = np.asarray(knots); dmin = float(dmin); info["attempts"] = k + 1
            ok = dmin >= 0 and np.abs(knots[0] - q0).max() <= 1e-3 and np.abs(knots[-1] - q1).max() <= 1e-3
            if ok:
                inv = np.argsort(self.perm)
                q = knots[:, inv]
                info.update(duration_s=D, knot_min_distance_m=dmin, t_plan_s=time.perf_counter() - t0)   # before the spline to 1 kHz
                return spline_through(np.arange(self.T) * dt, q, self.setup.robot.lower, self.setup.robot.upper), info
            D *= 1.5
        info["status"] = "PyRoki's own check failed on every attempt"; info["t_plan_s"] = time.perf_counter() - t0
        return None, info
