"""OMPL (ompl.kavrakilab.org) through its Python bindings: one of its geometric planners, its own path simplification,
then Ruckig under the shared limits, exactly as the VAMP entries are timed.

`algorithm:` picks the planner; each is a separate benchmark entry (benchmark/planners.yaml):
  rrtconnect  RRT-Connect      prm     PRM       kpiece   KPIECE1          (stop at the first solution)
  rrtstar     RRT*             bitstar BIT*                                (improving: run for `time_limit` seconds)

The collision model is the shared one. `checker:`
  vamp    the VAMP robot module compiled from the same spherized URDF (its spheres are compared with the URDF's in
          model_check). OMPL calls it once per state, through Python. Default when the module is available.
  numpy   planner-bench's own NumPy model, the one the gate uses. About 100 times slower per check; needs nothing.
Either way OMPL's planning time here includes a Python call per collision check, which a C++ OMPL program would not
pay. Motions are checked at OMPL's discrete resolution (`resolution:` in rad, default 0.02).

Seeds: OMPL takes one global seed per process. It is set once (`seed:`, default 1), and every plan then draws the
next stream from it, so a whole run is reproducible, but run k of a query cannot be replayed on its own.
"""
import time

import numpy as np

from ..traj import ruckig_through
from . import Planner

ALGORITHMS = {"rrtconnect": ("RRTConnect", "OMPL RRT-Connect", False), "prm": ("PRM", "OMPL PRM", False),
              "kpiece": ("KPIECE1", "OMPL KPIECE", False), "rrtstar": ("RRTstar", "OMPL RRT*", True),
              "bitstar": ("BITstar", "OMPL BIT*", True)}
_SEEDED = False
TRACE_TIMES = [0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0]


class Ompl(Planner):
    seeded = True

    def __init__(self, setup, options):
        super().__init__(setup, options)
        from ompl import base as ob, geometric as og, util as ou
        self.ob, self.og = ob, og
        ou.setLogLevel(ou.LOG_ERROR)
        global _SEEDED
        if not _SEEDED:                                      # once per process: OMPL refuses a second seed
            ou.RNG.setSeed(int(self.options.get("seed", 1))); _SEEDED = True
        self.algorithm = self.options.get("algorithm", "rrtconnect")
        if self.algorithm not in ALGORITHMS:
            raise RuntimeError(f"OMPL algorithm {self.algorithm!r} not one of {sorted(ALGORITHMS)}")
        self.cls, self.label, self.anytime = ALGORITHMS[self.algorithm]
        self.time_limit = float(self.options.get("time_limit", 1.0 if self.anytime else setup.budget_s))
        self.resolution = float(self.options.get("resolution", 0.02))
        self.simplify = bool(self.options.get("simplify", True))
        rob = setup.robot
        self.space = ob.RealVectorStateSpace(rob.dof)
        b = ob.RealVectorBounds(rob.dof)
        for i in range(rob.dof):
            b.setLow(i, float(rob.lower[i])); b.setHigh(i, float(rob.upper[i]))
        self.space.setBounds(b)
        self.n = rob.dof
        want = self.options.get("checker")
        self.vamp = self.vmod = None
        module = self.options.get("module") or setup.robot_cfg.get("vamp_module")
        if want in (None, "vamp") and module:
            try:
                import vamp
                if hasattr(vamp, module) and getattr(vamp, module).dimension() == rob.dof:
                    self.vamp, self.vmod = vamp, getattr(vamp, module)
            except ImportError:
                pass
        if want == "vamp" and self.vmod is None:
            raise RuntimeError(f"checker: vamp needs a VAMP build with the {module} module")
        self.checker = "vamp" if self.vmod is not None else "numpy"
        self.checks = 0

    def version(self):
        from importlib.metadata import version
        return f"ompl {version('ompl')} {self.cls}, checker {self.checker}, resolution {self.resolution} rad" + \
            (f", {self.time_limit:g} s" if self.anytime else "")

    def model_check(self):
        if self.vmod is None:
            return {}
        from .vamp_planner import Vamp
        return Vamp.model_check(self)

    def _valid_fn(self, scene):
        n = self.n
        if self.vmod is not None:
            from .vamp_planner import to_vamp_env
            env = to_vamp_env(self.vamp, scene); validate = self.vmod.validate

            def valid(state):
                self.checks += 1
                return validate([state[i] for i in range(n)], env)
        else:
            rob = self.setup.robot; R = rob.sphere_radius

            def valid(state):
                self.checks += 1
                q = np.array([[state[i] for i in range(n)]])
                return bool((scene.distance(rob.spheres(q)) - R).min() >= 0 and rob.self_distance(q)[0] >= 0)
        return valid

    def plan(self, query):
        ob, og = self.ob, self.og
        t0 = time.perf_counter(); self.checks = 0
        ss = og.SimpleSetup(self.space)
        ss.setStateValidityChecker(self._valid_fn(query.scene))
        si = ss.getSpaceInformation()
        si.setStateValidityCheckingResolution(self.resolution / self.space.getMaximumExtent())
        start, goal = self.space.allocState(), self.space.allocState()
        for i in range(self.n):
            start[i] = float(query.start[i]); goal[i] = float(query.goal[i])
        ss.setStartAndGoalStates(start, goal)
        planner = getattr(og, self.cls)(si)
        if self.anytime:
            ss.setOptimizationObjective(ob.PathLengthOptimizationObjective(si))
        ss.setPlanner(planner)
        info = {"status": None}
        if self.anytime:                                     # in slices, to record the best cost so far after each
            trace, used, solved = [], 0.0, False
            for t in [x for x in TRACE_TIMES if x < self.time_limit] + [self.time_limit]:
                st = ss.solve(max(t - used, 1e-4)); used = time.perf_counter() - t0
                if ss.haveExactSolutionPath():
                    solved = True
                    trace.append((used, float(ss.getSolutionPath().length())))
            info["cost_trace"] = trace; info["cost_trace_kind"] = "one run, best cost after each time slice"
        else:
            st = ss.solve(self.time_limit); solved = ss.haveExactSolutionPath()
        info["status"] = str(st.asString()) if hasattr(st, "asString") else str(st)
        info["checks"] = self.checks
        if not solved:
            info["t_plan_s"] = time.perf_counter() - t0
            return None, info
        info["raw_cost_rad"] = float(ss.getSolutionPath().length())
        if self.simplify:
            ss.simplifySolution()
        path = ss.getSolutionPath()
        P = np.array([[path.getState(k)[i] for i in range(self.n)] for k in range(path.getStateCount())])
        P[0], P[-1] = query.start, query.goal
        info.update(waypoints=int(len(P)), t_plan_s=time.perf_counter() - t0, checks=self.checks)
        L = self.setup.limits
        return ruckig_through(P, L["velocity"], L["acceleration"], L["jerk"]), info
