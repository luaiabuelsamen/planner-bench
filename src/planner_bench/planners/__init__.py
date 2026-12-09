"""Planner adapters. Each one turns a query into a 1 kHz trajectory (or None) the way that planner's own pipeline does,
and is timed from the moment it receives the query to the moment the trajectory is ready."""
from __future__ import annotations

import importlib

REGISTRY = {
    "straight-line": "planner_bench.planners.line_planner:StraightLine",
    "vamp": "planner_bench.planners.vamp_planner:Vamp",
    "pyroki": "planner_bench.planners.pyroki_planner:PyRoki",
    "curobo": "planner_bench.planners.curobo_planner:CuRobo",
    "curobo-v2": "planner_bench.planners.curobo_v2_planner:CuRoboV2",
    "ompl": "planner_bench.planners.ompl_planner:Ompl",
    "chomp": "planner_bench.planners.chomp_planner:Chomp",
    "trajopt": "planner_bench.planners.trajopt_planner:TrajOpt",
    "stomp": "planner_bench.planners.stomp_planner:Stomp",
    "ptp": "planner_bench.planners.industrial_planner:PTP",
    "lin": "planner_bench.planners.industrial_planner:LIN",
}


def get(name):
    mod, cls = REGISTRY[name].split(":")
    return getattr(importlib.import_module(mod), cls)


class Planner:
    """Base class. Subclasses set `label` and implement plan(query) -> (Trajectory | None, info dict)."""
    label = "planner"
    seeded = False        # True: reseed(k) changes what plan() returns (a sampling planner)
    anytime = False       # True: keeps improving its solution; plan() puts a cost trace in info["cost_trace"]

    def __init__(self, setup, options):
        self.setup, self.options, self.seed = setup, dict(options or {}), 0

    def version(self):
        return ""

    def model_check(self):
        """How this planner's robot model compares with the shared one (empty if it is built from the same files)."""
        return {}

    def reseed(self, seed):
        """Called before each plan with the run's seed index (0, 1, ...). Deterministic planners ignore it."""
        self.seed = int(seed)

    def plan(self, query):
        raise NotImplementedError
