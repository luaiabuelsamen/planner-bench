"""Planner adapters. Each one turns a query into a 1 kHz trajectory (or None) the way that planner's own pipeline does,
and is timed from the moment it receives the query to the moment the trajectory is ready."""
from __future__ import annotations

import importlib

REGISTRY = {
    "straight-line": "planner_bench.planners.line:StraightLine",
    "vamp": "planner_bench.planners.vamp_planner:Vamp",
    "pyroki": "planner_bench.planners.pyroki_planner:PyRoki",
    "curobo": "planner_bench.planners.curobo_planner:CuRobo",
}


def get(name):
    mod, cls = REGISTRY[name].split(":")
    return getattr(importlib.import_module(mod), cls)


class Planner:
    """Base class. Subclasses set `label` and implement plan(query) -> (Trajectory | None, info dict)."""
    label = "planner"

    def __init__(self, setup, options):
        self.setup, self.options = setup, dict(options or {})

    def version(self):
        return ""

    def model_check(self):
        """How this planner's robot model compares with the shared one (empty if it is built from the same files)."""
        return {}

    def plan(self, query):
        raise NotImplementedError
