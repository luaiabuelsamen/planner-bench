from ..traj import ruckig_through
from . import Planner


class StraightLine(Planner):
    """Reference: the straight joint-space line, timed with Ruckig. No collision checking, so it shows what the gate
    rejects when nothing plans around obstacles. Needs no planner library."""
    label = "straight line"

    def plan(self, query):
        L = self.setup.limits
        return ruckig_through([query.start, query.goal], L["velocity"], L["acceleration"], L["jerk"]), {"t_plan_s": 0.0}
