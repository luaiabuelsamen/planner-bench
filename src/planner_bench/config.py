"""A benchmark setup: one YAML file naming the robot, its limits, the scenes, the queries and the planners.

    robot:
      urdf: panda_spherized.urdf      # collision geometry as spheres (relative paths: relative to this file)
      srdf: panda.srdf                # optional; <disable_collisions> pairs are not checked
      joints: [...]                   # optional; planned joints in configuration order
      end_effector: panda_hand        # optional
    limits:                           # per joint, in configuration order (velocity defaults to the URDF's)
      velocity: [...]
      acceleration: [...]
      jerk: [...]
      jerk_judged: true               # false: jerk is reported, not pass/fail (where no published jerk limit exists)
    budget_s: 30                      # a query counts as solved only if its trajectory is ready within this time
    scenes:                           # boxes, spheres, cylinders (position, orientation_quat_xyzw, sizes)
      shelf: {box: [...], sphere: [...], cylinder: [...]}
    queries:
      - {name: q0, scene: shelf, start: [...], goal: [...]}
    problems: problems.json           # or: the queries in a JSON file next to the setup, {"queries": [...]}, each with
                                      # its own inline `scene` and a `family` (the scene family it is reported under)
    planners:                         # which planners to run and their options (python: interpreter to run it in)
      vamp: {module: panda}
      pyroki: {}
      curobo: {python: /path/to/curobo/venv/bin/python}
      curobo-patched: {planner: curobo, label: "cuRobo (patched)", env: {PYTHONPATH: /path/to/patched/src}}
                                    # any name: `planner:` picks the adapter, `label:` the name in the table
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from .robot import Robot, load_robot
from .scene import Scene


@dataclass
class Query:
    name: str
    start: np.ndarray
    goal: np.ndarray
    scene: Scene
    scene_name: str


@dataclass
class Setup:
    path: Path
    robot: Robot
    robot_cfg: dict
    limits: dict
    budget_s: float
    queries: list
    planners: dict = field(default_factory=dict)
    raw: dict = field(default_factory=dict)
    subset: str | None = None         # the named subsample in use (subsets.json), if any
    queries_in_set: int = 0           # how many queries the whole problem set has

    def resolve(self, p):
        return (self.path.parent / p).resolve() if p else None


def load_subsets(path) -> dict:
    """The pre-registered subsamples of a problem set: subsets.json next to its setup, {name: {"queries": [names]}}."""
    f = Path(path).resolve().parent / "subsets.json"
    return json.loads(f.read_text()) if f.exists() else {}


def load_setup(path, subset=None) -> Setup:
    """subset: keep only the queries of that named subsample (subsets.json next to the setup), in the set's order."""
    path = Path(path).resolve()
    raw = yaml.safe_load(path.read_text())
    if raw.get("problems"):
        raw = dict(raw); raw["queries"] = list(raw.get("queries") or []) + json.loads((path.parent / raw["problems"]).read_text())["queries"]
    rc = dict(raw["robot"])
    for k in ("urdf", "srdf"):
        if rc.get(k):
            rc[k] = str((path.parent / rc[k]).resolve())
    robot = load_robot(rc["urdf"], rc.get("srdf"), rc.get("joints"), rc.get("fixed_joint_values"))
    L = raw.get("limits") or {}
    n = robot.dof
    lim = {}
    for k in ("velocity", "acceleration", "jerk"):
        v = L.get(k)
        if v is None and k == "velocity":
            v = robot.urdf_velocity
        if v is None:
            raise ValueError(f"{path}: limits.{k} is required (one value per joint, or one value for all)")
        v = np.broadcast_to(np.asarray(v, float), (n,)).copy()
        if not np.all(np.isfinite(v)) or np.any(v <= 0):
            raise ValueError(f"{path}: limits.{k} must be positive and finite, got {v}")
        lim[k] = v
    # G3 (docs/record/runs.md): jerk is pass/fail only where the jerk limit is published; `jerk_judged: false` makes it reported only
    lim["jerk_judged"] = np.bool_(bool(L.get("jerk_judged", True)))
    scenes = {name: Scene.from_dict(d) for name, d in (raw.get("scenes") or {}).items()}
    if "scene" in raw:
        scenes["default"] = Scene.from_dict(raw["scene"])
    queries = []
    for i, q in enumerate(raw["queries"]):
        sn = q.get("scene", "default" if "default" in scenes else None)
        if isinstance(sn, dict):
            sc, sn = Scene.from_dict(sn), str(q.get("family", f"inline{i}"))
        elif sn is None:
            sc, sn = Scene(), "empty"
        else:
            sc = scenes[sn]
        s, g = np.asarray(q["start"], float), np.asarray(q["goal"], float)
        if len(s) != n or len(g) != n:
            raise ValueError(f"{path}: query {i} has {len(s)}/{len(g)} values, robot has {n} planned joints {robot.dof_names}")
        queries.append(Query(str(q.get("name", f"q{i}")), s, g, sc, sn))
    total = len(queries)
    if subset:
        subs = load_subsets(path)
        if subset not in subs:
            raise ValueError(f"{path}: no subsample {subset!r} in subsets.json (has: {sorted(subs)})")
        want = set(subs[subset]["queries"]); missing = want - {q.name for q in queries}
        if missing:
            raise ValueError(f"{path}: subsample {subset!r} names unknown queries {sorted(missing)[:5]}")
        queries = [q for q in queries if q.name in want]
    return Setup(path, robot, rc, lim, float(raw.get("budget_s", 30.0)), queries, dict(raw.get("planners") or {}), raw, subset, total)
