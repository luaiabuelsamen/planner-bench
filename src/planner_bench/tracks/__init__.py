"""Tracks: measures beyond the point-to-point benchmark (docs/ROADMAP.md), each behind the same robot model, gate and
stored trajectories, each writing one file in results/tracks/.

    torque       joint torques by inverse dynamics on the stored trajectories, at several payloads
    cartesian    tool paths (lines, arcs, blended sequences) at a commanded tool speed
    controller   the stream a simulated UR controller commands, against the plan
    cycle        pick-and-place cycles: whole-cycle time, tail planning time, determinism
    scene_error  plans made against a mis-calibrated scene, checked against the true one
"""
import json
from pathlib import Path

NAMES = ("torque", "cartesian", "controller", "cycle", "scene_error")


def load(results_dir="results"):
    """{track: results dict} for every results/tracks/<track>.json that exists, in NAMES order."""
    d = Path(results_dir) / "tracks"
    return {n: json.loads((d / f"{n}.json").read_text()) for n in NAMES if (d / f"{n}.json").exists()}


def write(name, res, results_dir="results"):
    d = Path(results_dir) / "tracks"; d.mkdir(parents=True, exist_ok=True)
    (d / f"{name}.json").write_text(json.dumps(res, indent=1, default=float))
    return d / f"{name}.json"
