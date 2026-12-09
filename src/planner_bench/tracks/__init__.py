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
# Tracks whose results are preliminary: a section in docs/results/index.md that says so and why, and no figure.
PRELIMINARY = {
    "controller": [
        "Universal Robots' controller simulator ran under processor emulation (its amd64 images on an arm64 board, slower "
        "than wall-clock time) and without its PolyScope user interface, not on an x86 machine or a real controller.",
        "Only one of the two registered ways of sending was run: streamed by a client over RTDE. The other, the same targets "
        "inside a controller program with no client in the timing loop, was stopped early (runs.md, T3 amendment 3), so "
        "whether the lag and the deviations come from the controller or from the client is not settled.",
        "The cause of the large deviations on plans that run near the joint speed limit is inferred, not shown.",
        "Its UR5e trajectories were planned on the sphere model and the 12 rad/s^2 limit that decisions 1 and 3 replaced "
        "(docs/record/decisions.md); it is not run again on this board (decision 4). How to run it on an x86 machine: "
        "docs/method/running.md, \"Controller track on an x86 machine\".",
    ],
}


def load(results_dir="results"):
    """{track: results dict} for every results/tracks/<track>.json that exists, in NAMES order."""
    d = Path(results_dir) / "tracks"
    return {n: json.loads((d / f"{n}.json").read_text()) for n in NAMES if (d / f"{n}.json").exists()}


def write(name, res, results_dir="results"):
    d = Path(results_dir) / "tracks"; d.mkdir(parents=True, exist_ok=True)
    (d / f"{name}.json").write_text(json.dumps(res, indent=1, default=float))
    return d / f"{name}.json"
