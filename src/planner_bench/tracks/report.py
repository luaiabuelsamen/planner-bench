"""Markdown sections of docs/results.md for the tracks, generated from results/tracks/*.json (never typed by hand)."""
from __future__ import annotations

import numpy as np

from . import load

SET_TITLES = {"mbm_panda": "Panda, MotionBenchMaker", "mbm_ur5": "UR5, MotionBenchMaker", "rail_pillars": "UR5e on a rail, two pillars",
              "rail_free": "UR5e on a rail, no obstacles", "ur5e_pillars": "UR5e, two pillars"}


def md(head, rows):
    return "\n".join(["| " + " | ".join(head) + " |", "|" + "---|" * len(head)] + ["| " + " | ".join(r) + " |" for r in rows]) + "\n"


def share(a, b):
    return "–" if not b else f"{a}/{b} ({100 * a / b:.0f}%)"


def planner_rows(sets):
    """[(name, label)] over the sets of a track result, in first-seen order."""
    out = {}
    for s in sets.values():
        for n, p in s["planners"].items():
            out.setdefault(n, p.get("label") or n)
    return list(out.items())


def torque_section(res):
    from .torque import summarize
    P = res["payloads_kg"]; kg = lambda m: f"{m:g} kg"
    parts = ["\n## Track: payload and torque feasibility\n",
             "Joint torques by inverse dynamics (" + res["library"] + ") on every stored trajectory that passed the gate, with a point mass at the tool. "
             "**Link inertias and torque limits are taken from the manufacturers' description files; they were not identified on a real robot, "
             "and friction and motor inertia are not modelled, so real torques are higher.** A run is within the limits when the peak of "
             "|torque| ÷ limit over joints and time is at most 1. Shares are over each planner's own solved runs. Plan: [runs.md](runs.md), T1; "
             "definitions: [measures.md](measures.md).\n",
             "\n### Robots, sources and which payloads are within the rating\n",
             md(["Set", "Model", "Gripper in the model", "Rated payload"] + [kg(m) for m in P] + ["Inertias and limits from"],
                [[SET_TITLES.get(st, st), s["robot"], f"{s['gripper_kg']:.2f} kg", f"{res['rated_payload_kg'][s['robot']]:g} kg"]
                 + ["reported" if ok else "over the rating" for ok in s["payload_within_rating"]] + [res["source"][s["robot"]]]
                 for st, s in res["sets"].items()]),
             "\n### Solved runs within the torque limits, all sets where the payload is within the rating\n",
             md(["Planner"] + [f"within limits, {kg(m)}" for m in P] + ["peak torque ÷ limit, median (largest): " + kg(P[0])] + [kg(m) for m in P[1:]],
                [[label] + [share(x["within"], x["runs"]) for x in summarize(res, n)]
                 + ["–" if x["median_ratio"] is None else f"{x['median_ratio']:.2f} ({x['max_ratio']:.2f})" for x in summarize(res, n)]
                 for n, label in planner_rows(res["sets"])])]
    for st, s in res["sets"].items():
        ok = [i for i, y in enumerate(s["payload_within_rating"]) if y]
        parts += [f"\n### {SET_TITLES.get(st, st)}: within limits, and which joint peaks most often at the largest rated payload\n",
                  md(["Planner"] + [kg(P[i]) for i in ok] + [f"joint with the peak at {kg(P[ok[-1]])} (runs)"],
                     [[label] + [share(*(lambda v: (sum(x <= 1 for x in v), len(v)))([r["peak_ratio"][i] for r in s["planners"][n]["records"]])) for i in ok]
                      + [_top_joint(s, n, ok[-1])] for n, label in planner_rows({st: s})])]
    return parts


def _top_joint(s, n, i):
    j = [r["peak_joint"][i] for r in s["planners"][n]["records"]]
    if not j:
        return "–"
    v, c = np.unique(j, return_counts=True); k = int(np.argmax(c))
    return f"{s['joints'][int(v[k])]} ({int(c[k])}/{len(j)})"


SECTIONS = {"torque": torque_section}


def sections(results_dir="results"):
    parts = []
    for name, res in load(results_dir).items():
        if name in SECTIONS:
            parts += SECTIONS[name](res)
    return parts
