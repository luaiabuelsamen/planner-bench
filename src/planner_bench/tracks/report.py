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


def _ml(v, scale=1.0, fmt="{:.2f}", pick=max):
    """'median (largest)' of a list, scaled; '–' when empty. pick=min gives 'median (smallest)'."""
    return "–" if not len(v) else f"{fmt.format(scale * float(np.median(v)))} ({fmt.format(scale * float(pick(v)))})"


def cartesian_section(res):
    from . import cartesian as C
    E = res["entries"]; tol = res["tolerances"]; tasks = res["tasks"]
    n_ok = sum(t["expect"] == "feasible" and t["name"] not in res["withdrawn"] for t in tasks)
    n_bad = {k: sum(t["expect"] == k and t["name"] not in res["withdrawn"] for t in tasks) for k in C.CANNOT}

    def cannot(e, k):
        t = C.tally(e, k); n = sum(t.values()) - t["not supported"]
        if not e.get("speed_input", True) and k == "too_fast":
            return "not scored (no speed input)"
        if n == 0:
            return "not supported"
        extra = ", ".join(f"{t[o]} {o}" for o in ("warned", "silent", "held") if t[o])
        return f"{t['refused']}/{n}" + (f" ({extra})" if extra else "")

    def tmed(e):
        v = [float(np.median([x for x in r["t_ready_s"] if x is not None])) for r in e["records"]
             if r["outcome"] != "not supported" and any(x is not None for x in r["t_ready_s"])]
        return "–" if not v else (f"{1e3 * np.median(v):.0f} ms" if np.median(v) < 1 else f"{np.median(v):.2f} s")

    def same(e):
        r = [x for x in e["records"] if x["outcome"] != "not supported"]
        return f"{sum(bool(x['repeats_identical']) for x in r)}/{len(r)}"

    parts = ["\n## Track: Cartesian tool paths\n",
             f"{len(tasks)} tool paths for the UR5e (lines, circular arcs, waypoint sequences with a blend radius), each with a commanded constant tool speed: "
             f"{n_ok} that can be held, in free space and beside a box, and {sum(n_bad.values())} where the right answer is to refuse "
             f"({n_bad['too_fast']} too fast for the joints, {n_bad['blocked']} blocked by a box, {n_bad['unreachable']} out of reach). "
             "The measures are named after ISO 9283 clause 8, which defines them for a real robot measured with an external instrument. "
             "**Here they are computed on the planned 1 kHz trajectory through the kinematic model: they are properties of the plan, not measured robot accuracy.** "
             f"A run *holds* a path when the tool stays within {1e3 * tol['path_m']:g} mm and {np.rad2deg(tol['orientation_rad']):g}° of it, reaches its end, keeps the "
             f"mean tool speed over the middle half within {100 * tol['speed']:g}% of the commanded speed, and passes the 1 kHz check. "
             "A returned trajectory that does not is *warned* if the planner said so itself and *silent* if not. Plan and amendment: [runs.md](runs.md), T2; "
             "definitions: [measures.md](measures.md).\n",
             "\n### Verdicts\n",
             md(["Entry", "Takes a tool speed", f"Can be held ({n_ok}): held", "warned", "silent", "refused", "not supported",
                 f"Too fast ({n_bad['too_fast']}): refused", f"Blocked ({n_bad['blocked']}): refused", f"Out of reach ({n_bad['unreachable']}): refused",
                 "Time to trajectory, median", "Same output on 3 repeats"],
                [[e["label"], "yes" if e["speed_input"] else "no"] + [str(C.tally(e, "feasible")[o]) for o in ("held", "warned", "silent", "refused", "not supported")]
                 + [cannot(e, k) for k in C.CANNOT] + [tmed(e), same(e)] for e in E.values()]),
             "\nFor an entry that takes no tool speed, *held* means the path was held; its speed is in the next table and is not counted against it.\n",
             "\n### Path and speed, on the paths that can be held (median, largest in brackets, over returned runs)\n",
             md(["Entry", "Path", "Runs", "Path deviation, max (mm)", "Path deviation, RMS (mm)", "Orientation deviation, max (°)",
                 "Speed accuracy AV (%)", "Speed fluctuation FV (%)", "Peak speed ÷ commanded"],
                [[e["label"], k, str(len(C.values(e, "path_dev_max_m", k))), _ml(C.values(e, "path_dev_max_m", k), 1e3, "{:.3f}"),
                  _ml(C.values(e, "path_dev_rms_m", k), 1e3, "{:.3f}"), _ml(C.values(e, "ori_dev_max_rad", k), 180 / np.pi, "{:.3f}"),
                  _ml(C.values(e, "speed_accuracy", k), 100, "{:+.1f}", pick=lambda v: max(v, key=abs)), _ml(C.values(e, "speed_fluctuation", k), 100, "{:.1f}"),
                  _ml(C.values(e, "speed_max_ratio", k), 1, "{:.2f}")]
                 for e in E.values() for k in ("line", "arc", "sequence") if C.values(e, "path_dev_max_m", k)]),
             "\n### Corners of the blended sequences (median, extreme in brackets, over corners)\n",
             md(["Entry", "Corners", "Round-off CR (mm)", "Overshoot CO (mm)", "Lowest tool speed in the blend ÷ commanded (median, smallest)"],
                [[e["label"], str(len(C.values(e, "round_off_m", "sequence", corner=True))), _ml(C.values(e, "round_off_m", "sequence", corner=True), 1e3),
                  _ml(C.values(e, "overshoot_m", "sequence", corner=True), 1e3), _ml(C.values(e, "corner_speed_ratio", "sequence", corner=True), 1, "{:.2f}", pick=min)]
                 for e in E.values() if C.values(e, "round_off_m", "sequence", corner=True)]),
             "\nThe commanded blend radii are 20 to 40 mm. A round-off of 0 with a lowest speed of 0 is a stop at the corner.\n",
             "\n### The planner's own waypoints against the 1 kHz stream interpolated from them\n",
             "Pilz returns a point every 0.1 s (its last step is shorter) and MoveIt's function one per 10 mm, each with a velocity and an acceleration; "
             "the 1 kHz stream is the quintic interpolation a joint trajectory controller would apply. Joint limits are judged on the planner's own values. "
             "The stream's peaks are shown and not judged: they depend on the interpolation as much as on the planner.\n\n",
             md(["Entry", "Peak joint velocity ÷ limit, own values (largest)", "Peak joint acceleration ÷ limit, own values (largest)",
                 "Peak joint acceleration ÷ limit, 1 kHz stream, median (largest)", "Sequences: speed accuracy at its own waypoints (%)", "the same in the 1 kHz stream (%)"],
                [[e["label"], _own(e, "own_vel_ratio"), _own(e, "own_acc_ratio"),
                  _ml([r["gate"]["max_acc_ratio"] for r in e["records"] if r.get("returned") and r["expect"] == "feasible"]),
                  _ml([r["info"]["own_speed_accuracy"] for r in e["records"] if r.get("returned") and r["expect"] == "feasible" and r["kind"] == "sequence"
                       and r["info"].get("own_speed_accuracy") is not None], 100, "{:+.1f}", pick=lambda v: max(v, key=abs)),
                  _ml(C.values(e, "speed_accuracy", "sequence"), 100, "{:+.1f}", pick=lambda v: max(v, key=abs))]
                 for e in E.values() if any(r.get("returned") for r in e["records"])]),
             "\n### Problems withdrawn after the run (not scored)\n",
             md(["Problem", "Why", *[e["label"] for e in E.values()]],
                [[f"`{t}`", why] + [next(r["outcome"] for r in e["records"] if r["task"] == t) for e in E.values()] for t, why in res["withdrawn"].items()])]
    return parts


def _own(e, key):
    v = [r["info"][key] for r in e["records"] if r.get("returned") and r["expect"] == "feasible" and r["info"].get(key) is not None]
    return f"{max(v):.2f}" if v else "plans at 1 kHz"


SECTIONS = {"torque": torque_section, "cartesian": cartesian_section}


def sections(results_dir="results"):
    parts = []
    for name, res in load(results_dir).items():
        if name in SECTIONS:
            parts += SECTIONS[name](res)
    return parts
