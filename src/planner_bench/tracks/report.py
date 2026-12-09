"""Markdown sections of docs/results/index.md for the tracks, generated from results/tracks/*.json (never typed by hand)."""
from __future__ import annotations

import numpy as np

from . import load

SET_TITLES = {"panda_mbm": "Panda, MotionBenchMaker", "ur5_mbm": "UR5, MotionBenchMaker", "ur5e_rail_pillars": "UR5e on a rail, two pillars",
              "ur5e_rail_free": "UR5e on a rail, no obstacles", "ur5e_pillars": "UR5e, two pillars"}


def md(head, rows):
    return "\n".join(["| " + " | ".join(head) + " |", "|" + "---|" * len(head)] + ["| " + " | ".join(r) + " |" for r in rows]) + "\n"


def share(a, b):
    return "–" if not b else f"{a}/{b} ({100 * a / b:.0f}%)"


def planner_rows(sets):
    """[(name, label)] over the sets of a track result, in first-seen order."""
    from .. import entries
    names = entries.about(); out = {}
    for s in sets.values():
        for n, p in s["planners"].items():
            out.setdefault(n, names[n]["name"] if n in names else (p.get("label") or n))      # the planners file's name for the entry
    return list(out.items())


def torque_section(res):
    from .torque import summarize
    P = res["payloads_kg"]; kg = lambda m: f"{m:g} kg"
    parts = ["\n## Track: payload and torque feasibility\n",
             "Joint torques by inverse dynamics (" + res["library"] + ") on every stored trajectory that passed the gate, with a point mass at the tool. "
             "**Link inertias and torque limits are taken from the manufacturers' description files; they were not identified on a real robot, "
             "and friction and motor inertia are not modelled, so real torques are higher.** A run is within the limits when the peak of "
             "|torque| ÷ limit over joints and time is at most 1. Shares are over each planner's own solved runs. "
             "**The timing scored is the trajectory as it passed the gate, so for most entries it is the harness's, not the planner's:** "
             "the harness's time law for VAMP and OMPL (a stop at every waypoint) and for CHOMP, STOMP and TrajOpt (a quintic spline, at rest at "
             "both ends, through their positions; PyRoki's and cuRobo v0.7's timed knots go through the same spline), after the gate's "
             "slow-down where that was needed; only cuRobo V2 is scored on its own timing. Velocity and acceleration, for every row: the "
             "positions held at rest before and after and differenced at the gate's step, as the gate judges them (G3). UR5e sets and the "
             "entries planned again on the Panda and UR5: R12's runs; the other Panda and UR5 entries: R9's stored trajectories judged "
             "again under G3. Plan: [runs.md](../record/runs.md), T1, T6 and T7; "
             "definitions: [measures.md](../method/measures.md).\n",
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


def cartesian_patched(k, path=None):
    """True if the Cartesian track's entry k ran cuRobo's patched build: its environment in benchmark/cartesian.yaml
    points at the patched source (CUROBO_PATCHED_SRC). Read from the file, so a label can never claim the release."""
    import re
    from pathlib import Path
    import yaml
    f = Path(path or Path(__file__).resolve().parents[3] / "benchmark" / "cartesian.yaml")
    if not f.exists():
        return False
    raw = yaml.safe_load(re.sub(r"\$\{(\w+)\}", r"<\1>", f.read_text())) or {}
    e = (raw.get("planners") or {}).get(k) or {}
    return "<CUROBO_PATCHED_SRC>" in str((e.get("env") or {}).get("PYTHONPATH", ""))


def cartesian_label(k, label):
    """The entry's label, with the cuRobo build named where it is the patched one."""
    if cartesian_patched(k) and "patched" not in label:
        return label.replace("cuRobo v0.7", "cuRobo v0.7, patched optimiser", 1)
    return label


def cartesian_section(res):
    from . import cartesian as C
    E = {k: dict(e, label=cartesian_label(k, e["label"])) for k, e in res["entries"].items()}; tol = res["tolerances"]; tasks = res["tasks"]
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
             "A returned trajectory that does not is *warned* if the planner said so itself and *silent* if not. Since run T6 on the UR5e model, limits "
             "and position rule of decisions 1 to 3 (docs/record/decisions.md). Plan and amendment: [runs.md](../record/runs.md), T2 and T6; "
             "definitions: [measures.md](../method/measures.md).\n",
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


def _t(x):
    if x is None:
        return "–"
    return f"{1e3 * x:.0f} ms" if x < 1 else f"{x:.2f} s"


def cycle_section(res):
    from .cycle import summarize
    names = planner_rows(res["sets"])
    n_cyc = sum(s["cycles"] for s in res["sets"].values()); n_legs = sum(s["legs"] for s in res["sets"].values())
    rows = []
    for n, label in names:
        s = summarize(res, n)
        if s is None:
            continue
        ct, sh, pd = s["cycle_time_s"], s["planning_share"], s["path_difference_rad"]
        rows.append([label, share(s["legs_solved"], s["legs"]), share(s["cycles_completed"], s["cycles"]),
                     "–" if not ct else f"{np.median(ct):.2f} ({max(ct):.2f})", "–" if not sh else f"{100 * np.median(sh):.1f}%",
                     _t(s["t_p50_s"]), _t(s["t_p95_s"]), _t(s["t_p99_s"]), _t(s["t_max_s"]), str(s["answers"]),
                     share(s["identical"], s["pairs"]), share(s["same_within_tolerance"], s["pairs"]),
                     "–" if not pd else f"{max(pd):.3g}", str(s["outcome_differs"])])
    tol = res["same_tolerance"]
    return ["\n## Track: whole pick-and-place cycles\n",
            f"{n_cyc} cycles of five point-to-point legs (approach, pick, transfer, place, return) built from existing queries, {n_legs} legs, over "
            + ", ".join(f"{SET_TITLES.get(st, st)} ({s['cycles']})" for st, s in res["sets"].items()) +
            ". Each leg is planned on its own, twice, in two fresh processes with the same input and seed. A cycle is completed when all five legs "
            "pass the gate; its time is planning plus motion over the five legs. Planning time is the time until the planner answered, over every answer "
            "of both passes, solved or not. Cycle times are over each planner's own completed cycles, so they are not comparable between planners that "
            "complete different cycles. Every record is under the gate's current rule (G3; run T7): on the UR5e cycles every entry was planned "
            "again; on the Panda's the entries planned again in R12 (the spline-timed ones, PTP, LIN, PyRoki and the cuRobo v0.7 rows); "
            "the others (straight line, VAMP, OMPL, cuRobo V2) keep T4 and T4b's records, carried: G3 changed none of these entries' "
            "verdicts on the stored trajectories of the main problem sets (G3 re-judge); the track's own trajectories were deleted after "
            "measuring, so these records were not judged again. "
            + (f"Cycles with a leg whose start or goal collides on the current model ({sum(len(s.get('cycles_blocked') or []) for s in res['sets'].values())}) "
               "cannot be completed by any entry and are left out of *Cycles completed*; their legs stay in *Legs solved*. ") +
            "Plan: [runs.md](../record/runs.md), T4, T4b, T6 and T7; "
            "definitions: [measures.md](../method/measures.md).\n",
            "\n### Cycles, cycle time, tail of the planning time, determinism\n",
            md(["Planner", "Legs solved", "Cycles completed", "Cycle time, s: median (largest)", "Planning share of cycle time, median",
                "Planning time: median", "95th percentile", "99th percentile", "largest", "answers",
                "Same trajectory twice: bit for bit", f"within {tol['rad']:g} rad and {tol['s']:g} s", "Largest path difference (rad)", "Legs solved in one pass only"], rows)]


def scene_error_section(res):
    from .scene_error import summarize
    names = planner_rows(res["sets"]); E = res["errors_mm"]
    n_q = sum(s["queries"] for s in res["sets"].values())
    blocked = {mm: sum(s["ends_blocked"][str(mm)] for s in res["sets"].values()) for mm in E}
    rows, rel = [], []
    for n, label in names:
        s = summarize(res, n)
        if s is None:
            continue
        b = s["by_error"]; z = s["clearance_no_error_m"]
        rows.append([label] + [f"{b[mm]['solved']}/{b[mm]['runs']}" for mm in E] + [share(b[mm]["collide"], b[mm]["solved"]) for mm in E]
                    + [f"{1e3 * max(b[mm]['deepest_m'] for mm in E):.1f}"])
        rel.append([label, "–" if not z else f"{1e3 * np.median(z):.1f}", "–" if not z else f"{1e3 * min(z):.2f}"]
                   + [share(b[mm]["closer_than_error_no_error"], b[mm]["no_error_runs"]) + " · " + share(b[mm]["collide"], b[mm]["solved"]) for mm in E])
    return ["\n## Track: scene-error sweep\n",
            f"{n_q} queries ({', '.join(SET_TITLES.get(st, st) + ': ' + str(s['queries']) for st, s in res['sets'].items())}), "
            f"each planned against a scene whose every obstacle is moved by {', '.join(str(mm) for mm in E)} mm in a fixed random direction, then checked "
            "against the true scene. *Solved* is in the scene the planner was given; *collides* is against the true scene, among the solved. "
            "Queries whose start or goal ends up inside a shifted obstacle cannot be solved by anyone: "
            + ", ".join(f"{blocked[mm]} at {mm} mm" for mm in E) + ". Every record is under the gate's current rule (G3; run T7): on the UR5e every entry was planned again; on the Panda and UR5 "
            "the entries planned again in R12; the others (straight line, VAMP, OMPL, cuRobo V2) keep T5's records, carried: G3 changed none "
            "of these entries' verdicts on the stored trajectories of the main problem sets (G3 re-judge); the track's own trajectories were "
            "deleted after measuring, so these records were not judged again. Plan: [runs.md](../record/runs.md), T5, T6 and T7; "
            "definitions: [measures.md](../method/measures.md).\n",
            "\n### Solved in the given scene, and collisions with the true scene\n",
            md(["Planner"] + [f"solved, {mm} mm" for mm in E] + [f"collides, {mm} mm" for mm in E] + ["Deepest penetration (mm)"], rows),
            "\n### Against the planner's closest approach with no error (same queries, main run)\n",
            "Each cell: the share of the planner's error-free runs that come closer to an obstacle than the error size · the share of its runs at that "
            "error size that collide with the true scene.\n\n",
            md(["Planner", "Closest approach with no error, median (mm)", "smallest (mm)"] + [f"closer than {mm} mm · collides at {mm} mm" for mm in E], rel)]


# point-to-point rows carry the planners file's names; the tool-path rows are the Cartesian track's own entries
CTRL_LABEL = {"vamp": "VAMP RRT-Connect", "ompl-rrtconnect": "OMPL RRT-Connect", "chomp-det": "CHOMP, deterministic",
              "stomp": "STOMP (library optimiser, task re-implemented)",
              "trajopt-margin": "TrajOpt, example settings", "pyroki": "PyRoki", "curobo-patched": "cuRobo v0.7, patched optimiser", "curobo-v2": "cuRobo V2",
              "lin": "LIN/CIRC baseline", "pilz": "Pilz (MoveIt)", "moveit-cartesian": "MoveIt computeCartesianPath", "descartes-trajopt": "Descartes + TrajOpt",
              "curobo": "cuRobo v0.7, patched optimiser, line constraint"}
MODE_TITLE = {"stream": "Streamed: one target per controller cycle sent over RTDE by a client",
              "program": "In a program: the same targets written into one controller program, no client in the loop"}


def controller_section(res):
    from .controller import summarize
    med = lambda v, sc=1e3, f="{:.0f}": "–" if not v else f"{f.format(sc * float(np.median(v)))} ({f.format(sc * float(max(v, key=abs)))})"
    from . import PRELIMINARY
    parts = ["\n## Track: controller in the loop (preliminary)\n",
             "**Preliminary, and not drawn in the figures,** for three reasons:\n\n"
             + "".join(f"- {x}\n" for x in PRELIMINARY["controller"]) + "\n"
             "Can a UR controller realise the plan? A subsample of UR5e trajectories from the point-to-point benchmark and from the Cartesian track is sent "
             "to Universal Robots' controller simulator as one `servoj` target per 2 ms controller cycle, and the controller's own commanded joint stream "
             "is compared with the plan, in the controller's own time. **The simulator runs the real controller software against a simulated arm with no "
             "real physics (the simulated arm follows the commanded stream exactly), here under processor emulation and without the PolyScope user "
             "interface. These numbers say what the controller commands, not how accurately a robot would move.** Median over the trajectories, the "
             "largest in brackets. "
             "**The trajectories sent are stored ones that passed the gate, timed as the gate passed them:** by the harness's time law for "
             "VAMP, OMPL, CHOMP, STOMP and TrajOpt (a stop at every waypoint, or the spline of the time, a clamped cubic, through the positions: "
             "these trajectories predate G3's quintic), not by the planner; "
             "cuRobo and PyRoki by their own timing. The gate of the time (before decision 2) judged cuRobo on the acceleration it reports; the controller is sent positions "
             "only, which for cuRobo v0.7 imply much larger accelerations (see the diagnostic above). "
             "Plan and amendment: [runs.md](../record/runs.md), T3; definitions: [measures.md](../method/measures.md).\n"]
    for mode in res["modes"]:
        keys = []
        for r in res["records"]:
            if r["mode"] == mode and (r["track"], r["planner"]) not in keys:
                keys.append((r["track"], r["planner"]))
        rows = []
        for track, p in keys:
            s = summarize(res, mode, p)
            rows.append([CTRL_LABEL.get(p, p), track, share(s["completed"], s["runs"]),
                         ", ".join(s["safety_events"]) or ("–" if not s["errors"] else f"{len(s['errors'])} not run"),
                         "–" if s["torque_warned"] is None else f"{s['torque_warned']}/{s['runs']}" + (f" (up to {s['torque_peak_ratio']:.2f} × limit)" if s["torque_peak_ratio"] else ""),
                         med(s["lag_s"]), med(s["tool_dev_max_m"], f="{:.1f}"), med(s["tool_dev_max_lag_removed_m"], f="{:.1f}"),
                         med(s["tool_path_dev_max_m"], f="{:.2f}"), med(s["start_latency_s"]), med(s["added_duration_s"])])
        m = res["modes"][mode]
        parts += [f"\n### {MODE_TITLE[mode]}\n",
                  f"Controller version {'.'.join(str(x) for x in m['controller_version'])}; {m['interface']}.\n\n" if mode == "stream" else "",
                  md(["Planner", "Trajectories from", "Completed", "Safety events", "Controller's torque warning on", "Lag (ms)",
                      "Tool deviation at the same time (mm)", "after removing the lag (mm)", "Off the planned path (mm)", "Start latency (ms)", "Added duration (ms)"], rows)]
        R = [r for r in res["records"] if r["mode"] == mode and r.get("plan_peak_speed_rad_s") is not None]
        split = []
        for name, f in (("below 2.8 rad/s", lambda v: v < 2.8), ("2.8 rad/s or more (the benchmark's limit for this robot is 3.14)", lambda v: v >= 2.8)):
            G = [r for r in R if f(r["plan_peak_speed_rad_s"])]
            if G:
                off = [1e3 * r["tool_path_dev_max_m"] for r in G]
                left = [o for o in off if o > 1.5]
                split.append([name, str(len(G)), share(sum(bool(r["completed"]) for r in G), len(G)), share(sum(o <= 1.5 for o in off), len(G)),
                              f"{np.median(off):.2f} ({max(off):.1f})", f"{np.median(left):.1f} ({len(left)})" if left else "–",
                              f"{max(r['stream_peak_speed_rad_s'] for r in G):.2f}"])
        parts += ["\n#### By the plan's own peak joint speed\n",
                  md(["Plan's peak joint speed", "Trajectories", "Completed", "Within 1.5 mm of the planned path", "Off the planned path (mm), median over all (largest)",
                      "Off the planned path (mm), median over those more than 1.5 mm off it (how many)", "Largest joint speed in the commanded stream (rad/s)"], split)]
    return parts


SECTIONS = {"torque": torque_section, "cartesian": cartesian_section, "controller": controller_section, "cycle": cycle_section, "scene_error": scene_error_section}


def sections(results_dir="results"):
    parts = []
    for name, res in load(results_dir).items():
        if name in SECTIONS:
            parts += SECTIONS[name](res)
    return parts
