"""Markdown tables of every measure, generated from results/<set>.json (never typed by hand).

    planner-bench report        writes docs/results/index.md, results/summary.json and the figures (plots.py)
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .glossary import plain
from .paths import EXAMPLE_NAMES
from .report import RECHECK_TYPES, measures

# the five full problem sets first, then the two six-query examples (the quick demo)
SET_TITLES = {"panda_mbm": "Panda, MotionBenchMaker", "ur5_mbm": "UR5, MotionBenchMaker", "ur5e_rail_pillars": "UR5e on a rail, two pillars",
              "ur5e_rail_free": "UR5e on a rail, no obstacles", "ur5e_pillars": "UR5e, two pillars",
              "panda_6": "Panda example, six MotionBenchMaker queries", "ur5e_cell": "UR5e example, three cells"}
SET_SHORT = {"panda_mbm": "Panda MBM", "ur5_mbm": "UR5 MBM", "ur5e_rail_pillars": "Rail, pillars", "ur5e_rail_free": "Rail, free",
             "ur5e_pillars": "UR5e, pillars", "panda_6": "Panda example", "ur5e_cell": "UR5e example"}


# The main run (docs/record/runs.md, R10) measured every trajectory and then deleted it, keeping those of every KEEP_EVERY-th
# problem of each set's subsample (scripts/history/run_r10.sh, KEEP=10; `bench --drop-trajectories --keep-every 10`).
KEEP_EVERY = 10


def kept_note(results):
    """What of the main run's trajectories was kept on disk, and why; counts from the result files."""
    full = {st: r for st, r in results.items() if r.get("tier") == "full"}
    if not full:
        return ""
    kept = {st: -(-r["queries"] // KEEP_EVERY) for st, r in full.items()}
    return (f"\n**Only every {KEEP_EVERY}th problem's trajectories of the main run were kept** (problems 1, {1 + KEEP_EVERY}, {1 + 2 * KEEP_EVERY}, … of each "
            f"set's subsample: {' + '.join(str(v) for v in kept.values())} = {sum(kept.values())} of {sum(r['queries'] for r in full.values())} problems, "
            "every run of every entry). Every trajectory was measured, with every measure in these tables, as soon as its planner had finished, and the "
            "others were then deleted: keeping all of them would have taken the board's disk below the free space it must keep. So a measure added "
            "later can be computed on the kept tenth only. The main runs are R10 for the Panda and UR5 and R11 for the UR5e ([runs.md](../record/runs.md)). "
            "The torque track's UR5e rows were computed from R11's trajectories before they were deleted; its Panda and UR5 rows, and the "
            "controller track, rest on R9's trajectories, which were all kept.\n")


def main_sets(results):
    """The sets the headline table and figures are about: the full problem sets when any has results, else all."""
    full = {st: r for st, r in results.items() if r.get("tier") == "full"}
    return full or results


def sample_note(res):
    """'56 queries, a pre-registered subsample of the set's 699' or '6 queries'."""
    if res.get("subset") and res.get("queries_in_set") and res["queries_in_set"] != res["queries"]:
        return f"{res['queries']} queries, a pre-registered stratified subsample (`{res['subset']}`) of the set's {res['queries_in_set']}"
    return f"{res['queries']} queries"


class Results(dict):
    """{set name: results dict}; `dir` is the directory they were read from (the tracks' files are in dir/tracks/)."""
    dir = None


def load_results(results_dir="results"):
    """{set name: results dict} for every results/<set>.json and results/examples/<example>.json, in SET_TITLES order."""
    out = Results(); out.dir = Path(results_dir)
    files = sorted([*Path(results_dir).glob("*.json"), *Path(results_dir).glob("examples/*.json")], key=lambda p: (p.stem not in SET_TITLES, list(SET_TITLES).index(p.stem) if p.stem in SET_TITLES else 0, p.stem))
    for f in files:
        d = json.loads(f.read_text())
        if isinstance(d, dict) and "planners" in d:
            from . import entries
            names = entries.about()
            for k, pl in d["planners"].items():                  # one name per entry in every table and figure: the planners file's
                if k in names and isinstance(pl, dict):
                    pl["label"] = names[k]["name"]
            out[f.stem] = d
    return out


def t(s):
    if s is None:
        return "–"
    if s < 1e-3:
        return f"{s * 1e6:.0f} µs"
    return f"{s * 1e3:.1f} ms" if s < 1 else f"{s:.2f} s"


def num(x, fmt="{:.2f}", none="–"):
    return none if x is None else fmt.format(x)


def sci(x):
    if x is None:
        return "–"
    if x == 0:
        return "0"
    e = int(np.floor(np.log10(abs(x))))
    if e == 0:
        return f"{x:.1f}"
    return f"{x:.0f}" if 0 < e < 4 else f"{x / 10 ** e:.1f}e{e}"


def mm(x):
    return "–" if x is None else f"{x * 1e3:.1f} mm"


def md(head, rows):
    return "\n".join(["| " + " | ".join(head) + " |", "|" + "---|" * len(head)] + ["| " + " | ".join(r) + " |" for r in rows]) + "\n"


def _ran(rows):
    return [r for r in rows if not r["error"]]


def pct_range(iv):
    return "–" if not iv else f"{iv[0] * 100:.1f} to {iv[1] * 100:.1f}%"


def t_range(iv):
    return "" if not iv else f" [{t(iv[0])} to {t(iv[1])}]"


def num_range(iv, fmt="{:.2f}", scale=1.0):
    return "" if not iv else f" [{fmt.format(iv[0] * scale)} to {fmt.format(iv[1] * scale)}]"


def success_table(rows):
    tol = max((r.get("penetration_tolerance_m") or 0.0 for r in rows if not r["error"]), default=0.0)
    head = ["Planner", f"Runs solved (n), penetration up to {tol * 1e3:g} mm accepted", "share", "95% interval: Wilson, on runs",
            "bootstrap over problems", "at zero tolerance", f"as returned ({tol * 1e3:g} mm)", "as returned (zero)",
            "Queries solved on every run", f"Not solved ({tol * 1e3:g} mm), why"]
    out = []
    for r in rows:
        if r["error"]:
            out.append([r["label"], "not run: " + r["error"][:70]] + [""] * (len(head) - 2)); continue
        why = "; ".join(f"{k} ({v})" for k, v in r["why_not"].items()) or "–"
        out.append([r["label"], f"{r['solved']}/{r['runs']}", num(r["success"], "{:.1%}"), pct_range(r["success_wilson"]),
                    pct_range(r["success_bootstrap"]), f"{r['solved_zero']}/{r['runs']}", f"{r['solved_as_returned']}/{r['runs']}",
                    f"{r['solved_as_returned_zero']}/{r['runs']}", f"{r['queries_solved_every_seed']}/{r['queries']}", why])
    return md(head, out)


def time_table(rows):
    """Time to an executable trajectory, split into the planner's own work and the harness's (docs/method/measures.md)."""
    head = ["Planner", "Solved runs (n)", "Planning time, median [95% interval]", "Harness time (to 1 kHz, rescaling), median",
            "Time to trajectory, median [95% interval]", "quartiles", "Motion time as executed, median [95% interval]"]
    out = []
    for r in _ran(rows):
        if not r["solved"]:
            out.append([r["label"], "0"] + ["–"] * (len(head) - 2)); continue
        c = r["ci"]
        out.append([r["label"], str(r["solved"]), t(r["t_plan_s"]) + t_range(c["t_plan_s"]), t(r["t_harness_s"]),
                    t(r["t_ready_s"]) + t_range(c["t_ready_s"]), f"{t(r['t_ready_p25_s'])} to {t(r['t_ready_p75_s'])}",
                    t(r["t_exec_s"]) + t_range(c["t_exec_s"])])
    return md(head, out)


def quality_table(rows):
    head = ["Planner", "Length ÷ best known, median [95% interval] (90th pct.)", "Length ÷ straight line", "Joint length", "Tool path length",
            "Closest approach, median [95% interval] (worst)", "Mean clearance"]
    out = []
    for r in _ran(rows):
        if not r["solved"]:
            out.append([r["label"], "none solved", "", "", "", "", ""]); continue
        c = r["ci"]
        out.append([r["label"], f"{num(r['length_ratio_best'])}{num_range(c['length_ratio_best'])} ({num(r['length_ratio_best_p90'])})",
                    num(r["length_over_straight"]),
                    num(r["joint_length_rad"], "{:.2f} rad"), num(r["cartesian_length_m"], "{:.2f} m"),
                    f"{mm(r['clearance_min_m'])}{num_range(c['clearance_min_m'], '{:.1f}', 1e3)} ({mm(r['clearance_min_worst_m'])})", mm(r["clearance_mean_m"])])
    return md(head, out)


def duration_table(rows):
    """Seconds of motion: as executed (the figure's column), and under the one spline law applied to every planner's path
    (docs/method/measures.md says why that one is in the tables only)."""
    head = ["Planner", "Motion time as executed, median [95% interval]", "who timed it", "Under the one spline law (no stops; penalises corners), median [95% interval]"]
    from . import entries
    out = []
    for r in _ran(rows):
        if not r["solved"]:
            out.append([r["label"], "none solved", "", ""]); continue
        a = entries.about().get(r["planner"], {})
        own, fam = a.get("own_timing"), a.get("family")
        knots = r["planner"] == "pyroki" or (a.get("options") or {}).get("output") == "knots"
        who = ("its own timed knots, through the harness's quintic spline" if knots else "the planner" if own
               else "the harness: Ruckig, a stop at every waypoint" if fam in ("vamp", "ompl") or r["planner"] == "straight-line"
               else "the harness: a quintic spline through its positions")
        out.append([r["label"], t(r["t_exec_s"]) + t_range(r["ci"]["t_exec_s"]), who,
                    t(r["common_duration_s"]) + t_range(r["ci"]["common_duration_s"])])
    return md(head, out)


def jerk_table(rows):
    """Jerk of the executed trajectory, only for entries whose timing is their own: for the others it would score the
    harness's time law (a stop at every waypoint, or a spline through sparse positions), not the planner."""
    from . import entries
    head = ["Planner", "∫jerk² as executed (rad²/s⁵)", "peak jerk (rad/s³)"]
    out = [[r["label"], sci(r["jerk_int_sq"]), sci(r["jerk_peak"])] for r in _ran(rows)
           if r["solved"] and entries.about().get(r["planner"], {}).get("own_timing")]
    return md(head, out) if out else ""


def carried_note(rows, st=None, results_dir="results"):
    """Entries whose records were judged under an earlier gate rule and carried (docs/record/runs.md, G3 re-judge and R12),
    with what G3 did to their stored trajectories (results/diagnostics/rejudge_rest_to_rest_rule.json). Third review, item 7e."""
    c = [r for r in rows if (r.get("gate_rule") or "").startswith(("carried", "R10"))]
    if not c:
        return ""
    f = Path(results_dir) / "diagnostics" / "rejudge_rest_to_rest_rule.json"
    G = [x for x in json.loads(f.read_text())["rows"] if x["set"] == st] if f.exists() else []
    names = {r["planner"] for r in c}
    n = sum(x["files"] for x in G if x["entry"] in names); ch = sum(x["pass_to_fail"] + x["fail_to_pass"] for x in G if x["entry"] in names)
    src = sorted({x["source"] for x in G if x["entry"] in names})
    test = (f" G3 applied to every stored trajectory of these entries on this set ({n:,} runs: {', '.join(src)}) changes "
            f"{ch} verdict{'s' if ch != 1 else ''} (`results/diagnostics/rejudge_rest_to_rest_rule.json`)." if G else "")
    return ("\n**Carried, judged under an earlier rule:** " + ", ".join(r["label"] for r in c) + ". These entries were not planned "
            "again under G3 (docs/record/runs.md, R12): their records are R10's, judged before decision 2, and R10 deleted their trajectories "
            "after measuring them except every tenth problem's, so most of their runs cannot be judged again. Their time law (Ruckig) "
            "or their own (cuRobo V2) is unchanged by G3." + test + " Every other entry of this set was planned again under G3.\n")


def rest_note(rows):
    """How many runs fail on the rest condition alone (decision 2: positions that end still moving)."""
    r_ = [r for r in rows if r.get("rest_only")]
    if not r_:
        return ""
    return ("\nRuns rejected for one reason only, that the trajectory ends still moving (faster than 0.01 rad/s at its last sample, "
            "from the positions): " + "; ".join(f"{r['label']} {r['rest_only']} of {r['runs']}" for r in r_) + ".\n")


SENS_DIR = "sensitivity_acc12"


def sensitivity_section(results_dir, main):
    """The UR5e at 12 rad/s^2 against 5 rad/s^2 on the same problems (docs/record/runs.md, R11s; docs/record/decisions.md, 3)."""
    d = Path(results_dir) / SENS_DIR
    if not d.exists():
        return []
    from .report import measures
    sens = load_results(d)
    out = ["\n## UR5e acceleration limit: 5 rad/s² (the results above) against 12 rad/s² (sensitivity)\n",
           "The same problems, entries and runs per query planned again with 12 rad/s² (the value used up to v0.5, from cuRobo's "
           "configuration; docs/record/runs.md, R11s), everything else unchanged. Reported here only. Solved: runs passing the gate at "
           "the stated tolerance; medians over each setting's own solved runs.\n",
           "**Not comparable row by row with the results above:** the 12 rad/s² runs (R11s) were judged under decision 2's rule, on "
           "the UR5e model before its base spheres; the 5 rad/s² columns are the current results (R12, rule G3, base spheres; some "
           "entries carried). R11s was not run again in the third review (docs/record/runs.md, R12). The 12 rad/s² columns say what the "
           "earlier rule and model gave at that limit, nothing more.\n"]
    for st, r12 in sens.items():
        if st not in main:
            continue
        a = {r["planner"]: r for r in measures(main[st])}; b = {r["planner"]: r for r in measures(r12)}
        rows = []
        for k, x in a.items():
            y = b.get(k)
            if y is None:
                continue
            rows.append([x["label"], f"{x['solved']} / {x['runs']}", f"{y['solved']} / {y['runs']}", num(x["t_exec_s"]), num(y["t_exec_s"]),
                         t(x["t_plan_s"]), t(y["t_plan_s"])])
        out += [f"\n### {SET_TITLES.get(st, st)} (`{st}`)\n",
                md(["Planner", "Solved, 5 rad/s²", "Solved, 12 rad/s²", "Duration (s), 5", "Duration (s), 12", "Planning time, 5", "Planning time, 12"], rows)]
    return out


def recheck_table(rows):
    names = {"collision": "collision", "self_collision": "self-collision", "joint_limit": "joint limit", "velocity": "velocity",
             "acceleration": "acceleration", "jerk": "jerk"}
    head = ["Planner", "Passed the gate", "of those, fail the re-check"] + [names[k] for k in RECHECK_TYPES] + \
           ["Worst acceleration ÷ limit: gate", "re-check", "Returned a trajectory", "of those, fail the re-check on (type: runs)"]
    out = []
    for r in _ran(rows):
        allr = ", ".join(f"{names[k]}: {v}" for k, v in r["recheck_returned"].items() if v) or "none"
        out.append([r["label"], str(r["solved"]), str(r["recheck_passed_gate_any"])] + [str(r["recheck_passed_gate"][k]) for k in RECHECK_TYPES]
                   + [num(r["gate_worst_acc_ratio"]), num(r["recheck_worst_acc_ratio"]), str(r["returned"]), allr])
    return md(head, out)


def collision_depth_table(rows):
    """Every run that returned a trajectory which enters an obstacle or overlaps itself at some 1 ms sample, and is
    therefore rejected at zero tolerance: how deep, and how many of them the stated tolerance lets through."""
    tol = max((r.get("penetration_tolerance_m") or 0.0 for r in rows if not r["error"]), default=0.0)
    head = ["Planner", "Runs rejected at zero tolerance that touch something", "Depth: median", "smallest", "largest",
            f"of them, at most {tol * 1e3:g} mm deep", "at most 1 mm deep", f"Solved at zero → at {tol * 1e3:g} mm"]
    out = []
    for r in _ran(rows):
        d = r["penetration_depths_m"]
        if d:
            out.append([r["label"], f"{len(d)}/{r['runs']}", f"{float(np.median(d)) * 1e3:.2f} mm", f"{d[0] * 1e3:.3f} mm", mm(d[-1]),
                        str(sum(x <= tol for x in d)), str(sum(x <= 1e-3 for x in d)), f"{r['solved_zero']} → {r['solved']}"])
    return md(head, out) if out else ""


def repeat_table(rows):
    head = ["Planner", "Uses the seed", "Queries solved on all of 5 or more runs", "Time spread (std ÷ mean)", "Length spread (std ÷ mean)",
            "Distance between repeated paths", "÷ path length"]
    out = []
    for r in _ran(rows):
        if not r["repeat_queries"]:
            out.append([r["label"], "yes" if r["seeded"] else "no", "fewer than 5 runs per query" if r["seeds"] < 5 else "0", "", "", "", ""]); continue
        out.append([r["label"], "yes" if r["seeded"] else "no", str(r["repeat_queries"]), num(r["repeat_time_cv"], "{:.1%}"),
                    num(r["repeat_length_cv"], "{:.1%}"), num(r["repeat_path_dispersion_rad"], "{:.3f} rad"),
                    num(r["repeat_path_dispersion_rel"], "{:.1%}")])
    return md(head, out)


def board_table(rows):
    head = ["Planner", "Build", "Warm-up (first plan)", "Peak process memory", "Board RAM rise", "Energy per plan, whole board",
            "above idle", "Time per plan in the energy loop", "Energy reading"]
    out = []
    for r in _ran(rows):
        ok = "reliable" if r["energy_reliable"] else f"not reliable: {r['energy_why_not']}"
        out.append([r["label"], t(r["build_s"]), t(r["warmup_s"]), num(r["peak_rss_mb"], "{:.0f} MB"), num(r["board_ram_rise_mb"], "{:.0f} MB"),
                    num(r["energy_gross_j"], "{:.3g} J"), num(r["energy_net_j"], "{:.3g} J"), t(r["energy_plan_s"]), ok])
    return md(head, out)


def budget_table(rows):
    b = [x["budget_s"] for x in rows[0]["success_vs_budget"]] if rows else []
    head = ["Planner"] + [t(x) for x in b]
    out = [[r["label"]] + [num(x["solved_share"], "{:.0%}") for x in r["success_vs_budget"]] for r in _ran(rows)]
    return md(head, out)


def cost_time_table(rows):
    any_ = [r for r in _ran(rows) if r.get("cost_vs_time")]
    if not any_:
        return ""
    ts = max(([x["t_s"] for x in r["cost_vs_time"]] for r in any_), key=len)
    head = ["Planner"] + [t(x) for x in ts]
    cell = lambda x: f"{num(x['cost_ratio_median'])} ({x['runs_with_solution']}/{x['runs']})" if x["cost_ratio_median"] is not None else "–"
    out = [[r["label"]] + [cell(x) for x in r["cost_vs_time"]] + ["not measured"] * (len(ts) - len(r["cost_vs_time"])) for r in any_]
    return md(head, out)


def scene_table(res):
    """Planner by scene: runs solved, and median time to trajectory, with the scene's obstacle count."""
    scenes = list(res["scenes"])
    head = ["Planner"] + [f"{s} ({res['scenes'][s]['obstacles']} obstacles)" for s in scenes]
    out = []
    for name, p in res["planners"].items():
        if p.get("error"):
            continue
        row = [p.get("label") or name]
        for s in scenes:
            recs = [r for r in p["records"] if r["scene"] == s]
            ok = [r["t_ready_r2_s"] for r in recs if r["solved_r2"]]
            row.append(f"{len(ok)}/{len(recs)}" + (f" · {t(float(np.median(ok)))}" if ok else ""))
        out.append(row)
    return md(head, out)


def scaling(results):
    """What the bundled problem sets allow: per planner, the rank correlation between a scene's obstacle count and the
    median time to trajectory in it (within a set), and the median time on each robot (joints differ between sets, but
    so do the robot and the scenes, so that column is a comparison of sets, not a controlled scaling)."""
    from scipy.stats import spearmanr
    rows = {}
    for st, res in results.items():
        for name, p in res["planners"].items():
            if p.get("error"):
                continue
            row = rows.setdefault(name, {"label": p.get("label") or name, "sets": {}})
            pts = []
            for s, info in res["scenes"].items():
                ok = [r["t_ready_r2_s"] for r in p["records"] if r["scene"] == s and r["solved_r2"]]
                if ok:
                    pts.append((info["obstacles"], float(np.median(ok))))
            allok = [r["t_ready_r2_s"] for r in p["records"] if r["solved_r2"]]
            rho = None
            if len(pts) >= 4 and len({a for a, _ in pts}) > 1 and len({b for _, b in pts}) > 1:
                rho = float(spearmanr([a for a, _ in pts], [b for _, b in pts])[0])
            row["sets"][st] = {"dof": res["dof"], "scenes_solved": len(pts), "obstacle_counts": sorted({a for a, _ in pts}),
                               "spearman_time_vs_obstacles": rho, "t_ready_s": float(np.median(allok)) if allok else None}
    return rows


def scaling_table(results):
    sc = scaling(results); sets = list(results)
    head = ["Planner"] + [f"{SET_SHORT.get(st, st)}: time vs. obstacle count (rank correlation, scenes)" for st in sets] + \
           [f"{SET_SHORT.get(st, st)} ({results[st]['dof']} joints): median time" for st in sets]
    out = []
    for name, row in sc.items():
        a = [(f"{num(row['sets'][st]['spearman_time_vs_obstacles'], '{:+.2f}')} ({row['sets'][st]['scenes_solved']})" if st in row["sets"] else "–") for st in sets]
        b = [t(row["sets"][st]["t_ready_s"]) if st in row["sets"] else "–" for st in sets]
        out.append([row["label"]] + a + b)
    return md(head, out)


PAGES = [  # (file, title, test on a section's heading), in the order the index lists them
    ("panda_mbm.md", "Panda, MotionBenchMaker", lambda h: h.endswith("(`panda_mbm`)")),
    ("ur5_mbm.md", "UR5, MotionBenchMaker", lambda h: h.endswith("(`ur5_mbm`)")),
    ("ur5e_rail_pillars.md", "UR5e on a rail, two pillars", lambda h: h.endswith("(`ur5e_rail_pillars`)")),
    ("ur5e_rail_free.md", "UR5e on a rail, no obstacles", lambda h: h.endswith("(`ur5e_rail_free`)")),
    ("ur5e_pillars.md", "UR5e, two pillars", lambda h: h.endswith("(`ur5e_pillars`)")),
    ("examples.md", "the two examples", lambda h: h.endswith(("(`panda_6`)", "(`ur5e_cell`)"))),
    ("sensitivity_ur5e_acceleration.md", "UR5e acceleration limit (sensitivity)", lambda h: h.startswith("UR5e acceleration limit")),
    ("diagnostics.md", "diagnostics", lambda h: h.startswith("Diagnostic")),
    ("track_torque.md", "payload and torque track", lambda h: h.startswith("Track: payload")),
    ("track_cartesian.md", "Cartesian tool-path track", lambda h: h.startswith("Track: Cartesian")),
    ("track_controller.md", "controller-in-the-loop track", lambda h: h.startswith("Track: controller")),
    ("track_cycle.md", "pick-and-place cycle track", lambda h: h.startswith("Track: whole pick-and-place")),
    ("track_scene_error.md", "scene-error track", lambda h: h.startswith("Track: scene-error")),
]


def results_pages(results):
    """docs/results/ as pages: index.md (the problem sets, the figures, scaling, and a list of the pages), one page per
    problem set, one for the examples, the sensitivity run, the diagnostics, and one per track. The text is results_md's,
    cut at its sections."""
    text = results_md(results)
    head, *secs = text.split("\n## ")
    pages = {"index.md": [head]}
    for s in secs:
        h = s.split("\n", 1)[0].strip()
        name = next((f for f, _, test in PAGES if test(h)), "index.md")
        pages.setdefault(name, []).append("## " + s)
    out = {}
    for f, title, _ in PAGES:
        if f in pages:
            body = "\n".join(x.rstrip("\n") + "\n" for x in pages[f])
            out[f] = (f"# Results: {title}\n\nGenerated by `planner-bench report`; every page is listed in [the index](index.md).\n\n" + body)
    listing = "\n## Pages\n\n" + "".join(f"- [{title[0].upper() + title[1:]}]({f})\n" for f, title, _ in PAGES if f in out)
    listing += "- [Limitations](limitations.md) (written by hand)\n"
    idx = "\n".join(x.rstrip("\n") + "\n" for x in pages["index.md"])
    out["index.md"] = idx + listing
    return {f: plain(s) for f, s in out.items()}        # run codes in words (glossary.py)


def write_results_pages(results, doc):
    """Write the results as pages into the directory doc (or as one file if doc ends in .md). Returns the files."""
    doc = Path(doc)
    if doc.suffix == ".md":
        doc.write_text(plain(results_md(results))); return [doc]
    doc.mkdir(parents=True, exist_ok=True); made = []
    for f, s in results_pages(results).items():
        (doc / f).write_text(s); made.append(doc / f)
    return made


def results_md(results):
    main = main_sets(results); demo = {st: r for st, r in results.items() if st not in main}
    fig = lambda f, alt: f"\n![{alt}](../../results/figures/{f}.png)\n"
    parts = ["# Results\n", "Generated by `planner-bench report` from `results/*.json`. Do not edit: change the results and regenerate. "
             "What each measure means is in [measures.md](../method/measures.md); what was run, and when, is in [runs.md](../record/runs.md).\n",
             "\n## Problem sets\n",
             md(["Set", "Robot joints", "Queries run", "Scene families", "Results file"],
                [[f"{SET_TITLES.get(st, st)} (`{st}`)", str(r["dof"]), sample_note(r), ", ".join(r["scenes"]), f"`results/{'examples/' if st in EXAMPLE_NAMES else ''}{st}.json`"] for st, r in results.items()]),
             kept_note(results),
             "\n## Figures\n",
             "All drawn by the same command from the same files (`src/planner_bench/plots.py`)" +
             (", for the full problem sets; the same figures for the two six-query examples are in `results/figures/demo/`. " if demo else ". ") +
             "A planner's colour is its family's; "
             "within a family each planner keeps one marker and line style in every figure, and every mark is also named on an axis "
             "or by a label, so nothing depends on colour. Greyscale copies, used to check that, are in `results/figures/greyscale/`.\n",
             fig("tradeoff", "Speed against path quality over all sets together, one labelled point per planner"),
             fig("success_vs_budget", "Share of runs solved within a time budget, one panel per planner family and problem set"),
             fig("tradeoff_by_set", "Speed against path quality, one panel per problem set"),
             fig("grid", "Planner by scene family: runs solved"),
             fig("distributions", "Distributions of path length over best known and closest approach, per planner, and jerk as executed for the entries that time their own trajectory"),
             fig("board_cost", "Board cost: warm-up, memory and energy per plan"),
             fig("cost_vs_time", "Improving planners: cost against planning time")]
    for st, res in results.items():
        rows = measures(res)
        seeds = sorted({r["seeds"] for r in rows})
        parts += [f"\n## {SET_TITLES.get(st, st)} (`{st}`)\n",
                  f"{sample_note(res)}; {res['dof']} joints, {res['budget_s']:g} s budget. A run is one query planned once; "
                  f"each planner planned every query {' or '.join(str(s) for s in seeds)} time{'s' if seeds != [1] else ''}. Medians are over runs that passed the gate "
                  f"with penetrations of at most {(res.get('gate') or {}).get('penetration_tolerance_m', 0) * 1e3:g} mm accepted (the stated tolerance, "
                  "[gate.md](../method/gate.md)); the zero-tolerance count is beside it.\n",
                  carried_note(rows, st, getattr(results, "dir", None) or "results"),
                  "\n### Success\n", success_table(rows), rest_note(rows),
                  "\n### Time\n", time_table(rows),
                  "\n### Share of runs solved within a time budget\n", budget_table(rows),
                  "\n### Planner by scene (runs solved · median time to trajectory)\n", scene_table(res),
                  "\n### Path length and clearance\n", quality_table(rows),
                  "\n### Trajectory duration\n", duration_table(rows),
                  "\n### Jerk, for the entries that time their own trajectory\n",
                  "The other entries return positions without times, or a path; their jerk would be the harness's time law's.\n\n", jerk_table(rows),
                  "\n### Re-check between the 1 kHz samples, from positions only (runs with a violation)\n", recheck_table(rows),
                  "\n### Repeatability over repeated runs of the same query\n", repeat_table(rows)]
        cd = collision_depth_table(rows)
        if cd:
            parts += ["\n### Penetration depth of every rejected run that touches an obstacle or itself\n",
                      "A run counted in the last two columns can still be rejected for another reason (a limit, the goal).\n\n", cd]
        ct = cost_time_table(rows)
        if ct:
            parts += ["\n### Improving planners: path cost ÷ best known length, by planning time (runs with a solution)\n", ct]
        parts += ["\n### Board cost\n", board_table(rows)]
    parts += ["\n## Scaling\n", "Only what these problem sets allow. Obstacle counts differ between the scene families of one set, so the first "
              "columns are a rank correlation over a handful of families (none where a set has fewer than four). The number of joints "
              "differs only between sets, together with the robot and the scenes: the last columns compare the sets, they do not "
              "isolate the joint count.\n\n",
              scaling_table(results)]
    if getattr(results, "dir", None) is not None:              # the tracks (results/tracks/*.json), each its own section
        from .tracks.report import sections
        parts += sensitivity_section(results.dir, results)
        parts += d3_section(results.dir)
        parts += sections(results.dir)
    return "\n".join(parts)


def summary(results):
    return {st: {"queries": res["queries"], "dof": res["dof"], "budget_s": res["budget_s"], "best_known": res.get("best_known"),
                 "planners": measures(res)} for st, res in results.items()} | {"scaling": scaling(results)}


# ------------------------------------------------------------------------------------------- the README's table
RUNS_ON = {"straight-line": "CPU", "ptp": "CPU", "lin": "CPU", "pyroki": "GPU", "curobo": "GPU", "curobo-default": "GPU", "curobo-patched": "GPU", "curobo-v2": "GPU"}
START, END = "<!-- results-table:start (generated by `planner-bench report`; do not edit) -->", "<!-- results-table:end -->"


def readme_table(results):
    """One row per planner over the main problem sets (main_sets): runs solved per set, then medians over the solved
    runs of those sets together."""
    results = main_sets(results); sets = list(results); names = []
    for res in results.values():
        names += [n for n in res["planners"] if n not in names]
    head = ["Planner", "On"] + [f"{SET_SHORT.get(st, st)}: runs solved" for st in sets] + \
           ["Time to trajectory", "Length ÷ best known", "Closest approach", "Jerk ÷ straight line's", "Energy per plan"]
    out = []
    for n in names:
        label, solved, pool, energy, err = n, [], [], [], False
        for st in sets:
            p = results[st]["planners"].get(n)
            if p is None or p.get("error"):
                solved.append("not run"); err = err or p is not None; continue
            label = p.get("label") or n
            recs = p["records"]; ok = [r for r in recs if r["solved_r2"]]
            solved.append(f"{len(ok)}/{results[st]['queries'] * (p.get('seeds') or 1)}"); pool += ok
            e = (p.get("board") or {}).get("energy") or {}
            if e.get("net_j_per_plan") is not None and e.get("reliable"):
                energy.append(e["net_j_per_plan"])
        med = lambda f: float(np.median([f(r) for r in pool if f(r) is not None])) if any(f(r) is not None for r in pool) else None
        jerk = med(lambda r: r["metrics"]["jerk_dimensionless"])
        out.append([label, RUNS_ON.get(n, "CPU")] + solved + [
            t(med(lambda r: r["t_ready_r2_s"])), num(med(lambda r: r["metrics"]["length_ratio_best"])),
            mm(med(lambda r: r["metrics"]["clearance_min_m"])), "–" if jerk is None else sci(jerk / 720.0),
            num(float(np.mean(energy)) if energy else None, "{:.2g} J")])
    return md(head, out)


def update_readme(results, path="README.md"):
    """Replace the block between the markers in the README with the generated table. Returns True if it changed."""
    p = Path(path)
    if not p.exists():
        return False
    s = p.read_text()
    if START not in s or END not in s:
        return False
    a, b = s.index(START) + len(START), s.index(END)
    new = s[:a] + "\n" + plain(readme_table(results)) + s[b:]
    if new != s:
        p.write_text(new)
    return new != s


# ------------------------------------------------------------- diagnostic D3: cuRobo v0.7's output interpolation
D3_WINDOWS = (4, 20, 100)       # ms: the re-check's own window and the two others shown (docs/record/runs.md, D3)


def d3_classes(d):
    """Per interpolation option, the share of the trajectories cuRobo returned that fail the re-check on acceleration
    at the registered 4 ms window, and its class by the rule fixed in docs/record/runs.md, D3: 'fails' (at least 95%),
    'passes' (at most 5%), or 'mixed'."""
    out = {}
    for k, o in d["options"].items():
        share = o["fail_recheck_acceleration"] / o["returned"] if o.get("returned") else None
        out[k] = (share, None if share is None else "fails" if share >= 0.95 else "passes" if share <= 0.05 else "mixed")
    return out


def d3_sample(d, results=None):
    """'230 of 1,697 problems, pre-registered subsample, one run per problem' for the diagnostic's own runs."""
    n = max((o.get("runs") or 0) for o in d["options"].values())
    total = sum(r.get("queries_in_set") or r["queries"] for r in main_sets(results).values()) if results else None
    return f"{n} of {total:,} problems, pre-registered subsample, one run per problem and output setting" if total else f"{n} problems, one run per problem and output setting"


def d3_sentence(d, short=False):
    """What was measured, worded by the rule of docs/record/runs.md, D3. Every number is from the diagnostic's result file.
    short: only which options fail and how the size depends on the window (for a figure caption)."""
    cl = {k: v for k, v in d3_classes(d).items() if v[1]}; name = lambda k: f"`{k}`"
    by = lambda c: [k for k, (_, x) in cl.items() if x == c]
    fails, passes, mixed = by("fails"), by("passes"), by("mixed")
    lst = lambda ks: ", ".join(name(k) for k in ks[:-1]) + (" and " if len(ks) > 1 else "") + name(ks[-1])
    parts = []
    if fails and not passes and not mixed:
        parts.append(f"With every output interpolation of cuRobo v0.7 that runs here ({lst(fails)}), the 1 ms positions fail the positions-only "
                     f"re-check on acceleration (differenced over 4 ms) in at least 95% of the trajectories it returns.")
    else:
        if fails:
            parts.append(f"With {lst(fails)} as its output interpolation, cuRobo v0.7's 1 ms positions fail the positions-only re-check on "
                         f"acceleration (differenced over 4 ms) in at least 95% of the trajectories it returns.")
        if passes:
            parts.append(f"With {lst(passes)} at most 5% do.")
        for k in mixed:
            parts.append(f"With {name(k)} {cl[k][0]:.0%} do.")
    ref = "linear_cuda" if "linear_cuda" in d["options"] else next(iter(d["options"]))
    o = d["options"][ref]; a = o["implied_acc_ratio"]
    if all(a.get(str(w)) for w in D3_WINDOWS):
        m = [a[str(w)]["median"] for w in D3_WINDOWS]
        parts.append(f"The size of the implied acceleration depends on the window: with {name(ref)} (cuRobo's default; the diagnostic "
                     f"row 'cuRobo v0.7, LINEAR_CUDA output') the median peak is {m[0]:.1f} times the limit at {D3_WINDOWS[0]} ms, {m[1]:.1f} times at "
                     f"{D3_WINDOWS[1]} ms and {m[2]:.1f} times at {D3_WINDOWS[2]} ms"
                     + (f", and its optimiser's knots are {o['knot_dt_ms']['median']:.0f} ms apart in the median run" if o.get("knot_dt_ms") else "")
                     + (f". The acceleration cuRobo reports beside those positions peaks at {o['reported_acc_ratio_max']:.2f} times the limit."
                        if o.get("reported_acc_ratio_max") is not None else "."))
    parts.append("Since decision 2 the gate judges every planner's positions this way, acceleration over 4 ms. Since the third review "
                 "cuRobo v0.7's main row is its own knots through the harness's spline, and `cubic` and `linear_cuda` are diagnostic rows.")
    if short:
        return " ".join(parts)
    nosup = [k for k, o in d["options"].items() if o.get("returned") and not o.get("supplies_derivatives")]
    if nosup:
        parts.append(f"With {lst(nosup)} cuRobo fills in positions only (its velocity and acceleration fields stay zero), so in D3 the "
                     f"gate differenced the positions itself, over 1 ms (since decision 2 it judges every planner's positions, at 2 ms).")
    for k, o in d["options"].items():
        if o.get("returned") and not o.get("solved"):
            why = ", ".join(f"{w}: {n}" for w, n in list((o.get("rejected_by_the_gate_for") or {}).items())[:3])
            parts.append(f"In D3, none of the {o['returned']} trajectories returned with {name(k)} passed the gate of the time ({why}).")
    na = d.get("not_available") or {}
    if na:
        parts.append("Not run: " + "; ".join(f"{name(k)} ({v})" for k, v in na.items()) + ".")
    return " ".join(parts)


def d3_section(results_dir):
    f = Path(results_dir) / "diagnostics" / "curobo_interpolation.json"
    if not f.exists():
        return []
    d = json.loads(f.read_text()); cl = d3_classes(d)
    head = ["Output interpolation", "Runs", "Returned a trajectory", "cuRobo supplies velocity and acceleration", "Solved as returned (stated tolerance)",
            "after slow-down", "slow-down factor, median", "of the returned: fail the re-check on acceleration, 4 ms", "on jerk, 8 ms",
            "Reported peak acceleration ÷ limit, largest"] + \
           [f"Implied peak acceleration ÷ limit at {w} ms: median (largest)" for w in D3_WINDOWS] + ["Knot spacing, median (range)"]
    rows = []
    for k, o in d["options"].items():
        if not o.get("returned"):
            rows.append([f"`{k}`", str(o["runs"]), "0"] + ["–"] * (len(head) - 3)); continue
        a = o["implied_acc_ratio"]; kd = o.get("knot_dt_ms")
        rows.append([f"`{k}`" + (" (cuRobo's default)" if k == "linear_cuda" else ""), str(o["runs"]), str(o["returned"]),
                     "yes" if o["supplies_derivatives"] == o["returned"] else "no" if not o["supplies_derivatives"] else f"{o['supplies_derivatives']} of {o['returned']}",
                     str(o["solved_as_returned"]), str(o["solved"]), num(o["slow_down_median"], "{:.1f}"),
                     f"{o['fail_recheck_acceleration']} ({cl[k][1] or '–'})", str(o["fail_recheck_jerk"]), num(o["reported_acc_ratio_max"])]
                    + [(f"{a[str(w)]['median']:.2f} ({a[str(w)]['max']:.1f})" if a.get(str(w)) else "–") for w in D3_WINDOWS]
                    + [f"{kd['median']:.0f} ms ({kd['min']:.0f} to {kd['max']:.0f})" if kd else "–"])
    return ["\n## Diagnostic: cuRobo v0.7's output interpolation and the positions-only re-check\n",
            "Stock cuRobo v0.7.7 on the same problems, one run each, once per output interpolation that runs here "
            "([runs.md](../record/runs.md), D3). The re-check differences positions over 4 ms for acceleration (2 ms for velocity, 8 ms for jerk); "
            "the last columns show what the same positions, exactly as returned, imply at that window and at two longer ones. "
            "\"Solved\" is the gate's verdict: it uses the velocity and acceleration cuRobo supplies, and differences the positions over 1 ms where it supplies none.\n\n",
            d3_sentence(d) + "\n\n", md(head, rows)]


# ------------------------------------------------- docs/method/planners.md: every entry, its name and its budget, in one table
ENTRIES_START, ENTRIES_END = "<!-- entries-table:start (generated by `planner-bench report` from benchmark/planners.yaml; do not edit) -->", "<!-- entries-table:end -->"


VAMP_ANYTIME = ("fcit", "aorrtc", "grrtstar")
FCIT_BATCH = 1000          # VAMP's RoadmapSettings.batch_size default: FCIT* counts one iteration per batch of samples


def cap_of(k):
    """(what the cap is, test(record) -> True if the run reached it, or None if it reports no count) for an entry
    with an iteration or time cap besides the 30 s budget; None for the others."""
    from . import entries
    o = entries.about()[k].get("options", {}); planner = o.get("planner", k)
    if planner == "vamp" and o.get("algorithm") in VAMP_ANYTIME:
        n = int(o.get("max_iterations", 10_000))
        if o["algorithm"] == "fcit":           # the adapter sets max_samples = max_iterations; FCIT* adds them a batch per iteration
            b = -(-n // FCIT_BATCH)
            return f"{n:,} samples ({b} batches)", lambda r: None if (r.get("info") or {}).get("iterations") is None else r["info"]["iterations"] >= b
        return f"{n:,} iterations", lambda r: None if (r.get("info") or {}).get("iterations") is None else r["info"]["iterations"] >= n
    if planner == "ompl" and o.get("time_limit"):
        t = float(o["time_limit"])
        return f"{t:g} s", lambda r: None if (r.get("info") or {}).get("t_plan_s") is None else r["info"]["t_plan_s"] >= t
    return None


def effort(results):
    """{entry: summary} for the entries with a cap (cap_of), read from the main result files: how many runs reached
    the cap, how many stopped before it, and how many of those were on a query whose straight line passes the gate
    (the straight-line baseline solved it). fixed_effort is True only if every run that reports a count reached the cap."""
    out = {}
    sets = main_sets(results) if results else {}
    for k in __import__("planner_bench.entries", fromlist=["about"]).about():
        c = cap_of(k)
        if not c:
            continue
        what, test = c; e = {"cap": what, "runs": 0, "no_count": 0, "at_cap": 0, "early": 0, "early_line_free": 0, "early_t_plan_s": [], "early_by_set": {}}
        for st, res in sets.items():
            P = res["planners"]
            free = {r["query"] for r in (P.get("straight-line") or {}).get("records", []) if r.get("solved_r1") or r.get("solved_r2")}
            for r in (P.get(k) or {}).get("records", []):
                e["runs"] += 1; t = test(r)
                if t is None:
                    e["no_count"] += 1
                elif t:
                    e["at_cap"] += 1
                else:
                    e["early"] += 1; e["early_line_free"] += r["query"] in free
                    e["early_by_set"][st] = e["early_by_set"].get(st, 0) + 1
                    if (r.get("info") or {}).get("t_plan_s") is not None:
                        e["early_t_plan_s"].append(r["info"]["t_plan_s"])
        e["fixed_effort"] = e["runs"] > e["no_count"] and e["early"] == 0
        # its time is mostly its cap's: a small time spread then says nothing about the planner (no ring for it)
        e["mostly_at_cap"] = e["at_cap"] > 0.5 * (e["runs"] - e["no_count"])
        out[k] = e
    return out


def _effort_text(e):
    if not e["runs"]:
        return "–"
    counted = e["runs"] - e["no_count"]
    t = f"reached it in {e['at_cap']:,} of {counted:,} runs" + (f" ({e['no_count']} report no count)" if e["no_count"] else "")
    if e["early"]:
        where = "every one of them" if e["early_line_free"] == e["early"] else f"{e['early_line_free']} of them"
        t += (f"; stopped earlier in {e['early']:,} (median {_ms(np.median(e['early_t_plan_s']))}), {where} on a query whose straight line "
              f"passes the gate")
    return t + ("; **fixed effort**" if e["fixed_effort"] else "; not a fixed effort, but its time is the cap's in most runs" if e["mostly_at_cap"] else "; not a fixed effort")


def _ms(x):
    return f"{1e3 * x:.1f} ms" if x < 1 else f"{x:.2f} s"


def entries_table(results=None):
    """One row per entry of benchmark/planners.yaml: what it is called where, what it runs on, when it stops planning
    a query, and how many times each problem was planned in the results (from the result files, where there are any)."""
    from . import entries
    a = entries.about(); c = entries.counts()
    runs = {}
    for res in (main_sets(results) if results else {}).values():
        for k, p in res["planners"].items():
            if not p.get("error"):
                runs.setdefault(k, set()).add(p.get("seeds") or 1)
    E = effort(results) if results else {}
    head = ["Entry (`benchmark/planners.yaml`)", "Name in tables", "In figures", "Runs on", "Stops planning a query at", "Its cap, in the results",
            "Runs per problem in the results"]
    rows = []
    for k, v in a.items():
        what = v["name"] + (f" (a second setting or build of `{v['of']}`)" if v.get("of") else "")
        rows.append([f"`{k}`", what, "not drawn (baseline)" if v["kind"] == "baseline" else (v["fig"] if v.get("figure", True) else "not drawn: in the tables only"),
                     v["runs_on"], v.get("stops", "–"), f"{E[k]['cap']}: " + _effort_text(E[k]) if k in E else "–",
                     " or ".join(str(x) for x in sorted(runs[k])) if k in runs else "–"])
    note = (f"{c['entries']} entries: {c['planner_entries']} planner entries ({c['planners']} planners, {c['second_settings']} of them also in a second "
            f"setting or build) and {c['baselines']} baselines that do not plan around obstacles and are not counted as planners. Every entry also "
            "stops at the 30 s budget: a trajectory that is not ready by then does not count as solved.\n\n")
    return note + md(head, rows)


def update_inline(path, start, end, text):
    """Replace what is between every pair of the two markers in a document with `text`. True if the file changed."""
    import re
    p = Path(path)
    if not p.exists():
        return False
    s = p.read_text()
    new = re.sub(re.escape(start) + ".*?" + re.escape(end), lambda m: start + text + end, s, flags=re.S)
    if new != s:
        p.write_text(new)
    return new != s


def sample_phrase(results, keys=None):
    """'230 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 for GPU entries': what the
    results figures rest on, from the result files of the full problem sets. keys: only these entries."""
    from . import entries
    a = entries.about(); full = main_sets(results)
    n = sum(r["queries"] for r in full.values()); total = sum(r.get("queries_in_set") or r["queries"] for r in full.values())
    seeds = {}
    for res in full.values():
        for k, p in res["planners"].items():
            if not p.get("error") and (keys is None or k in keys) and a.get(k, {}).get("kind") != "baseline":
                seeds.setdefault(a.get(k, {}).get("runs_on", "CPU"), set()).add(p.get("seeds") or 1)
    how = ", ".join(f"{' or '.join(str(x) for x in sorted(v))} run{'s' if max(v) > 1 else ''} per problem for {on} entries" for on, v in sorted(seeds.items()))
    sub = "pre-registered subsample" if n < total else "every problem"
    return f"{n} of {total:,} problems, {sub}; {how}"


def counts_phrase():
    from . import entries
    c = entries.counts()
    return f"{c['planners']} planners in {c['planner_entries']} planner entries, beside {c['baselines']} baselines that do not plan around obstacles,"


def update_block(path, start, end, text, inline=False):
    """Replace what is between two markers of a document with `text` (on its own lines, or inline: on the markers'
    line). Returns True if the file changed."""
    p = Path(path)
    if not p.exists():
        return False
    s = p.read_text()
    if start not in s or end not in s:
        return False
    a, b = s.index(start) + len(start), s.index(end)
    new = s[:a] + (text if inline else "\n" + text) + s[b:]
    if new != s:
        p.write_text(new)
    return new != s


# sentences that documents quote from the diagnostics, kept in step with the result files by `planner-bench report`
D3_START, D3_END = "<!-- d3:start -->", "<!-- d3:end -->"
D4_START, D4_END = "<!-- d4:start -->", "<!-- d4:end -->"


def d4_sentence(d, short=False):
    """What diagnostic D4 measured (docs/record/runs.md): the benchmark's OMPL adapter against a compiled OMPL driver on the
    same checker. Worded by the rule fixed there; every number is from results/diagnostics/ompl_overhead.json."""
    a = d["summary"]["all"]; py, cc = a["python"], a["compiled"]
    per_set = [v["factor_median_planning_time"] for k, v in d["summary"].items() if k != "all"]
    f = a["factor_median_planning_time"]
    if short:
        return (f"about {f:.1f} times a compiled OMPL's with the same collision checker "
                f"({min(per_set):.1f} to {max(per_set):.1f} over the five sets; measured for RRT-Connect, inferred for the other OMPL entries)")
    return (f"Measured for RRT-Connect on the {len({(r['set'], r['query']) for r in d['records']['python']})} problems, "
            f"{d['runs_per_query']} runs each ([runs.md](../record/runs.md), D4): the median planning time through the Python bindings is "
            f"{py['t_plan_median_s'] * 1e3:.0f} ms, and {cc['t_plan_median_s'] * 1e3:.0f} ms for a compiled driver that calls the same checker from "
            f"OMPL's C++ library: about {f:.1f} times ({min(per_set):.1f} to {max(per_set):.1f} over the five sets). Per collision check: "
            f"{py['time_per_check_us']:.1f} µs against {cc['time_per_check_us']:.1f} µs. Both solve every run they were given "
            f"({py['solved']} of {py['runs']} and {cc['solved']} of {cc['runs']}). The compiled driver links OMPL 1.6 (the ROS install's) and the "
            f"bindings are OMPL 2.0.1, so part of the ratio may be the library version and not the call. For the other OMPL entries the "
            f"ratio is inferred, not measured: their time is also mostly collision checks, but the share differs.")


READER_PAGES = ("README.md", "docs/figs/README.md")     # pages a reader starts from: run codes in words (glossary.plain)
UNPOOLED = ("ur5e_rail_free",)     # never pooled in a figure (scripts/figures/figs.py, FREE; fourth review, item A)


def update_documents(results, root="."):
    """Every generated block outside docs/results/index.md: the entries table of docs/method/planners.md, and the sentences that
    README.md, docs/method/planners.md and docs/figs/README.md quote from the diagnostics. Returns the files changed."""
    root = Path(root); changed = []
    if update_block(root / "docs" / "method" / "planners.md", ENTRIES_START, ENTRIES_END, entries_table(results)):
        changed.append("docs/method/planners.md (entries)")
    if main_sets(results):
        for doc in ("README.md",):
            # the quality and cost figures pool only the sets with obstacles (scripts/figures/figs.py, POOLED): their captions
            # carry the pooled sample (sample-pooled), the per-set figures the whole one (sample)
            pooled = {st: r for st, r in results.items() if st not in UNPOOLED}
            if update_inline(root / doc, "<!-- sample:start -->", "<!-- sample:end -->", plain(sample_phrase(results))) | \
               update_inline(root / doc, "<!-- sample-pooled:start -->", "<!-- sample-pooled:end -->", plain(sample_phrase(pooled))) | \
               update_inline(root / doc, "<!-- counts:start -->", "<!-- counts:end -->", plain(counts_phrase())):
                changed.append(f"{doc} (sample, counts)")
    f = Path(getattr(results, "dir", None) or root / "results") / "diagnostics" / "curobo_interpolation.json"
    if f.exists():
        d3 = json.loads(f.read_text()); where = d3_sample(d3, results) + ". "
        sent = d3_sentence(d3)
        short = recheck_sentence(results)            # README and gallery: from the current results (third review, item 5)
        for doc, text in (("README.md", short), ("docs/figs/README.md", short), ("docs/method/planners.md", "Run D3 (2026-11-24, on the replaced UR5e model and 12 rad/s², 230 problems): " + sent)):
            if update_block(root / doc, D3_START, D3_END, plain(text) if doc in READER_PAGES else text, inline=True):
                changed.append(f"{doc} (D3)")
    f = Path(getattr(results, "dir", None) or root / "results") / "diagnostics" / "ompl_overhead.json"
    if f.exists():
        d = json.loads(f.read_text())
        for doc, text in (("README.md", d4_sentence(d, short=True)), ("docs/figs/README.md", d4_sentence(d, short=True)), ("docs/method/planners.md", d4_sentence(d))):
            if update_block(root / doc, D4_START, D4_END, plain(text) if doc in READER_PAGES else text, inline=True):
                changed.append(f"{doc} (D4)")
    return changed


# ------------------------------------------------------------- fig_recheck: what positions imply, by window (item 5)
RECHECK_ENTRIES = ("curobo", "curobo-cubic", "curobo-default", "curobo-v2")
RECHECK_NAMES = {"curobo": "cuRobo v0.7 (its knots through the harness spline)", "curobo-cubic": "cuRobo v0.7, CUBIC output (diagnostic)",
                 "curobo-default": "cuRobo v0.7, LINEAR_CUDA output (diagnostic)", "curobo-v2": "cuRobo V2"}


def recheck_runs(results, entries=RECHECK_ENTRIES):
    """Per entry: the peak acceleration / limit implied by the 1 ms positions as returned, by window, for every run of
    the five full sets that returned a trajectory, from the current results files. Records from before the field
    existed are used only where the trajectory was not slowed down (then the measured trajectory is the returned one)."""
    out = {}
    for st, res in main_sets(results).items():
        for k in entries:
            p = res["planners"].get(k)
            if not p:
                continue
            o = out.setdefault(k, {"runs": [], "sets": set(), "gate_rules": set(), "returned": 0})
            for r in p.get("records") or []:
                if "R1" not in r:
                    continue
                o["returned"] += 1
                w = r.get("implied_acc_as_returned") or ((r.get("metrics") or {}).get("recheck") or {}).get("by_window") if "R2" not in r or r.get("implied_acc_as_returned") else None
                if w:
                    o["runs"].append(w); o["sets"].add(st); o["gate_rules"].add(p.get("gate_rule") or (res.get("gate") or {}).get("rule", "?"))
    return out


def recheck_sentence(results):
    R = recheck_runs(results); ws = ("4", "20", "100"); parts = []
    for k in RECHECK_ENTRIES:
        if k not in R or not R[k]["runs"]:
            continue
        m = [float(np.median([r[w] for r in R[k]["runs"] if r.get(w) is not None])) for w in ws]
        parts.append(f"{RECHECK_NAMES[k]}: {m[0]:.1f} times the limit at 4 ms, {m[1]:.1f} at 20 ms, {m[2]:.1f} at 100 ms "
                     f"({len(R[k]['runs'])} trajectories)")
    if not parts:
        return "No cuRobo trajectories in the results files."
    return ("Median peak acceleration implied by the 1 ms positions as returned, over every trajectory returned on the five problem "
            "sets in the current results files (each set's own limits; the gate differences acceleration over 4 ms): " + "; ".join(parts) + ".")
