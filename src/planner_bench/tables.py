"""Markdown tables of every measure, generated from results/<set>.json (never typed by hand).

    planner-bench report        writes docs/results.md, results/summary.json and the figures (plots.py)
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .report import RECHECK_TYPES, measures

# the five full problem sets first, then the two six-query examples (the quick demo)
SET_TITLES = {"mbm_panda": "Panda, MotionBenchMaker", "mbm_ur5": "UR5, MotionBenchMaker", "rail_pillars": "UR5e on a rail, two pillars",
              "rail_free": "UR5e on a rail, no obstacles", "ur5e_pillars": "UR5e, two pillars",
              "panda_mbm": "Panda example, six MotionBenchMaker queries", "ur5e_cell": "UR5e example, three cells"}
SET_SHORT = {"mbm_panda": "Panda MBM", "mbm_ur5": "UR5 MBM", "rail_pillars": "Rail, pillars", "rail_free": "Rail, free",
             "ur5e_pillars": "UR5e, pillars", "panda_mbm": "Panda example", "ur5e_cell": "UR5e example"}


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
    """{set name: results dict} for every results/<set>.json, in SET_TITLES order."""
    out = Results(); out.dir = Path(results_dir)
    files = sorted(Path(results_dir).glob("*.json"), key=lambda p: (p.stem not in SET_TITLES, list(SET_TITLES).index(p.stem) if p.stem in SET_TITLES else 0, p.stem))
    for f in files:
        d = json.loads(f.read_text())
        if isinstance(d, dict) and "planners" in d:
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


def success_table(rows):
    head = ["Planner", "Runs solved", "as returned", "Queries solved on every seed", "Time to trajectory, median (quartiles)",
            "of which planning", "Execution time", "Not solved, why"]
    out = []
    for r in rows:
        if r["error"]:
            out.append([r["label"], "not run: " + r["error"][:70], "", "", "", "", "", ""]); continue
        why = "; ".join(f"{k} ({v})" for k, v in r["why_not"].items()) or "–"
        q = f"{t(r['t_ready_s'])} ({t(r['t_ready_p25_s'])}–{t(r['t_ready_p75_s'])})" if r["solved"] else "–"
        out.append([r["label"], f"{r['solved']}/{r['runs']}", f"{r['solved_as_returned']}/{r['runs']}",
                    f"{r['queries_solved_every_seed']}/{r['queries']}", q, t(r["t_plan_s"]), t(r["t_exec_s"]), why])
    return md(head, out)


def quality_table(rows):
    head = ["Planner", "Length ÷ best known, median (90th pct.)", "Length ÷ straight line", "Joint length", "Tool path length",
            "Closest approach, median (worst)", "Mean clearance"]
    out = []
    for r in _ran(rows):
        if not r["solved"]:
            out.append([r["label"], "none solved", "", "", "", "", ""]); continue
        out.append([r["label"], f"{num(r['length_ratio_best'])} ({num(r['length_ratio_best_p90'])})", num(r["length_over_straight"]),
                    num(r["joint_length_rad"], "{:.2f} rad"), num(r["cartesian_length_m"], "{:.2f} m"),
                    f"{mm(r['clearance_min_m'])} ({mm(r['clearance_min_worst_m'])})", mm(r["clearance_mean_m"])])
    return md(head, out)


def jerk_table(rows):
    head = ["Planner", "As executed: ∫jerk² (rad²/s⁵)", "peak jerk (rad/s³)", "Common time law: duration", "∫jerk² (rad²/s⁵)",
            "peak jerk (rad/s³)", "dimensionless jerk (720 = straight line)"]
    out = []
    for r in _ran(rows):
        if not r["solved"]:
            out.append([r["label"], "none solved", "", "", "", "", ""]); continue
        out.append([r["label"], sci(r["jerk_int_sq"]), sci(r["jerk_peak"]), t(r["common_duration_s"]), sci(r["common_jerk_int_sq"]),
                    sci(r["common_jerk_peak"]), sci(r["jerk_dimensionless"])])
    return md(head, out)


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
    """Runs that returned a trajectory the gate rejected for hitting an obstacle: how deep."""
    head = ["Planner", "Runs rejected for collision with an obstacle", "Deepest penetration: median", "smallest", "largest"]
    out = []
    for r in _ran(rows):
        d = r["collision_fail_depths_m"]
        if d:
            out.append([r["label"], f"{len(d)}/{r['runs']}", mm(float(np.median(d))), f"{d[0] * 1e3:.2f} mm", mm(d[-1])])
    return md(head, out) if out else ""


def repeat_table(rows):
    head = ["Planner", "Uses the seed", "Queries with 2+ solved runs", "Time spread (std ÷ mean)", "Length spread (std ÷ mean)",
            "Distance between repeated paths", "÷ path length"]
    out = []
    for r in _ran(rows):
        if not r["repeat_queries"]:
            out.append([r["label"], "yes" if r["seeded"] else "no", "0", "–", "–", "–", "–"]); continue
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


def results_md(results):
    main = main_sets(results); demo = {st: r for st, r in results.items() if st not in main}
    fig = lambda f, alt: f"\n![{alt}](../results/figures/{f}.png)\n"
    parts = ["# Results\n", "Generated by `planner-bench report` from `results/*.json`. Do not edit: change the results and regenerate. "
             "What each measure means is in [measures.md](measures.md); what was run, and when, is in [runs.md](runs.md).\n",
             "\n## Problem sets\n",
             md(["Set", "Robot joints", "Queries run", "Scene families", "Results file"],
                [[f"{SET_TITLES.get(st, st)} (`{st}`)", str(r["dof"]), sample_note(r), ", ".join(r["scenes"]), f"`results/{st}.json`"] for st, r in results.items()]),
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
             fig("distributions", "Distributions of path length over best known, closest approach and dimensionless jerk, per planner"),
             fig("board_cost", "Board cost: warm-up, memory and energy per plan"),
             fig("cost_vs_time", "Improving planners: cost against planning time")]
    for st, res in results.items():
        rows = measures(res)
        seeds = sorted({r["seeds"] for r in rows})
        parts += [f"\n## {SET_TITLES.get(st, st)} (`{st}`)\n",
                  f"{sample_note(res)}; {res['dof']} joints, {res['budget_s']:g} s budget. A run is one query planned once; "
                  f"each planner planned every query {' or '.join(str(s) for s in seeds)} time{'s' if seeds != [1] else ''}. Medians are over runs that passed the gate.\n",
                  "\n### Success and time\n", success_table(rows),
                  "\n### Share of runs solved within a time budget\n", budget_table(rows),
                  "\n### Planner by scene (runs solved · median time to trajectory)\n", scene_table(res),
                  "\n### Path length and clearance\n", quality_table(rows),
                  "\n### Smoothness\n", jerk_table(rows),
                  "\n### Re-check between the 1 kHz samples, from positions only (runs with a violation)\n", recheck_table(rows),
                  "\n### Repeatability over repeated runs of the same query\n", repeat_table(rows)]
        cd = collision_depth_table(rows)
        if cd:
            parts += ["\n### Trajectories rejected for collision: how deep\n", cd]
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
        parts += sections(results.dir)
    return "\n".join(parts)


def summary(results):
    return {st: {"queries": res["queries"], "dof": res["dof"], "budget_s": res["budget_s"], "best_known": res.get("best_known"),
                 "planners": measures(res)} for st, res in results.items()} | {"scaling": scaling(results)}


# ------------------------------------------------------------------------------------------- the README's table
RUNS_ON = {"straight-line": "CPU", "ptp": "CPU", "lin": "CPU", "pyroki": "GPU", "curobo": "GPU", "curobo-patched": "GPU", "curobo-v2": "GPU"}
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
    new = s[:a] + "\n" + readme_table(results) + s[b:]
    if new != s:
        p.write_text(new)
    return new != s
