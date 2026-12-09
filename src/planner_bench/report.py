"""The 1 kHz-gated table and figure from results.json."""
from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

import numpy as np

# Fixed per planner (checked for colour-vision deficiency separation); the reference line is neutral grey.
# planner hues: validated as a categorical set (all pairs, incl. colour-vision deficiency); the reference line is grey
COLOR = {"straight-line": "#8c8c8c", "vamp": "#2a78d6", "pyroki": "#eb6834", "curobo": "#4a3aa7", "curobo-default": "#8a7fd0", "curobo-patched": "#1baf7a"}
EXTRA = ["#3f8f5a", "#b8442a", "#555555"]


def summarize(res):
    rows = []
    for name, p in res["planners"].items():
        recs = p.get("records") or []
        n = res["queries"] * (p.get("seeds") or 1)        # runs: every query, every seed
        ok2 = [r for r in recs if r["solved_r2"]]
        tr = [r["t_ready_r2_s"] for r in ok2]; te = [r["t_exec_r2_s"] for r in ok2]
        why = Counter(r["why"] for r in recs if not r["solved_r2"])
        if len(recs) < n:
            why["not run"] += n - len(recs)
        rows.append({"planner": name, "label": p.get("label") or name, "version": p.get("version"), "error": p.get("error"),
                     "queries": n, "solved_r1": sum(r["solved_r1"] for r in recs), "solved_r2": len(ok2),
                     "t_ready_median_s": float(np.median(tr)) if tr else None,
                     "t_exec_median_s": float(np.median(te)) if te else None,
                     "warmup_s": p.get("warmup_s"), "model_check": p.get("model_check"), "why": dict(why.most_common())})
    return rows


def fmt_t(s):
    if s is None:
        return "–"
    return f"{s * 1e3:.1f} ms" if s < 1 else f"{s:.2f} s"


def table(res, rows=None):
    rows = rows or summarize(res)
    head = ["Planner", "Solved as returned", "Solved after slow-down", "Time to trajectory (median)", "Execution time (median)", "Not solved, why"]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in rows:
        if r["error"]:
            lines.append(f"| {r['label']} | not run: {r['error'][:80]} | | | | |"); continue
        why = "; ".join(f"{k} ({v})" for k, v in r["why"].items()) or "–"
        lines.append(f"| {r['label']} | {r['solved_r1']}/{r['queries']} | {r['solved_r2']}/{r['queries']} | "
                     f"{fmt_t(r['t_ready_median_s'])} | {fmt_t(r['t_exec_median_s'])} | {why} |")
    notes = [f"Gate: every 1 ms sample collision-free (shared sphere model, exact obstacle shapes), within joint limits, "
             f"and |velocity|, |acceleration|, |jerk| at most {res['gate']['tolerance']} times the limits; "
             f"starts at the start and ends at the goal at rest. Solved also requires the trajectory to be ready within "
             f"{res['budget_s']:g} s. Times are medians over solved queries, after one untimed warm-up query."]
    for r in rows:
        mc = r.get("model_check") or {}
        if mc and not mc.get("same_model", True):
            notes.append(f"{r['label']}: its robot model differs from the URDF's ({mc}); its collision checks are not the shared model's.")
    return "\n".join(lines) + "\n\n" + "\n".join(notes) + "\n"


def figure(res, path, rows=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rows = rows or summarize(res)
    fig, (a, b) = plt.subplots(1, 2, figsize=(10, 4.1), dpi=150, gridspec_kw={"width_ratios": [1.5, 1]})
    from matplotlib.lines import Line2D
    extra = iter(EXTRA); handles = []
    for i, (name, p) in enumerate(res["planners"].items()):
        recs = p.get("records") or []; c = COLOR.get(name) or next(extra); lab = p.get("label") or name
        n = res["queries"] * (p.get("seeds") or 1)
        for key, t_key, style, suffix in (("solved_r2", "t_ready_r2_s", dict(lw=3, alpha=0.45), "after slow-down"),
                                          ("solved_r1", "t_ready_s", dict(lw=1.3, ls="--"), "as returned")):
            t = np.sort([r[t_key] for r in recs if r[key]])
            if len(t):
                x = np.concatenate([t[:1], t, [res["budget_s"]]]); y = np.concatenate([[0], np.arange(1, len(t) + 1), [len(t)]]) / n * 100
                a.step(x, y, where="post", color=c, **style)
        handles.append(Line2D([], [], color=c, lw=3, label=lab))
        te = [r["t_exec_r2_s"] for r in recs if r["solved_r2"]]
        if not te:
            b.text(i, 0.03, "none\nsolved", transform=b.get_xaxis_transform(), ha="center", va="bottom", fontsize=7.5, color="#666")
        if te:
            b.scatter(np.full(len(te), i) + np.linspace(-0.15, 0.15, len(te)), te, s=16, color=c, alpha=0.85)
            b.hlines(np.median(te), i - 0.25, i + 0.25, color=c, lw=2)
    a.set_xscale("log"); a.set_xlabel("time to an executable trajectory (s, log)"); a.set_ylabel("queries solved (%)")
    a.set_ylim(0, 102); a.axvline(res["budget_s"], color="#999", lw=0.8, ls=":")
    a.text(res["budget_s"], 1, "budget ", fontsize=7, color="#777", va="bottom", ha="right"); a.grid(alpha=0.25, which="both")
    handles = list({h.get_label(): h for h in handles}.values()) + [
        Line2D([], [], color="#555", lw=3, alpha=0.45, label="after slow-down"), Line2D([], [], color="#555", lw=1.3, ls="--", label="as returned")]
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), fontsize=8, frameon=False)
    a.set_title("Solved vs. time (1 kHz gate)", fontsize=10)
    names = [p.get("label") or k for k, p in res["planners"].items()]
    b.set_xticks(range(len(names)), [n.replace(" (", "\n(") for n in names], fontsize=8); b.set_xlim(-0.6, len(names) - 0.4); b.set_ylabel("execution time (s)")
    b.set_title("Execution time, solved queries", fontsize=10); b.grid(alpha=0.25, axis="y"); b.set_ylim(bottom=0)
    fig.tight_layout(rect=(0, 0.07, 1, 1)); fig.savefig(path); plt.close(fig)


# ------------------------------------------------------------------------------- every measure, per planner
def _med(x):
    x = [v for v in x if v is not None]
    return float(np.median(x)) if x else None


def _pct(x, q):
    x = [v for v in x if v is not None]
    return float(np.percentile(x, q)) if x else None


def _depth(r):
    """Deepest penetration (of an obstacle or of a checked sphere pair) of the trajectory the gate judged last; None
    if the run returned no trajectory or touched nothing."""
    g = r.get("R2") or r.get("R1")
    if not g:
        return None
    d = max(g.get("penetration_m", max(0.0, -(g.get("min_clearance_m") or 0.0)) if g.get("colliding_samples") else 0.0),
            g.get("self_penetration_m", 0.0))
    return d or None


MIN_REPEATS = 5        # a spread over fewer repeats of a query is not reported


RECHECK_TYPES = ("collision", "self_collision", "joint_limit", "velocity", "acceleration", "jerk")


def measures(res):
    """One row per planner with every measure of metrics.py, aggregated over the runs that passed the gate
    (medians unless named otherwise). `runs` is queries x seeds."""
    from . import metrics as M, stats
    rows = []
    for name, p in res["planners"].items():
        recs = p.get("records") or []; seeds = p.get("seeds") or 1; n = res["queries"] * seeds
        ok = [r for r in recs if r["solved_r2"]]
        m = [r["metrics"] for r in ok]
        g = lambda k: [x.get(k) for x in m]
        by_q = {}
        for r in recs:
            by_q.setdefault(r["query"], []).append(r["solved_r2"])
        # spread over repeats: only with five runs per query, over the queries solved on all five (docs/method/measures.md)
        rep = [v for v in (p.get("repeat") or {}).values() if seeds >= MIN_REPEATS and v["runs"] >= MIN_REPEATS]
        recs_q = {}
        for r in recs:
            recs_q.setdefault(r["query"], []).append(r)
        groups = lambda f: [[x for x in (f(r) for r in rq if r["solved_r2"]) if x is not None] for rq in recs_q.values()]
        ci = lambda f: stats.cluster_bootstrap(groups(f))
        share = stats.share_interval([[bool(r["solved_r2"]) for r in rq] + [False] * max(0, seeds - len(rq)) for rq in recs_q.values()]
                                     + [[False] * seeds] * max(0, res["queries"] - len(recs_q)))
        returned = [r for r in recs if "metrics" in r]
        row = {
            "planner": name, "label": p.get("label") or name, "error": p.get("error"), "version": p.get("version"),
            "seeds": seeds, "seeded": p.get("seeded"), "anytime": p.get("anytime"),
            "runs": n, "solved": len(ok), "solved_as_returned": sum(r["solved_r1"] for r in recs),
            # the same two counts with no penetration accepted at all (gate.PEN_TOL; older files have one verdict only)
            "solved_zero": sum(r.get("solved_r2_zero", r["solved_r2"]) for r in recs),
            "solved_as_returned_zero": sum(r.get("solved_r1_zero", r["solved_r1"]) for r in recs),
            "penetration_tolerance_m": (res.get("gate") or {}).get("penetration_tolerance_m", 0.0),
            "success": len(ok) / n if n else None,
            # 95% intervals: Wilson on runs, percentile bootstrap over problems, and the wider of the two (stats.py)
            "success_wilson": share["wilson"], "success_bootstrap": share["bootstrap"], "success_interval": share["interval"],
            "problems": res["queries"],
            "ci": {"t_ready_s": ci(lambda r: r["t_ready_r2_s"]), "t_plan_s": ci(lambda r: (r.get("info") or {}).get("t_plan_s")),
                   "t_exec_s": ci(lambda r: r["t_exec_r2_s"]),
                   "length_ratio_best": ci(lambda r: r["metrics"].get("length_ratio_best")),
                   "clearance_min_m": ci(lambda r: r["metrics"].get("clearance_min_m")),
                   "common_duration_s": ci(lambda r: r["metrics"].get("common_duration_s"))},
            "queries": res["queries"], "queries_solved_every_seed": sum(all(v) and len(v) == seeds for v in by_q.values()),
            "queries_solved_any_seed": sum(any(v) for v in by_q.values()),
            "success_vs_budget": M.success_vs_budget([r["t_ready_r2_s"] for r in ok], n),
            "why_not": dict(Counter(r["why"] for r in recs if not r["solved_r2"]).most_common()),
            "t_ready_s": _med([r["t_ready_r2_s"] for r in ok]), "t_ready_p25_s": _pct([r["t_ready_r2_s"] for r in ok], 25),
            "t_ready_p75_s": _pct([r["t_ready_r2_s"] for r in ok], 75),
            "t_plan_s": _med([(r.get("info") or {}).get("t_plan_s") for r in ok]),
            # the harness's own share of the time to trajectory: turning the planner's output into 1 kHz samples, and the
            # rescaling when the gate slowed the trajectory down (None for adapters that do not report t_plan_s)
            "t_harness_s": _med([r["t_ready_r2_s"] - r["info"]["t_plan_s"] for r in ok if (r.get("info") or {}).get("t_plan_s") is not None]),
            "t_exec_s": _med([r["t_exec_r2_s"] for r in ok]),
            "joint_length_rad": _med(g("joint_length_rad")), "cartesian_length_m": _med(g("cartesian_length_m")),
            "length_ratio_best": _med(g("length_ratio_best")), "length_ratio_best_p90": _pct(g("length_ratio_best"), 90),
            "length_over_straight": _med(g("length_over_straight")),
            "clearance_min_m": _med(g("clearance_min_m")), "clearance_min_worst_m": min([v for v in g("clearance_min_m") if v is not None], default=None),
            "clearance_mean_m": _med(g("clearance_mean_m")),
            "jerk_int_sq": _med(g("jerk_int_sq")), "jerk_peak": _med(g("jerk_peak")),
            "common_duration_s": _med(g("common_duration_s")), "common_jerk_int_sq": _med(g("common_jerk_int_sq")),
            "common_jerk_peak": _med(g("common_jerk_peak")), "jerk_dimensionless": _med(g("jerk_dimensionless")),
            # the re-check: runs with a violation of each type, among runs that passed the gate and among all returned
            "recheck_passed_gate": {t: sum(bool(x["recheck"][t]) for x in m) for t in RECHECK_TYPES},
            "recheck_passed_gate_any": sum(bool(x["recheck"]["violations"]) for x in m),
            "recheck_returned": {t: sum(bool(r["metrics"]["recheck"][t]) for r in returned) for t in RECHECK_TYPES},
            "returned": len(returned),
            "recheck_worst_acc_ratio": max([x["recheck"].get("max_acc_ratio", 0) for x in m], default=None),
            "recheck_worst_jerk_ratio": max([x["recheck"].get("max_jerk_ratio", 0) for x in m], default=None),
            "gate_worst_acc_ratio": max([(r.get("R2") or r["R1"])["max_acc_ratio"] for r in ok], default=None),
            # every run rejected at zero tolerance whose trajectory enters an obstacle or overlaps itself: how deep
            "penetration_depths_m": sorted(d for d in (_depth(r) for r in recs if not r.get("solved_r2_zero", r["solved_r2"])) if d),
            "repeat_queries": len(rep),
            "repeat_time_cv": _med([v["time_s"]["cv"] for v in rep]), "repeat_length_cv": _med([v["length_rad"]["cv"] for v in rep]),
            "repeat_path_dispersion_rad": _med([v["path_dispersion_rad"] for v in rep]),
            "repeat_path_dispersion_rel": _med([v["path_dispersion_rel"] for v in rep]),
            "build_s": p.get("build_s"), "warmup_s": p.get("warmup_s"),
            # runs rejected for one reason only: the trajectory ends still moving (the gate's rest condition)
            "rest_only": sum(1 for r in recs if not r["solved_r2"] and "R1" in r
                             and (r.get("R2") or r["R1"])["reasons_tol"] == ["not at rest"] and r["t_ready_s"] <= res["budget_s"]),
            "gate_rule": p.get("gate_rule"),
        }
        b = p.get("board") or {}; e = b.get("energy") or {}
        row.update(peak_rss_mb=b.get("peak_rss_mb"), board_ram_rise_mb=b.get("board_ram_rise_mb"),
                   energy_gross_j=e.get("gross_j_per_plan"), energy_net_j=e.get("net_j_per_plan"),
                   energy_reliable=e.get("reliable"), energy_why_not=e.get("why_not"), energy_from=b.get("energy_from"),
                   energy_plan_s=(e.get("planning_time_s") / e["plans"]) if e.get("plans") else None)
        if p.get("anytime"):
            best = res.get("best_known") or {}
            traces = [((r.get("info") or {}).get("cost_trace"), best.get(r["query"], {}).get("joint_length_rad")) for r in recs]
            traces = [(t, b_) for t, b_ in traces if t and b_]
            curve = []; t_max = max((tr[-1][0] for tr, _ in traces), default=0.0)
            for t in M.BUDGETS_S:
                if t > t_max:                                # nothing was measured beyond the longest trace
                    break
                c = [M.cost_at(tr, t) for tr, _ in traces]
                ratio = [ci / b_ for ci, (_, b_) in zip(c, traces) if ci is not None]
                curve.append({"t_s": t, "runs_with_solution": len(ratio), "runs": n,
                              "cost_ratio_median": float(np.median(ratio)) if ratio else None})
            row["cost_vs_time"] = curve
        rows.append(row)
    return rows


def write(res, out):
    out = Path(out); rows = summarize(res)
    (out / "table.md").write_text(table(res, rows))
    (out / "summary.json").write_text(json.dumps(rows, indent=1, default=float))
    figure(res, out / "figure.png", rows)
    return rows
