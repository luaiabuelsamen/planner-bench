"""The 1 kHz-gated table and figure from results.json."""
from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

import numpy as np

# Fixed per planner (checked for colour-vision deficiency separation); the reference line is neutral grey.
# planner hues: validated as a categorical set (all pairs, incl. colour-vision deficiency); the reference line is grey
COLOR = {"straight-line": "#8c8c8c", "vamp": "#2a78d6", "pyroki": "#eb6834", "curobo": "#4a3aa7", "curobo-patched": "#1baf7a"}
EXTRA = ["#3f8f5a", "#b8442a", "#555555"]


def summarize(res):
    rows = []
    for name, p in res["planners"].items():
        recs = p.get("records") or []
        n = res["queries"]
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
    n = res["queries"]
    fig, (a, b) = plt.subplots(1, 2, figsize=(10, 4.1), dpi=150, gridspec_kw={"width_ratios": [1.5, 1]})
    from matplotlib.lines import Line2D
    extra = iter(EXTRA); handles = []
    for i, (name, p) in enumerate(res["planners"].items()):
        recs = p.get("records") or []; c = COLOR.get(name) or next(extra); lab = p.get("label") or name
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


def write(res, out):
    out = Path(out); rows = summarize(res)
    (out / "table.md").write_text(table(res, rows))
    (out / "summary.json").write_text(json.dumps(rows, indent=1, default=float))
    figure(res, out / "figure.png", rows)
    return rows
