"""planner-bench figure set. One style, three family colours, every value read from results/*.json and every name
and count from benchmark/planners.yaml.

  python3 scripts/figures/figs.py  (from the repository root)  ->  docs/figs/fig_quality, fig_cost, fig_scenes, fig_time,
  fig_recheck, one per track (fig_torque, ...) as pdf, svg and png, and docs/figs/README.md (the gallery, with its numbers)

Rules that every row figure follows (docs/figs/README.md states them for the reader):
  - the dot is the median over the entry's solved runs and the bar the middle half; in a column that is a share, the
    bar is the 95% interval of the share;
  - a bar or dot beyond the axis is cut at the axis and marked with a small arrowhead there;
  - the black ring marks the best entry of a column only if its 95% interval and the runner-up's do not overlap and
    their values differ by at least the column's minimum meaningful difference (`mmd`, listed in the gallery), among
    the entries that solve at least half their runs; a column with no stated difference, or whose values have no
    interval, has no ring. Time columns ring on the planner's own planning time only, never on a time that includes
    the harness's; spread columns never ring an entry whose repeats return the same path every time.
"""
import json
import os
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.transforms import offset_copy  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from planner_bench import entries, stats  # noqa: E402
from planner_bench.glossary import plain  # noqa: E402
from planner_bench import gate as _gate  # noqa: E402
from planner_bench.tracks import cycle as _cycle  # noqa: E402

plt.rcParams.update({"font.family": ["Times New Roman", "Liberation Serif", "DejaVu Serif"], "font.size": 7.2, "axes.linewidth": 0.5,
                     "xtick.major.width": 0.5, "ytick.major.width": 0.5, "xtick.major.size": 2.2, "ytick.major.size": 2.2,
                     "xtick.minor.size": 0, "ytick.minor.size": 0, "xtick.labelsize": 6.2, "ytick.labelsize": 6.2,
                     "axes.spines.top": False, "axes.spines.right": False, "pdf.fonttype": 42, "svg.fonttype": "none", "mathtext.fontset": "stix"})
INK = "#111111"; MUTE = "#555555"; RULE = "#e0e0e0"
FAM = ["#0072B2", "#009E73", "#D55E00"]; TINT = ["#a9cbe3", "#a6d9c8", "#f0c0a0"]
FAMKEY = {"vamp": 0, "ompl": 1, "optimisation": 2}
# the five full problem sets; the six-query examples are in docs/results/index.md. The pooled figures and columns rest on the four
# sets with obstacles (POOLED); `ur5e_rail_free`, whose only obstacle is the arm's mounting plane, is shown on its own and never
# pooled (fourth review, item A: pooled, its easy problems lifted the optimisers' Solved share by up to 11.5 points).
ALL_SETS = ("panda_mbm", "ur5_mbm", "ur5e_rail_pillars", "ur5e_pillars", "ur5e_rail_free")
FREE = "ur5e_rail_free"
SETS = POOLED = tuple(s for s in ALL_SETS if s != FREE)
TITLE = {"panda_mbm": "Panda, MotionBenchMaker", "ur5_mbm": "UR5, MotionBenchMaker", "ur5e_rail_pillars": "UR5e on a rail, pillars",
         "ur5e_rail_free": "UR5e on a rail, mounting plane only (not pooled)", "ur5e_pillars": "UR5e, pillars"}
D = {n: json.load(open(f"results/{n}.json")) for n in ALL_SETS}; P = {n: D[n]["planners"] for n in ALL_SETS}
ABOUT = entries.about()
ROWS = [k for k, v in ABOUT.items() if v["kind"] == "planner" and v.get("figure", True)]      # entries drawn as rows
GROUPS = entries.groups(ROWS)
FAMOF = {k: FAMKEY[ABOUT[k]["family"]] for k in ROWS}
LABEL = {k: lab for _, items in GROUPS for k, lab in items}
TOL_MM = 1e3 * max((D[s].get("gate") or {}).get("penetration_tolerance_m", 0.0) for s in ALL_SETS)
MIN_REPEATS = 5


def recs(k, sets=SETS):
    return [dict(r, _set=s) for s in sets for r in (P[s].get(k, {}).get("records") or [])]


def sol(k, sets=SETS):
    return [r for r in recs(k, sets) if r.get("solved_r2") and r.get("metrics")]


def tt(r):
    return r.get("t_ready_r2_s") or r["t_ready_s"]


def by_problem(R, f):
    """{(set, query): [f(r), ...]} with None dropped: the groups that the problem-resampling bootstrap draws."""
    g = {}
    for r in R:
        g.setdefault((r["_set"], r["query"]), [])
        x = f(r)
        if x is not None and np.isfinite(x):
            g[(r["_set"], r["query"])].append(float(x))
    return list(g.values())


def med_cell(groups):
    """A column cell for a median: dot, middle half, and the 95% interval of the median (for the ring)."""
    v = np.array([x for g in groups for x in g], float)
    if not len(v):
        return None
    return {"m": float(np.median(v)), "lo": float(np.percentile(v, 25)), "hi": float(np.percentile(v, 75)), "ci": stats.cluster_bootstrap(groups)}


def share_cell(groups):
    """A column cell for a share (in %): dot, and the 95% interval as the bar: the wider of Wilson on runs and the
    bootstrap over problems (stats.share_interval)."""
    s = stats.share_interval(groups)
    if not s["n"]:
        return None
    ci = (100 * s["interval"][0], 100 * s["interval"][1])
    return {"m": 100 * s["share"], "lo": ci[0], "hi": ci[1], "ci": ci}


def value_cell(x):
    """A cell with one reading and no interval (memory, build time): a dot, never ringed."""
    return None if x is None else {"m": float(x), "lo": float(x), "hi": float(x), "ci": None}


def med(k, f, sets=SETS):
    return med_cell(by_problem(sol(k, sets), f))


def solved_share(k, key="solved_r2", sets=SETS):
    R = recs(k, sets)
    return share_cell(by_problem(R, lambda r: float(bool(r.get(key))))) if R else None


def half(k):
    R = recs(k)
    return bool(R) and len(sol(k)) >= 0.5 * len(R)


def save(fig, name):
    os.makedirs("docs/figs", exist_ok=True)
    for e in ("pdf", "svg"):
        fig.savefig(f"docs/figs/{name}.{e}")
    fig.savefig(f"docs/figs/{name}.png", dpi=270); plt.close(fig)


def layout(groups=None):
    """groups: [(title, [(key, label), ...]), ...] (default: the planner GROUPS); a third element picks the family colour"""
    rows = []; heads = []; y = 0
    for g, grp in enumerate(groups or GROUPS):
        title, items = grp[0], grp[1]; fam = grp[2] if len(grp) > 2 else g
        heads.append((y, title, fam)); y += 1
        for k, lab in items:
            rows.append((y, k, lab, fam)); y += 1
        y += 0.35
    return rows, heads, y - 0.35


def col(title, unit, get, log=False, better=None, xlim=(0, 100), ticks=(0, 50, 100), tl=None, no_ring=None, mark=None, mmd=None, mmd_text=None, why=None):
    """One column of a row figure. get(key) -> cell | None. better: 'high', 'low' or None (the arrow under the title).
    mmd: the minimum meaningful difference, in the column's own unit (mmd_text says it in words); without one the
    column has no ring, and why says why. no_ring(key): this entry is never ringed here. mark(key): a second value
    shown as a small open tick."""
    return dict(title=title, unit=unit, get=get, log=log, better=better, xlim=xlim, ticks=list(ticks), tl=tl, no_ring=no_ring, mark=mark,
                mmd=mmd, mmd_text=mmd_text, why=why)


RINGS = []          # (figure, column, minimum meaningful difference or why none, the entry ringed or None): for the gallery
DRAWN = {}          # {figure: {column title: {key: (cell, mark value)}}}, in row order: the values each figure is drawn from


def ring_of(vals, better, eligible, no_ring=None, mmd=None):
    """The entry to ring: the best by its dot among the eligible ones, if its interval and the runner-up's do not
    overlap and the two dots differ by at least mmd. No mmd, no ring."""
    if not better or mmd is None:
        return None
    c = [k for k, v in vals.items() if v and v.get("ci") and eligible(k) and not (no_ring and no_ring(k))]
    if len(c) < 2:
        return None
    c.sort(key=lambda k: vals[k]["m"], reverse=(better == "high"))
    if abs(vals[c[0]]["m"] - vals[c[1]]["m"]) < mmd:
        return None
    return c[0] if stats.separated(vals[c[0]]["ci"], vals[c[1]]["ci"]) else None


def rowfig(COLS, name, height=3.95, groups=None, eligible=half, axes=(0.085, 0.81)):
    """One row per planner, one column per measure."""
    rows, heads, YMAX = layout(groups); fig = plt.figure(figsize=(7.2, height)); L = 0.235; W = (0.995 - L) / len(COLS)
    for ci, C in enumerate(COLS):
        xlim = C["xlim"]; ticks = C["ticks"]; log = C["log"]
        ax = fig.add_axes([L + ci * W + 0.010, axes[0], W - 0.020, axes[1]]); ax.set_ylim(YMAX - 0.4, -0.6)
        if log:
            ax.set_xscale("log")
        ax.set_xlim(*xlim); ax.set_xticks(ticks); ax.set_yticks([])
        ax.set_xticklabels(C["tl"] if C["tl"] else ([("1" if t == 1 else f"$10^{{{int(round(np.log10(t)))}}}$") for t in ticks] if log else [f"{t:g}" for t in ticks]))
        ax.spines["left"].set_visible(False)
        for t in ticks:
            ax.axvline(t, color=RULE, lw=0.5, zorder=1)
        vals = {k: C["get"](k) for _, k, _, _ in rows}
        DRAWN.setdefault(name, {})[C["title"]] = {k: (vals[k], C["mark"](k) if C["mark"] else None) for _, k, _, _ in rows}
        best = ring_of(vals, C["better"], eligible, C["no_ring"], C["mmd"])
        RINGS.append((name, C["title"], C["mmd_text"] if C["mmd"] is not None else f"none: {C['why'] or 'no ring in this column'}", best))
        cl = lambda x: min(max(x, xlim[0]), xlim[1])
        for yy, k, lab, f in rows:
            v = vals.get(k); c = FAM[f]
            if not v:
                continue
            m, lo, hi = v["m"], v["lo"], v["hi"]; isb = k == best
            if hi > lo:
                ax.plot([cl(lo), cl(hi)], [yy, yy], color=TINT[f], lw=1.6, solid_capstyle="butt", zorder=3)
            ax.plot(cl(m), yy, "o", ms=5.6 if isb else 4.0, mfc=c, mec=(INK if isb else "white"), mew=(1.1 if isb else 0.5), zorder=4, clip_on=False)
            # cut at the axis: a small arrowhead says the bar or the dot goes on beyond it; where the dot itself is cut,
            # the arrowhead sits outside the dot (shifted by the dot's radius and a gap), so the dot cannot hide it
            out_hi, out_lo = hi > xlim[1] * (1 + 1e-9), lo < xlim[0] * (1 - 1e-9) - (0 if log else 1e-9)
            dot_hi, dot_lo = m > xlim[1] * (1 + 1e-9), m < xlim[0] * (1 - 1e-9) - (0 if log else 1e-9)
            gap = (5.6 if isb else 4.0) / 2 + 2.2
            if out_hi:
                ax.plot(xlim[1], yy, marker=">", ms=3.0, mfc=c, mec=c, mew=0, zorder=5, clip_on=False,
                        transform=offset_copy(ax.transData, fig=fig, x=gap if dot_hi else 0, y=0, units="points"))
            if out_lo:
                ax.plot(xlim[0], yy, marker="<", ms=3.0, mfc=c, mec=c, mew=0, zorder=5, clip_on=False,
                        transform=offset_copy(ax.transData, fig=fig, x=-gap if dot_lo else 0, y=0, units="points"))
            if C["mark"]:
                x2 = C["mark"](k)
                if x2 is not None and abs(x2 - m) > 0.5:
                    ax.plot(cl(x2), yy, marker="|", ms=5.0, mec=c, mew=0.9, zorder=4, clip_on=False)
        arrow = {"high": r"  $\rightarrow$", "low": r"  $\leftarrow$", None: ""}[C["better"]]
        ty = 1 + 0.07 * 0.80 * 3.75 / (axes[1] * height); uy = 1 + 0.015 * 0.80 * 3.75 / (axes[1] * height)     # the same distances above the axes at any height
        ax.text(0.5, ty, C["title"], transform=ax.transAxes, ha="center", va="bottom", fontsize=7.0 if len(COLS) > 5 else 7.6, fontweight="bold")
        ax.text(0.5, uy, C["unit"] + arrow, transform=ax.transAxes, ha="center", va="bottom", fontsize=6.0 if len(COLS) > 5 else 6.3, color=MUTE)
        if ci == 0:
            # row labels at the same place in every row figure (figure x 0.026 for the family square, 0.040 for the text),
            # whatever the number of columns, so a long name never runs into the first column
            x0, aw = L + 0.010, W - 0.020
            rowlabels(ax, rows, heads, (0.026 - x0) / aw, (0.040 - x0) / aw)
    save(fig, name)


def rowlabels(ax, rows, heads, xs, xt):
    tr = ax.get_yaxis_transform()
    for yy, title, g in heads:
        ax.plot(xs, yy + 0.12, "s", ms=4.2, color=FAM[g], transform=tr, clip_on=False)
        ax.text(xt, yy + 0.12, title, transform=tr, fontsize=6.6, fontweight="bold", va="center", ha="left", clip_on=False)
    for yy, k, lab, *_ in rows:
        ax.text(xt, yy, lab, transform=tr, fontsize=6.8, va="center", ha="left", clip_on=False)


TIME = dict(log=True, xlim=(1e-4, 30), ticks=[1e-3, 1e-2, 1e-1, 1, 10], tl=["1 ms", "", "0.1 s", "", "10 s"])
PCT = dict(xlim=(0, 100), ticks=[0, 50, 100])

# ---------- 1. quality: the main figure ----------
rowfig([
    col("Solved", f"%, {TOL_MM:g} mm tol.", solved_share, better="high", **PCT, mmd=5, mmd_text="5 percentage points",
        mark=lambda k: (lambda c: c and c["m"])(solved_share(k, "solved_r1"))),
    col("Solved, rail free", "%, not pooled", lambda k: solved_share(k, sets=(FREE,)), better="high", **PCT, mmd=5, mmd_text="5 percentage points",
        mark=lambda k: (lambda c: c and c["m"])(solved_share(k, "solved_r1", sets=(FREE,)))),
    col("Planning time", "the planner's own", lambda k: med(k, lambda r: (r.get("info") or {}).get("t_plan_s")), better="low", **TIME, mmd=1e-3, mmd_text="1 ms"),
    col("Time to trajectory", "planning + harness", lambda k: med(k, tt), better="low", **TIME,
        why="it includes the harness's own time-parameterisation; the planning-time column is the one ringed"),
    col("Path length", r"$\div$ best known", lambda k: med(k, lambda r: r["metrics"]["length_ratio_best"]), better="low", xlim=(0.95, 2.3), ticks=[1, 1.5, 2], tl=["1.0", "1.5", "2.0"],
        mmd=0.02, mmd_text="0.02 (2% of the best known length)"),
    col("Closest approach", "mm to an obstacle", lambda k: med(k, lambda r: None if r["metrics"].get("clearance_min_m") is None else 1e3 * r["metrics"]["clearance_min_m"]),
        better="high", xlim=(0, 45), ticks=[0, 20, 40], mmd=1, mmd_text="1 mm"),
    # seconds of motion of the trajectory that passed the gate: the planner's own timing where it has one, otherwise the
    # harness's time law (for the sampling planners it stops at every waypoint: docs/method/measures.md). No ring: who timed it differs.
    col("Trajectory duration", "s of motion, as executed", lambda k: med(k, lambda r: r.get("t_exec_r2_s")), xlim=(0, 8), ticks=[0, 4, 8],
        why="who timed the trajectory differs between entries")],
    "fig_quality")


# ---------- 2. cost and repeatability, same layout ----------
def rep(k, field):
    """Spread over the repeats of one query, for entries with five runs per query, over the queries solved on all five."""
    g = []
    for s in SETS:
        p = P[s].get(k) or {}
        if (p.get("seeds") or 1) < MIN_REPEATS:
            continue
        for qn, d in (p.get("repeat") or {}).items():
            x = d.get(field) if field == "path_dispersion_rel" else (d.get(field) or {}).get("cv")
            if x is not None and d.get("runs", 0) >= MIN_REPEATS:
                g.append([100 * x])
    return med_cell(g)


def board(k, f):
    v = [f(P[s][k]["board"]) for s in SETS if k in P[s] and P[s][k].get("board")]; v = [x for x in v if x]
    return value_cell(float(np.mean(v))) if v else None


def startup(k):
    v = [(P[s][k].get("build_s") or 0) + (P[s][k].get("warmup_s") or 0) for s in SETS if k in P[s] and P[s][k].get("build_s") is not None]
    return value_cell(float(np.mean(v))) if v else None


def energy(b):
    e = b.get("energy") or {}
    return e.get("net_j_per_plan") if e.get("reliable") and e.get("net_j_per_plan", 0) > 0 else None


def same_path_every_time(k):
    """True if every query the entry ran five times gave the same path on all five (path spread exactly 0): its spreads
    say nothing about the planner, so it is never ringed for them. Read from the results, not assumed."""
    d = [x for s in SETS for x in [((P[s].get(k) or {}).get("repeat") or {}).get(q, {}).get("path_dispersion_rel") for q in ((P[s].get(k) or {}).get("repeat") or {})]
         if x is not None]
    return bool(d) and all(x == 0 for x in d)


SAME_PATH = [k for k in ROWS if same_path_every_time(k)]
from planner_bench import tables as _tables  # noqa: E402
EFFORT = _tables.effort(D)                   # which entries ran to their iteration or time cap on every run: from the results
rowfig([
    col("Time spread", "% across 5 repeats", lambda k: rep(k, "time_s"), log=True, better="low", xlim=(0.03, 300), ticks=[0.1, 1, 10, 100], tl=["0.1", "1", "10", "100"],
        no_ring=lambda k: bool((EFFORT.get(k) or {}).get("mostly_at_cap")) or k in SAME_PATH, mmd=5, mmd_text="5 percentage points of the coefficient of variation"),
    col("Path spread", "% between 5 repeats", lambda k: rep(k, "path_dispersion_rel"), better="low", xlim=(0, 40), ticks=[0, 20, 40],
        no_ring=lambda k: k in SAME_PATH, mmd=1, mmd_text="1 percentage point"),
    col("Fails strict re-check", "% of solved runs", lambda k: share_cell(by_problem(sol(k), lambda r: float(bool(r["metrics"].get("recheck", {}).get("violations"))))) if sol(k) else None,
        better="low", **PCT, mmd=5, mmd_text="5 percentage points"),
    col("Build and warm-up", "s, once per start", startup, log=True, better="low", xlim=(0.1, 400), ticks=[1, 10, 100], tl=["1", "10", "100"], why="one reading per set, no interval"),
    col("Peak memory", "MB", lambda k: board(k, lambda b: b.get("peak_rss_mb")), log=True, better="low", xlim=(50, 8000), ticks=[100, 1000], tl=["100", "1000"], why="one reading per set, no interval"),
    col("Energy per plan", "J above idle", lambda k: board(k, energy), log=True, better="low", xlim=(3e-3, 200), ticks=[1e-2, 1, 1e2], why="one reading per set, no interval")],
    "fig_cost")

# ---------- 3. which scene families each planner solves ----------
rows, heads, YMAX = layout(); fig = plt.figure(figsize=(7.2, 4.1)); ax = fig.add_axes([0.235 + 0.012, 0.02, 0.74, 0.97]); ax.set_ylim(YMAX - 0.4, -0.6)
MBM_ORDER = sorted(D["panda_mbm"]["scenes"])                 # one order of the scene families for both MotionBenchMaker robots
order = lambda s: [f for f in MBM_ORDER if f in D[s]["scenes"]] + [f for f in D[s]["scenes"] if f not in MBM_ORDER]
QS = [(s, f) for s in ALL_SETS for f in order(s)]; ax.axis("off")
NPROB = {(s, f): len({r["query"] for k in ROWS for r in (P[s].get(k, {}).get("records") or []) if r["scene"] == f}) for s, f in QS}
FEW = {sf for sf, n in NPROB.items() if n < 5}               # columns that rest on fewer than five problems: drawn hollow
gap = {s: 0.6 * i + (0.9 if s == FREE else 0) for i, s in enumerate(ALL_SETS)}; xs = [i + gap[s] for i, (s, f) in enumerate(QS)]; ax.set_xlim(-0.6, max(xs) + 2.2)
for x, (s, f) in zip(xs, QS):
    ax.plot([x, x], [0.6, YMAX - 0.6], color=RULE, lw=0.5, zorder=1)
    ax.text(x, -0.1, f.replace("_", " "), rotation=40, ha="left", va="bottom", fontsize=6.0, rotation_mode="anchor")
for s in ALL_SETS:
    xx = [x for x, (ss, _) in zip(xs, QS) if ss == s]
    ax.text(min(xx) - 0.25, -4.7, {"panda_mbm": "Panda\nMotionBenchMaker", "ur5_mbm": "UR5\nMotionBenchMaker", "ur5e_rail_pillars": "UR5e rail\npillars",
                                   "ur5e_rail_free": "UR5e rail,\nplane only", "ur5e_pillars": "UR5e\npillars"}[s], ha="left", va="bottom", fontsize=6.8, fontweight="bold", linespacing=1.05,
            color=MUTE if s == FREE else INK)
xf = min(x for x, (ss, _) in zip(xs, QS) if ss == FREE) - 0.75
ax.plot([xf, xf], [-0.2, YMAX - 0.6], color=MUTE, lw=0.6, ls=(0, (2, 2)), zorder=1)
for yy, k, lab, _ in rows:
    for x, (s, fam) in zip(xs, QS):
        R = [r for r in (P[s].get(k, {}).get("records") or []) if r["scene"] == fam]
        if not R:
            continue
        f = sum(bool(r.get("solved_r2")) for r in R) / len(R); c = FAM[FAMOF[k]]
        if f == 0:
            ax.plot(x, yy, "o", ms=2.2, mfc="white", mec="#b5b5b5", mew=0.6, zorder=3)
        elif (s, fam) in FEW:
            ax.plot(x, yy, "o", ms=2.0 + 4.4 * np.sqrt(f), mfc="white", mec=c, mew=0.8, zorder=3)
        else:
            ax.plot(x, yy, "o", ms=2.0 + 4.4 * np.sqrt(f), mfc=c, mec="white", mew=0.4, zorder=3)
ax.set_ylim(YMAX + 1.4, -6.6)
lx = max(xs) - 11.5
for i, (f, t, hollow) in enumerate([(1.0, "all", False), (0.4, "some", False), (0, "none", False), (1.0, "fewer than 5 problems", True)]):
    x = lx + i * 2.6
    ax.plot(x, YMAX + 0.9, "o", ms=(2.0 + 4.4 * np.sqrt(f)) if f else 2.2, mfc=("white" if hollow or not f else "#777777"),
            mec=("#777777" if hollow else ("white" if f else "#b5b5b5")), mew=0.8 if hollow else 0.5, clip_on=False)
    ax.text(x + 0.35, YMAX + 0.9, t, fontsize=6.2, va="center", color=MUTE)
ax.text(lx - 0.4, YMAX + 0.9, "runs solved in the scene family (dot area):", fontsize=6.2, va="center", ha="right", color=MUTE)
rowlabels(ax, rows, heads, -0.318, -0.305); save(fig, "fig_scenes")

# ---------- 4. solved within time: one labelled line per family (its best by solved share), a band for the family's range ----------
T0, T1 = 1e-3, 30.0
GRID = np.logspace(np.log10(T0), np.log10(T1), 400)
BUDGETS = [(1.0, "1 s"), (10.0, "10 s"), (30.0, "30 s")]     # the time budgets in use (docs/method/planners.md): where they cut a curve


def curve(k, s):
    """Share of all runs of entry k on set s solved within each time of GRID, in %."""
    R = recs(k, (s,)); t = np.sort([tt(r) for r in sol(k, (s,))])
    return None if not R else 100 * np.searchsorted(t, GRID, side="right") / len(R)


fig = plt.figure(figsize=(7.2, 3.5)); NC = 3; PW, PH, GUT = 0.180, 0.335, 0.132
for i, (s, tag) in enumerate(zip(ALL_SETS, "abcde")):
    r_, c_ = divmod(i, NC)
    ax = fig.add_axes([0.065 + c_ * (PW + GUT), 0.585 - r_ * 0.47, PW, PH])
    ends = []
    for fam, g in FAMKEY.items():
        C = {k: curve(k, s) for k in ROWS if ABOUT[k]["family"] == fam}; C = {k: v for k, v in C.items() if v is not None}
        if not C:
            continue
        A = np.array(list(C.values())); ax.fill_between(GRID, A.min(axis=0), A.max(axis=0), color=TINT[g], alpha=0.45, lw=0, zorder=2)
        lead = max(C, key=lambda k: (C[k][-1], -np.searchsorted(C[k], 0.5 * C[k][-1])))      # most solved; ties: the faster
        ax.plot(GRID, C[lead], color=FAM[g], lw=1.3, zorder=3, drawstyle="steps-post")
        ends.append([C[lead][-1], ABOUT[lead]["fig"] if fam == "optimisation" else f"{'VAMP' if fam == 'vamp' else 'OMPL'} {ABOUT[lead]['fig']}", FAM[g]])
    for b, _ in BUDGETS[:-1]:
        ax.axvline(b, color=MUTE, lw=0.5, ls=(0, (1, 2)), zorder=1)
    ax.set_xscale("log"); ax.set_xlim(T0, T1); ax.set_ylim(0, 101); ax.set_xticks([1e-3, 1e-2, 1e-1, 1, 10]); ax.set_xticklabels(["1 ms", "", "0.1 s", "", "10 s"])
    ax.set_yticks([0, 25, 50, 75, 100]); ax.grid(True, axis="y", color=RULE, lw=0.5); ax.set_axisbelow(True)
    if c_:
        ax.set_yticklabels([])                              # the scale is the first column's; the room goes to the line labels
    ax.set_title(f"({tag})  {TITLE[s]}", fontsize=6.4, fontweight="bold", loc="left", pad=4)
    # labels at the line ends, right of the axes, pushed apart where two lines end close together
    ends.sort(key=lambda e: -e[0]); ypos = []
    for e in ends:
        y = e[0] if not ypos else min(e[0], ypos[-1] - 9.5)
        ypos.append(y)
    low = min(ypos) if ypos else 0
    if low < 2:                                             # pushed below the axis: shift the whole stack up
        ypos = [y + (2 - low) for y in ypos]
    for (ye, lab, c), y in zip(ends, ypos):
        # a short leader from the line's end to just before the label, so it never runs into the text
        ax.plot([1.0, 1.035], [ye / 101, y / 101], transform=ax.transAxes, color=c, lw=0.4, clip_on=False, zorder=3)
        ax.text(1.045, y / 101, lab, transform=ax.transAxes, fontsize=6.0, color=c, va="center", ha="left", clip_on=False)
    if r_ == 1 or i + NC >= len(ALL_SETS):
        ax.set_xlabel("time to an executable trajectory", fontsize=6.6)
    if c_ == 0:
        ax.set_ylabel("runs solved within time (%)", fontsize=6.6)
save(fig, "fig_time")

# ---------- 5. what cuRobo's 1 ms positions imply, by output and differencing window (third review, item 5) ----------
# From the current results files (every set, its own limits, the gate's current rule): every trajectory each cuRobo row
# returned, as returned. Up to v0.6 this figure was drawn from run D3 (the replaced UR5e model, 12 rad/s^2, 230 problems).
from planner_bench import tables as _tables  # noqa: E402
RC = _tables.recheck_runs(D)
W = [2, 4, 10, 20, 50, 100]
if any(v["runs"] for v in RC.values()):
    fig, ax = plt.subplots(figsize=(4.7, 2.6)); ax.axhspan(1e-2, 1, color="#000000", alpha=0.07, lw=0, zorder=2.5); ax.axhline(1, color=MUTE, lw=0.6, ls=(0, (2, 2)), zorder=2.6)
    STY = {"curobo": "-", "curobo-cubic": (0, (1, 1.2)), "curobo-default": (0, (4, 1.5)), "curobo-v2": "-"}
    SHORTN = {"curobo": "v0.7, own knots + harness spline", "curobo-cubic": "v0.7, CUBIC (diagnostic)", "curobo-default": "v0.7, LINEAR_CUDA (diagnostic)", "curobo-v2": "V2"}
    ends = []
    for k in _tables.RECHECK_ENTRIES:
        S = RC.get(k, {}).get("runs") or []
        if not S:
            continue
        A = np.array([[r.get(str(w)) if r.get(str(w)) is not None else np.nan for w in W] for r in S], float)
        mid = np.nanmedian(A, axis=0); lo, hi = np.nanpercentile(A, 5, axis=0), np.nanpercentile(A, 95, axis=0)
        c = MUTE if k == "curobo-v2" else FAM[2]
        if k != "curobo-v2":
            ax.fill_between(W, lo, hi, color=TINT[2], alpha=0.30, lw=0, zorder=2)
        ax.plot(W, mid, color=c, lw=1.2 if k != "curobo-v2" else 1.0, ls=STY[k], zorder=3)
        ends.append([mid[-1], SHORTN[k], c])
    ax.set_xscale("log"); ax.set_yscale("log"); ax.set_xlim(W[0], W[-1]); ax.set_ylim(0.2, 60)
    ax.set_xticks(W); ax.set_xticklabels([str(w) for w in W]); ax.set_yticks([1, 10]); ax.set_yticklabels(["1", "10"])
    ax.axvline(4, color=INK, lw=0.7, ls=(0, (1, 1.5)), zorder=2.7)
    ax.text(4 * 1.04, 45, "the gate's\nwindow", fontsize=5.8, color=INK, ha="left", va="top")
    ax.set_xlabel("differencing window (ms)"); ax.set_ylabel(r"peak acceleration $\div$ limit," + "\nfrom the 1 ms positions as returned")
    # labels to the right of the 100 ms end, at least a factor 1.4 apart (log axis), each with a short leader to its line
    ends.sort(key=lambda e: -e[0]); ys = []
    for y0, lab, c in ends:
        ys.append(min(y0, ys[-1] / 1.4) if ys else y0)
    lo_ = np.log10(0.25); shift = max(0.0, lo_ - np.log10(ys[-1])); ys = [y * 10 ** shift for y in ys]
    tr = ax.get_yaxis_transform()
    for (y0, lab, c), y in zip(ends, ys):
        ax.plot([1.005, 1.045], [y0, y], transform=tr, color=c, lw=0.4, clip_on=False, zorder=3)
        ax.text(1.055, y, lab, transform=tr, fontsize=5.8, color=c, va="center", ha="left", clip_on=False)
    ax.text(W[0] * 1.06, 0.23, "within the limit", fontsize=6.2, color=MUTE, ha="left", va="bottom")
    fig.subplots_adjust(left=0.13, right=0.66, bottom=0.17, top=0.96); save(fig, "fig_recheck")


# ---------- tracks (results/tracks/*.json), same layout: one row per planner, one column per measure ----------
def track(name):
    f = f"results/tracks/{name}.json"
    return json.load(open(f)) if os.path.exists(f) else None


one = lambda v: [[x] for x in v if x is not None]            # every value its own group: no repeats to resample together
DROPPED = {}                                                 # figure -> entries left out because a record is not under the current rule


def current_rule(rec):
    """A track record judged under the gate's current rule, or carried with the G3 re-judge's finding that the rule
    changes none of that entry's stored verdicts (third review, item 4)."""
    g = rec.get("gate_rule") or ""
    return g == _gate.RULE or g.startswith("carried") or g.startswith("G3, identical under G4")


def track_rows(fig, recs_of):
    """Keep a figure's rows whose every record is under the current rule; remember the others for the caption."""
    for k in ROWS:
        R = recs_of(k)
        if R and not all(current_rule(r) for r in R):
            DROPPED.setdefault(fig, []).append(k)
    keep = [k for k in ROWS if k not in DROPPED.get(fig, [])]
    return [(g[0], [(k, lab) for k, lab in g[1] if k in keep], *g[2:]) for g in GROUPS]
figname = lambda k: ABOUT[k]["fig"] + f" ({ABOUT[k]['runs_on']})"

# ---------- 6. payload and torque feasibility (run T1) ----------
TQ = track("torque")
if TQ:
    def tq(k, i):
        """peak |torque| / limit of planner k's solved runs at payload i, over the sets where that payload is within the robot's rating"""
        return [r["peak_ratio"][i] for s in TQ["sets"].values() if s["payload_within_rating"][i] for r in (s["planners"].get(k) or {}).get("records", [])]
    within = lambda i: (lambda k: share_cell(one([float(x <= 1) for x in tq(k, i)])) if tq(k, i) else None)
    TQG = track_rows("fig_torque", lambda k: [r for s in TQ["sets"].values() for r in (s["planners"].get(k) or {}).get("records", [])])
    rowfig([
        col("No payload", "% within torque limits", within(0), better="high", **PCT, why="how a trajectory was timed sets its torque, and who timed it differs between entries"),
        col("1 kg at the tool", "% within torque limits", within(1), better="high", **PCT, why="how a trajectory was timed sets its torque, and who timed it differs between entries"),
        col("3 kg (UR5, UR5e)", "% within torque limits", within(2), better="high", **PCT, why="how a trajectory was timed sets its torque, and who timed it differs between entries"),
        col("5 kg (UR5e)", "% within torque limits", within(3), better="high", **PCT, why="how a trajectory was timed sets its torque, and who timed it differs between entries"),
        col("Peak torque, 5 kg", r"$\div$ limit", lambda k: med_cell(one(tq(k, 3))), better="low", xlim=(0.4, 1.6), ticks=[0.5, 1, 1.5], tl=["0.5", "1", "1.5"],
            why="how a trajectory was timed sets its torque, and who timed it differs between entries")], "fig_torque", groups=TQG)

# ---------- 7. Cartesian tool paths (run T2): one row per entry ----------
CT = track("cartesian")
from planner_bench.tracks.report import cartesian_patched  # noqa: E402   (which cuRobo build the track ran: benchmark/cartesian.yaml)
if CT:
    CE = CT["entries"]; SHORT = {"lin": "LIN/CIRC baseline", "pilz": "Pilz (MoveIt)", "moveit-cartesian": "MoveIt Cartesian path †",
                                 "curobo": ("cuRobo v0.7 patched" if cartesian_patched("curobo") else "cuRobo v0.7") + ", lines † (GPU)", "descartes-trajopt": "Descartes + TrajOpt (CPU)"}
    CG = [("Tool-space interpolation (CPU)", [(k, SHORT[k]) for k in ("lin", "pilz", "moveit-cartesian") if k in CE], 0),
          ("Optimisation", [(k, SHORT[k]) for k in ("descartes-trajopt", "curobo") if k in CE], 2)]

    def scored(k, expect):
        e = CE[k]; out = []
        for r in e["records"]:
            x = r["expect"]
            if x == "withdrawn" or r["outcome"] == "not supported" or (x == "too_fast" and not e["speed_input"]):
                continue
            if (x == "feasible") == (expect == "feasible"):
                out.append(r)
        return out

    def cval(k, key, corner=False):
        v = []
        for r in scored(k, "feasible"):
            if not r.get("returned"):
                continue
            v += [c[key] for c in r["measures"]["corners"] if c.get(key) is not None] if corner else ([r["measures"][key]] if r["measures"].get(key) is not None else [])
        return v
    pct = lambda k, expect, outcome: share_cell(one([float(r["outcome"] == outcome) for r in scored(k, expect)])) if scored(k, expect) else None
    rowfig([
        col("Path and speed held", "% of holdable paths", lambda k: pct(k, "feasible", "held"), better="high", **PCT, mmd=5, mmd_text="5 percentage points"),
        col("Path deviation", "largest, mm", lambda k: med_cell(one([1e3 * x for x in cval(k, "path_dev_max_m")])), log=True, better="low", xlim=(5e-4, 2), ticks=[1e-3, 1e-2, 1e-1, 1], tl=["0.001", "", "0.1", "1"],
            mmd=0.1, mmd_text="0.1 mm"),
        col("Corner round-off", "mm", lambda k: med_cell(one([1e3 * x for x in cval(k, "round_off_m", True)])), xlim=(-0.5, 11), ticks=[0, 5, 10],
            why="rounding a corner is what a blend radius asks for, so less is not better"),
        col("Speed error", "% of commanded", lambda k: med_cell(one([100 * abs(x) for x in cval(k, "speed_accuracy")])), log=True, better="low", xlim=(5e-3, 5e3), ticks=[1e-2, 1, 1e2], tl=["0.01", "1", "100"],
            mmd=1, mmd_text="1 percentage point"),
        col("Honest refusal", "% of unholdable paths", lambda k: pct(k, "cannot", "refused"), better="high", **PCT, mmd=5, mmd_text="5 percentage points")],
        "fig_cartesian", height=1.75, groups=CG, eligible=lambda k: CE[k]["speed_input"], axes=(0.19, 0.56))   # the ring: only entries that take a tool speed

# ---------- the controller track (run T3) is preliminary and has no figure: docs/results/index.md says why ----------

# ---------- 9. whole pick-and-place cycles (run T4) ----------
CY = track("cycle")
if CY:
    # cycles a leg of which starts or ends in collision on the current model: no entry can complete them (item 4)
    BLOCKED = {(st, c) for st, s in CY["sets"].items() for c in s.get("cycles_blocked", [])}
    ALLCYC = {(st, r["cycle"]) for st, s in CY["sets"].items() for p in s["planners"].values() for r in p.get("records", [])}
    NOMOTION = {(st, q) for st, s in CY["sets"].items() for q in s.get("legs_no_motion") or []}     # T8 amendment 1

    def cyc(k):
        legs = [(st, r) for st, s in CY["sets"].items() for r in (s["planners"].get(k) or {}).get("records", []) if (st, r["query"]) not in NOMOTION]
        C = {}
        for st, r in legs:
            if (st, r["cycle"]) not in BLOCKED:
                C.setdefault((st, r["cycle"]), []).append(r["passes"][0])
        for st, s in CY["sets"].items():           # a no-motion leg the planner failed with its own error fails its cycle (T8 amendment 1, revised)
            for r in (s["planners"].get(k) or {}).get("records", []):
                if (st, r["query"]) in NOMOTION and (st, r["cycle"]) not in BLOCKED and _cycle.no_motion_failed(r["passes"][0]):
                    C.setdefault((st, r["cycle"]), []).append(r["passes"][0])
        done = [c for c in C.values() if all(p["solved"] for p in c)]
        ans = [p["t_answer_s"] for _, r in legs for p in r["passes"] if p.get("t_answer_s") is not None]
        det = [r["determinism"] for _, r in legs if r["determinism"].get("both_returned")]
        return C, done, ans, det

    def ccomp(k):
        C, done, _, _ = cyc(k)
        return share_cell(one([float(all(p["solved"] for p in c)) for c in C.values()])) if C else None

    def ctime(k):
        return med_cell(one([sum(p["t_ready_s"] + p["t_exec_s"] for p in c) for c in cyc(k)[1]]))

    def cshare(k):
        return med_cell(one([100 * sum(p["t_ready_s"] for p in c) / sum(p["t_ready_s"] + p["t_exec_s"] for p in c) for c in cyc(k)[1]]))

    def cp99(k):
        ans = cyc(k)[2]                                      # the dot is the 99th percentile; the bar runs from the median to it; no interval, no ring
        return {"m": float(np.percentile(ans, 99)), "lo": float(np.percentile(ans, 50)), "hi": float(np.percentile(ans, 99)), "ci": None} if ans else None

    def csame(k):
        det = cyc(k)[3]
        return share_cell(one([float(d["identical"]) for d in det])) if det else None
    rowfig([
        col("Cycles completed", f"% of {len(ALLCYC - BLOCKED)} cycles", ccomp, better="high", **PCT,
            mmd=5, mmd_text="5 percentage points"),
        col("Cycle time", "s, planning + motion", ctime, better="low", xlim=(0, 60), ticks=[0, 20, 40, 60],
            why="it includes the harness's own time-parameterisation and the harness's time law, and is over each entry's own completed cycles"),
        col("Planning share", "% of cycle time", cshare, log=True, better="low", xlim=(0.01, 100), ticks=[0.1, 1, 10, 100], tl=["0.1", "1", "10", "100"],
            why="its median is over completed cycles only and hides the tail of the planning time (next column)"),
        col("Planning time", "median to 99th pct.", cp99, log=True, better="low", xlim=(1e-3, 60), ticks=[1e-2, 1e-1, 1, 10], tl=["10 ms", "", "1 s", ""],
            why="a percentile with no interval; it is also the time until the planner answered, harness included"),
        col("Same twice", "% identical bit for bit", csame, better="high", **PCT, mmd=5, mmd_text="5 percentage points")], "fig_cycle", height=3.95,
        groups=track_rows("fig_cycle", lambda k: [r for s in CY["sets"].values() for r in (s["planners"].get(k) or {}).get("records", [])]))

# ---------- 10. scene-error sweep (run T5) ----------
SE = track("scene_error")
if SE:
    def serr(k, mm):
        R = [r for s in SE["sets"].values() for r in (s["planners"].get(k) or {}).get("records", []) if r["error_mm"] == mm and r["solved"]]
        return share_cell(one([float(r["collides"]) for r in R])) if R else None

    def sclear(k):
        return med_cell(one([1e3 * r["clearance_m"] for s in SE["sets"].values() for r in (s["planners"].get(k) or {}).get("no_error", []) if r["clearance_m"] is not None]))
    whole = lambda k: all(k in s["planners"] for s in SE["sets"].values()) and half(k)   # the ring: run on every set, and solves half of the main run
    rowfig([col(f"{mm} mm error", "% that collide", (lambda mm: (lambda k: serr(k, mm)))(mm), better="low", **PCT, mmd=5, mmd_text="5 percentage points") for mm in SE["errors_mm"]]
           + [col("Closest approach", "mm, with no error", sclear, better="high", xlim=(0, 45), ticks=[0, 20, 40], mmd=1, mmd_text="1 mm")], "fig_scene_error", eligible=whole)



# ---------- the gallery: docs/figs/README.md, with every number taken from the result files ----------
def sample_phrase(sets=ALL_SETS):
    """'230 of 1,697 problems, pre-registered subsample; 5 runs per problem for CPU entries, 3 for GPU entries'"""
    n = sum(D[s]["queries"] for s in sets); total = sum(D[s].get("queries_in_set") or D[s]["queries"] for s in sets)
    seeds = {}
    for k in ROWS:
        for s in sets:
            if k in P[s] and not P[s][k].get("error"):
                seeds.setdefault(ABOUT[k]["runs_on"], set()).add(P[s][k].get("seeds") or 1)
    how = ", ".join(f"{' or '.join(str(x) for x in sorted(v))} run{'s' if max(v) > 1 else ''} per problem for {on} entries" for on, v in sorted(seeds.items()))
    return f"{n} of {total:,} problems, pre-registered subsample; {how}"


def why_zero(keys, recs_of, why_of, fig, is_zero=None, name=None):
    """Rows of a figure whose share is 0%, each with the commonest reasons its runs failed (third review, item 3:
    a row at 0% needs its reason in the caption). recs_of(k) -> records; why_of(r) -> reason text or None if passed."""
    from collections import Counter
    out = []
    for k in keys:
        R = recs_of(k)
        if not R or (is_zero(k) is False if is_zero else any(why_of(r) is None for r in R)):
            continue
        c = Counter()
        for r in [r for r in R if why_of(r) is not None]:
            for w in str(why_of(r)).split(", "):
                c[w] += 1
        top = "; ".join(f"{w} ({n} of {len(R)} runs)" for w, n in c.most_common(3))
        out.append(f"{name(k) if name else (ABOUT[k]['fig'] if k in ABOUT else k)}: {top}")
    return (f" Rows at 0% and why their runs failed: " + ". ".join(out) + ".") if out else ""


def free_note():
    """Fourth review, item A: why ur5e_rail_free is not pooled, with the numbers from the results files."""
    def share(k, sets):
        R = recs(k, sets)
        return 100 * sum(bool(r.get("solved_r2")) for r in R) / len(R) if R else None
    lift = {k: share(k, ALL_SETS) - share(k, POOLED) for k in ROWS if share(k, POOLED) is not None and share(k, ALL_SETS) is not None}
    top = max(lift, key=lift.get) if lift else None
    sl = share("straight-line", (FREE,)); nf = D[FREE]["queries"]; npool = sum(D[s]["queries"] for s in POOLED)
    return (f" Every column but the second is pooled over the four problem sets with obstacles ({npool} problems). The second is `ur5e_rail_free` alone "
            f"({nf} problems), whose only obstacle is the arm's mounting plane: the straight line, which plans around nothing, solves "
            f"{sl:.0f}% of its runs, so pooled it would lift the optimisers' Solved share (by up to {lift[top]:.1f} percentage points, "
            f"{ABOUT[top]['fig']}) and narrow the gap to the sampling planners. It is shown on its own here, last in the scene-family and "
            f"time figures, and is in no pooled column of any figure.") if top else ""


def carried_caption():
    """Rows not planned again under the gate's current rule (G4), named, with why (fourth review; from the results files and
    results/diagnostics/rejudge_current_rule.json)."""
    carried, ident = {}, {}
    for st in ALL_SETS:
        g = D[st].get("gate") or {}
        for k in g.get("carried") or []:
            if k in ROWS:
                carried.setdefault(k, []).append(st)
        for k in g.get("identical_under_g4") or []:
            if k in ROWS:
                ident.setdefault(k, []).append(st)
    if not carried and not ident:
        return f" Every row is under the gate's current rule ({_gate.RULE})."
    out = ""
    if carried:
        G4F = "results/diagnostics/rejudge_current_rule.json"
        # only the stored trajectories of the run each carried row rests on: R12's kept tenth for a row carried from G3, R10's kept
        # tenth and R9's for a row carried from R10 (R9's and R10's spline-timed files are clamped cubics no current row rests on)
        src_of = lambda k, st: {"R12 kept tenth"} if (P[st][k].get("gate_rule") or "").startswith("carried: G3") else {"R10 kept tenth", "R9"}
        G = [x for x in json.load(open(G4F))["rows"] if x["entry"] in carried and x["set"] in carried[x["entry"]]
             and x["source"] in src_of(x["entry"], x["set"])] if os.path.exists(G4F) else []
        n = sum(x["files"] for x in G); ch = sum(x["pass_to_fail"] + x["fail_to_pass"] for x in G)
        src = sorted({x["source"] for x in G})
        out += (" Rows carried on the Panda set from an earlier run (most of their trajectories were deleted after measuring, so most runs "
                "cannot be judged again): " + "; ".join(ABOUT[k]['name'] for k in carried)
                + f". G4 applied to every stored trajectory of the run each of these rows rests on ({n:,}: R12's kept tenth for the rows carried "
                f"from G3, R10's kept tenth and R9's for the others) changes {ch} verdict{'s' if ch != 1 else ''}; R9's and R10's clamped-cubic "
                f"trajectories of the spline-timed entries, which no row rests on, do change ([docs/record/runs.md](../record/runs.md), G4 re-judge).")
    if ident:
        old = {}                                            # rows on a UR set whose records are R10's, carried under G3 before G4
        for k, sts in ident.items():
            for st in sts:
                if (P[st][k].get("gate_rule") or "").startswith("carried"):
                    old.setdefault(k, []).append(TITLE[st])
        out += (" On the UR5 and UR5e sets the rows not planned again are judged identically by G4: there G4 differs from G3 only for a "
                "run of a knot-timed entry that failed on joint limits, and the entries with such runs were planned again. They are G3 "
                "records" + (", except " + "; ".join(f"on {st}: " + ", ".join(ABOUT[k]['name'] for k, v in old.items() if st in v)
                                                    for st in dict.fromkeys(x for v in old.values() for x in v))
                             + ", whose records are R10's, carried under G3 (G3 re-judge: no verdict changed)" if old else "") + ".")
    return out


def quality_table():
    """The pooled values the quality figure draws (DRAWN, filled by rowfig while drawing it), one row per entry in the
    figure's row order: the Solved dot, the Solved tick (as returned) and the planning-time dot."""
    pct = lambda x: "–" if x is None else f"{x:.1f}"
    sig3 = lambda x: f"{x:.{max(0, 2 - int(np.floor(np.log10(x))))}f}"          # three significant figures: 26.0, 113, 1.02
    t3 = lambda s: "–" if s is None else (f"{sig3(s * 1e3)} ms" if s < 1 else f"{sig3(s)} s")
    Q = DRAWN["fig_quality"]; S, T = Q["Solved"], Q["Planning time"]
    lines = ["| Entry | Solved % (after the gate's slow-down) | Solved % as returned | Median planning time |", "|---|---|---|---|"]
    for k, (c, r1) in S.items():
        lines.append(f"| {ABOUT[k]['name'].replace('*', chr(92) + '*')} | {pct(c and c['m'])} | {pct(r1)} | {t3((T[k][0] or {}).get('m'))} |")
    return "### Pooled values (four sets with obstacles)\n\n" + "\n".join(lines)


def gallery():
    c = entries.counts(); S = sample_phrase(); SP = sample_phrase(POOLED); few = sorted({f for _, f in FEW})
    TQS = "Not computed"
    if TQ:                                                  # the torque track rests on the stored trajectories of the earlier run
        TQS = ("Computed on stored trajectories: every solved run of the latest run that planned the entry on the set (R13 under the gate's current "
               "rule, G4, or R12 under G3), computed before that run deleted its trajectories; for the Panda and UR5 entries planned in neither, the "
               "earlier run's stored trajectories (R9; 1 or 2 runs per problem) judged again under G4. R12's rows on the UR robots are G3 records that "
               "G4 judges identically there; R12's Panda rows of CHOMP, TrajOpt (both settings) and PyRoki are carried, G4 changing none of their "
               "stored verdicts ([docs/record/runs.md](../record/runs.md), T8 and the G4 re-judge)")
    drop = lambda f: (" Left out because a record of theirs is not under the gate's current rule: " + ", ".join(ABOUT[k]["name"] for k in DROPPED[f]) + ".") if DROPPED.get(f) else ""
    if CY:
        per = ", ".join(f"{len({r['cycle'] for p in s['planners'].values() for r in p.get('records', [])})} {TITLE.get(st, st)}" for st, s in CY["sets"].items())
        nb = len(BLOCKED); bl = ", ".join(f"{sum(1 for b in BLOCKED if b[0] == st)} of {TITLE.get(st, st)}" for st in CY["sets"] if any(b[0] == st for b in BLOCKED))
        cyctext = (f"{len(ALLCYC)} cycles ({per}) of five legs built from existing queries of the problem sets (the track's own pre-registered problem set; "
               f"runs and rules in [docs/record/runs.md](../record/runs.md), T7). {nb} of them ({bl}) have a leg whose start or goal collides on the current model, so no entry "
               f"can complete them: they are left out of the share completed, which is over the other {len(ALLCYC) - nb}.") if nb else f"{len(ALLCYC)} cycles ({per})."
        nm = len(NOMOTION)
        NMFAIL = {k: n for k in ROWS if (n := sum(1 for st, s in CY["sets"].items() for r in (s["planners"].get(k) or {}).get("records", [])
                                                 if (st, r["query"]) in NOMOTION and _cycle.no_motion_failed(r["passes"][0])))}
        cyctext += ((" The Panda's cycles were planned again under the gate's current rule (G4, run T8); the UR5e's are G3 records that G4 judges "
                     "identically there (a UR robot, no joint-limit failure), except CHOMP deterministic on the rail, planned again.")
                    + (f" {nm} legs (each Panda cycle's approach) start exactly where they end; they are not motions, and an entry that answers them "
                       "with a single sample would fail the gate's minimum length, so a leg the entry answered (returned a trajectory) counts as passed, "
                       "at no time, while a leg the planner failed with its own error stays failed and its cycle is not completed"
                       + (" (legs failed so: " + "; ".join(f"{ABOUT[k]['name']} {n}" for k, n in sorted(NMFAIL.items(), key=lambda x: -x[1])) + ")" if NMFAIL else "")
                       + " ([docs/record/runs.md](../record/runs.md), T8 amendment 1, revised after the fifth review)." if nm else ""))
    else:
        cyctext = "No cycle results."
    SECARRIED = ""
    if SE:                                  # which entries' "closest approach with no error" rests on carried main-benchmark records (fifth review, D)
        src = lambda g: "R10" if g.startswith("carried: R10") else "G3" if g.startswith("carried: G3") else "decision 2 (positions only)" if g.startswith("carried: positions only") else g
        by = {}
        for st, s in SE["sets"].items():
            for k in ROWS:
                for g in {r["gate_rule"] for r in (s["planners"].get(k) or {}).get("no_error", []) if r["gate_rule"].startswith("carried")}:
                    by.setdefault(src(g), {}).setdefault(k, set()).add(TITLE.get(st, st).split(",")[0])
        if by:
            SECARRIED = ": " + "; ".join(f"{w} records of " + ", ".join(f"{ABOUT[k]['name']} ({' and '.join(sorted(v))})" for k, v in ks.items())
                                         for w, ks in by.items())
    t = f"""# Figures

Drawn by `scripts/figures/figs.py` and `scripts/figures/fig_system.py` from `results/*.json`; names and counts come from `benchmark/planners.yaml`. Do not edit this file: it is written by `scripts/figures/figs.py`.

**What the results figures rest on:** {S}. Each figure draws {len(ROWS)} of the {c['planner_entries']} planner entries; the other {c['planner_entries'] - len(ROWS)} (a second setting or build of an entry that is drawn) and the {c['baselines']} baselines are in [docs/results/index.md](../results/index.md).

**How to read a row figure.**
- One row per planner, one column per measure, one colour per family: blue for VAMP's samplers, green for OMPL's, orange for the optimisers.
- The dot is the median over that planner's own solved runs and the bar is the middle half of them. In a column that is a share (a percentage), the bar is the 95% interval of the share.
- "Solved" means the trajectory passed the 1 kHz gate within 30 s, with a penetration of at most {TOL_MM:g} mm accepted (the stated tolerance, the same for every planner; the zero-tolerance counts are in the tables).
- A bar or dot that would leave the axis is cut there and marked with a small arrowhead.
- **The black ring** marks the best entry of a column only where (1) its 95% interval and the runner-up's do not overlap, (2) the two values differ by at least the column's minimum meaningful difference (listed at the end of this page), and (3) both entries solve at least half their runs. Otherwise there is no ring. Intervals: for a share, the wider of the Wilson interval on runs and a bootstrap over problems; for a median, a bootstrap over problems. Time is ringed only on the planner's own planning time, never on a time that includes the harness's. A column whose values have no interval, or that has no stated difference, never has a ring. In the spread columns, an entry whose repeats returned the same path every time (SAME_PATH_LIST, read from the results) is never ringed, and neither is an entry that ran to its iteration or time cap in more than half its runs (FIXED_LIST, read from the results: [docs/method/planners.md](../method/planners.md)) for its time spread.
- **STOMP\\*** is the ros-industrial STOMP library's optimiser with the task (noise, cost, filter) of MoveIt's stomp_moveit re-implemented here, because stomp_moveit does not exist for this ROS version ([docs/method/planners.md](../method/planners.md)).
- OMPL's times include a Python call per collision check and are upper bounds for OMPL: OMPL_SENTENCE ([docs/method/planners.md](../method/planners.md)).

## How the benchmark works
![Block diagram: problem, planners, one gate, measures](fig_system.png)

## Quality
{SP}.{free_note()} Solved share with its 95% interval (the small tick is the share as returned, before the gate's uniform slow-down, where it differs), the planner's own planning time, the time to a 1 kHz trajectory (planning plus the harness's time-parameterisation), path length, closest approach to an obstacle, and the seconds of motion of the trajectory that passed the gate, as executed: timed by the planner where it times its own trajectory (cuRobo, PyRoki), otherwise by the harness, whose time law stops at every waypoint of the sampling planners' paths and puts its spline (a quintic that starts and ends at rest) through the optimisers' positions and through PyRoki's and cuRobo v0.7's timed knots ([docs/method/measures.md](../method/measures.md)); this column has no ring, because who timed it differs. OMPL's planning times include a Python call per collision check: OMPL_SENTENCE ([measured in docs/method/planners.md](../method/planners.md#ompl-cpu-through-its-python-bindings)).{carried_caption()}{why_zero(ROWS, lambda k: recs(k), lambda r: None if r.get("solved_r2") else (r.get("why") or "not solved"), "fig_quality")}

QUALITY_TABLE

![Solved, planning time, time to trajectory, path length, closest approach and trajectory duration for {len(ROWS)} planner entries](fig_quality.png)

## Cost and repeatability
{SP}; pooled over the four sets with obstacles, as the quality figure. Spread cells are empty for entries with fewer than five runs per problem. Build and warm-up is what a planner costs once per start, before its first plan.
![Time spread, path spread, strict re-check failures, build and warm-up time, peak memory and energy per plan](fig_cost.png)

## Which scene families each planner solves
{S}. The scene families are in the same order for both MotionBenchMaker robots. `ur5e_rail_free` (mounting plane only) is last, after the dashed line, and is not pooled with the others anywhere. Hollow dots are columns with fewer than five problems ({', '.join(f'`{x}`' for x in few) or 'none'}).
![Planner by scene family grid](fig_scenes.png)

## Solved within time
{S}. One panel per problem set, `ur5e_rail_free` (mounting plane only) last, (e); nothing is pooled. One labelled line per family and problem set: the family's entry that solves most there; the band is the range of the family's other entries. This is where the entries' different budgets show: the dotted lines are the time budgets in use (1 s for OMPL RRT\\*, at most 1 s for BIT\\*, 10 s per attempt for CHOMP and STOMP; every entry stops at 30 s, the right edge), and the entries with an iteration cap instead are listed in [docs/method/planners.md](../method/planners.md).
![Share of runs solved within a given time, per problem set](fig_time.png)

## What cuRobo's 1 ms positions imply, by output and by window
RECHECK_SENTENCE
![Peak acceleration implied by the 1 ms positions as returned against the differencing window, for cuRobo v0.7's three outputs and cuRobo V2](fig_recheck.png)

## Track: payload and torque feasibility
Share of each planner's solved runs whose joint torques stay within the manufacturer's limits with 0, 1, 3 and 5 kg at the tool, by inverse dynamics on stored trajectories; inertias and limits are from description files, not identified on a robot. The timing scored is the trajectory as it passed the gate: the harness's time law for VAMP, OMPL, CHOMP, STOMP and TrajOpt (a stop at every waypoint, or a quintic spline through their positions), and for PyRoki and cuRobo v0.7 the harness's spline through their own timed knots; cuRobo V2 is scored on its own timing. Velocity and acceleration are the positions differenced at the gate's step, for every row. So these shares say as much about the time law as about the planner, and the figure has no ring. {TQS}.{drop("fig_torque")}
![Share of solved runs within torque limits at four payloads, and peak torque over limit at 5 kg](fig_torque.png)

## Track: Cartesian tool paths
Lines, arcs and blended sequences at a commanded tool speed: how often each entry holds path and speed, how far its plan leaves the path, how much it rounds corners, how far its speed is off, and whether it refuses paths that cannot be held; entries marked † take no tool speed and are scored on the path only (cuRobo v0.7, the patched build the track registered, also takes only lines at a fixed orientation); 42 tool paths of the track's own pre-registered set (run T2), one run each; all values are properties of the plan, not measured robot accuracy. Judged again under the gate's current rule ({((CT or {}).get('gate') or {}).get('rule') or _gate.RULE}; run T8, no planning): a plan that starts or stops with more than a quarter of the UR5e's acceleration limit fails, whatever its path.{why_zero(list(CT["entries"]) if CT else [], lambda k: [r for r in CT["entries"][k]["records"] if r.get("expect") == "feasible" and r.get("outcome") != "not supported"], lambda r: None if r.get("outcome") == "held" else (", ".join(r.get("violations") or []) or r.get("outcome")), "fig_cartesian", name=lambda k: SHORT.get(k, k)) if CT else ""}
![Path and speed held, path deviation, corner round-off, speed error and honest refusal for five Cartesian entries](fig_cartesian.png)

The controller-in-the-loop track (run T3) is preliminary and has no figure; its tables, and the reasons, are in [docs/results/index.md](../results/index.md).

## Track: whole pick-and-place cycles
{cyctext} Every leg is planned twice in fresh processes and judged at zero tolerance: cycles completed, planning plus motion time, the planning share of it, planning time from the median to the 99th percentile, and how often two runs of the same input give the same trajectory bit for bit.{drop("fig_cycle")}{why_zero(ROWS, lambda k: [r["passes"][0] for st, s_ in CY["sets"].items() for r in (s_["planners"].get(k) or {}).get("records", []) if (st, r["cycle"]) not in BLOCKED and (st, r["query"]) not in NOMOTION], lambda p: None if p.get("solved") else (p.get("why") or "not solved"), "fig_cycle",
    is_zero=lambda k: not cyc(k)[1]) if CY else ""}
![Cycles completed, cycle time, planning share, planning time to the 99th percentile and determinism](fig_cycle.png)

## Track: scene-error sweep
35 queries of the earlier run's problem sets (the track's own pre-registered set, run T5). The Panda rows, and on the UR5 the rows of the straight line, VAMP, OMPL, cuRobo V2 and the knot-timed optimisers that had runs fail on joint limits (CHOMP deterministic, STOMP, TrajOpt example settings, PyRoki, cuRobo v0.7 and its patched build), were planned again under the gate's current rule (G4, run T8); the other UR5 and the UR5e rows are G3 records that G4 judges identically there (a UR robot, no joint-limit failure), each planned against a scene whose obstacles are shifted by 2, 5, 10 or 20 mm and checked against the true scene (one run per problem and error size, zero tolerance): the share of its solved runs that collide, beside its closest approach to an obstacle when there is no error. That last column is not planned in this track: it is each entry's own runs on the same queries in the main benchmark, and where an entry's main records are carried from earlier runs, so is the column{SECARRIED} (labelled `carried: …` in `results/tracks/scene_error.json`); it is a geometric measure, and the gate's current rule changes no verdict of those entries' stored trajectories.{drop("fig_scene_error")}
![Share of solved runs that collide with the true scene at four error sizes, and closest approach without error](fig_scene_error.png)
"""
    sent = _tables.recheck_sentence(D) + " Every set, at its own limits, under the gate's current rule; runs and rules in [docs/record/runs.md](../record/runs.md). Up to v0.6 this figure was drawn from run D3 (the replaced UR5e model and 12 rad/s²); D3's own table stays in [docs/results/index.md](../results/index.md)."
    D4F = "results/diagnostics/ompl_overhead.json"; ompl = "the factor was not measured"
    if os.path.exists(D4F):
        from planner_bench import tables
        ompl = tables.d4_sentence(json.load(open(D4F)), short=True)
    names = lambda ks: ", ".join(ABOUT[k]["name"] for k in ks) or "none"
    figs = {}
    for f, c, m, b in RINGS:
        figs.setdefault(f, []).append(f"  - {c}: {m}" + (f"; ringed: {ABOUT[b]['name'] if b in ABOUT else b}" if b else ""))
    rings = "\n\n## Minimum meaningful difference, per figure and column\n\nTwo values closer than this are not called different, whatever their intervals. Each line also names the entry ringed, if any.\n\n" + "\n".join(
        f"- `{f}`\n" + "\n".join(v) for f, v in figs.items()) + "\n"
    Path("docs/figs/README.md").write_text(plain(t.replace("RECHECK_SENTENCE", sent).replace("OMPL_SENTENCE", ompl).replace("QUALITY_TABLE", quality_table()).replace("SAME_PATH_LIST", names(SAME_PATH)).replace("FIXED_LIST", names([k for k in ROWS if (EFFORT.get(k) or {}).get("mostly_at_cap")])) + rings))


gallery()
print("done")
