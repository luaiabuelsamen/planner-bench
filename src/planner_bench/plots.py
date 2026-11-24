"""Every figure of the benchmark, drawn from results/<set>.json by one command:  planner-bench report

  success_vs_budget.png   share of runs solved within a time budget
  tradeoff.png            speed against quality: time to trajectory vs path length, one labelled point per planner
  grid.png                planner by scene: share of runs solved
  distributions.png       path length / best known, closest approach to an obstacle, jerk under the common time law
  board_cost.png          warm-up, memory and energy per plan
  cost_vs_time.png        the improving planners: path cost against planning time

Identity never rests on colour alone. A planner's colour is its family's (VAMP, OMPL, ...); within a family each
planner has its own marker and line style, fixed in STYLE and the same in every figure; and every mark is also named
on an axis or by a label next to it. So the figures read the same in greyscale (checked by rendering them through a
luminance conversion: results/figures/greyscale/).
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from .report import measures
from .tables import SET_TITLES

# Family hues: the validated categorical palette already used by report.py (blue, orange, violet, green, magenta),
# grey for the baselines that do not plan around obstacles.
FAMILY = {"VAMP": "#2a78d6", "OMPL": "#008300", "cuRobo": "#6250d6", "PyRoki": "#eb6834", "CHOMP": "#c2407b", "baseline": "#6b6b6b"}
# planner entry -> (family, marker, line style)
STYLE = {
    "straight-line": ("baseline", "x", "-"), "ptp": ("baseline", "+", "--"), "lin": ("baseline", "1", ":"),
    "vamp": ("VAMP", "o", "-"), "vamp-prm": ("VAMP", "s", "--"), "vamp-fcit": ("VAMP", "^", ":"),
    "vamp-aorrtc": ("VAMP", "D", "-."), "vamp-grrtstar": ("VAMP", "v", (0, (5, 1, 1, 1, 1, 1))),
    "ompl-rrtconnect": ("OMPL", "o", "-"), "ompl-rrtconnect-fine": ("OMPL", "D", (0, (3, 1, 1, 1))), "ompl-prm": ("OMPL", "s", "--"), "ompl-kpiece": ("OMPL", "P", (0, (1, 1))),
    "ompl-rrtstar": ("OMPL", "v", "-."), "ompl-bitstar": ("OMPL", "^", ":"),
    "curobo": ("cuRobo", "o", "-"), "curobo-patched": ("cuRobo", "s", "--"), "curobo-v2": ("cuRobo", "^", ":"),
    "pyroki": ("PyRoki", "o", "-"), "chomp": ("CHOMP", "o", "-"), "chomp-det": ("CHOMP", "s", "--"),
}
FAMILY_ORDER = ["baseline", "VAMP", "OMPL", "CHOMP", "PyRoki", "cuRobo"]
INK, MUTED, GRID = "#1a1a1a", "#666666", "#dddddd"
EXTRA_MARKERS = ["*", "h", "X", "d", "<", ">"]


def style(name):
    fam, marker, ls = STYLE.get(name, ("baseline", EXTRA_MARKERS[sum(map(ord, name)) % len(EXTRA_MARKERS)], "-"))
    return {"family": fam, "color": FAMILY[fam], "marker": marker, "ls": ls}


def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 8.5, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED, "ytick.color": MUTED,
                         "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 9.5, "axes.titleweight": "bold",
                         "figure.dpi": 150, "savefig.bbox": "tight", "legend.frameon": False})
    return plt


def _rows(results):
    return {st: [r for r in measures(res) if not r["error"]] for st, res in results.items()}


def _ordered(rows):
    key = lambda r: (FAMILY_ORDER.index(style(r["planner"])["family"]), list(STYLE).index(r["planner"]) if r["planner"] in STYLE else 99)
    return sorted(rows, key=key)


def _title(st):
    return SET_TITLES.get(st, st)


def success_vs_budget(results, path):
    """Small multiples: one panel per planner family and problem set, so no panel holds more than five lines."""
    plt = _plt(); rows = _rows(results)
    fams = [f for f in FAMILY_ORDER if any(style(r["planner"])["family"] == f for rs in rows.values() for r in rs)]
    fig, axes = plt.subplots(len(rows), len(fams), figsize=(2.75 * len(fams), 2.4 * len(rows) + 1.3), sharex=True, sharey=True, squeeze=False)
    handles = {}
    for i, (st, rs) in enumerate(rows.items()):
        for j, fam in enumerate(fams):
            ax = axes[i, j]
            for r in _ordered(rs):
                s = style(r["planner"])
                if s["family"] != fam:
                    continue
                b = [x["budget_s"] for x in r["success_vs_budget"]]; y = [100 * x["solved_share"] for x in r["success_vs_budget"]]
                h, = ax.plot(b, y, color=s["color"], ls=s["ls"], marker=s["marker"], ms=5, lw=1.6, mfc="white", mew=1.3, label=r["label"], clip_on=False)
                handles.setdefault(fam, {}).setdefault(r["label"], h)
            ax.set_xscale("log"); ax.set_ylim(0, 100); ax.grid(color=GRID, lw=0.6); ax.set_axisbelow(True)
            if i == 0:
                ax.set_title(fam)
            if j == 0:
                ax.set_ylabel(f"{_title(st)}\nruns solved (%)")
            if i == len(rows) - 1:
                ax.set_xlabel("time budget (s)")
    fig.suptitle("Share of runs with an executable trajectory ready within a time budget", fontsize=10.5, fontweight="bold", y=1.0)
    fig.tight_layout(rect=(0, 0.2, 1, 1))
    for j, fam in enumerate(fams):                           # one legend per family, under its column, clear of the lines
        hs = handles.get(fam, {})
        axes[-1, j].legend(hs.values(), hs.keys(), fontsize=6.8, loc="upper left", bbox_to_anchor=(-0.05, -0.3), handlelength=3.4, borderaxespad=0)
    fig.savefig(path); plt.close(fig)


def _label_column(ax, pts):
    """One label per point in a column right of the axes, in the points' vertical order, each joined to its point by
    a thin line. Sorting by height keeps the lines from crossing much; nothing is identified by colour alone."""
    tr = ax.transData; inv = ax.transAxes.inverted()
    items = sorted(((inv.transform(tr.transform((x, y)))[1], x, y, lab) for x, y, lab in pts), key=lambda a: a[0])
    n = len(items)
    for k, (_, x, y, lab) in enumerate(items):
        ty = (k + 0.5) / n
        ax.annotate(lab, (x, y), xytext=(1.03, ty), textcoords="axes fraction", fontsize=7.2, color=INK, ha="left", va="center",
                    arrowprops=dict(arrowstyle="-", color="#b5b5b5", lw=0.45, shrinkA=1, shrinkB=6), annotation_clip=False)


def tradeoff(results, path):
    """Speed against quality. x: median time to an executable trajectory. y: median path length over the best known
    for the query. Marker area: share of runs solved (also printed). Planners that solved nothing are listed."""
    plt = _plt(); rows = _rows(results)
    fig, axes = plt.subplots(1, len(rows), figsize=(7.6 * len(rows), 5.4), squeeze=False)
    for ax, (st, rs) in zip(axes[0], rows.items()):
        pts, none = [], []
        for r in _ordered(rs):
            s = style(r["planner"])
            if not r["solved"]:
                none.append(r["label"]); continue
            ax.scatter(r["t_ready_s"], r["length_ratio_best"], s=30 + 150 * r["success"], marker=s["marker"], color=s["color"],
                       facecolors=s["color"] if s["marker"] in "x+1" else "white", linewidths=1.8, zorder=3)
            pts.append((r["t_ready_s"], r["length_ratio_best"], f"{r['label']}  {r['solved']}/{r['runs']}"))
        ax.set_xscale("log"); ax.grid(color=GRID, lw=0.6, which="major"); ax.set_axisbelow(True)
        lo, hi = ax.get_ylim(); ax.set_ylim(min(lo, 0.97), hi + 0.12 * (hi - lo))
        x0, x1 = ax.get_xlim(); ax.set_xlim(x0 / 2, x1 * 2)
        _label_column(ax, pts)
        ax.axhline(1.0, color=MUTED, lw=0.8, ls=":")
        ax.set_xlabel("median time to an executable trajectory (s, log)"); ax.set_ylabel("median path length ÷ best known for the query")
        ax.set_title(_title(st))
        if none:
            import textwrap
            ax.text(0.0, -0.17, textwrap.fill("Solved no run: " + ", ".join(none), 95), transform=ax.transAxes, ha="left", va="top", fontsize=7, color=MUTED)
        ax.text(0.01, 0.985, "better: left and down\nlabel: runs solved / runs (larger marker = more)", transform=ax.transAxes, fontsize=6.8, color=MUTED, va="top")
    fig.suptitle("Speed against path quality (runs that passed the 1 kHz gate)", fontsize=10.5, fontweight="bold")
    fig.tight_layout(w_pad=14); fig.subplots_adjust(right=0.86); fig.savefig(path); plt.close(fig)


def grid(results, path):
    """Planner by scene: share of runs solved, one sequential hue, each cell also carrying its count."""
    plt = _plt()
    from matplotlib.colors import LinearSegmentedColormap
    cmap = LinearSegmentedColormap.from_list("blues", ["#f3f6fb", "#2a78d6", "#0b2f66"])
    names = []
    for res in results.values():
        names += [n for n, p in res["planners"].items() if not p.get("error") and n not in names]
    names = sorted(names, key=lambda n: (FAMILY_ORDER.index(style(n)["family"]), list(STYLE).index(n) if n in STYLE else 99))
    widths = [len(res["scenes"]) for res in results.values()]
    fig, axes = plt.subplots(1, len(results), figsize=(1.25 * sum(widths) + 2.6, 0.33 * len(names) + 1.6), squeeze=False,
                             gridspec_kw={"width_ratios": widths})
    label = {}
    for ax, (st, res) in zip(axes[0], results.items()):
        scenes = list(res["scenes"]); M = np.full((len(names), len(scenes)), np.nan); txt = {}
        for i, n in enumerate(names):
            p = res["planners"].get(n)
            if not p or p.get("error"):
                continue
            label[n] = p.get("label") or n
            for j, s in enumerate(scenes):
                recs = [r for r in p["records"] if r["scene"] == s]
                if recs:
                    k = sum(r["solved_r2"] for r in recs); M[i, j] = k / len(recs); txt[i, j] = f"{k}/{len(recs)}"
        ax.imshow(M, cmap=cmap, vmin=0, vmax=1, aspect="auto")
        for (i, j), s in txt.items():
            ax.text(j, i, s, ha="center", va="center", fontsize=7.5, color="white" if M[i, j] > 0.55 else INK)
        for i in range(len(names)):
            for j in range(len(scenes)):
                if np.isnan(M[i, j]):
                    ax.text(j, i, "not run", ha="center", va="center", fontsize=6.5, color=MUTED)
        ax.set_xticks(range(len(scenes)), [f"{s.replace('_', ' ')}\n{res['scenes'][s]['obstacles']} obst." for s in scenes], fontsize=7)
        ax.set_xticks(np.arange(-0.5, len(scenes)), minor=True); ax.set_yticks(np.arange(-0.5, len(names)), minor=True)
        ax.grid(which="minor", color="white", lw=2); ax.tick_params(which="both", length=0)
        ax.set_title(_title(st)); ax.set_frame_on(False)
        if ax is axes[0][0]:
            ax.set_yticks(range(len(names)), [label.get(n, n) for n in names], fontsize=8, color=INK)
        else:
            ax.set_yticks([])
    fig.suptitle("Runs solved, planner by scene (gate-passing runs / runs)", fontsize=10.5, fontweight="bold")
    fig.tight_layout(); fig.savefig(path); plt.close(fig)


def distributions(results, path):
    """One row per planner, one dot per solved run, a tick at the median."""
    plt = _plt()
    cols = [("length_ratio_best", "path length ÷ best known", False, None), ("clearance_min_m", "closest approach to an obstacle (mm)", False, 1e3),
            ("jerk_dimensionless", "dimensionless jerk (log; 720 = straight line)", True, None)]
    n_pl = max(sum(1 for p in res["planners"].values() if not p.get("error")) for res in results.values())
    fig, axes = plt.subplots(len(results), len(cols), figsize=(4.3 * len(cols), (0.27 * n_pl + 0.9) * len(results)), squeeze=False)
    rng = np.random.default_rng(0)
    for i, (st, res) in enumerate(results.items()):
        names = [n for n, p in res["planners"].items() if not p.get("error")]
        names = sorted(names, key=lambda n: (FAMILY_ORDER.index(style(n)["family"]), list(STYLE).index(n) if n in STYLE else 99))[::-1]
        for j, (key, title, log, scale) in enumerate(cols):
            ax = axes[i, j]
            for y, n in enumerate(names):
                s = style(n)
                v = np.array([r["metrics"][key] for r in res["planners"][n]["records"] if r["solved_r2"] and r["metrics"].get(key) is not None], float)
                if scale:
                    v = v * scale
                if not len(v):
                    ax.text(0.02, y, "none solved", transform=ax.get_yaxis_transform(), fontsize=6.5, color=MUTED, va="center"); continue
                ax.scatter(v, y + rng.uniform(-0.22, 0.22, len(v)), s=11, marker=s["marker"], color=s["color"], alpha=0.75, linewidths=0.9,
                           facecolors=s["color"] if s["marker"] in "x+1" else "none")
                ax.plot([np.median(v)] * 2, [y - 0.36, y + 0.36], color=INK, lw=1.6)
            ax.set_yticks(range(len(names)), [res["planners"][n].get("label") or n for n in names] if j == 0 else [""] * len(names), color=INK)
            ax.set_ylim(-0.6, len(names) - 0.4); ax.grid(axis="x", color=GRID, lw=0.6); ax.set_axisbelow(True); ax.tick_params(axis="y", length=0)
            if log:
                ax.set_xscale("log")
            if key == "length_ratio_best":
                ax.axvline(1.0, color=MUTED, lw=0.8, ls=":")
            ax.set_xlabel(title)
            if j == 1:
                ax.set_title(_title(st))
    fig.suptitle("Path quality of the runs that passed the gate (one mark per run, black tick = median)", fontsize=10.5, fontweight="bold", y=1.0)
    fig.tight_layout(rect=(0, 0, 1, 0.985)); fig.savefig(path); plt.close(fig)


def board_cost(results, path):
    """Dot plot per planner: warm-up, memory and energy per plan. Filled circle: first problem set; open square: second.
    An energy reading that failed its reliability conditions is drawn as a small grey cross."""
    plt = _plt(); rows = _rows(results)
    names, label = [], {}
    for rs in rows.values():
        for r in _ordered(rs):
            if r["planner"] not in names:
                names.append(r["planner"])
            label[r["planner"]] = r["label"]
    names = sorted(names, key=lambda n: (FAMILY_ORDER.index(style(n)["family"]), list(STYLE).index(n) if n in STYLE else 99))[::-1]
    cols = [("warm", "build + first plan (s, log)"), ("peak_rss_mb", "peak process memory (MB, log)"), ("board_ram_rise_mb", "board RAM rise, incl. GPU (MB, log)"),
            ("energy_net_j", "energy per plan above idle (J, log)")]
    fig, axes = plt.subplots(1, len(cols), figsize=(3.5 * len(cols), 0.3 * len(names) + 1.7), squeeze=False, sharey=True)
    set_marks = [("o", True), ("s", False), ("^", False)]
    for j, (key, title) in enumerate(cols):
        ax = axes[0, j]
        for k, (st, rs) in enumerate(rows.items()):
            by = {r["planner"]: r for r in rs}
            for y, n in enumerate(names):
                r = by.get(n)
                if not r:
                    continue
                v = (r["build_s"] or 0) + (r["warmup_s"] or 0) if key == "warm" else r.get(key)
                if v is None or v <= 0:
                    continue
                s = style(n); m, filled = set_marks[k % 3]
                if key == "energy_net_j" and not r["energy_reliable"]:
                    ax.scatter(v, y + 0.16 * (1 - 2 * k), s=22, marker="x", color=MUTED, linewidths=1.0, zorder=3)
                else:
                    ax.scatter(v, y + 0.16 * (1 - 2 * k), s=34, marker=m, color=s["color"], facecolors=s["color"] if filled else "white", linewidths=1.4, zorder=3)
        ax.set_xscale("log"); ax.grid(axis="x", color=GRID, lw=0.6); ax.set_axisbelow(True); ax.set_xlabel(title); ax.tick_params(axis="y", length=0)
        ax.set_yticks(range(len(names)), [label[n] for n in names], color=INK); ax.set_ylim(-0.7, len(names) - 0.3)
        for y in range(len(names)):
            ax.axhline(y, color=GRID, lw=0.4, zorder=0)
    from matplotlib.lines import Line2D
    h = [Line2D([], [], marker=set_marks[k % 3][0], ls="", color=INK, mfc=INK if set_marks[k % 3][1] else "white", label=_title(st)) for k, st in enumerate(rows)]
    h.append(Line2D([], [], marker="x", ls="", color=MUTED, label="energy reading not reliable"))
    fig.legend(handles=h, loc="lower center", ncol=len(h), fontsize=8, bbox_to_anchor=(0.5, -0.02))
    fig.suptitle("Board cost on the Jetson Orin NX", fontsize=10.5, fontweight="bold")
    fig.tight_layout(rect=(0, 0.04, 1, 1)); fig.savefig(path); plt.close(fig)


def cost_vs_time(results, path):
    """Improving planners: median path cost over the best known length, against planning time."""
    plt = _plt(); rows = _rows(results)
    if not any(r.get("cost_vs_time") for rs in rows.values() for r in rs):
        return False
    fig, axes = plt.subplots(1, len(rows), figsize=(5.4 * len(rows), 3.9), squeeze=False, sharey=True)
    for ax, (st, rs) in zip(axes[0], rows.items()):
        for r in _ordered(rs):
            c = [x for x in (r.get("cost_vs_time") or []) if x["cost_ratio_median"] is not None and x["runs_with_solution"] >= x["runs"] / 2]
            if not c:
                continue
            s = style(r["planner"])
            ax.plot([x["t_s"] for x in c], [x["cost_ratio_median"] for x in c], color=s["color"], ls=s["ls"], marker=s["marker"], ms=5, lw=1.6,
                    mfc="white", mew=1.3, label=r["label"])
        ax.set_xscale("log"); ax.grid(color=GRID, lw=0.6); ax.set_axisbelow(True); ax.axhline(1.0, color=MUTED, lw=0.8, ls=":")
        ax.set_xlabel("planning time (s, log)"); ax.set_title(_title(st)); ax.legend(fontsize=7.5, handlelength=3.2)
    axes[0][0].set_ylabel("median raw path cost ÷ best known length\n(shown once half the runs have a solution)")
    fig.suptitle("Improving planners: cost against time (before simplification)", fontsize=10.5, fontweight="bold")
    fig.tight_layout(); fig.savefig(path); plt.close(fig)
    return True


def greyscale(src, dst):
    """The figure as a greyscale image (luminance), to check it still reads."""
    from PIL import Image
    Image.open(src).convert("L").save(dst)


def write_all(results, out="results/figures"):
    out = Path(out); (out / "greyscale").mkdir(parents=True, exist_ok=True)
    made = []
    for name, fn in (("success_vs_budget", success_vs_budget), ("tradeoff", tradeoff), ("grid", grid), ("distributions", distributions),
                     ("board_cost", board_cost), ("cost_vs_time", cost_vs_time)):
        p = out / f"{name}.png"
        if fn(results, p) is False:
            continue
        greyscale(p, out / "greyscale" / f"{name}.png"); made.append(str(p))
    return made
