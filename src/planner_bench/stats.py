"""Intervals for the tables and figures: how sure a share or a median is, given how many problems it rests on.

  wilson(k, n)                 95% Wilson score interval of a share k/n, in the same units as k/n
  cluster_bootstrap(groups)    95% percentile interval of the median (or mean) of the pooled values when whole
                               problems are resampled

Runs of one problem are not independent trials: a planner that fails a problem on one seed usually fails it on the
others, and a planner that ignores the seed returns the same trajectory every time. A Wilson interval on runs is then
too narrow. So every interval that decides something (the bar drawn on a share, the ring around a best value) is the
problem-resampled one, or the wider of the two for a share: share_interval().
"""
from __future__ import annotations

import numpy as np

Z95 = 1.959963984540054
N_BOOT = 2000
SEED = 20261124


def wilson(k, n, z=Z95):
    """(lo, hi) of the Wilson score interval for k successes in n trials; (None, None) for n = 0."""
    if not n:
        return None, None
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return float(max(0.0, c - h)), float(min(1.0, c + h))


def cluster_bootstrap(groups, stat="median", n_boot=N_BOOT, seed=SEED):
    """groups: one list of values per problem (empty lists allowed: a problem with no solved run). Problems are drawn
    with replacement, their values pooled, and the median (or mean) taken; (lo, hi) are the 2.5th and 97.5th
    percentiles over n_boot draws. None if no problem has a value. A draw with no value at all is skipped.

    Done without a loop: a draw is how many times each problem was picked (a multinomial count), and the pooled
    median is the weighted median of all values with their problem's count as weight."""
    groups = [np.asarray(g, float).ravel() for g in groups]
    lens = np.array([len(g) for g in groups])
    if not lens.sum():
        return None
    vals = np.concatenate(groups); gid = np.repeat(np.arange(len(groups)), lens)
    rng = np.random.default_rng(seed); n = len(groups)
    counts = rng.multinomial(n, np.full(n, 1.0 / n), size=n_boot)         # (n_boot, problems)
    if stat == "mean":
        den = counts @ lens; ok = den > 0
        est = (counts @ np.array([g.sum() for g in groups]))[ok] / den[ok]
    elif stat == "median":
        order = np.argsort(vals, kind="stable"); v = vals[order]
        cw = np.cumsum(counts[:, gid[order]], axis=1); tot = cw[:, -1]; ok = tot > 0
        lo = (cw >= ((tot + 1) // 2)[:, None]).argmax(axis=1)             # the two middle order statistics of the pooled
        hi = (cw >= (tot // 2 + 1)[:, None]).argmax(axis=1)               # sample (the same one when its size is odd)
        est = (0.5 * (v[lo] + v[hi]))[ok]
    else:
        raise ValueError(stat)
    return float(np.percentile(est, 2.5)), float(np.percentile(est, 97.5))


def share_interval(solved_by_problem, n_boot=N_BOOT, seed=SEED):
    """solved_by_problem: one list of 0/1 outcomes per problem (its repeats). Returns {"share", "k", "n", "problems",
    "wilson": (lo, hi) on runs, "bootstrap": (lo, hi) over problems, "interval": the wider of the two}."""
    g = [np.asarray(x, float) for x in solved_by_problem if len(x)]
    k = int(sum(x.sum() for x in g)); n = int(sum(len(x) for x in g))
    if not n:
        return {"share": None, "k": 0, "n": 0, "problems": 0, "wilson": None, "bootstrap": None, "interval": None}
    w = wilson(k, n); b = cluster_bootstrap(g, "mean", n_boot, seed)
    return {"share": k / n, "k": k, "n": n, "problems": len(g), "wilson": w, "bootstrap": b,
            "interval": (min(w[0], b[0]), max(w[1], b[1]))}


def separated(a, b):
    """True if two (lo, hi) intervals do not overlap."""
    return a is not None and b is not None and (a[1] < b[0] or b[1] < a[0])
