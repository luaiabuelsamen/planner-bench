"""Known answers for the intervals behind the tables, the bars and the ring."""
import numpy as np

from planner_bench import stats


def test_wilson_matches_published_values():
    lo, hi = stats.wilson(81, 263)                           # Newcombe (1998), method 3: 0.2553 to 0.3662
    assert abs(lo - 0.2553) < 5e-4 and abs(hi - 0.3662) < 5e-4
    lo, hi = stats.wilson(0, 10)
    assert lo == 0.0 and abs(hi - 0.2775) < 5e-4             # 0/10: upper limit 0.2775
    assert abs(stats.wilson(10, 10)[1] - 1.0) < 1e-12 and stats.wilson(0, 0) == (None, None)


def test_bootstrap_over_problems_is_wider_than_wilson_when_repeats_agree():
    """230 problems, five identical repeats each: Wilson on 1,150 runs is too narrow by about the square root of five."""
    rng = np.random.default_rng(0); solved = rng.random(230) < 0.8
    s = stats.share_interval([[x] * 5 for x in solved])
    w, b = s["wilson"], s["bootstrap"]
    assert (b[1] - b[0]) > 1.8 * (w[1] - w[0])
    assert s["interval"] == (min(w[0], b[0]), max(w[1], b[1])) and s["n"] == 1150 and s["problems"] == 230
    one = stats.share_interval([[x] for x in solved])        # one run per problem: the two agree to within sampling
    assert abs((one["bootstrap"][1] - one["bootstrap"][0]) - (one["wilson"][1] - one["wilson"][0])) < 0.02


def test_cluster_bootstrap_of_a_median_covers_it_and_skips_unsolved_problems():
    rng = np.random.default_rng(1); groups = [list(rng.normal(10, 1, 5)) for _ in range(100)] + [[] for _ in range(20)]
    lo, hi = stats.cluster_bootstrap(groups)
    assert lo < 10 < hi and hi - lo < 0.6
    assert stats.cluster_bootstrap([[], []]) is None
    assert stats.cluster_bootstrap(groups) == stats.cluster_bootstrap(groups), "same seed, same interval"


def test_cluster_bootstrap_equals_the_plain_loop():
    """The vectorised weighted median is the median of the pooled resample, draw for draw."""
    rng = np.random.default_rng(2); groups = [list(rng.random(rng.integers(0, 6))) for _ in range(40)]
    n = len(groups); draw = np.random.default_rng(stats.SEED).multinomial(n, np.full(n, 1.0 / n), size=200)
    for stat, f in (("median", np.median), ("mean", np.mean)):
        slow = [f(np.concatenate([np.tile(groups[i], c) for i, c in enumerate(row)])) for row in draw]
        want = (np.percentile(slow, 2.5), np.percentile(slow, 97.5))
        got = stats.cluster_bootstrap(groups, stat, n_boot=200)
        assert np.allclose(got, want), (stat, got, want)


def test_separated():
    assert stats.separated((0.1, 0.2), (0.21, 0.3)) and not stats.separated((0.1, 0.2), (0.2, 0.3))
    assert not stats.separated(None, (0, 1))
