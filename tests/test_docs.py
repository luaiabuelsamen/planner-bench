"""The README stays short, it shows every figure, and the tables in docs/ are the ones generated from the results files."""
from pathlib import Path

import pytest

from planner_bench import tables
from planner_bench.glossary import plain

ROOT = Path(__file__).resolve().parents[1]


def test_readme_is_under_80_lines():
    assert len((ROOT / "README.md").read_text().splitlines()) < 80


def test_readme_shows_every_figure_and_no_table():
    s = (ROOT / "README.md").read_text()
    assert tables.START not in s and "\n|---" not in s, "the README carries figures; the tables live in docs/results/index.md"
    for png in sorted((ROOT / "docs" / "figs").glob("*.png")):
        assert f"docs/figs/{png.name}" in s, png.name


def results_text():
    """docs/results/ as one text, its pages in the order the index lists them."""
    d = ROOT / "docs" / "results"
    return "\n".join((d / f).read_text() for f in ["index.md", *(f for f, _, _ in tables.PAGES)] if (d / f).exists())


def test_readme_sample_phrases_are_the_ones_each_figure_uses():
    """The quality and cost figures pool the sets with obstacles; their README captions give that sample, not the whole one."""
    results = tables.load_results(ROOT / "results")
    if not tables.main_sets(results):
        pytest.skip("no results files")
    s = (ROOT / "README.md").read_text()
    pooled = {k: v for k, v in results.items() if k not in tables.UNPOOLED}
    for marker, phrase, n in (("sample-pooled", tables.sample_phrase(pooled), 2), ("sample", tables.sample_phrase(results), 2)):
        found = s.split(f"<!-- {marker}:start -->")[1:]
        assert len(found) == n and all(f.split(f"<!-- {marker}:end -->")[0] == plain(phrase) for f in found), marker


def test_results_doc_is_generated_from_the_results_files():
    results = tables.load_results(ROOT / "results")
    if not results:
        pytest.skip("no results files")
    pages = tables.results_pages(results)
    for f, s in pages.items():
        assert (ROOT / "docs" / "results" / f).read_text() == s, f"{f}: run `planner-bench report`"


def test_every_readme_link_exists():
    import re
    s = (ROOT / "README.md").read_text()
    for target in re.findall(r"\]\(([^)#]+)\)", s):
        if not target.startswith("http"):
            assert (ROOT / target).exists(), target


def test_every_figure_is_described_in_the_figure_index():
    s = (ROOT / "docs" / "figs" / "README.md").read_text()
    for png in sorted((ROOT / "docs" / "figs").glob("*.png")):
        assert f"]({png.name})" in s, png.name


def test_every_track_with_results_has_a_table_a_figure_and_a_plan():
    from planner_bench import tracks
    doc = results_text(); runs = (ROOT / "docs" / "record" / "runs.md").read_text()
    for name in tracks.load(ROOT / "results"):
        assert f"results/tracks/{name}.json" in runs, f"{name}: no plan in docs/record/runs.md"
        if name in tracks.PRELIMINARY:
            continue                                   # tested below: a section that says why it is preliminary, and no figure
        assert "## Track: " in doc and (ROOT / "docs" / "figs" / f"fig_{name}.png").exists(), name


def test_a_preliminary_track_says_so_and_why_and_has_no_figure():
    from planner_bench import tracks
    doc = results_text(); readme = (ROOT / "README.md").read_text()
    gallery = (ROOT / "docs" / "figs" / "README.md").read_text()
    for name, why in tracks.PRELIMINARY.items():
        if name not in tracks.load(ROOT / "results"):
            continue
        sec = doc[doc.index("## Track: "):]
        assert "(preliminary)" in sec and all(plain(w) in doc for w in why), name     # the pages say run codes in words
        assert f"fig_{name}" not in readme and f"fig_{name}" not in gallery, name
        assert not (ROOT / "docs" / "figs" / f"fig_{name}.png").exists(), name
