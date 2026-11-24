"""The README stays short, it shows every figure, and the tables in docs/ are the ones generated from the results files."""
from pathlib import Path

import pytest

from planner_bench import tables

ROOT = Path(__file__).resolve().parents[1]


def test_readme_is_under_80_lines():
    assert len((ROOT / "README.md").read_text().splitlines()) < 80


def test_readme_shows_every_figure_and_no_table():
    s = (ROOT / "README.md").read_text()
    assert tables.START not in s and "\n|---" not in s, "the README carries figures; the tables live in docs/results.md"
    for png in sorted((ROOT / "docs" / "figs").glob("*.png")):
        assert f"docs/figs/{png.name}" in s, png.name


def test_results_doc_is_generated_from_the_results_files():
    results = tables.load_results(ROOT / "results")
    if not results:
        pytest.skip("no results files")
    assert (ROOT / "docs" / "results.md").read_text() == tables.results_md(results), "run `planner-bench report`"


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
    doc = (ROOT / "docs" / "results.md").read_text(); runs = (ROOT / "docs" / "runs.md").read_text()
    for name in tracks.load(ROOT / "results"):
        assert "## Track: " in doc and (ROOT / "docs" / "figs" / f"fig_{name}.png").exists(), name
        assert f"results/tracks/{name}.json" in runs, f"{name}: no plan in docs/runs.md"
