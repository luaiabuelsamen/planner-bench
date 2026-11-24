"""The README stays short, and its results table is the one generated from the results files."""
from pathlib import Path

import pytest

from planner_bench import tables

ROOT = Path(__file__).resolve().parents[1]


def test_readme_is_under_80_lines():
    assert len((ROOT / "README.md").read_text().splitlines()) < 80


def test_readme_table_is_generated_from_the_results_files():
    results = tables.load_results(ROOT / "results")
    if not results:
        pytest.skip("no results files")
    s = (ROOT / "README.md").read_text()
    block = s[s.index(tables.START) + len(tables.START):s.index(tables.END)]
    assert block.strip() == tables.readme_table(results).strip(), "run `planner-bench report`"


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
