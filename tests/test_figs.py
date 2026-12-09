"""The pooled-values table under the quality figure in docs/figs/README.md holds the values the figure is drawn from."""
import os
import runpy
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
HEAD = "### Pooled values (four sets with obstacles)"


def committed_table():
    s = (ROOT / "docs" / "figs" / "README.md").read_text()
    assert HEAD in s, "run `python scripts/figures/figs.py`"
    lines = s.split(HEAD, 1)[1].strip().splitlines()
    rows = []
    for ln in lines[2:]:
        if not ln.startswith("|"):
            break
        rows.append([c.strip() for c in ln.strip("|").split("|")])
    return rows


def test_quality_table_solved_values_are_the_figures(tmp_path):
    """Draw the figures in a scratch directory (the committed files are untouched) and compare the table's Solved
    columns with the cells rowfig drew for fig_quality, row by row in the figure's order."""
    if not (ROOT / "results" / "panda_mbm.json").exists():
        pytest.skip("no results files")
    (tmp_path / "results").symlink_to(ROOT / "results")
    cwd = os.getcwd()
    os.chdir(tmp_path)
    try:
        g = runpy.run_path(str(ROOT / "scripts" / "figures" / "figs.py"), run_name="figs")
    finally:
        os.chdir(cwd)
    solved = g["DRAWN"]["fig_quality"]["Solved"]
    rows = committed_table()
    assert len(rows) == len(solved) == len(g["ROWS"])
    pct = lambda x: "–" if x is None else f"{x:.1f}"
    for (k, (cell, as_returned)), row in zip(solved.items(), rows):
        assert row[0] == g["ABOUT"][k]["name"].replace("*", "\\*"), k
        assert row[1] == pct(cell and cell["m"]), k
        assert row[2] == pct(as_returned), k
        # and the drawn cell is the pooled share computed afresh from the result files
        fresh = g["solved_share"](k)
        assert (fresh and fresh["m"]) == (cell and cell["m"]), k
    assert (tmp_path / "docs" / "figs" / "README.md").read_text() == (ROOT / "docs" / "figs" / "README.md").read_text()
