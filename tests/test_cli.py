import json

import numpy as np

from conftest import DATA
from planner_bench import cli
from planner_bench.config import load_setup


def test_run_end_to_end(tmp_path, capsys):
    rc = cli.main(["run", str(DATA / "setup.yaml"), "--out", str(tmp_path), "--quiet"])
    assert rc == 0
    res = json.loads((tmp_path / "results.json").read_text())
    recs = {r["query"]: r for r in res["planners"]["straight-line"]["records"]}
    assert recs["free"]["solved_r1"] and recs["free"]["solved_r2"]
    assert not recs["through_wall"]["solved_r2"] and "collision" in recs["through_wall"]["why"]
    assert (tmp_path / "figure.png").stat().st_size > 10_000
    table = (tmp_path / "table.md").read_text()
    assert "| straight line | 1/2 | 1/2 |" in table and "collision (1)" in table


def test_check_command(capsys):
    assert cli.main(["check", str(DATA / "setup.yaml")]) == 0
    assert "2 planned joints" in capsys.readouterr().out


def test_example_setup_loads():
    s = load_setup(cli.EXAMPLE)
    assert s.robot.dof == 7 and len(s.queries) == 6 and len(s.robot.sphere_radius) == 59
    assert np.all(s.limits["jerk"] >= 3750)


def test_missing_planner_reported(tmp_path):
    res = cli.runner.run(DATA / "setup.yaml", ["curobo"], tmp_path, quiet=True)
    p = res["planners"]["curobo"]
    assert p.get("error") and not p.get("records")
