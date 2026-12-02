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


def test_ur5e_example_loads():
    s = load_setup(cli.EXAMPLES["ur5e_cell"])
    # 67 spheres until 2026-11-26; since decision 1 the UR5e files of the sets and the example are one foam model of 30;
    # since the third review (item 7c, CHANGELOG 0.7.0) also 6 spheres on the base: 36
    assert s.robot.dof == 6 and len(s.queries) == 6 and len(s.robot.sphere_radius) == 36
    for q in s.queries:  # starts and goals are collision-free in the shared model
        for c in (q.start, q.goal):
            assert (q.scene.distance(s.robot.spheres(c[None])) - s.robot.sphere_radius).min() > 0
            assert s.robot.self_distance(c[None])[0] > 0


def test_planner_alias_runs_adapter_under_its_own_label(tmp_path):
    import yaml
    d = yaml.safe_load((DATA / "setup.yaml").read_text())
    for k in ("urdf", "srdf"):
        if d["robot"].get(k):
            d["robot"][k] = str((DATA / d["robot"][k]).resolve())
    d["planners"] = {"straight-line": {}, "line-again": {"planner": "straight-line", "label": "line (again)"}}
    (tmp_path / "s.yaml").write_text(yaml.safe_dump(d))
    res = cli.runner.run(tmp_path / "s.yaml", None, tmp_path / "out", quiet=True)
    a, b = res["planners"]["straight-line"], res["planners"]["line-again"]
    assert b["label"] == "line (again)"
    assert [r["solved_r2"] for r in a["records"]] == [r["solved_r2"] for r in b["records"]]
