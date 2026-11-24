"""The OMPL benchmark-log export: read back with the rules of OMPL's own log reader (ompl_benchmark_statistics.py)."""
from planner_bench import ompl_log


def results():
    rec = lambda q, seed, solved, t, why=None: {"query": q, "seed": seed, "solved_r2": solved, "solved_r1": solved, "t_ready_s": t, "t_ready_r2_s": t,
                                                "t_exec_r2_s": 2.0, "why": why, "metrics": {"joint_length_rad": 3.5, "clearance_min_m": 0.01}}
    return {"queries": 2, "dof": 6, "budget_s": 30.0, "query_names": ["a", "b"], "subset": None,
            "planners": {"p1": {"label": "Planner One", "version": "1.0", "host": "h", "records": [rec("a", 0, True, 0.01), rec("b", 0, False, 31.0, "over budget")]},
                         "p2": {"label": None, "records": [rec("a", 0, False, 0.5, "collision"), rec("a", 1, False, None, "no trajectory"), rec("b", 0, True, 0.2)]},
                         "broken": {"error": "not installed", "records": None}}}


def read(text):
    """The reading rules of OMPL 1.6's readBenchmarkLog, for the parts this export writes."""
    L = iter(text.splitlines())
    head = [next(L) for _ in range(5)]
    assert head[1].split()[0] == "Experiment" and head[2].split()[-2:] == ["experiment", "properties"] and head[3].startswith("Running on")
    for _ in range(2):                                    # the setup and machine blocks
        assert next(L) == "<<<|"
        while next(L) != "|>>>":
            pass
    assert next(L).split()[-2:] == ["random", "seed"]
    limit = float(next(L).split()[0]); next(L); next(L); next(L)
    enums = {}
    for _ in range(int(next(L).split()[0])):
        e = next(L).split("|"); enums[e[0]] = e[1:]
    out = {}
    for _ in range(int(next(L).split()[0])):
        name = next(L)
        common = [next(L) for _ in range(int(next(L).split()[0]))]
        props = ["_".join(next(L).split()[:-1]) for _ in range(int(next(L).split()[0]))]
        runs = [dict(zip(props, (next(L) + "\n").split("; ")[:-1])) for _ in range(int(next(L).split()[0]))]
        assert next(L) == "."
        out[name] = (common, runs)
    return limit, enums, out


def test_log_reads_back_with_ompls_rules():
    limit, enums, P = read(ompl_log.log_text("demo", results()))
    assert limit == 30.0 and enums["status"][6] == "Exact solution" and enums["outcome"] == ompl_log.OUTCOME
    assert list(P) == ["Planner One", "p2"], "an entry that did not run has no planner block"
    a, b = P["Planner One"][1]
    assert (a["solved"], a["status"], a["outcome"], a["query"], float(a["time"]), float(a["solution_length"])) == ("1", "6", "0", "0", 0.01, 3.5)
    assert (b["solved"], b["status"], b["outcome"], b["query"], b["solution_length"]) == ("0", "4", "3", "1", "")
    c, d, e = P["p2"][1]
    assert (c["outcome"], d["outcome"], d["time"], d["seed"], e["solved"]) == ("1", "2", "", "1", "1")
    assert all(len(r) == len(ompl_log.PROPERTIES) for _, runs in P.values() for r in runs)
