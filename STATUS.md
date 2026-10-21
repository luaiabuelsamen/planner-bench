# STATUS — planner-bench

Milestone: every planner has now run on the Jetson Orin NX.
- **GPU run (R2, docs/runs.md):** VAMP 6/6, cuRobo 5/6 and PyRoki 2/6 on the bundled Panda example; the README figure and table come from it.
- **Fresh install** from a clean clone: `pip install -e ".[vamp,pyroki,test]"` builds VAMP from source in 463 s, and the venv is 746 MB. In it, 24 tests pass (the VAMP tests included), `planner-bench demo` takes 11 s, and PyRoki runs on the CPU.
- Local commits only; no GitHub repo.

Next: (1) a second example robot (UR5e) with a Cricket-built VAMP module; (2) the CI file runs once a repo exists.

Blocked: the GitHub repo and push wait for Luai's OK (outside-work policy check).

Updated: 2026-10-21
