# STATUS — planner-bench

Milestone: UR5e example v0.2. Every query is solvable (checked by `tests/test_solvable.py`), and its table comes from pre-registered run R4. Local commits only (no GitHub repo).
- **Panda (R2):** VAMP 6/6, cuRobo 5/6, PyRoki 2/6.
- **UR5e v0.2 (R4):** VAMP 6/6, cuRobo (patched) 3/6, cuRobo 0/6, PyRoki 0/6.
- **UR5e v0.1 (R3):** kept in `docs/results_ur5e.json`. Its `shelf_mid_to_side` had no solution.
- **cuRobo fix:** a local branch `fix/newton-best-init` in ~/projects/curobo-fix. The PR is held for Luai: it needs a DCO sign-off and a target, since cuRobo's main is V2.

Next: open questions, none blocking.
- Why patched cuRobo fails the two bin queries in v0.2 but solved the same poses with v0.1's goal joint values.
- Whether cuRobo should get sphere obstacles as meshes (exact), not boxes.

Blocked: the GitHub repo and push wait for Luai's OK (outside-work policy check).

Updated: 2026-10-23
