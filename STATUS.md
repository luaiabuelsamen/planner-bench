# STATUS — planner-bench

Milestone: two examples, every planner run on the Jetson Orin NX, and both UR5e open questions settled. Local commits only (no GitHub repo).
- **Panda (R2):** VAMP 6/6, cuRobo 5/6, PyRoki 2/6.
- **UR5e (R3):** VAMP 5/6, cuRobo 0/6, PyRoki 0/6.
  - `shelf_mid_to_side` has no solution: the shoulder-lift joint would have to pass through a band where the upper arm hits the mount.
  - cuRobo's 0/6 is a cuRobo v0.7 optimizer bug (`docs/curobo_newton_fix.md`). With the fix, cuRobo solves 4/6.
  - A planner-bench adapter bug, sphere obstacles that cuRobo ignored, is fixed and recorded in the CHANGELOG.
- **cuRobo fix:** a local branch `fix/newton-best-init` in ~/projects/curobo-fix (based on v0.7.8), with a regression test. 46 of cuRobo's tests pass. It is not opened as a PR. Before opening, it needs a DCO sign-off, and a target, since cuRobo's main is now V2.

Next: optional, for Luai.
- Whether to open the cuRobo PR.
- Whether a later example version should replace `shelf_mid_to_side`, by sampling goals on the start's side of the band. R3 keeps it as run.

Blocked: the GitHub repo and push wait for Luai's OK (outside-work policy check).

Updated: 2026-10-23
