# STATUS — planner-bench

Milestone: two examples, every planner run on the Jetson Orin NX, and local commits only (no GitHub repo).
- **Panda (R2):** VAMP 6/6, cuRobo 5/6, PyRoki 2/6.
- **UR5e (R3):** VAMP 5/6, cuRobo 0/6, PyRoki 0/6.
  - The UR5e uses spheres fitted to UR's own meshes and a mesh-based SRDF. VAMP's module agrees with planner-bench's collision verdicts on all 9,000 random configurations tested.
  - cuRobo's `DT_EXCEPTION` failures on the UR5e are unexplained. Raising `maximum_trajectory_dt` to 0.5 s did not change them (D1).
- **Tests and install:** 27 tests pass with the ur5e VAMP build; the 2 spherizer tests need trimesh and are skipped without it. The fresh install was tested 2026-10-21.

Next: none of the planned items remain. Open questions:
- Why cuRobo fails the UR5e queries.
- Whether `shelf_mid_to_side` has a solution at all.

Blocked: the GitHub repo and push wait for Luai's OK (outside-work policy check).

Updated: 2026-10-23
