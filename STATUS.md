# STATUS — planner-bench

Milestone: v0.1.0 works end to end, with local commits only and no GitHub repo. `planner-bench demo` runs the bundled Panda example (six MotionBenchMaker scenes) in about 9 s on the Jetson CPU, with the straight-line reference and VAMP. VAMP's spheres match the URDF model to 2e-7 m, and the collision verdicts agree. A run with PyRoki on the CPU (21–76 s per query) gives the README figure. 22 tests pass, plus 2 VAMP tests run with VAMP on the path.
Next: (1) run cuRobo and PyRoki on the GPU in a scheduled slot, and update the README figure if that changes it; (2) test a fresh `pip install -e ".[vamp,pyroki]"` (vamp-planner builds from source on aarch64, so report before installing); (3) a second example robot (UR5e) with a Cricket-built VAMP module.
Blocked: GitHub repo and push wait for Luai's OK (outside-work policy check). The cuRobo adapter cannot be tested until a GPU slot.
Updated: 2026-10-20
