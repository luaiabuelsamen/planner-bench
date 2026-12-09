"""Try cuRobo v0.7's QUINTIC output interpolation once, and record what happens (docs/record/runs.md, D5).

    python scripts/diagnostics/curobo_quintic.py SETUP.yaml OUT.json     # in cuRobo v0.7's environment, PYTHONPATH=cuRobo's src

cuRobo v0.7 lists QUINTIC in curobo.util.trajectory.InterpolateType, and MotionGenConfig's docstring names it, with
CUBIC, as suitable for real robot execution. The benchmark's adapter is built with interpolation_type quintic and
plans the setup's first query once. The exception, if any, is recorded with its type, message and the frame it came
from; nothing else is run.
"""
import json
import sys
import traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from planner_bench.config import load_setup  # noqa: E402
from planner_bench.planners.curobo_planner import CuRobo  # noqa: E402

setup = load_setup(sys.argv[1]); out = {"setup": Path(sys.argv[1]).parent.name, "query": setup.queries[0].name, "interpolation_type": "quintic"}
try:
    import curobo
    out["curobo"] = getattr(curobo, "__version__", "")
    p = CuRobo(setup, {"interpolation_type": "quintic"}); out["stage"] = "plan"
    tr, info = p.plan(setup.queries[0])
    out.update(raised=False, returned=tr is not None, info={k: v for k, v in info.items() if isinstance(v, (str, int, float, bool))})
except Exception as e:                                       # the point of the script: record it, do not hide it
    tb = traceback.extract_tb(e.__traceback__)[-1]
    out.update(raised=True, error_type=type(e).__name__, error=str(e)[:500], where=f"{Path(tb.filename).name}:{tb.lineno} in {tb.name}")
    out.setdefault("stage", "build")
Path(sys.argv[2]).parent.mkdir(parents=True, exist_ok=True); Path(sys.argv[2]).write_text(json.dumps(out, indent=1))
print(json.dumps(out, indent=1))
