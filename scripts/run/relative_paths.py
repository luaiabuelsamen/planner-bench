"""Rewrite absolute home-directory paths in the result files relative to the repository root (run from the root).

    python scripts/run/relative_paths.py [results]

New result files are written that way already (planner_bench.paths); this fixes files written before that.
tests/test_public.py fails if any tracked file still contains an absolute path under the home directories."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(ROOT / "src"))
from planner_bench.paths import relativise  # noqa: E402

HOMES = tuple("/" + h + "/" for h in ("home", "Users", "root"))   # spelled out so this file does not contain them

for f in sorted(Path(sys.argv[1] if len(sys.argv) > 1 else "results").rglob("*.json")):
    text = f.read_text()
    if not any(h in text for h in HOMES):
        continue
    indent = 1 if text.startswith("{\n ") else None
    f.write_text(json.dumps(relativise(json.loads(text), ROOT), indent=indent, default=float))
    print("rewrote", f)
