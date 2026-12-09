"""Result files carry no machine paths: every absolute path under a home directory is rewritten relative to the
repository root (an interpreter in another checkout becomes ../other/venv/bin/python).

    relativise(obj, root)        the same JSON-like object with such paths rewritten in every string
    python scripts/run/relative_paths.py [results]      rewrites the result files in place

Where a problem set's results file is: <results>/<set>.json for the five problem sets, <results>/examples/<name>.json
for the two examples (results_file).
"""
from __future__ import annotations

import os
import re
from pathlib import Path

_ABS = re.compile(r"/(?:home|Users|root)/[^\s\"'<>|;,)\]]+")


def relativise_text(s: str, root) -> str:
    root = str(Path(root).resolve())
    return _ABS.sub(lambda m: os.path.relpath(m.group(0), root), s) if isinstance(s, str) else s


def relativise(obj, root):
    if isinstance(obj, str):
        return relativise_text(obj, root)
    if isinstance(obj, dict):
        return {k: relativise(v, root) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [relativise(v, root) for v in obj]
    return obj


EXAMPLE_NAMES = ("panda_6", "ur5e_cell")
# problem-set names before 0.8.1 (CLI aliases): the old example `panda_mbm` is now `panda_6`, and `panda_mbm` is the Panda set
OLD_SET_NAMES = {"mbm_panda": "panda_mbm", "mbm_ur5": "ur5_mbm", "rail_pillars": "ur5e_rail_pillars", "rail_free": "ur5e_rail_free"}
OLD_EXAMPLE_NAMES = {"panda_mbm": "panda_6"}


def results_file(results_dir, name) -> Path:
    """The results file of a problem set or example in results_dir (an example's is under examples/ when that file
    exists or when there is no flat one)."""
    d = Path(results_dir)
    if name in EXAMPLE_NAMES:
        sub = d / "examples" / f"{name}.json"
        if sub.exists() or not (d / f"{name}.json").exists():
            return sub
    return d / f"{name}.json"
