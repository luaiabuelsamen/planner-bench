"""Result files carry no machine paths: every absolute path under a home directory is rewritten relative to the
repository root (an interpreter in another checkout becomes ../other/venv/bin/python).

    relativise(obj, root)        the same JSON-like object with such paths rewritten in every string
    python scripts/run/relative_paths.py [results]      rewrites the result files in place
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
