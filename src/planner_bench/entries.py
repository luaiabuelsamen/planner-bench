"""What each benchmark entry is: read from the `about:` section of benchmark/planners.yaml, so that tables, figures
and the README take every name and every count from one place.

    about()     {entry: {kind, family, name, fig, runs_on, of, stops, own_timing, options}} in the file's order; options are
                the entry's settings from the planners: block (machine paths removed). Whether an entry runs to a fixed
                effort is not stated here: tables.effort() reads it from the results.
    counts()    {"entries", "baselines", "planner_entries", "planners", "second_settings"}
    name(k), fig(k), family(k), is_baseline(k)
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import yaml

FILE = Path(__file__).resolve().parents[2] / "benchmark" / "planners.yaml"
FAMILIES = {"vamp": "Sampling, VAMP (CPU)", "ompl": "Sampling, OMPL (CPU)", "optimisation": "Optimisation"}


@lru_cache(maxsize=None)
def _load(path):
    import re
    text = re.sub(r"\$\{(\w+)\}", "", Path(path).read_text())           # machine paths are not needed here
    d = yaml.safe_load(text) or {}
    out = {}
    for k in d.get("planners", {}):
        a = dict((d.get("about") or {}).get(k) or {})
        a.setdefault("kind", "planner"); a.setdefault("name", k); a.setdefault("fig", a["name"]); a.setdefault("runs_on", "CPU")
        a["options"] = dict(d["planners"][k] or {})
        out[k] = a
    return out


def about(path=None):
    return _load(str(path or FILE))


def counts(path=None):
    a = about(path)
    base = [k for k, v in a.items() if v["kind"] == "baseline"]
    entries = [k for k in a if k not in base]
    second = [k for k in entries if a[k].get("of")]
    return {"entries": len(a), "baselines": len(base), "planner_entries": len(entries), "planners": len(entries) - len(second),
            "second_settings": len(second)}


def name(k, path=None):
    return about(path).get(k, {}).get("name", k)


def fig(k, path=None):
    return about(path).get(k, {}).get("fig", k)


def family(k, path=None):
    return about(path).get(k, {}).get("family")


def is_baseline(k, path=None):
    return about(path).get(k, {}).get("kind") == "baseline"


def groups(keys=None, path=None):
    """[(family title, [(entry, figure label), ...]), ...] in the file's order: the rows of a figure. keys: only these."""
    a = about(path); out = []
    for fam, title in FAMILIES.items():
        items = [(k, v["fig"] + (f" ({v['runs_on']})" if fam == "optimisation" else "")) for k, v in a.items()
                 if v.get("family") == fam and (keys is None or k in keys)]
        if items:
            out.append((title, items))
    return out
