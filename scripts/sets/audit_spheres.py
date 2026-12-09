"""Compare every sphere model of the repository with the sphere sets of cuRobo's robot configs, sphere by sphere.

    python scripts/sets/audit_spheres.py CUROBO_V07_CONTENT [CUROBO_V2_CONTENT] [--out results/diagnostics/sphere_provenance.json]

CUROBO_*_CONTENT: a cuRobo checkout's src/curobo/content (v0.7, NVIDIA License) or curobo/content (V2, Apache-2.0).
A sphere of a repository model "equals" a cuRobo sphere when, on a link of the same name, centre and radius agree
within 1 mm (as 4-vectors). The count is a provenance signal, not proof either way: equal spheres can come from one
file copying the other or from a common ancestor. docs/LICENSES.md reports it.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from planner_bench.robot import load_robot  # noqa: E402

TOL = 1e-3


def curobo_sets(content):
    """{config file name: {link: (k, 4) array}} for every robot config with collision spheres."""
    out = {}
    for f in sorted(Path(content, "configs/robot").rglob("*.yml")):
        try:
            y = yaml.safe_load(f.read_text())
        except Exception:
            continue
        if not isinstance(y, dict):
            continue
        cs = y.get("collision_spheres") or ((y.get("robot_cfg") or {}).get("kinematics") or {}).get("collision_spheres")
        if isinstance(cs, str):
            p = Path(content, "configs/robot", cs)
            cs = yaml.safe_load(p.read_text()).get("collision_spheres") if p.exists() else None
        if isinstance(cs, dict):
            out[str(f.relative_to(Path(content, "configs/robot")))] = {
                k: np.array([list(s["center"]) + [s["radius"]] for s in v], float) for k, v in cs.items() if v}
    return out


def compare(urdf, sets):
    r = load_robot(urdf)
    best = None
    for name, S in sets.items():
        per = {}
        for li, link in enumerate(r.links):
            V = np.c_[r.sphere_center[r.sphere_link == li], r.sphere_radius[r.sphere_link == li]]
            C = S.get(link)
            eq = int((np.linalg.norm(V[:, None] - C[None], axis=-1).min(1) < TOL).sum()) if C is not None and len(C) else 0
            per[link] = [eq, int(len(V))]
        n = sum(v[0] for v in per.values())
        if best is None or n > best["equal"]:
            best = {"config": name, "equal": n, "spheres": int(len(r.sphere_radius)), "per_link": per}
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("v07"); ap.add_argument("v2", nargs="?")
    ap.add_argument("--out", default="results/diagnostics/sphere_provenance.json")
    ap.add_argument("--also", nargs="*", default=[], metavar="LABEL=URDF", help="other models to audit, e.g. removed files taken from git history")
    a = ap.parse_args()
    root = Path(__file__).resolve().parents[2]
    srcs = {"cuRobo v0.7 (NVIDIA License)": curobo_sets(a.v07)}
    if a.v2:
        srcs["cuRobo V2 (Apache-2.0)"] = curobo_sets(a.v2)
    models = [(str(p.relative_to(root)), p) for p in sorted((root / "src/planner_bench").rglob("*.urdf")) if "dynamics_models" not in p.parts]
    models += [(lbl, Path(f)) for lbl, f in (x.split("=", 1) for x in a.also)]
    report = {"tolerance_m": TOL, "models": {}}
    for rel, m in models:
        try:
            report["models"][rel] = {k: compare(m, s) for k, s in srcs.items()}
        except ValueError as e:                                    # no spheres (not a collision model)
            report["models"][rel] = {"skipped": str(e)[:120]}
            continue
        line = "; ".join(f"{k}: {v['equal']}/{v['spheres']} equal to {v['config']}" for k, v in report["models"][rel].items())
        print(f"{rel}: {line}")
    Path(root / a.out).parent.mkdir(parents=True, exist_ok=True); (root / a.out).write_text(json.dumps(report, indent=1))


if __name__ == "__main__":
    main()
