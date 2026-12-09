"""Mark every track record with the gate rule it was judged under (third review, item 4; docs/runs.md).

    python scripts/history/mark_gate_rules.py [--results results]

Rules, by the run that made the record (docs/runs.md):
  v0.5  the generator's own velocity and acceleration where it supplied them, 1 ms differences otherwise (T1, T3, T4,
        T4b, T5 and their completions: every track run before decision 2)
  D2    decision 2: positions only, central differences at 2 ms inside the trajectory, rest by a backward difference
        at the last sample (G2 amendment 1); T6 and the R11 runs the UR5e torque rows rest on
  G3    the third review's rule (gate.RULE): written by the track code itself from then on
A record that already carries `gate_rule` is left as it is. Each file gets a top-level `gate_rules` note.

    python scripts/history/mark_gate_rules.py --carry ENTRY,... --sets SET,...   (after T7)
marks those entries' cycle and scene-error records on those sets as carried: "carried: <rule>; G3 changes no verdict of
this entry's stored trajectories (G3 re-judge)" (docs/runs.md, T7: their time law, Ruckig's, is unchanged by G3).
"""
import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
UR5E = ("ur5e_pillars", "rail_pillars", "rail_free")
NOTE = {"v0.5": "before decision 2: the generator's own velocity and acceleration where supplied",
        "D2": "decision 2: positions at 2 ms, inside the trajectory only (no padding), end rest by a backward difference",
        "G3": "third review: padded positions, rest at both ends, slow-down by search, jerk judged only where published"}


def mark(rec, rule):
    rec.setdefault("gate_rule", rule)


def carry(T, entries, sets):
    for name in ("cycle", "scene_error"):
        f = T / f"{name}.json"; d = json.loads(f.read_text()); n = 0
        for st, s in d["sets"].items():
            if st not in sets:
                continue
            for k, p in s["planners"].items():
                if k not in entries:
                    continue
                for r in (p.get("records") or []) + (p.get("no_error") or []):
                    g = r.get("gate_rule") or "v0.5"
                    if not g.startswith(("carried", "G3")):
                        r["gate_rule"] = f"carried: {g}; G3 changes no verdict of this entry's stored trajectories (G3 re-judge)"; n += 1
        d.setdefault("gate_rules", NOTE); f.write_text(json.dumps(d, indent=1, default=float))
        print(f"{name}: {n} records marked carried")


IDENT = ("G3, identical under G4: a UR robot, where G4 differs from G3 only for a knot-timed run that failed on joint "
         "limits (docs/runs.md, fourth review)")


def g4(T):
    """After T8: every G3 cycle and scene-error record on a UR robot that is not a joint-limit failure is judged
    identically by G4 and is marked so; anything else still under G3 is reported (it should be none)."""
    import re
    for name in ("cycle", "scene_error"):
        f = T / f"{name}.json"; d = json.loads(f.read_text()); n = left = 0
        for st, s in d["sets"].items():
            for k, p in s["planners"].items():
                for r in (p.get("records") or []) + (p.get("no_error") or []):
                    if r.get("gate_rule") != "G3":
                        continue
                    whys = [x.get("why") or "" for x in r.get("passes", [])] + [r.get("why") or ""]
                    if st != "mbm_panda" and not any(re.search("joint limits", w) for w in whys):
                        r["gate_rule"] = IDENT; n += 1
                    else:
                        left += 1
        d["gate_rules"] = dict(d.get("gate_rules") or NOTE, G4="fourth review: rest at a quarter of the limit everywhere, Panda jerk at 1 ms "
                               "as libfranka, the harness spline within joint limits", **{"G3, identical under G4": IDENT})
        f.write_text(json.dumps(d, indent=1, default=float))
        print(f"{name}: {n} G3 records marked identical under G4; {left} G3 records left (not identical by construction)")


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--results", default=str(ROOT / "results"))
    ap.add_argument("--carry"); ap.add_argument("--g4", action="store_true"); ap.add_argument("--sets", default="mbm_panda,mbm_ur5"); a = ap.parse_args()
    T = Path(a.results) / "tracks"
    if a.g4:
        return g4(T)
    if a.carry:
        return carry(T, set(a.carry.split(",")), set(a.sets.split(",")))
    # torque: the UR5e sets rest on R11's runs (decision 2), the Panda and UR5 on R9's (T1, before it)
    f = T / "torque.json"; d = json.loads(f.read_text())
    for st, s in d["sets"].items():
        rule = "D2" if st in UR5E else "v0.5"
        for p in s["planners"].values():
            for r in p.get("records") or []:
                mark(r, rule)
    d["gate_rules"] = NOTE; f.write_text(json.dumps(d, indent=1, default=float))
    # cycle and scene error: UR5e rows from T6 (decision 2); Panda and UR5 rows from T4b/T5 (v0.5) except the entry
    # added in decision 2 (curobo-default), which T6 ran there too (T6 result, deviation)
    for name in ("cycle", "scene_error"):
        f = T / f"{name}.json"; d = json.loads(f.read_text())
        for st, s in d["sets"].items():
            for k, p in s["planners"].items():
                rule = "D2" if st in UR5E or k == "curobo-default" else "v0.5"
                for r in (p.get("records") or []) + (p.get("no_error") or []):
                    mark(r, rule)
        d["gate_rules"] = NOTE; f.write_text(json.dumps(d, indent=1, default=float))
    # Cartesian: T6 (decision 2)
    f = T / "cartesian.json"; d = json.loads(f.read_text())
    for e in d["entries"].values():
        for r in e.get("records") or []:
            mark(r, "D2")
    d["gate_rules"] = NOTE; f.write_text(json.dumps(d, indent=1, default=float))
    # controller: T3 (before decision 2)
    f = T / "controller.json"
    if f.exists():
        d = json.loads(f.read_text())
        for r in d.get("records") or []:
            mark(r, "v0.5")
        d["gate_rules"] = NOTE; f.write_text(json.dumps(d, indent=1, default=float))
    print("marked:", ", ".join(p.name for p in sorted(T.glob("*.json"))))


if __name__ == "__main__":
    main()
