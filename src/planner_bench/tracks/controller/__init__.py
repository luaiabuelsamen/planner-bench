"""Controller in the loop: can a UR controller realise the plan?

A subsample of UR5e trajectories is sent to Universal Robots' controller simulator (URSim) the way a user's program
streams a trajectory: one joint target per controller cycle to `servoj`, over RTDE. The controller's own commanded
joint stream (RTDE `target_q`, one sample per 2 ms controller cycle) is recorded and compared with the plan.

**URSim runs the real controller software against a simulated arm with no real physics: no payload, no friction, no
torque saturation. This track measures what the controller commands, not how accurately a robot would move.**

Time is the controller's own (RTDE `timestamp`). The client sends the plan sample for the next cycle each time it
receives a controller cycle, so a simulator that runs slower than wall time does not distort the comparison.

  start latency     controller time from the first target sent until the commanded stream first leaves the start
                    (by ONSET_RAD), minus the same for the plan itself
  deviation         largest joint difference between the commanded stream and the plan at the same time: maximum and
                    RMS over the plan's duration
  lag               the constant delay that best explains the difference (least RMS), and the deviation left after
                    shifting the plan by it
  path deviation    largest distance of the commanded stream from the planned path as a curve, whatever the time: what
                    is a change of shape, as opposed to being early or late on the same path
  added duration    controller time until the commanded stream stays within SETTLE_RAD of the plan's end, minus the
                    time at which the plan itself does
  stop / rejection  the controller's safety status left NORMAL, its program stopped by itself, or it would not start
"""
from __future__ import annotations

import numpy as np

from ...traj import DT

ONSET_RAD = 1e-4
SETTLE_RAD = 1e-3
CYCLE_S = 0.002                 # the e-Series controller cycle


def plan_at(q, t):
    """The 1 kHz plan q (n, dof) at times t (s), held at its ends."""
    n = len(q); x = np.clip(np.asarray(t, float) / DT, 0, n - 1)
    i = np.minimum(x.astype(int), n - 2) if n > 1 else np.zeros(len(x), int)
    f = (x - i)[:, None]
    return q[i] * (1 - f) + q[np.minimum(i + 1, n - 1)] * f


def onset(t, q, tol=ONSET_RAD):
    """First time the stream has left its first sample by more than tol on any joint (None: never)."""
    m = np.abs(q - q[0]).max(axis=1) > tol
    return float(t[np.argmax(m)]) if m.any() else None


def polyline_distance(P, V):
    """Distance from each point of P (n, d) to the polyline through V (m, d): the path, whatever the time."""
    from scipy.spatial import cKDTree
    P = np.asarray(P, float); V = np.asarray(V, float)
    if len(V) == 1:
        return np.linalg.norm(P - V[0], axis=1)
    _, i = cKDTree(V).query(P)
    best = np.full(len(P), np.inf)
    for a in (np.clip(i - 1, 0, len(V) - 2), np.clip(i, 0, len(V) - 2)):       # the two segments at the nearest vertex
        A, B = V[a], V[a + 1]; AB = B - A; L2 = np.einsum("nd,nd->n", AB, AB)
        u = np.clip(np.einsum("nd,nd->n", P - A, AB) / np.where(L2 > 0, L2, 1.0), 0, 1)
        best = np.minimum(best, np.linalg.norm(P - (A + u[:, None] * AB), axis=1))
    return best


def settle_time(t, q, end, tol=SETTLE_RAD):
    """The time from which the stream stays within tol of `end` on every joint (None: it does not, by the last sample)."""
    far = np.abs(q - end).max(axis=1) > tol
    if not far.any():
        return float(t[0])
    if far[-1]:
        return None
    return float(t[len(far) - np.argmax(far[::-1])])


def compare(plan_q, t, stream_q, lags=np.arange(0.0, 0.2001, 0.001), tool=None):
    """plan_q: (n, dof) at 1 kHz. t, stream_q: the controller's commanded joint stream, t in controller seconds from the
    cycle in which the first target was sent. tool: q (n, dof) -> tool positions (n, 3); with it the deviations are
    also given at the tool, in metres."""
    plan_q = np.asarray(plan_q, float); t = np.asarray(t, float); stream_q = np.asarray(stream_q, float)
    T = (len(plan_q) - 1) * DT
    during = (t >= 0) & (t <= T)
    err = np.abs(stream_q - plan_at(plan_q, t)).max(axis=1)
    out = {"plan_duration_s": T, "samples": int(len(t)), "cycle_s": float(np.median(np.diff(t))) if len(t) > 1 else None,
           "dev_max_rad": float(err[during].max()), "dev_rms_rad": float(np.sqrt(np.mean(err[during] ** 2)))}
    a, b = onset(t, stream_q), onset(np.arange(len(plan_q)) * DT, plan_q)
    out["start_latency_s"] = None if a is None or b is None else a - b
    best = (np.inf, 0.0, None)
    for lag in lags:                                           # the plan, delayed by lag, against the stream
        m = (t >= lag) & (t <= T + lag)
        if m.sum() < 2:
            continue
        e = np.abs(stream_q[m] - plan_at(plan_q, t[m] - lag)).max(axis=1); r = float(np.sqrt(np.mean(e ** 2)))
        if r < best[0]:
            best = (r, float(lag), float(e.max()))
    out.update(lag_s=best[1], dev_rms_lag_removed_rad=best[0], dev_max_lag_removed_rad=best[2])
    out["path_dev_max_rad"] = float(polyline_distance(stream_q, plan_q).max())     # off the planned joint path, whatever the time
    if tool is not None:
        P = tool(stream_q)
        out["tool_path_dev_max_m"] = float(polyline_distance(P, tool(plan_q)).max())
        out["tool_dev_max_m"] = float(np.linalg.norm(P - tool(plan_at(plan_q, t)), axis=1)[during].max())
        m = (t >= best[1]) & (t <= T + best[1])
        out["tool_dev_max_lag_removed_m"] = float(np.linalg.norm(P[m] - tool(plan_at(plan_q, t[m] - best[1])), axis=1).max())
    settle = settle_time(t, stream_q, plan_q[-1])
    plan_settle = settle_time(np.arange(len(plan_q)) * DT, plan_q, plan_q[-1])
    out["settle_s"] = settle; out["added_duration_s"] = None if settle is None else settle - plan_settle
    out["end_error_rad"] = float(np.abs(stream_q[-1] - plan_q[-1]).max())
    return out


# ------------------------------------------------------------------------------------------- running the track
P2P_SET = "ur5e_pillars"
P2P_PLANNERS = ("vamp", "ompl-rrtconnect", "chomp-det", "stomp", "trajopt-margin", "pyroki", "curobo-patched", "curobo-v2")
P2P_EACH = 5                    # each planner's first solved runs with seed 0, in the set's order
CART_ENTRIES = ("lin", "pilz", "moveit-cartesian", "descartes-trajopt", "curobo")
CART_EACH = 2                   # per entry and kind of path: its first returned trajectories on problems that can be held
PROGRAM_MAX_S = 30.0            # longer trajectories are not written into a controller program
HOME = np.array([0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0])


class Stuck(RuntimeError):
    """The controller answers every move with a protective stop: it has to be restarted."""


def reach(link, q):
    """Bring the simulated arm to q with movej: directly, or if the controller stops that move, by way of HOME.
    Returns which. Raises Stuck when both end in a protective stop (seen here after some protective stops: from then
    on the controller stopped every move until it was restarted, whatever the configuration)."""
    last = None
    for name, via in (("direct", ()), ("by way of home", (HOME,))):
        try:
            for x in (*via, q):
                link.ensure_normal(40.0); link.move_to(np.asarray(x, float), timeout_s=45.0)
            return name
        except RuntimeError as e:
            last = e
    raise Stuck(str(last))


def subsample(results_dir="results", runs_dir="runs"):
    """[(track, planner, name, path of the stored trajectory, slow-down factor | None)]: the pre-registered subsample."""
    import json
    from pathlib import Path
    out = []
    res = json.loads((Path(results_dir) / f"{P2P_SET}.json").read_text())
    for p in P2P_PLANNERS:
        if p not in res["planners"] or not (Path(runs_dir) / P2P_SET / p / "timings.json").exists():
            continue                    # a machine without that planner (the CPU-only workflow, .github/workflows/controller.yml)
        tm = json.loads((Path(runs_dir) / P2P_SET / p / "timings.json").read_text())
        files = {(r["query"], r.get("seed", 0)): r.get("file") for r in tm["records"]}
        rows = [r for r in res["planners"][p]["records"] if r.get("solved_r2") and r.get("seed", 0) == 0][:P2P_EACH]
        for r in rows:
            scale = (r.get("R2") or {}).get("scale") if not r["R1"]["valid"] else None
            out.append(("point to point", p, r["query"], str(Path(runs_dir) / P2P_SET / p / files[(r["query"], 0)]), scale))
    cf = Path(results_dir) / "tracks" / "cartesian.json"
    cart = json.loads(cf.read_text()) if cf.exists() else {"entries": {}}
    for e in CART_ENTRIES:
        if e not in cart["entries"]:
            continue
        for kind in ("line", "arc", "sequence"):
            rows = [r for r in cart["entries"][e]["records"] if r["kind"] == kind and r["expect"] == "feasible" and r.get("returned")][:CART_EACH]
            out += [("tool path", e, r["task"], str(Path(runs_dir) / "tracks" / "cartesian" / e / f"{r['task']}.npz"), None) for r in rows]
    return out


def torque_warnings(log_text):
    """The controller's own 'Target torque level exceeds limit' warnings in its log: [(unix time UTC, joint, target, limit)]."""
    import calendar
    import re
    out = []
    for m in re.finditer(r"^(\d{4})-(\d\d)-(\d\d)_(\d\d):(\d\d):(\d\d):(\d+) .*Target torque level exceeds limit \(Joint: (\d)\).*Target=(-?[\d.]+) N\*m\. Limit=([\d.]+)", log_text, re.M):
        y, mo, d, h, mi, sec, frac, j, tgt, lim = m.groups()
        out.append((calendar.timegm((int(y), int(mo), int(d), int(h), int(mi), int(sec))) + float("0." + frac), int(j), float(tgt), float(lim)))
    return out


def run(host, results_dir="results", runs_dir="runs", limit=0, mode="stream"):
    """mode 'stream': one target per controller cycle sent over RTDE by this client (the registered run).
    mode 'program': the same targets written into one controller program (docs/record/runs.md, T3 amendment 1)."""
    import json
    import time
    from pathlib import Path
    from ...config import load_setup
    from ...runner import load_traj
    from ...traj import slow_down
    from .. import write
    from .link import GAIN, LOOKAHEAD_S, SAFETY, SAFETY_NORMAL, Link
    setup = load_setup(Path(__file__).resolve().parents[2] / "sets" / P2P_SET / "setup.yaml", "r9")
    ee = setup.robot_cfg["end_effector"]; tool = lambda q: setup.robot.link_pose(q, ee)[:, :3, 3]
    items = subsample(results_dir, runs_dir)[: limit or None]
    link = Link(host); robot_mode = link.power_on()
    out = Path(runs_dir) / "tracks" / "controller" / mode; out.mkdir(parents=True, exist_ok=True)
    part = Path(runs_dir) / "tracks" / "controller" / f"run_{mode}.partial.json"
    if part.exists():                                              # resumed after a restart of the controller
        res = json.loads(part.read_text()); res["controller_restarts"] = res.get("controller_restarts", 0) + 1
    else:
        res = {"track": "controller", "mode": mode, "controller_version": list(link.version), "robot_mode_after_power_on": robot_mode,
               "interface": f"servoj(q, t={link.cycle:g}, lookahead_time={LOOKAHEAD_S:g}, gain={GAIN}), one target per controller cycle",
               "onset_rad": ONSET_RAD, "settle_rad": SETTLE_RAD, "loadavg_start": open("/proc/loadavg").read().split()[:3], "controller_restarts": 0,
               "records": []}
    done = {(r["planner"], r["name"]) for r in res["records"]}
    fresh = bool(part.exists())                                    # the first trajectory after a restart is marked
    for track, planner, name, path, scale in items:
        if (planner, name) in done:
            continue
        tr = load_traj(path)
        if scale:
            tr = slow_down(tr, scale)
        rec = {"mode": mode, "track": track, "planner": planner, "name": name, "plan_duration_s": tr.duration}
        if fresh:
            rec["controller_restarted_before"] = True; fresh = False
        if mode == "program" and tr.duration > PROGRAM_MAX_S:
            rec["error"] = f"not sent: longer than {PROGRAM_MAX_S:g} s (the program would be over {int(PROGRAM_MAX_S / CYCLE_S)} lines)"; rec["completed"] = False
            res["records"].append(rec); part.write_text(json.dumps(res, default=float)); print(f"[controller] {planner} {name}: {rec['error']}", flush=True); continue
        try:
            ok, seen = link.ensure_normal()
            if seen:
                rec["safety_before_start"] = seen
            if not ok:
                raise RuntimeError(f"the controller stayed in {seen}")
            w0 = time.time()
            w0 = time.time(); how = reach(link, tr.q[0])
            if how != "direct":
                rec["start_reached"] = how
            rec["move_to_start_wall_s"] = time.time() - w0
            s = link.state(); p_ur = np.array(s.actual_TCP_pose[:3]); p_model = tool(np.array(s.actual_q)[None])[0]
            # the controller's base frame is the model's base_link turned half a turn about z
            rec["tcp_model_difference_m"] = float(np.linalg.norm(p_ur * np.array([-1, -1, 1]) - p_model))
            w0 = time.time(); R = link.stream(tr.q) if mode == "stream" else link.program(tr.q); rec["stream_wall_s"] = time.time() - w0
            rec["wall_start"], rec["wall_end"] = w0, time.time()
            np.savez_compressed(out / f"{planner}__{name}.npz", **R)
            rec.update(compare(tr.q, R["t"], R["target_q"], tool=tool))
            rec["cycle_max_s"] = float(np.diff(R["t"]).max()); rec["speed_fraction_min"] = float(R["speed_fraction"].min())
            bad = sorted({SAFETY.get(int(x), str(int(x))) for x in R["safety_status"] if x != SAFETY_NORMAL})
            rec["safety_events"] = bad
            rec["program_ran"] = bool((R["runtime_state"] == 2).any())           # RTDE runtime_state 2: playing
            rec["completed"] = bool(not bad and rec["program_ran"] and rec["added_duration_s"] is not None)
            if bad:
                rec["unlocked"] = link.ensure_normal()[0]
        except Stuck as e:
            if rec.get("controller_restarted_before"):             # stuck straight after a restart: do not loop, record it
                rec["error"] = f"Stuck: {e}"; rec["completed"] = False
            else:
                print(f"[controller] {planner} {name}: the controller stops every move ({e}); it has to be restarted", flush=True)
                part.write_text(json.dumps(res, default=float)); link.close()
                raise
        except Exception as e:
            rec["error"] = f"{type(e).__name__}: {e}"; rec["completed"] = False
        res["records"].append(rec); part.write_text(json.dumps(res, default=float))
        print(f"[controller] {planner} {name}: " + (rec.get("error") or f"completed={rec['completed']} dev {1e3 * rec['tool_dev_max_m']:.2f} mm, "
              f"lag {1e3 * rec['lag_s']:.0f} ms, after lag {1e3 * rec['tool_dev_max_lag_removed_m']:.3f} mm, added {rec['added_duration_s']}"), flush=True)
    link.close()
    res["loadavg_end"] = open("/proc/loadavg").read().split()[:3]
    f = Path(runs_dir) / "tracks" / "controller" / f"run_{mode}.json"; f.write_text(json.dumps(res, indent=1, default=float)); part.unlink()
    return collect(results_dir, runs_dir)


def collect(results_dir="results", runs_dir="runs"):
    """results/tracks/controller.json from the run files of each mode (runs/tracks/controller/run_<mode>.json), with every
    measure recomputed from the recorded controller streams and the stored plans, and the controller's own torque
    warnings (its log, saved as runs/tracks/controller/controller_<mode>.log) counted per trajectory."""
    import json
    from pathlib import Path
    from ...config import load_setup
    from ...runner import load_traj
    from ...traj import slow_down
    from .. import write
    setup = load_setup(Path(__file__).resolve().parents[2] / "sets" / P2P_SET / "setup.yaml", "r9")
    ee = setup.robot_cfg["end_effector"]; tool = lambda q: setup.robot.link_pose(q, ee)[:, :3, 3]
    plans = {(p, n): (path, scale) for _, p, n, path, scale in subsample(results_dir, runs_dir)}
    d = Path(runs_dir) / "tracks" / "controller"; res = {"track": "controller", "modes": {}, "records": []}
    for mode in ("stream", "program"):
        f = d / f"run_{mode}.json"
        if not f.exists():
            continue
        run_ = json.loads(f.read_text())
        res["modes"][mode] = {k: run_.get(k) for k in ("controller_version", "robot_mode_after_power_on", "interface", "loadavg_start", "loadavg_end",
                                                         "controller_restarts")}
        res.update(onset_rad=ONSET_RAD, settle_rad=SETTLE_RAD)
        log = d / f"controller_{mode}.log"
        warn = torque_warnings(log.read_text(errors="replace")) if log.exists() else None
        for rec in run_["records"]:
            rec["mode"] = mode
            g = d / mode / f"{rec['planner']}__{rec['name']}.npz"
            if not rec.get("error") and g.exists():
                path, scale = plans[(rec["planner"], rec["name"])]
                tr = load_traj(path); tr = slow_down(tr, scale) if scale else tr
                R = np.load(g)
                rec.update(compare(tr.q, R["t"], R["target_q"], tool=tool))
                rec["actual_minus_target_max_rad"] = float(np.abs(R["actual_q"] - R["target_q"]).max())
                rec["plan_peak_speed_rad_s"] = float(np.abs(np.gradient(tr.q, DT, axis=0)).max())
                rec["stream_peak_speed_rad_s"] = float(np.abs(np.gradient(R["target_q"], R["t"], axis=0)).max())
                rec["completed"] = bool(not rec["safety_events"] and rec["program_ran"] and rec["added_duration_s"] is not None)
                if warn is not None and rec.get("wall_start"):
                    w = [x for x in warn if rec["wall_start"] <= x[0] <= rec["wall_end"] + 1.0]
                    rec["torque_warnings"] = len(w)
                    rec["torque_warning_peak_ratio"] = max((abs(x[2]) / x[3] for x in w), default=None)
            res["records"].append(rec)
    return write("controller", res, results_dir)


def summarize(res, mode, planner):
    R = [r for r in res["records"] if r["mode"] == mode and r["planner"] == planner]
    ok = [r for r in R if not r.get("error")]
    v = lambda k: [r[k] for r in ok if r.get(k) is not None]
    return {"runs": len(R), "completed": sum(bool(r.get("completed")) for r in R), "errors": [r["error"] for r in R if r.get("error")],
            "safety_events": sorted({e for r in ok for e in r.get("safety_events", [])}),
            "torque_warned": sum(bool(r.get("torque_warnings")) for r in ok) if any("torque_warnings" in r for r in ok) else None,
            "torque_peak_ratio": max(v("torque_warning_peak_ratio"), default=None),
            **{k: v(k) for k in ("lag_s", "tool_dev_max_m", "tool_dev_max_lag_removed_m", "tool_path_dev_max_m", "start_latency_s", "added_duration_s")}}


def main(a):
    import os
    if a.collect_only:
        print(collect(a.results, a.runs)); return 0
    host = os.environ.get("URSIM_HOST")
    if not host:
        raise SystemExit("set URSIM_HOST to the controller's address (scripts/run/ursim_controller.sh start prints it)")
    try:
        print(run(host, a.results, a.runs, mode=os.environ.get("CONTROLLER_MODE", "stream")))
    except Stuck:
        return 3                                                   # restart the controller and run the same command again: it resumes
    return 0
