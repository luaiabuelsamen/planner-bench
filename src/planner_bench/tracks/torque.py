"""Payload and torque feasibility: joint torques by inverse dynamics on the trajectories already stored.

For every run that passed the gate, the trajectory that would be executed (slowed down if that is what passed) goes
through the recursive Newton-Euler algorithm (Pinocchio) at 1 kHz, with a point mass of 0, 1, 3 and 5 kg at the
origin of the setup's end-effector link, and the peak of |torque| / limit over joints and time is recorded.

What the model is, and is not:
  - Link masses, centres of mass, inertia tensors and torque limits come from the manufacturers' description files
    (dynamics_models/, written by scripts/sets/make_dynamics_models.py, which names the source of each). They were not
    identified on a robot here. The Panda's are the identification of Gaz et al. that Franka's own file ships and
    calls "not official".
  - The benchmark's own URDFs are used for kinematics only. Their inertials are not used for the arm (the UR5e sets'
    files carried UR5 masses until v0.6); links the manufacturer's file does not have (a gripper) keep the set file's inertials.
    Before any torque is computed the two models are checked to be the same mechanism (`match`).
  - Rigid bodies only: no joint friction, no motor or gear inertia, no cable forces. Real torques are higher.
  - Velocity and acceleration are the ones the gate judges: central differences of the 1 kHz positions at the gate's
    step (gate.position_derivatives, 2 ms), for every planner. (Up to v0.5: the planner's own where it supplied them.)
  - A joint without a manufacturer's limit (the rail) is computed but not judged.
A payload counts as within the robot's rating when the gripper in the model plus the payload is at most the rated
payload (RATED_KG, from the manufacturers' datasheets).
"""
from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .. import gate
from ..traj import slow_down

MODELS = Path(__file__).resolve().parents[1] / "dynamics_models"
PAYLOADS_KG = (0.0, 1.0, 3.0, 5.0)
# which manufacturer model each robot file of the benchmark is checked against, and that robot's rated payload
ROBOTS = {"ur5e_spherized.urdf": "ur5e", "ur5e_rail_spherized.urdf": "ur5e", "ur5_spherized.urdf": "ur5", "panda_spherized.urdf": "panda"}
RATED_KG = {"ur5e": 5.0, "ur5": 5.0, "panda": 3.0}
SOURCE = {"ur5e": "Universal Robots ur_description 2.5.0: config/ur5e/physical_parameters.yaml and joint_limits.yaml",
          "ur5": "Universal Robots ur_description 2.5.0: config/ur5/physical_parameters.yaml and joint_limits.yaml",
          "panda": "franka_description (frankaemika/franka_ros, develop): robots/common/inertial.yaml (the identification of Gaz et al., "
                   "RA-L 2019; the file says these are not official values) and robots/panda/joint_limits.yaml"}


def _pin():
    import pinocchio
    return pinocchio


def _chain_xml(text, dof_names, drop_inertial=()):
    """URDF text -> the same tree with every joint outside dof_names made fixed, continuous joints made revolute (one
    coordinate each), and the inertials of the links in drop_inertial removed."""
    root = ET.fromstring(text)
    for j in root.findall("joint"):
        for m in j.findall("mimic"):
            j.remove(m)
        if j.get("name") not in dof_names:
            j.set("type", "fixed")
        elif j.get("type") == "continuous":
            j.set("type", "revolute")
            lim = j.find("limit") if j.find("limit") is not None else ET.SubElement(j, "limit")
            lim.set("lower", "-1e9"); lim.set("upper", "1e9"); lim.set("effort", lim.get("effort", "0")); lim.set("velocity", lim.get("velocity", "0"))
    for l in root.findall("link"):
        if l.get("name") in drop_inertial:
            for el in l.findall("inertial"):
                l.remove(el)
    return ET.tostring(root, encoding="unicode")


@dataclass
class Dynamics:
    model: object               # Pinocchio model of the set's robot: its kinematics, the manufacturer's inertias
    unit: object                # the same with 1 kg at the end-effector origin
    cols: np.ndarray            # configuration column of each Pinocchio joint
    limit: np.ndarray           # torque limit per configuration column (nan: no manufacturer's limit, not judged)
    robot: str
    gripper_kg: float
    kept_links: list            # links whose inertials are the set file's (not in the manufacturer's model)

    def rated(self, payload_kg):
        return bool(self.gripper_kg + payload_kg <= RATED_KG[self.robot] + 1e-9)

    def torques(self, q, qd, qdd, payload_kg=0.0):
        """(n, dof) joint torques (N m; N for a prismatic joint) along a trajectory, in the setup's joint order."""
        pin = _pin()
        q, qd, qdd = (np.atleast_2d(np.asarray(x, float))[:, self.cols] for x in (q, qd, qdd))
        d0, d1 = self.model.createData(), self.unit.createData()
        t0 = np.empty_like(q); t1 = np.empty_like(q)
        for i in range(len(q)):
            t0[i] = pin.rnea(self.model, d0, q[i], qd[i], qdd[i])
            if payload_kg:
                t1[i] = pin.rnea(self.unit, d1, q[i], qd[i], qdd[i])
        tau = t0 + payload_kg * (t1 - t0) if payload_kg else t0    # torque is affine in a point mass at a fixed place
        out = np.empty_like(tau); out[:, self.cols] = tau
        return out

    def peak_ratios(self, q, qd, qdd, payloads=PAYLOADS_KG):
        """Per payload: (peak |torque| / limit over judged joints and time, the joint it occurs on)."""
        pin = _pin()
        q, qd, qdd = (np.atleast_2d(np.asarray(x, float))[:, self.cols] for x in (q, qd, qdd))
        d0, d1 = self.model.createData(), self.unit.createData()
        t0 = np.empty_like(q); t1 = np.empty_like(q)
        for i in range(len(q)):
            t0[i] = pin.rnea(self.model, d0, q[i], qd[i], qdd[i]); t1[i] = pin.rnea(self.unit, d1, q[i], qd[i], qdd[i])
        lim = self.limit[self.cols]; judged = np.isfinite(lim)
        out = []
        for m in payloads:
            r = np.abs(t0 + m * (t1 - t0))[:, judged] / lim[judged]
            k = int(np.argmax(r.max(axis=0)))
            out.append((float(r.max()), int(self.cols[np.nonzero(judged)[0][k]])))
        return out


def match(S, M, n=8, tol=1e-6, seed=0):
    """Check that Pinocchio models S (the benchmark's robot) and M (the manufacturer's) are the same mechanism, and
    return, per joint of M, (joint index in S, the constant placement of M's joint frame in S's joint frame).

    The two files may put their link frames differently; what must hold is that, with M's base placed on S's, every
    joint frame of M is rigidly attached to the same-named joint frame of S at every configuration."""
    pin = _pin()
    base = next((M.frames[i].name for i in range(len(M.frames))
                 if M.frames[i].parentJoint == 0 and M.frames[i].type == pin.FrameType.BODY and S.existFrame(M.frames[i].name)
                 and M.frames[i].name != "world"), None)
    if base is None:
        raise ValueError("no link of the manufacturer's base is in the benchmark's model")
    common = [n_ for n_ in M.names[1:] if S.existJointName(n_)]
    if len(common) != M.njoints - 1:
        raise ValueError(f"joints of the manufacturer's model not in the benchmark's: {sorted(set(M.names[1:]) - set(common))}")
    rng = np.random.default_rng(seed); dS, dM = S.createData(), M.createData(); X = {}
    for k in range(n):
        qm = rng.uniform(-2, 2, M.nq)
        qs = rng.uniform(-0.5, 0.5, S.nq)
        for name in common:
            qs[S.joints[S.getJointId(name)].idx_q] = qm[M.joints[M.getJointId(name)].idx_q]
        pin.framesForwardKinematics(S, dS, qs); pin.framesForwardKinematics(M, dM, qm)
        B = dS.oMf[S.getFrameId(base)] * dM.oMf[M.getFrameId(base)].inverse()
        for name in common:
            x = dS.oMi[S.getJointId(name)].inverse() * B * dM.oMi[M.getJointId(name)]
            if name in X:
                err = np.abs(x.homogeneous - X[name].homogeneous).max()
                if err > tol:
                    raise ValueError(f"the two models differ at {name}: its frame moves by {err:.2e} between configurations")
            else:
                X[name] = x
    return {M.getJointId(name): (S.getJointId(name), X[name]) for name in common}


def build(robot, robot_cfg, model_name=None, set_text=None):
    """The Dynamics of a setup's robot. robot: the shared Robot; robot_cfg: the setup's robot section."""
    pin = _pin()
    name = model_name or ROBOTS.get(Path(robot_cfg["urdf"]).name)
    if name is None:
        raise ValueError(f"no manufacturer's dynamics model is registered for {Path(robot_cfg['urdf']).name}")
    fixed = {k: v for k, v in (robot.fixed_values or {}).items() if abs(v) > 0}
    if fixed:
        raise ValueError(f"unplanned joints held away from zero are not supported here: {fixed}")
    M = pin.buildModelFromXML(_chain_xml((MODELS / f"{name}.urdf").read_text(), robot.dof_names))
    text = set_text or Path(robot_cfg["urdf"]).read_text()
    m_links = {f.name for f in M.frames}
    S = pin.buildModelFromXML(_chain_xml(text, robot.dof_names, drop_inertial=m_links))
    for jid, (sid, X) in match(S, M).items():
        S.inertias[sid] = S.inertias[sid] + X.act(M.inertias[jid])
    cols = np.array([robot.dof_names.index(n) for n in S.names[1:]])
    if sorted(cols) != list(range(robot.dof)) or S.nq != robot.dof:
        raise ValueError("planned joints and model joints differ")
    limit = np.full(robot.dof, np.nan)
    for jid in range(1, M.njoints):
        e = float(M.effortLimit[M.joints[jid].idx_v])
        if e > 0:
            limit[robot.dof_names.index(M.names[jid])] = e
    ee = robot_cfg.get("end_effector") or robot.joints[-1].child
    f = S.frames[S.getFrameId(ee)]
    unit = S.copy(); unit.inertias[f.parentJoint] = unit.inertias[f.parentJoint] + pin.Inertia(1.0, f.placement.translation, np.zeros((3, 3)))
    kept = [l.get("name") for l in ET.fromstring(text).findall("link") if l.get("name") not in m_links and l.find("inertial/mass") is not None
            and float(l.find("inertial/mass").get("value")) > 0]
    last = S.njoints - 1
    grip = sum(float(l.find("inertial/mass").get("value")) for l in ET.fromstring(text).findall("link")
               if l.get("name") in kept and S.frames[S.getFrameId(l.get("name"))].parentJoint == last)
    # the manufacturer's own tool (the Panda's hand is in Franka's file) also counts against the rating
    tool = {"panda": ("panda_hand", "panda_leftfinger", "panda_rightfinger")}.get(name, ())
    grip += sum(float(l.find("inertial/mass").get("value")) for l in ET.fromstring((MODELS / f"{name}.urdf").read_text()).findall("link")
                if l.get("name") in tool and l.find("inertial/mass") is not None)
    return Dynamics(S, unit, cols, limit, name, float(grip), kept)


def executed(pdir, timing_rec, result_rec, lower=None, upper=None, from_knots=False):
    """The trajectory a solved run would execute: as stored, or slowed by the factor the gate applied (with the joint
    limits, as the gate slows it: traj.slow_down)."""
    from ..runner import load_traj
    tr = load_traj(Path(pdir) / timing_rec["file"])
    s = (result_rec.get("R2") or {}).get("scale")
    return slow_down(tr, s, lower, upper, from_knots) if s and not result_rec["R1"]["valid"] else tr


def run_planner(dyn, pdir, result_planner, lower=None, upper=None, from_knots=False):
    """Records for one planner on one set: one per run that passed the gate."""
    meta = json.loads((Path(pdir) / "timings.json").read_text())
    files = {(r["query"], r.get("seed", 0)): r for r in meta.get("records", []) if r.get("returned")}
    out = []
    for r in result_planner.get("records") or []:
        if not r.get("solved_r2"):
            continue
        tr = executed(pdir, files[(r["query"], r.get("seed", 0))], r, lower, upper, from_knots)
        # velocity and acceleration from the positions at the gate's step, as the gate judges them (decision 2)
        # on the padded positions, as the gate judges them (G3): the rest before and after is part of the motion
        qp = gate.padded(tr.q); qd, qdd, _ = gate.position_derivatives(qp)
        h = gate.H_STEP
        pk = dyn.peak_ratios(qp[h:len(qp) - h], qd, qdd)
        out.append({"query": r["query"], "scene": r["scene"], "seed": r.get("seed", 0), "duration_s": tr.duration,
                    "peak_ratio": [p[0] for p in pk], "peak_joint": [p[1] for p in pk]})
    return out


def _job(args):
    from ..config import load_setup
    setup_path, subset, pdir, rp = args
    setup = load_setup(setup_path, subset)
    return run_planner(build(setup.robot, setup.robot_cfg), pdir, rp, setup.robot.lower, setup.robot.upper, gate.jerk_judged(setup.limits))


def store(setup_path, subset, pdir, result_planner):
    """Torque records of one planner on one set, written next to its trajectories (pdir/torque.json) so that a run that
    deletes its trajectories after measuring can compute them first (scripts/run/plan.sh). run() uses them."""
    recs = _job((str(setup_path), subset, str(pdir), result_planner))
    (Path(pdir) / "torque.json").write_text(json.dumps({"records": recs}))
    return recs


def run(results_dir="results", runs_dir="runs", sets=None, jobs=1, label=None):
    """Every solved run of every planner in results/<set>.json whose robot has a dynamics model -> results/tracks/torque.json.
    sets: recompute only these; the other sets of an existing torque.json are kept as they are, each with the run it
    rests on (`rests_on`). A planner whose runs directory holds torque.json (store()) is read from it."""
    from .. import tables
    from ..config import load_setup
    from . import write
    root = Path(__file__).resolve().parents[1]
    results = tables.load_results(results_dir)
    res = {"track": "torque", "payloads_kg": list(PAYLOADS_KG), "rated_payload_kg": RATED_KG, "source": SOURCE,
           "library": f"Pinocchio {_pin().__version__}, recursive Newton-Euler", "sets": {}, "gate": gate.rule_summary()}
    for st, r in results.items():
        if r.get("tier") != "full" or (sets and st not in sets):
            continue
        setup_path = root / "sets" / st / "setup.yaml"
        setup = load_setup(setup_path, r.get("subset"))
        dyn = build(setup.robot, setup.robot_cfg)
        names = [n for n, p in r["planners"].items() if (Path(runs_dir) / st / n / "timings.json").exists() and p.get("records")]
        stored = {n: json.loads((Path(runs_dir) / st / n / "torque.json").read_text())["records"]
                  for n in names if (Path(runs_dir) / st / n / "torque.json").exists()}
        args = [(str(setup_path), r.get("subset"), str(Path(runs_dir) / st / n), r["planners"][n]) for n in names if n not in stored]
        if jobs > 1:
            from concurrent.futures import ProcessPoolExecutor
            with ProcessPoolExecutor(jobs) as ex:
                computed = list(ex.map(_job, args))
        else:
            computed = [_job(a) for a in args]
        computed = dict(zip([n for n in names if n not in stored], computed))
        done = [stored.get(n, computed.get(n)) for n in names]
        res["sets"][st] = {"robot": dyn.robot, "gripper_kg": dyn.gripper_kg, "set_file_inertia_links": dyn.kept_links,
                           "torque_limit": [None if np.isnan(x) else float(x) for x in dyn.limit], "joints": setup.robot.dof_names,
                           "payload_within_rating": [dyn.rated(m) for m in PAYLOADS_KG],
                           "planners": {n: {"label": r["planners"][n].get("label"), "runs": len(r["planners"][n]["records"]), "records": d}
                                        for n, d in zip(names, done)},
                           "rests_on": label or r.get("note") or ""}
        print(f"torque: {st}: {sum(len(d) for d in done)} solved runs of {len(names)} planners", flush=True)
    prev = Path(results_dir) / "tracks" / "torque.json"
    if sets and prev.exists():                                   # keep the sets not recomputed, as they were
        for st, v in json.loads(prev.read_text()).get("sets", {}).items():
            if st not in res["sets"]:
                v.setdefault("rests_on", "R9 (run T1)"); res["sets"][st] = v
    return write("torque", res, results_dir)


def summarize(res, planner, sets=None):
    """Per payload, over the sets where that payload is within the robot's rating: (solved runs, runs within the torque
    limits, median peak ratio, largest peak ratio)."""
    out = []
    for i, m in enumerate(res["payloads_kg"]):
        v = [r["peak_ratio"][i] for st, s in res["sets"].items() if (not sets or st in sets) and s["payload_within_rating"][i]
             for r in (s["planners"].get(planner) or {}).get("records", [])]
        out.append({"payload_kg": m, "runs": len(v), "within": int(sum(x <= 1.0 for x in v)),
                    "median_ratio": float(np.median(v)) if v else None, "max_ratio": float(max(v)) if v else None})
    return out


def main(a):
    sets = [x.strip() for x in a.sets.split(",")] if getattr(a, "sets", None) else None
    print(run(a.results, a.runs, sets=sets, jobs=a.jobs, label=getattr(a, "label", None)))
    return 0
