"""Robot model shared by every planner and by the gate: a URDF whose collision geometry is spheres, plus an optional
SRDF whose <disable_collisions> pairs are excluded from self-collision checking.

Forward kinematics is batched NumPy (float64), independent of every planner.
"""
from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

MOVABLE = ("revolute", "continuous", "prismatic")


def _floats(s, n, default=0.0):
    return np.array([float(x) for x in s.split()]) if s else np.full(n, default)


def _origin(el):
    o = el.find("origin") if el is not None else None
    xyz = _floats(o.get("xyz") if o is not None else None, 3)
    rpy = _floats(o.get("rpy") if o is not None else None, 3)
    return _tf(_rpy(rpy), xyz)


def _rpy(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _tf(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    return T


def _axis_angle(axis, ang):
    """(n,) angles about a unit axis -> (n, 3, 3)."""
    x, y, z = axis
    c, s = np.cos(ang), np.sin(ang); C = 1 - c
    R = np.empty((len(ang), 3, 3))
    R[:, 0, 0] = c + x * x * C; R[:, 0, 1] = x * y * C - z * s; R[:, 0, 2] = x * z * C + y * s
    R[:, 1, 0] = y * x * C + z * s; R[:, 1, 1] = c + y * y * C; R[:, 1, 2] = y * z * C - x * s
    R[:, 2, 0] = z * x * C - y * s; R[:, 2, 1] = z * y * C + x * s; R[:, 2, 2] = c + z * z * C
    return R


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    lower: float = -np.inf
    upper: float = np.inf
    velocity: float = np.inf


@dataclass
class Robot:
    urdf_path: Path
    joints: list[Joint]                       # every joint, parent before child
    root: str
    dof_names: list[str]                      # planned joints, in configuration order
    sphere_link: np.ndarray                   # (S,) link index of each sphere
    sphere_center: np.ndarray                 # (S, 3) in the link frame
    sphere_radius: np.ndarray                 # (S,)
    links: list[str]
    self_pairs: np.ndarray                    # (P, 2) sphere-index pairs checked for self-collision
    fixed_values: dict = field(default_factory=dict)  # movable joints that are not planned, held at these values

    @property
    def dof(self):
        return len(self.dof_names)

    def joint(self, name):
        return next(j for j in self.joints if j.name == name)

    @property
    def lower(self):
        return np.array([self.joint(n).lower for n in self.dof_names])

    @property
    def upper(self):
        return np.array([self.joint(n).upper for n in self.dof_names])

    @property
    def urdf_velocity(self):
        return np.array([self.joint(n).velocity for n in self.dof_names])

    def link_transforms(self, q):
        """q: (n, dof) -> {link: (n, 4, 4)} world transforms."""
        q = np.atleast_2d(np.asarray(q, float)); n = len(q)
        col = {name: i for i, name in enumerate(self.dof_names)}
        T = {self.root: np.broadcast_to(np.eye(4), (n, 4, 4))}
        for j in self.joints:
            P = T[j.parent] @ j.origin
            if j.type in MOVABLE:
                v = q[:, col[j.name]] if j.name in col else np.full(n, self.fixed_values.get(j.name, 0.0))
                M = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
                if j.type == "prismatic":
                    M[:, :3, 3] = v[:, None] * j.axis
                else:
                    M[:, :3, :3] = _axis_angle(j.axis, v)
                P = P @ M
            T[j.child] = P
        return T

    def spheres(self, q):
        """q: (n, dof) -> sphere centres (n, S, 3) in the world frame."""
        T = self.link_transforms(q)
        out = np.empty((len(np.atleast_2d(q)), len(self.sphere_radius), 3))
        for li, link in enumerate(self.links):
            idx = np.nonzero(self.sphere_link == li)[0]
            if len(idx):
                Tl = T[link]
                out[:, idx] = np.einsum("nij,sj->nsi", Tl[:, :3, :3], self.sphere_center[idx]) + Tl[:, None, :3, 3]
        return out

    def self_distance(self, q):
        """Minimum signed distance between sphere pairs checked for self-collision, (n,)."""
        if not len(self.self_pairs):
            return np.full(len(np.atleast_2d(q)), np.inf)
        c = self.spheres(q); a, b = self.self_pairs[:, 0], self.self_pairs[:, 1]
        d = np.linalg.norm(c[:, a] - c[:, b], axis=-1) - self.sphere_radius[a] - self.sphere_radius[b]
        return d.min(axis=1)

    def link_pose(self, q, link):
        return self.link_transforms(q)[link]


def load_robot(urdf, srdf=None, joints=None, fixed_values=None, ignore_adjacent=False):
    """Parse a spherized URDF.

    joints: the planned joints in configuration order (default: every movable, non-mimic joint in tree order).
    ignore_adjacent: also skip self-collision between bodies joined by a movable joint (off by default: VAMP's generator
    skips only what the SRDF lists, plus links on one rigid body).
    """
    urdf = Path(urdf)
    root_el = ET.fromstring(urdf.read_text())
    J = []
    for j in root_el.findall("joint"):
        ax = j.find("axis"); lim = j.find("limit")
        a = _floats(ax.get("xyz") if ax is not None else None, 3)
        a = a / np.linalg.norm(a) if np.linalg.norm(a) > 0 else np.array([1.0, 0, 0])
        jt = Joint(j.get("name"), j.get("type"), j.find("parent").get("link"), j.find("child").get("link"), _origin(j), a)
        if lim is not None and jt.type in ("revolute", "prismatic"):
            jt.lower, jt.upper = float(lim.get("lower", "-inf")), float(lim.get("upper", "inf"))
        if lim is not None and lim.get("velocity"):
            jt.velocity = float(lim.get("velocity"))
        jt.mimic = j.find("mimic") is not None
        J.append(jt)
    children = {j.child for j in J}
    link_names = [l.get("name") for l in root_el.findall("link")]
    roots = [l for l in link_names if l not in children]
    if len(roots) != 1:
        raise ValueError(f"{urdf}: expected one root link, found {roots}")
    order, frontier = [], [roots[0]]
    while frontier:
        p = frontier.pop(0)
        for j in J:
            if j.parent == p:
                order.append(j); frontier.append(j.child)
    dof_names = list(joints) if joints else [j.name for j in order if j.type in MOVABLE and not j.mimic]
    missing = set(dof_names) - {j.name for j in order if j.type in MOVABLE}
    if missing:
        raise ValueError(f"{urdf}: planned joints not found or not movable: {sorted(missing)}")

    links, s_link, s_c, s_r = [], [], [], []
    for l in root_el.findall("link"):
        name = l.get("name")
        sph = [(c, c.find("geometry/sphere")) for c in l.findall("collision")]
        sph = [(c, s) for c, s in sph if s is not None]
        if not sph:
            continue
        links_i = len(links); links.append(name)
        for c, s in sph:
            r = float(s.get("radius"))
            if r <= 0:
                continue
            s_link.append(links_i); s_c.append(_origin(c)[:3, 3]); s_r.append(r)
    if not s_r:
        raise ValueError(f"{urdf}: no <sphere> collision geometry; planner-bench needs a spherized URDF")
    other = [l.find("collision/geometry") for l in root_el.findall("link")]
    nonsphere = sum(1 for g in other if g is not None and g.find("sphere") is None)

    # Self-collision pairs follow VAMP's robot generator (Cricket): links joined by fixed joints form one rigid body
    # and are never checked against each other, and an SRDF <disable_collisions> pair applies to the two whole bodies.
    body = {}

    def find(x):
        while body.get(x, x) != x:
            x = body[x]
        return x
    for j in order:
        if j.type == "fixed":
            body[find(j.child)] = find(j.parent)
    skip = set()
    if srdf:
        for d in ET.fromstring(Path(srdf).read_text()).findall("disable_collisions"):
            skip.add(frozenset((find(d.get("link1")), find(d.get("link2")))))
    if ignore_adjacent:
        skip |= {frozenset((find(j.parent), find(j.child))) for j in order}
    s_link = np.array(s_link)
    pairs = []
    for a in range(len(links)):
        for b in range(a + 1, len(links)):
            ba, bb = find(links[a]), find(links[b])
            if ba == bb or frozenset((ba, bb)) in skip:
                continue
            ia, ib = np.nonzero(s_link == a)[0], np.nonzero(s_link == b)[0]
            pairs += [(x, y) for x in ia for y in ib]
    rob = Robot(urdf, order, roots[0], dof_names, s_link, np.array(s_c), np.array(s_r), links,
                np.array(pairs, int).reshape(-1, 2), dict(fixed_values or {}))
    rob.nonsphere_collision_links = nonsphere
    return rob


def strip_mimic(urdf_text):
    """URDF text without <mimic> tags (some loaders reject a mimic whose leader is fixed)."""
    return re.sub(r"<mimic\b[^>]*?(/>|>\s*</mimic>)", "", urdf_text)
