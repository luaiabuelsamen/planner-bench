"""Scenes: boxes, spheres and cylinders, each with a position and an orientation quaternion (x, y, z, w).

The gate measures exact signed distances to these shapes. A planner may represent a shape more conservatively (VAMP
checks cylinders as capsules; cuRobo gets each cylinder as its bounding box). That can only make it refuse more, never
let a colliding trajectory through the gate.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


def quat_to_matrix(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_euler_xyz(R):
    """Euler angles (roll, pitch, yaw) with R = Rz(yaw) Ry(pitch) Rx(roll), the convention of VAMP's Cuboid/Cylinder."""
    pitch = np.arcsin(-np.clip(R[2, 0], -1, 1))
    if abs(np.cos(pitch)) > 1e-9:
        return np.array([np.arctan2(R[2, 1], R[2, 2]), pitch, np.arctan2(R[1, 0], R[0, 0])])
    return np.array([np.arctan2(-R[1, 2], R[1, 1]), pitch, 0.0])


@dataclass
class Box:
    position: np.ndarray
    half_extents: np.ndarray
    quat_xyzw: np.ndarray = field(default_factory=lambda: np.array([0.0, 0, 0, 1]))
    name: str = ""

    def distance(self, p):
        R = quat_to_matrix(self.quat_xyzw)
        local = (np.asarray(p) - self.position) @ R          # world -> box frame (R orthonormal)
        d = np.abs(local) - self.half_extents
        outside = np.linalg.norm(np.maximum(d, 0), axis=-1)
        inside = np.minimum(d.max(axis=-1), 0)
        return outside + inside


@dataclass
class Sphere:
    position: np.ndarray
    radius: float
    name: str = ""

    def distance(self, p):
        return np.linalg.norm(np.asarray(p) - self.position, axis=-1) - self.radius


@dataclass
class Cylinder:
    """Axis along the local z axis, centred on position; length is the full height."""
    position: np.ndarray
    radius: float
    length: float
    quat_xyzw: np.ndarray = field(default_factory=lambda: np.array([0.0, 0, 0, 1]))
    name: str = ""

    def distance(self, p):
        R = quat_to_matrix(self.quat_xyzw)
        local = (np.asarray(p) - self.position) @ R
        dr = np.linalg.norm(local[..., :2], axis=-1) - self.radius
        dz = np.abs(local[..., 2]) - self.length / 2
        outside = np.hypot(np.maximum(dr, 0), np.maximum(dz, 0))
        return outside + np.minimum(np.maximum(dr, dz), 0)


@dataclass
class Scene:
    boxes: list = field(default_factory=list)
    spheres: list = field(default_factory=list)
    cylinders: list = field(default_factory=list)

    @property
    def shapes(self):
        return [*self.boxes, *self.spheres, *self.cylinders]

    def distance(self, p):
        """Signed distance from points (..., 3) to the nearest obstacle (inf with no obstacles)."""
        p = np.asarray(p, float)
        if not self.shapes:
            return np.full(p.shape[:-1], np.inf)
        return np.min([s.distance(p) for s in self.shapes], axis=0)

    @classmethod
    def from_dict(cls, d):
        d = d or {}
        q = lambda o: np.asarray(o.get("orientation_quat_xyzw", o.get("quat_xyzw", [0, 0, 0, 1])), float)
        return cls(
            boxes=[Box(np.asarray(o["position"], float), np.asarray(o["half_extents"], float), q(o), o.get("name", ""))
                   for o in d.get("box", d.get("boxes", []))],
            spheres=[Sphere(np.asarray(o["position"], float), float(o["radius"]), o.get("name", ""))
                     for o in d.get("sphere", d.get("spheres", []))],
            cylinders=[Cylinder(np.asarray(o["position"], float), float(o["radius"]), float(o["length"]), q(o), o.get("name", ""))
                       for o in d.get("cylinder", d.get("cylinders", []))])

    def to_dict(self):
        L = lambda a: [float(x) for x in a]
        return {"box": [{"name": b.name, "position": L(b.position), "half_extents": L(b.half_extents), "orientation_quat_xyzw": L(b.quat_xyzw)} for b in self.boxes],
                "sphere": [{"name": s.name, "position": L(s.position), "radius": float(s.radius)} for s in self.spheres],
                "cylinder": [{"name": c.name, "position": L(c.position), "radius": float(c.radius), "length": float(c.length),
                              "orientation_quat_xyzw": L(c.quat_xyzw)} for c in self.cylinders]}
