"""CAD interop for the HAND20 builders. No export or filesystem side effects."""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
import re
from typing import Any

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf

from .skeleton import LINKS, Pose, delta

PROCESSES = ('print', 'buy', 'machine', 'cast', 'textile', 'reference')
SKINS = ('balanced', 'organic', 'mechanical')
GROUPS = ('finger', 'thumb', 'palm', 'drive', 'transmission', 'electronics', *SKINS)


def _shape(value: cq.Shape | cq.Workplane) -> cq.Shape:
    if isinstance(value, cq.Shape):
        return value
    if isinstance(value, cq.Workplane):
        items = value.vals()
        if items and all(isinstance(obj, cq.Shape) for obj in items):
            return items[0] if len(items) == 1 else cq.Compound.makeCompound(items)
    raise TypeError('Expected a CadQuery shape or populated shape workplane')


def place(shape: cq.Shape | cq.Workplane, T: np.ndarray) -> cq.Shape:
    """Apply a proper rigid transform, preserving exact analytic B-rep surfaces."""
    a = np.asarray(T, dtype=float)
    if a.shape != (4, 4) or not np.isfinite(a).all():
        raise ValueError('Expected a finite 4 by 4 transform')
    R = a[:3, :3]
    if not (np.allclose(a[3], [0, 0, 0, 1], rtol=0, atol=1e-8)
            and np.allclose(R.T @ R, np.eye(3), rtol=0, atol=1e-8)
            and np.linalg.det(R) > 0):
        raise ValueError('Expected a rigid transform without reflection or scale')
    tr = gp_Trsf()
    tr.SetValues(*a[:3].ravel().tolist())
    return _shape(shape).moved(cq.Location(tr))


@dataclass(frozen=True, eq=False)
class Part:
    """One physical instance. Builders supply shapes already in neutral world mm."""

    name: str
    link: str
    shape: cq.Shape | cq.Workplane
    material: str
    process: str
    color: str
    group: str
    meta: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not re.fullmatch(r'[a-z][a-z0-9_]*', self.name):
            raise ValueError(f'Invalid part name {self.name!r}, use lowercase snake_case')
        if self.link not in LINKS:
            raise ValueError(f'{self.name} has unknown link {self.link!r}')
        if self.process not in PROCESSES or self.group not in GROUPS:
            raise ValueError(f'{self.name} has unknown process or group {self.process!r}, {self.group!r}')
        if not re.fullmatch(r'#[0-9a-fA-F]{6}', self.color):
            raise ValueError(f'{self.name} needs sRGB #RRGGBB')
        if not isinstance(self.material, str) or not self.material.strip():
            raise ValueError(f'{self.name} needs a material')
        if not isinstance(self.meta, dict):
            raise TypeError(f'{self.name} needs a metadata dictionary')
        json.dumps(self.meta, allow_nan=False)
        object.__setattr__(self, 'shape', _shape(self.shape))

    def posed(self, pose: Pose) -> Part:
        """Displace a neutral part once. For batches reuse a single delta(pose)."""
        return replace(self, shape=place(self.shape, delta(pose)[self.link]))


def face_approach(a: cq.Face, link_a: str, b: cq.Face, link_b: str,
                  p: Pose = 'neutral') -> dict[str, Any]:
    """Measure the closest points of two designated outward-facing pad faces.

    Supply trimmed faces of the neutral world solids. A boundary solution
    flags possible edge contact. Zero unsigned distance alone cannot tell
    tangency from penetration. Shared face normals at seams may be ambiguous.
    """
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape

    if not isinstance(a, cq.Face) or not isinstance(b, cq.Face):
        raise TypeError('Select one exterior face on each neutral pad')
    D = delta(p)
    fa, fb = place(a, D[link_a]), place(b, D[link_b])
    query = BRepExtrema_DistShapeShape(fa.wrapped, fb.wrapped)
    if not query.IsDone() or query.NbSolution() == 0:
        raise ValueError('Closest points could not be determined on the selected faces')
    pa = np.array(query.PointOnShape1(1).Coord())
    pb = np.array(query.PointOnShape2(1).Coord())
    na = np.array(fa.normalAt(tuple(pa)).toTuple())
    nb = np.array(fb.normalAt(tuple(pb)).toTuple())
    supports = (cq.Shape.cast(query.SupportOnShape1(1)).ShapeType(),
                cq.Shape.cast(query.SupportOnShape2(1)).ShapeType())
    return {
        'distance_mm': float(query.Value()),
        'points_mm': [pa.tolist(), pb.tolist()],
        'normals': [na.tolist(), nb.tolist()],
        'angle_deg': float(np.rad2deg(np.arccos(np.clip(na @ nb, -1., 1.)))),
        'facing_mm': [float(na @ (pb - pa)), float(nb @ (pa - pb))],
        'on_boundary': supports != ('Face', 'Face'),
        'solutions': query.NbSolution(),
    }
