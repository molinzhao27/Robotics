"""Shared CadQuery construction helpers. Distances are in millimetres."""

from __future__ import annotations

from dataclasses import dataclass
from math import pi

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf

from deskarm.geometry import rotate, translate

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
M2 = 2.45
M3 = 3.45
PILOT = 2.62  # tune the pilot on the coupon and pre-thread off the robot
HORN_BCD = 14.0
HORN_CENTER = 7.7
INK = "1c1f22"
SHELL = "e4eceb"
COPPER = "ef8747"
STEEL = "535860"
PAD = "e6e6df"
METAL = "43464c"
BRASS = "d8a246"
WHITE = "ebebe7"
BLACK = "272a2e"
PETG = "222528"
TPU = "57b86a"
ELASTOMER = "393d42"  # same 95A as the tips, shown dark at the desk
PRINT = {
    ELASTOMER: "TPU 95A",
    TPU: "TPU 95A",
    WHITE: "White PLA",
    BLACK: "Black PLA",
    PETG: "Black PETG",
}


def box(x1, x2, y1, y2, z1, z2, fillet=0, axis="Z"):
    result = cq.Solid.makeBox(x2 - x1, y2 - y1, z2 - z1, (x1, y1, z1))
    if fillet:
        result = cq.Workplane(obj=result).edges("|" + axis).fillet(fillet).val()
    return result


def cyl(r, start, end, d=Z, a=0, b=0):
    """Cylinder along d. a, b are remaining coordinates in alphabetical order."""
    p = {X: (start, a, b), Y: (a, start, b), Z: (a, b, start)}[d]
    return cq.Solid.makeCylinder(r, end - start, p, d)


def bore(diameter, start, end, d=Z, a=0, b=0):
    return cyl(diameter / 2, start, end, d, a, b)


def poly(pts, start, end, d=Z):
    def vector(a, b):
        return cq.Vector(*{X: (start, a, b), Y: (a, start, b), Z: (a, b, start)}[d])

    return cq.Solid.extrudeLinear(
        cq.Wire.makePolygon([vector(*pt) for pt in pts], close=True),
        [],
        cq.Vector(*d).multiply(end - start),
    )


def union(*shapes):
    return shapes[0].fuse(*shapes[1:]).clean() if len(shapes) > 1 else shapes[0]


def subtract(s, *tools):
    return s.cut(*tools).clean() if tools else s


def drill_horn(shape, d, start, end, a=0, b=0, centre=HORN_CENTER, recess=None):
    """The four M2s hold the printed part. Access to the original centre screw stays open."""
    r = HORN_BCD / 2
    tools = [bore(centre, start, end, d, a, b)]
    for u, v in [(r, 0), (0, r), (-r, 0), (0, -r)]:
        tools.append(bore(M2, start, end, d, a + u, b + v))
        if recess:
            tools.append(bore(4.9, *recess, d, a + u, b + v))
    return subtract(shape, *tools)


def transform(shape, pose):
    tr = gp_Trsf()
    tr.SetValues(*np.array(pose[:3, :], dtype=float).ravel())
    return shape.moved(cq.Location(tr))


def rot(axis, angle):
    return rotate(axis, angle * pi / 180)


T = translate


@dataclass
class Item:
    name: str
    body: str
    shape: cq.Shape
    pose: np.ndarray
    color: str
    up: str | None
    mass_g: float | None
    group: str
    note: str

    @property
    def local(self):
        return transform(self.shape, self.pose)

    def bed_pose(self):
        turn = {
            "+Z": np.eye(4),
            "-Z": rot("x", 180),
            "+X": rot("y", -90),
            "-X": rot("y", 90),
            "+Y": rot("x", 90),
            "-Y": rot("x", -90),
        }[self.up]
        part = transform(self.shape, turn)
        b = part.BoundingBox()
        return T(-(b.xmin + b.xmax) / 2, -(b.ymin + b.ymax) / 2, -b.zmin) @ turn


class Design:
    def __init__(self):
        self.items = []

    def add(self, name, body, shape, color, *, pose=None, up=None, grams=None, group="", note=""):
        if pose is None:
            pose = np.eye(4)
        if up:
            assert color in PRINT
            assert len(shape.Solids()) == 1 and shape.isValid(), f"{name}: expected one valid solid"
        else:
            assert grams is not None
        self.items.append(Item(name, body, shape, pose, color, up, grams, group, note))
