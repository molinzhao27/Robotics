"""The space inside a finished Pearl skin, as one closed solid in palm world mm (+Y to the fingers, +Z back of the hand).

The input is the exported `organic_skin` part itself, STEP or BREP, neutral pose, with its lip. Taking that solid out of a
block leaves its inside with the lip groove already in it, so nothing is copied from the solver or from the collar and a new
export needs no manual change. Below the hem the opening runs straight on to `END`, for the run-off band and the foot.
"""
from __future__ import annotations
import hashlib
from pathlib import Path
import cadquery as cq
import numpy as np
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools

SHRINK = 1.004                  # linear, as in handcad.organic_tooling. An assumption, measure your own material
END = -26.                      # bottom of the wrist extension
HEM = -3.0                      # just above the finished hem (-3.05), where the rolled edge starts


def load(path):
    """One closed skin solid at nominal size, and what it was."""
    path = Path(path); kind = path.suffix.lower()
    if kind in ('.step', '.stp'): s = cq.importers.importStep(str(path)).val()
    elif kind == '.brep': s = cq.Shape.importBrep(str(path))
    else: raise ValueError('the skin must be a STEP or BREP file, a mesh is not exact enough')
    if len(s.Solids()) != 1 or not s.isValid(): raise ValueError(f'{path.name}: {len(s.Solids())} solids, valid {s.isValid()}')
    s = s.Solids()[0]; b = s.BoundingBox()
    if not (170 < b.ymax < 225 and -5 < b.ymin < -2 and 130 < b.xlen < 190): raise ValueError(f'{path.name} is not the neutral Pearl skin in palm world mm')
    return s, dict(file=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(), bytes=path.stat().st_size)


def _slab(y0, y1): return cq.Solid.makeBox(400, y1 - y0, 200, cq.Vector(-200, y0, -100))


def level(s, y, tol=1e-6): return [f for f in s.Faces() if f.geomType() == 'PLANE' and abs(f.Center().y - y) < tol and abs(f.normalAt().y) > .999]


def cavity(skin, scale=SHRINK, end=END):
    """(inside of the skin with its lip groove, wrist outline just above the hem), both at mould scale."""
    s = skin.scale(scale); y = HEM * scale; rest = _slab(y, 260.).cut(s).Solids()
    if len(rest) != 2: raise ValueError(f'the skin does not close off one inside at the hem, {len(rest)} spaces')
    body = min(rest, key=lambda q: q.BoundingBox().xlen); foot = level(body, y)
    if len(foot) != 1 or foot[0].innerWires(): raise ValueError('the wrist opening is not one clean outline')
    wire = foot[0].outerWire(); body = body.fuse(cq.Solid.extrudeLinear(_smooth(wire, end, -.02), [], cq.Vector(0, y + .3 - end, 0)))     # .02 in, so no faces coincide
    if len(body.Solids()) != 1 or not body.isValid(): raise ValueError('the inside is not one valid solid')
    return body.Solids()[0], wire


def _smooth(wire, y, gap=0., n=96):
    """One smooth closed curve at height y, `gap` outside a wrist outline. Offsetting the outline leaves edges too short for STEP."""
    p = np.array([q.toTuple() for q in wire.positions(np.arange(n) / n)])[:, [0, 2]]; d = np.roll(p, -1, 0) - np.roll(p, 1, 0)
    out = np.c_[d[:, 1], -d[:, 0]] / np.linalg.norm(d, axis=1)[:, None]; out *= np.sign((out * (p - p.mean(0))).sum()); p = p + gap * out
    return cq.Wire.assembleEdges([cq.Edge.makeSpline([cq.Vector(x, y, z) for x, z in p], periodic=True)])


def mesh(shape, tol=.03, ang=.3):
    """Triangles, asked for `tol` mm. The mesher can miss that several times over on long patches, so the export measures it.
    `cq.tessellate` and `exportStl` read a tolerance as a share of the edge length by default, up to 0.6 mm wrong here."""
    import trimesh
    BRepTools.Clean_s(shape.wrapped); BRepMesh_IncrementalMesh(shape.wrapped, tol, False, ang, False); v, f = shape.tessellate(tol, ang)
    m = trimesh.Trimesh([p.toTuple() for p in v], f); m.merge_vertices(); m.update_faces(m.nondegenerate_faces(height=1e-9)); return m
