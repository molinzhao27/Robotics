"""The relieved little fingertip cup: the stock solid with one cylinder cut out beside the motor. Lengths in mm.

The stock solid is read from the 416 STEP itself, not built again. The recipe is candidate A2 of the
padresolve233 study. `check` works on any stock and trimmed solid, so it also judges files read back later.

Local frame `little_dip`: origin on the last hinge, +Y to the tip, -X the motor side, +Z the back of the finger.
"""
from __future__ import annotations

from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepTools import BRepTools
from OCP.BRepTopAdaptor import BRepTopAdaptor_FClass2d
from OCP.gp import gp_Pnt, gp_Pnt2d
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT

from handcad.core import place
from slim import mechanical_digits as md

STOCK, RELIEVED = "plate_little_dip_cup", "plate_little_dip_cup_relief"
LINK, CORE = "little_dip", "little_dip_tip"
# The recipe of candidate A2.
RADIUS = 9.65                       # the stock mouth here is md.MOUTH_CAN_R, 8.55
X, Z, BLEND = (-12.0, -3.5), (-10.0, 6.2), 1.4
CANDIDATE = "plate_little_dip_cup_candA2_crescent_1p1mm.step"
CANDIDATE_SHA256 = "f9695972666ef82e9fdb866000c4e5d628a8ffdf85d3139b3a51c2547cea5982"
# Measured on that cut of the 416 cup. Another recipe or another cup does not land here.
VOLUME, REMOVED, FACES = 1062.864, 17.597, 132
FIT = 1e-4                          # surfaces that must be the same surface
VOLUME_FIT = .1                     # of the volume integrals on the cup's free-form faces, measured 0.065


class CupError(ValueError):
    """The solid is not the stock cup with only the relief taken out."""


def load(data: bytes) -> cq.Shape:
    """One solid from STEP bytes."""
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / "part.step"
        path.write_bytes(data)
        solids = cq.importers.importStep(str(path)).val().Solids()
    if len(solids) != 1:
        raise CupError(f"expected one solid, found {len(solids)}")
    return solids[0]


def cutter(radius: float = RADIUS) -> cq.Shape:
    """The recipe's cylinder about the hinge, clipped to the motor side, in the local frame."""
    round_ = cq.Workplane("YZ", origin=(X[0], 0, 0)).circle(radius).extrude(X[1] - X[0])
    clip = cq.Workplane("XY", origin=(sum(X) / 2, 0, sum(Z) / 2)).box(X[1] - X[0], 2 * radius + 2, Z[1] - Z[0])
    return round_.intersect(clip).edges(">X or >Z").fillet(BLEND).val()


def cut(stock: cq.Shape, frame, tool: cq.Shape | None = None) -> tuple[cq.Shape, dict]:
    """Cut in assembly coordinates, so faces the tool misses keep their exact surfaces and numbers."""
    tool = place(tool or cutter(), frame)
    op = BRepAlgoAPI_Cut(stock.wrapped, tool.wrapped)
    solids = cq.Shape(op.Shape()).Solids()
    if not op.IsDone() or len(solids) != 1:
        raise CupError(f"the cut left {len(solids)} solids")
    fate = Counter("removed" if op.IsDeleted(f.wrapped) else "trimmed" if op.Modified(f.wrapped).Size() else "same"
                   for f in stock.Faces())
    left = sum(op.Modified(f.wrapped).Size() for f in tool.Faces())
    return solids[0], {"stock_faces_same": fate["same"], "stock_faces_trimmed": fate["trimmed"],
                       "stock_faces_removed": fate["removed"], "cutter_faces_left": left}


# ---- measuring ---------------------------------------------------------------
def _box(shape):
    b = shape.BoundingBox()
    return np.array([[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]])


def _common(a, b) -> cq.Shape:
    return cq.Shape(BRepAlgoAPI_Common(a.wrapped, b.wrapped).Shape())


def _points(face, n=6, grid=12):
    """Points exactly on one face: along its edges, and a grid of its surface inside the outline."""
    out = [e.positionAt(t).toTuple() for e in face.Edges() for t in np.linspace(0, 1, n)
           if not BRep_Tool.Degenerated_s(e.wrapped)]
    inside, surface = BRepTopAdaptor_FClass2d(face.wrapped, 1e-7), BRepAdaptor_Surface(face.wrapped)
    u0, u1, v0, v1 = BRepTools.UVBounds_s(face.wrapped)
    for u in np.linspace(u0, u1, grid + 2)[1:-1]:
        for v in np.linspace(v0, v1, grid + 2)[1:-1]:
            if inside.Perform(gp_Pnt2d(u, v)) == TopAbs_IN:
                p = surface.Value(u, v)
                out.append((p.X(), p.Y(), p.Z()))
    return np.array(out)


def _same_faces(a, b, fit=FIT):
    """Pair faces of equal kind, area, centre and extent. Returns the unpaired faces of both."""
    def key(f):
        return np.r_[f.Area(), f.Center().toTuple(), _box(f).ravel()], f.geomType()
    left = [(key(f), f) for f in b]
    alone = []
    for f in a:
        k, kind = key(f)
        hit = next((i for i, ((o, other), _) in enumerate(left) if kind == other and abs(o - k).max() < fit), None)
        alone.append(f) if hit is None else left.pop(hit)
    return alone, [f for _, f in left]


def _off(P, shape) -> float:
    """Largest distance of the points from a surface."""
    return max(BRepExtrema_DistShapeShape(cq.Vertex.makeVertex(*map(float, p)).wrapped, shape).Value() for p in P)


def _rim(faces):
    """Width of the cut face across the wall, at heights along the motor side."""
    P = np.concatenate([_points(f, 40, 60) for f in faces])
    wide = [np.ptp(P[abs(P[:, 2] - z) < .15, 0]) for z in np.arange(-4., 4.1, .5)]
    return {"rim_area_mm2": round(sum(f.Area() for f in faces), 3),
            "rim_width_mm": [round(float(f(wide)), 3) for f in (min, np.median, max)]}


def check(stock: cq.Shape, new: cq.Shape, frame, tool: cq.Shape | None = None, *, recipe=True) -> dict:
    """Prove that `new` is `stock` minus the relief and nothing else. Both in assembly coordinates.

    Uses the two solids only. Together the parts below say: every point of `new` is in `stock`, and what is
    gone lies inside the cutter. So at any pose no gap to any other part can be smaller than with the stock cup.
    """
    tool, back = tool or cutter(), np.linalg.inv(frame)
    a, b = place(stock, back), place(new, back)
    if not new.isValid() or len(new.Solids()) != 1 or len(new.Shells()) != 1 or not new.Shells()[0].Closed():
        raise CupError("not one valid closed solid")
    va, vb = a.Volume(1e-6), b.Volume(1e-6)
    gone = _common(a, tool)
    vg, box = gone.Volume(1e-6), _box(gone)
    if vg > 0 and box[1, 1] >= md.BEAD[0]:
        raise CupError("the relief reaches the retention bead")
    if vg <= 0 or abs(va - vb - vg) > VOLUME_FIT:
        raise CupError(f"{va - vb:.3f} mm3 are gone, the relief holds {vg:.3f}")
    rest = _common(b, tool)
    if rest.Solids() and rest.Volume(1e-6) > VOLUME_FIT:
        raise CupError("material is left inside the relief")
    # Each Faces() call creates new Python wrappers. Keep the same objects for
    # the identity check on the retention bead below.
    stock_faces = a.Faces()
    old_only, new_only = _same_faces(stock_faces, b.Faces())
    solid, rim, worst = BRepClass3d_SolidClassifier(a.wrapped), [], 0.
    for f in new_only:
        P = _points(f)
        off = _off(P, tool.Shells()[0].wrapped)
        if off <= FIT:
            rim.append(f)
            for p in P:                              # the cut runs through the stock cup, never beside it
                solid.Perform(gp_Pnt(*map(float, p)), FIT)
                if solid.State() == TopAbs_OUT:
                    raise CupError(f"material outside the stock cup at {np.round(p, 3).tolist()}")
        else:                                        # else it must be a smaller piece of one stock face
            some = P[::max(1, len(P) // 4)]
            source = min(old_only, key=lambda g: _off(some, g.wrapped), default=None)
            off = _off(P, source.wrapped) if source else np.inf
        if off > FIT:
            raise CupError(f"a new face lies on neither the stock cup nor the cutter, off by {off:.4f}")
        worst = max(worst, off)
    if not rim:
        raise CupError("no cut face found")
    # Everything past the furthest cut point must be the same faces: bead, seat, nail land and tip.
    end = float(box[1, 1])
    reach = max(float(_box(f)[1, 1]) for f in rim)
    bead = [f for f in stock_faces if md.BEAD[0] - .01 <= _box(f)[0, 1] and _box(f)[1, 1] <= md.BEAD[-1] + .01]
    hurt = [f for f in old_only if any(f is g for g in bead)]
    if not bead or hurt:
        raise CupError("the relief reaches the retention bead")
    la, lb = _box(a), _box(b)
    if abs(la[1] - lb[1]).max() > FIT or abs(la[0, [0, 2]] - lb[0, [0, 2]]).max() > FIT:
        raise CupError(f"the outer size changed: {np.round(lb - la, 4).tolist()}")
    out = {
        "volume_mm3": round(vb, 3), "stock_volume_mm3": round(va, 3), "removed_mm3": round(vg, 3),
        "removed_box_mm": np.round(box, 3).tolist(), "volume_balance_mm3": round(va - vb - vg, 4),
        "faces": len(b.Faces()), "faces_equal_to_stock": len(b.Faces()) - len(new_only),
        "faces_trimmed": len(new_only) - len(rim), "faces_new": len(rim), "new_faces_off_surface_mm": round(worst, 7),
        "tip_y_mm": round(float(lb[1, 1]), 4), "tip_change_mm": round(float(lb[1, 1] - la[1, 1]), 6),
        "rear_y_mm": [round(float(la[0, 1]), 4), round(float(lb[0, 1]), 4)],
        "bead_faces_equal": len(bead), "relief_to_bead_mm": round(md.BEAD[0] - max(end, reach), 3),
        **_rim(rim)}
    if recipe and (abs(vb - VOLUME) > .05 or abs(vg - REMOVED) > .05 or len(b.Faces()) != FACES):
        raise CupError(f"not candidate A2: {out}")
    return out


def same_solid(a: cq.Shape, b: cq.Shape) -> float:
    """Raise unless both have the same faces. Returns their volume difference."""
    left = _same_faces(a.Faces(), b.Faces(), 1e-3)      # areas of free-form faces are integrals, good to 5e-4
    if any(left) or len(a.Edges()) != len(b.Edges()):
        raise CupError(f"{len(left[0])} and {len(left[1])} faces have no partner")
    return abs(a.Volume(1e-6) - b.Volume(1e-6))
