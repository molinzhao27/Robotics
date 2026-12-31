"""Small helpers for the thumb CMC study. Kept here so nothing outside cmc/ is shared.

STEP reading, collision scene, contact search, fabric rays and wire distance.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import cadquery as cq
import numpy as np

from slim import profile as S

TOL, FINE = .03, .008       # chord error of ordinary meshes and of the parts under test


def sha(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_step(path: Path) -> dict[str, cq.Shape]:
    """Every named component, in world mm at zero pose."""
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

    doc = TDocStd_Document(TCollection_ExtendedString('step'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if int(reader.ReadFile(str(path))) != 1 or not reader.Transfer(doc):
        raise ValueError(f'Cannot read {path}')
    roots, out = TDF_LabelSequence(), {}
    XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()).GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        parts = TDF_LabelSequence()
        XCAFDoc_ShapeTool.GetComponents_s(roots.Value(i), parts)
        for k in range(1, parts.Length() + 1):
            label, name = parts.Value(k), TDataStd_Name()
            label.FindAttribute(TDataStd_Name.GetID_s(), name)
            key = name.Get().ToExtString()
            if key in out:
                raise ValueError(f'Duplicate part {key}')
            out[key] = cq.Shape.cast(XCAFDoc_ShapeTool.GetShape_s(label))
    return out


def release(step: Path) -> tuple[dict, dict]:
    """The 412 released solids and their manifest rows."""
    solids = read_step(step)
    rows = {p['name']: p for p in json.loads((Path(step).parent / 'manifest.json').read_text())['parts']}
    if len(solids) != 412 or set(solids) != set(rows):
        raise SystemExit(f'Expected the 412-part Slim mechanism, got {len(solids)}')
    return solids, rows


def read_brep(path) -> cq.Shape:
    from OCP.BRep import BRep_Builder
    from OCP.BRepTools import BRepTools
    from OCP.TopoDS import TopoDS_Shape
    s = TopoDS_Shape()
    BRepTools.Read_s(s, str(path), BRep_Builder())
    return cq.Shape.cast(s)


def cover_link(name: str) -> str:
    """Link that carries a part of the Plate cover."""
    return 'palm' if name in ('plate_palm', 'plate_shield', 'plate_palm_grip') else '_'.join(name.split('_')[1:3])


def subtree(link: str) -> set[str]:
    out = {link}
    for j in S.joints():
        if j.parent in out:
            out.add(j.child)
    return out


def mesh(shape, tol=TOL):
    v, f = shape.tessellate(tol, .3 if tol >= TOL else .1)
    return np.array([p.toTuple() for p in v]), np.array(f)


class Scene:
    """Parts in world millimetres at zero pose, moving with the Slim frames."""

    def __init__(self, parts: dict, link: dict, fine=()):
        import fcl
        self.fcl, self.link, self.src, self.fine = fcl, link, parts, set(fine)
        self.obj, self.box = {}, {}
        for n, s in parts.items():
            b = s.BoundingBox(.1)
            self.box[n] = np.array([b.xmin + b.xmax, b.ymin + b.ymax, b.zmin + b.zmax]) / 2, b.DiagonalLength / 2

    def body(self, n):
        if n not in self.obj:
            v, f = mesh(self.src[n], FINE if n in self.fine else TOL)
            b = self.fcl.BVHModel()
            b.beginModel(len(v), len(f))
            b.addSubModel(v, f)
            b.endModel()
            self.obj[n] = self.fcl.CollisionObject(b, self.fcl.Transform())
        T = self.T[n]
        self.obj[n].setTransform(self.fcl.Transform(T[:3, :3], T[:3, 3]))
        return self.obj[n]

    def pose(self, q, extra=None):
        """`extra` adds a world-neutral transform to single parts."""
        D = S.delta(q)
        self.T = {n: D[self.link[n]] @ (extra or {}).get(n, np.eye(4)) for n in self.src}
        self.at = {n: T[:3, :3] @ self.box[n][0] + T[:3, 3] for n, T in self.T.items()}

    def near(self, a, b, reach):
        return np.linalg.norm(self.at[a] - self.at[b]) - self.box[a][1] - self.box[b][1] < reach

    def hit(self, a, b) -> bool:
        return self.near(a, b, 0.) and bool(self.fcl.collide(
            self.body(a), self.body(b), self.fcl.CollisionRequest(), self.fcl.CollisionResult()))

    def gap(self, a, b, reach=3.) -> float:
        if not self.near(a, b, reach):
            return reach
        if self.hit(a, b):
            return 0.
        return min(reach, self.fcl.distance(self.body(a), self.body(b),
                                            self.fcl.DistanceRequest(), self.fcl.DistanceResult()))


def contact(scene, joint, movers, against, side, start, reach=60., extra=None):
    """First joint angle where a new pair touches, going back (-1) or bending (+1)."""
    lo, hi = S._BY_NAME[joint].limits
    end = lo - reach if side < 0 else hi + reach

    def hits(q):
        scene.pose({joint: q}, extra)
        return {(a, b) for a in movers for b in against if scene.hit(a, b)}
    known, last = hits(start), start
    for q in np.arange(start, end, float(side))[1:]:
        if hits(q) - known:
            a, b = last, q
            while abs(b - a) > .005:
                m = (a + b) / 2
                a, b = (a, m) if hits(m) - known else (m, b)
            return {'angle_deg': round(float(b), 2), 'past_limit_deg': round(float(lo - b if side < 0 else b - hi), 2),
                    'pairs': sorted('/'.join(p) for p in hits(b) - known)}
        last = q
    return None


def rays(skin, frame, xs, degs) -> np.ndarray:
    """Radius from the joint axis to the first fabric face, by station and direction."""
    import trimesh
    near = np.linalg.norm(skin.triangles_center - frame[:3, 3], axis=1) < 34
    shell = trimesh.Trimesh(skin.vertices, skin.faces[near], process=False)
    a = np.radians(degs)
    d = np.array([frame[:3, :3] @ [0, np.cos(t), np.sin(t)] for _ in xs for t in a])
    o = np.array([frame[:3, 3] + x * frame[:3, 0] for x in xs for _ in a])
    hit, ray, _ = shell.ray.intersects_location(o, d)
    r = np.full(len(o), 99.)
    np.minimum.at(r, ray, np.linalg.norm(hit - o[ray], axis=1))
    return r.reshape(len(xs), -1)
