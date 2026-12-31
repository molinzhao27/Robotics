"""Open CASCADE checks for inter-station motor and transmission clearance."""
from __future__ import annotations

import numpy as np
from OCP.OSD import OSD_ThreadPool
from OCP.BOPAlgo import BOPAlgo_Options
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from reach_model import norm, unit, dot

# Load after Hand has resolved --root. Never move a stator with its output.
_POOL = OSD_ThreadPool.DefaultPool_s(1)
BOPAlgo_Options.SetParallelMode_s(False)
import cadquery as cq
from handcad import drives, transmission
from handcad.core import place


def common_volume(a, b):
    query = BRepAlgoAPI_Common()
    from OCP.TopTools import TopTools_ListOfShape
    x, y = TopTools_ListOfShape(), TopTools_ListOfShape()
    x.Append(a.wrapped)
    y.Append(b.wrapped)
    query.SetArguments(x)
    query.SetTools(y)
    query.SetRunParallel(False)
    query.Build()
    if not query.IsDone():
        raise ArithmeticError("OCCT common failed")
    shape = cq.Shape.cast(query.Shape())
    if not shape.isValid():
        raise ArithmeticError("OCCT invalid common")
    return sum(s.Volume() for s in shape.Solids())


def distance(a, b):
    query = BRepExtrema_DistShapeShape()
    query.SetMultiThread(False)
    query.LoadS1(a.wrapped)
    query.LoadS2(b.wrapped)
    query.Perform()
    if not query.IsDone() or not query.NbSolution():
        raise ArithmeticError("OCCT distance failed")
    return query.Value()


def box(shape):
    bounds = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, bounds, False, True)
    lo, hi = np.reshape(bounds.Get(), (2, 3))
    return (lo + hi)/2, (hi - lo)/2 + 1.e-6


class DriveCAD:
    """Branch and bound over all part pairs from distinct stations.

    Drive-frame bounding boxes provide conservative projection lower bounds.
    The minimum and any overlaps are evaluated on the original B-reps.
    """
    def __init__(self, hand):
        self.hand = hand
        sk = hand.sk
        self.parts = parts = drives.build() + transmission.build()
        self.station = np.array([hand.names.index(p.meta["joint"]) for p in parts])
        self.motor = np.array([p.group == "drive" for p in parts])
        if len({p.name for p in parts}) != len(parts):
            raise ValueError("Duplicate CAD parts")
        if not np.all(np.bincount(self.station, minlength=20)):
            raise ValueError("Missing drive station")
        bases = np.array([sk.drive_frame(n) for n in hand.names])
        self.frame = bases[self.station]
        cubes = []
        for p, f, k in zip(parts, self.frame, self.station):
            joint = sk.joints()[k]
            stator = p.meta.get("role") in ("stator", "contacts")
            if p.link != (joint.parent if stator else joint.child):
                raise ValueError("Unexpected moving link for " + p.name)
            if not p.shape.isValid() or not p.shape.Solids():
                raise ArithmeticError("Invalid shape " + p.name)
            cubes.append(box(place(p.shape, np.linalg.inv(f))))
        self.local, self.half = np.array(cubes).transpose(1, 0, 2)
        a, b = np.triu_indices(len(parts), 1)
        mask = self.station[a] != self.station[b]
        self.pairs = a[mask], b[mask]
        self.radius = norm(self.half)

    def scan(self, q):
        delta = self.hand.sk.delta(self.hand.qmap(q))
        shift = np.array([delta[p.link] for p in self.parts])
        frame = shift @ self.frame
        R = frame[:, :3, :3]
        c = frame[:, :3, 3] + (R @ self.local[:, :, None])[..., 0]
        a, b = self.pairs
        d = c[b] - c[a]
        lower = norm(d) - self.radius[a] - self.radius[b]
        # Refine nearby bounds. Distant pairs keep their valid sphere bound.
        near = np.flatnonzero(lower < 12.)
        i, j, v = a[near], b[near], d[near]
        axes = np.concatenate([R[i].transpose(0, 2, 1), R[j].transpose(0, 2, 1),
                               unit(v)[:, None, :]], axis=1)
        support = lambda k: np.einsum("nki,ni->nk", abs(axes @ R[k]), self.half[k])
        planes = abs(dot(v[:, None, :], axes)) - support(i) - support(j)
        lower[near] = np.maximum(lower[near], planes.max(axis=1))
        solids, overlaps, queries = {}, [], 0
        best = {"motor": (np.inf, None), "stack": (np.inf, None)}
        for k in np.argsort(lower, kind="stable"):
            if lower[k] > max(best["motor"][0], 1.e-6):
                break
            i, j = a[k], b[k]
            pure = self.motor[i] and self.motor[j]
            bucket = "motor" if pure else "stack"
            if lower[k] > max(best[bucket][0], 1.e-6):
                continue
            for p in (i, j):
                if p not in solids:
                    solids[p] = place(self.parts[p].shape, shift[p])
            gap = distance(solids[i], solids[j])
            queries += 1
            if lower[k] > gap + 1.e-5:
                raise ArithmeticError("Broadphase bound exceeds exact clearance")
            names = [self.parts[n].name for n in (i, j)]
            if gap <= 1.e-6:
                overlaps.append(dict(pair=names, mm3=common_volume(solids[i], solids[j])))
            for kind in (("motor", "stack") if pure else ("stack",)):
                if gap < best[kind][0] - 1.e-7:
                    best[kind] = (gap, names)
        return dict(queries=queries, overlaps=overlaps,
                    **{k: dict(mm=g, pair=names) for k, (g, names) in best.items()})

    def reserve(self, q, pair, tail):
        """Check a head cylinder against the adjacent reserved rear cylinder."""
        h = self.hand
        fr = [h.sk.drive_frame(j, h.qmap(q)) for j in pair]
        def cylinder(f, lo, hi, r):
            return place(cq.Solid.makeCylinder(r, hi-lo, (lo, 0, 0), (1, 0, 0)), f)
        A = cylinder(fr[0], h.half, h.front, h.head_r)
        B = cylinder(fr[1], -tail, -h.half, h.r)
        gap = distance(A, B)
        return dict(pair=pair, gap_mm=gap, overlap_mm3=common_volume(A, B) if gap < 1.e-6 else 0.)
