"""Clearance of the fitted collar and of its way on and off, against the whole mechanism."""
from __future__ import annotations
import numpy as np
import fcl
import trimesh
from . import collar as C, flex as F


def bvh(v, f):
    b = fcl.BVHModel(); b.beginModel(len(v), len(f)); b.addSubModel(np.asarray(v, float), np.asarray(f, np.int64)); b.endModel(); return b


class Solids:
    """Triangle meshes with a closest distance, 0 when surfaces cross. {name: (vertices, faces)} in world mm."""
    def __init__(self, parts, reach=(-30., 9.)):
        self.parts = {n: (np.asarray(v, float), np.asarray(f)) for n, (v, f) in parts.items() if np.asarray(v)[:, 1].min() < reach[1]}
        self.b = {n: fcl.CollisionObject(bvh(v, f)) for n, (v, f) in self.parts.items()}

    def clearance(self, m, names=None):
        q = fcl.CollisionObject(bvh(m.vertices, m.faces)); out = {}
        for n in names or self.b:
            if fcl.collide(q, self.b[n], fcl.CollisionRequest(), fcl.CollisionResult()): out[n] = 0.; continue
            out[n] = fcl.distance(q, self.b[n], fcl.DistanceRequest(), fcl.DistanceResult())
        return out

    def least(self, m, names=None): d = self.clearance(m, names); n = min(d, key=d.get); return round(d[n], 3), n


def side(m, back):
    """Faces of one arm. `back` flags the vertices of the back arm in the unbent mesh."""
    g = m.copy(); g.update_faces(back[m.faces].all(1)); g.remove_unreferenced_vertices(); return g


def slide(world, force=.45, steps=range(64, 0, -2)):
    """Move the opened collar from the little-finger side to its place. Least distance at each step."""
    m, u, P, S = F.model(); Q, th, e = F.bend(u, P, S, ((0, force), (0, -force))); g = F.carry(m, P, Q, th); rows = []
    for d in steps:
        h = g.copy(); h.vertices = h.vertices + (d, 0, 0); rows.append((d, *world.least(h)))
    return dict(end_force_N=force, end_gap_mm=round(float(Q[0, 1] - Q[-1, 1]), 1), peak_strain=round(float(e.max()), 4), rows=rows), g


def close(world, lifts=(14, 10, 7, 5, 4, 3, 2, 1, 0)):
    """Lower the back arm to its place beside the key slot, pushing its end outward by hand just enough to clear hard
    parts. The cord is soft and may be brushed, so it is left out. Letting go then drops the tongue into the slot."""
    m, u, P, S = F.model(); back = F.on_back(m.vertices); hard = [n for n in world.b if n != 'cord']; rows = []
    for lift in lifts:
        for fx in np.arange(0, 4.01, .1):
            Q, th, e = _at(lift, fx, u, P, S); d, n = world.least(side(F.carry(m, P, Q, th), back), hard)
            if d > .03: rows.append(dict(lift_mm=lift, push_out_N=round(float(fx), 2), out_mm=round(float(P[0, 0] - Q[0, 0]), 2), least_mm=d, nearest=n, strain=round(float(e.max()), 4))); break
        else: rows.append(dict(lift_mm=lift, push_out_N=None))
    return rows


def _at(lift, fx, u, P, S):
    """Back arm with its end held `lift` high while pushed outward with `fx`."""
    f = lambda z: F.bend(u, P, S, ((-fx, z), (0, 0))); err = lambda z: f(z)[0][0, 1] - P[0, 1] - lift
    a, b = 0., .05; fa, fb = err(a), err(b)
    for _ in range(25):
        if abs(fb) < .01 or fb == fa: break
        a, fa, b = b, fb, b - np.clip(fb * (b - a) / (fb - fa), -.3, .3); fb = err(b)
    if abs(fb) > .05: raise ValueError(f'no shape at lift {lift}, push {fx}')
    return f(b)


def poses(moving, near=14.):
    """Least distance from the fitted collar to every moving part in every named pose."""
    from slim import profile
    m = F.model()[0]; F0 = profile.frames('neutral'); out = {}
    for pose in profile.POSES:
        T = profile.frames(pose); now = {}
        for n, (link, v, f) in moving.items():
            M = T[link] @ np.linalg.inv(F0[link]); w = v @ M[:3, :3].T + M[:3, 3]
            if w[:, 1].min() < near: now[n] = (w, f)
        out[pose] = Solids(now, (0, near)).least(m) if now else (None, f'nothing within Y {near}')
    return out
