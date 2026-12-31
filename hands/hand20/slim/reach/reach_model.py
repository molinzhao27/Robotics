"""Kinematic path checks on Slim collision bodies. Millimetres and degrees.

A leg is a straight line in joint space. Between two samples no point can
approach another faster than the joint rates times its reach, so

    gap(t) >= gap(t_mid) - rate * half_interval

holds over the whole interval. `Model.minimum` subdivides until the smallest
gap of a leg is bracketed to `tol`. That bracket covers the meshed nominal
solids in `reach_bodies`, never tolerances, wires, skins, loads or control.
"""
from __future__ import annotations

import heapq
import json
from math import radians
from pathlib import Path

import fcl
import numpy as np

from reach_bodies import one_thread, use_root

CAP = 5.0                    # gaps above this are only reported as "> CAP"
OWN = ('_rotor', '_rotor_screw')


class Model:
    def __init__(self, root, cache):
        use_root(root)
        from slim import profile
        self.P = profile
        self.cache = Path(cache)
        self.record = json.loads((self.cache / 'bodies.json').read_text())
        self.revision = self.record['revision']
        # Requested chord, or the largest deviation measured on any part if that is worse.
        self.chord = max(self.record['chord_mm'], self.record['largest_deviation_mm'])
        one_thread()
        mesh = np.load(self.cache / 'mesh.npz')
        self.bodies = self.record['bodies']
        self.verts = [mesh[f'v{i}'] for i in range(len(self.bodies))]
        self.faces = [mesh[f'f{i}'] for i in range(len(self.bodies))]
        self.J = {j.name: j for j in profile.joints()}
        self.paths = {'palm': ()}
        for n, j in self.J.items():
            self.paths[n] = (*self.paths[j.parent], n)
        self.neutral = profile.frames()
        self.nominal_touch = self._touch_allowance()
        self._shape = {}
        self.legs = {}
        self._groups()
        self._pairs()

    # ---- bodies -----------------------------------------------------------
    def _touch_allowance(self):
        """Skin still missing between the two meshed tips, from the 2 mm tip allowance.

        Returns 0.0 when both thumb_ip_pad and all four finger outer contact pads
        (e.g. plate_*_dip_cup) are modeled as real solids.
        """
        skin = self.P.CONFIG['interface']['tip_allowance']
        thumb_pad = any(b['cls'] == 'soft' and b['link'] == 'thumb_ip' for b in self.bodies)
        finger_pads = all(
            any(b['cls'] == 'soft' and b['link'] == f'{f}_dip' for b in self.bodies)
            for f in self.P.FINGERS
        )
        if thumb_pad and finger_pads:
            return 0.0
        return float(skin if thumb_pad else 2 * skin)

    def group(self, ids):
        """One BVH from several bodies on one link, keeping the triangle owner."""
        ids = list(ids)
        v = np.vstack([self.verts[i] for i in ids])
        n = np.cumsum([0, *(len(self.verts[i]) for i in ids)])
        f = np.vstack([self.faces[i] + k for i, k in zip(ids, n)])
        owner = np.concatenate([np.full(len(self.faces[i]), i) for i in ids])
        bvh = fcl.BVHModel()
        bvh.beginModel(len(v), len(f))
        bvh.addSubModel(v, f)
        bvh.endModel()
        link = self.bodies[ids[0]]['link']
        T = self.neutral[link]
        local = (v - T[:3, 3]) @ T[:3, :3]
        lo, hi = local.min(0), local.max(0)
        return dict(obj=fcl.CollisionObject(bvh, fcl.Transform()), owner=owner, link=link, ids=ids,
                    centre=T[:3, :3] @ ((lo + hi) / 2) + T[:3, 3], half=(hi - lo) / 2,
                    axes=T[:3, :3], reach=float(np.linalg.norm(local, axis=1).max()))

    def _groups(self):
        keys = {}
        for i, b in enumerate(self.bodies):
            plan_base = b['cls'] == 'plan' and b['name'].endswith('_base')
            keys.setdefault((b['link'], 'planbase' if plan_base else b['cls']), []).append(i)
        self.G = {k: self.group(v) for k, v in keys.items()}

    def rates(self, link):
        """Largest distance from each upstream joint to any point of a group on `link`."""
        out, names = {}, self.paths[link]
        for i, n in enumerate(names):
            out[n] = sum(float(np.linalg.norm(self.J[m].origin[:3, 3])) for m in names[i + 1:])
        return out

    def _pairs(self):
        """All cross-link pairs except parent and child, which `hinge` covers."""
        rows, keys = [], list(self.G)
        for i, a in enumerate(keys):
            for b in keys[i + 1:]:
                (la, ca), (lb, cb) = a, b
                if la == lb:
                    continue
                plan = {ca, cb} & {'plan', 'planbase'}
                if plan:
                    link = lb if ca.startswith('plan') else la
                    if 'planbase' in plan and not link.startswith('thumb'):
                        continue              # fingers meet their own real base drive instead
                    if link.endswith('_spread'):
                        continue
                elif self.J.get(la, _NONE).parent == lb or self.J.get(lb, _NONE).parent == la:
                    continue
                rows.append((a, b))
        self.pairs = rows
        A, B = ([self.G[r[k]] for r in rows] for k in (0, 1))
        self.pa, self.pb = A, B
        # Planned boxes are flat, everything else may bulge past its mesh by one chord.
        flat = [[self.bodies[g['ids'][0]]['cls'] == 'plan' for g in side] for side in (A, B)]
        self.chords = self.chord * (2. - np.sum(flat, axis=0))
        self.speed = np.zeros((len(rows), 20))   # mm per radian of each joint
        cols = {n: k for k, n in enumerate(self.P.JOINTS)}
        for r, (a, b) in enumerate(zip(A, B)):
            pa, pb = set(self.paths[a['link']]), set(self.paths[b['link']])
            for g, mine, other in ((a, pa, pb), (b, pb, pa)):
                for n, d in self.rates(g['link']).items():
                    if n not in other:
                        self.speed[r, cols[n]] += d + g['reach']

    def kinds(self, touch=None):
        """Sort link pairs by what they mean.

        `target`  hard thumb tip against the hard tip of the finger it should meet
        `touch`   the soft thumb pad against that same finger tip
        `thumb`   any other thumb part, pad included, against any finger part
        `fingers` finger against finger, and non-neighbouring links in one digit
        `palm`    anything against the palm, its base drives or its planned boxes
        """
        fingers, out = [touch] if isinstance(touch, str) else touch or (), []
        both_soft = self.nominal_touch == 0.0
        for a, b in self.pairs:
            links, cls = {a[0], b[0]}, {a[1], b[1]}
            meet = any(links == {'thumb_ip', f'{f}_dip'} for f in fingers)
            digits = {l.split('_')[0] for l in links}
            is_touch = (cls == {'soft'}) if both_soft else ('soft' in cls)
            out.append(('touch' if is_touch else 'target') if meet and 'tail' not in cls
                       else 'palm' if 'palm' in links else 'thumb' if 'thumb' in digits and len(digits) > 1
                       else 'fingers')
        return np.array(out, object)

    # ---- distances --------------------------------------------------------
    def moves(self, q):
        D = self.P.delta(dict(zip(self.P.JOINTS, map(float, q))))
        for g in self.G.values():
            g['obj'].setTransform(fcl.Transform(D[g['link']][:3, :3], D[g['link']][:3, 3]))
        return D

    def bounds(self, D, idx):
        """Separating-axis lower bounds of the oriented boxes, vectorised."""
        A, B = [self.pa[i] for i in idx], [self.pb[i] for i in idx]
        Ma, Mb = (np.array([D[g['link']] for g in s]) for s in (A, B))
        Ra = Ma[:, :3, :3] @ np.array([g['axes'] for g in A])
        Rb = Mb[:, :3, :3] @ np.array([g['axes'] for g in B])
        ca = np.einsum('nij,nj->ni', Ma[:, :3, :3], np.array([g['centre'] for g in A])) + Ma[:, :3, 3]
        cb = np.einsum('nij,nj->ni', Mb[:, :3, :3], np.array([g['centre'] for g in B])) + Mb[:, :3, 3]
        a, b = Ra.transpose(0, 2, 1), Rb.transpose(0, 2, 1)
        x = np.cross(a[:, :, None], b[:, None]).reshape(-1, 9, 3)
        N = np.concatenate((a, b, x), 1)
        L = np.linalg.norm(N, axis=2)
        flat = L < 1e-6
        N /= np.where(flat, 1., L)[..., None]
        d = abs(np.einsum('nki,ni->nk', N, ca - cb))
        e = np.einsum('nkj,nj->nk', abs(N @ Ra), np.array([g['half'] for g in A]))
        e += np.einsum('nkj,nj->nk', abs(N @ Rb), np.array([g['half'] for g in B]))
        return np.where(flat, -np.inf, d - e).max(1)

    @staticmethod
    def query(a, b):
        """Mesh distance and the two body ids. Contact returns 0."""
        r = fcl.DistanceResult()
        d = fcl.distance(a['obj'], b['obj'], fcl.DistanceRequest(), r)
        return max(0., float(d)), int(a['owner'][r.b1]), int(b['owner'][r.b2])

    def at(self, q, touch=None, cap=CAP, only=None):
        """Smallest gap per kind at one pose."""
        D, kind = self.moves(q), self.kinds(touch)
        idx = np.flatnonzero([only is None or k in only for k in kind])
        low = dict(zip(idx, self.bounds(D, idx)))
        out = {k: (cap, None) for k in set(kind[idx])}
        for i in sorted(low, key=low.get):
            k = kind[i]
            if low[i] >= out[k][0]:
                continue
            d, a, b = self.query(self.pa[i], self.pb[i])
            if d < out[k][0]:
                out[k] = d, (self.bodies[a]['name'], self.bodies[b]['name'])
        return out

    def contacts(self, q, touch=None):
        """Every pair of links that must stay apart but intersects."""
        D, kind = self.moves(q), self.kinds(touch)
        low, rows = self.bounds(D, range(len(self.pairs))), []
        for i in np.flatnonzero((low <= 0) & ~np.isin(kind, ('target', 'touch'))):
            d, a, b = self.query(self.pa[i], self.pb[i])
            if d <= 0:
                rows.append((kind[i], self.bodies[a]['name'], self.bodies[b]['name']))
        return rows

    def minimum(self, q0, q1, touch=None, tol=.05, cap=CAP, only=None, stop=0., nodes=6000):
        """Bracket the smallest gap per kind over a straight leg.

        `gap` is the smallest mesh distance found, at `t`. `bound` is a lower
        bound for the whole leg, with both chord errors removed. A kind stops
        early, without a bracket, once a sample reaches `stop`.
        """
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        kind = self.kinds(touch)
        rate = self.speed @ np.radians(abs(q1 - q0))
        use = [k for k in sorted(set(kind)) if only is None or k in only]
        # `low` is the smallest gap less chord error, `floor` its bound over the leg.
        out = {k: dict(gap=cap, t=None, pair=None, low=cap, floor=cap, hit=False) for k in use}
        start = np.flatnonzero(np.isin(kind, use))
        count = 0

        def sample(t, idx, h):
            nonlocal count
            count += 1
            D = self.moves(q0 + t * (q1 - q0))
            box, keep = self.bounds(D, idx) - self.chords[idx], []
            for k in np.argsort(box):
                i, o = idx[k], out[kind[idx[k]]]
                if o['hit']:
                    continue
                slack, need = rate[i] * h, o['low'] - tol
                if box[k] - slack >= need:
                    o['floor'] = min(o['floor'], box[k] - slack)
                    continue
                d, a, b = self.query(self.pa[i], self.pb[i])
                low = d - self.chords[i]
                if low < o['low']:
                    o.update(gap=d, low=low, t=float(t),
                             pair=(self.bodies[a]['name'], self.bodies[b]['name']))
                    if d <= stop:
                        o['hit'] = True
                        continue
                if low - slack >= o['low'] - tol:
                    o['floor'] = min(o['floor'], low - slack)
                else:
                    keep.append((low - slack, i))
            return keep

        for t in (0., 1., .25, .75):          # good incumbents before subdividing
            sample(t, start, 1.)
        for o in out.values():
            o['floor'] = cap
        heap = [(0., 0., 1., start)]
        while heap and count < nodes:
            _, a, b, idx = heapq.heappop(heap)
            keep = sample((a + b) / 2, idx, (b - a) / 2)
            if keep:
                worst = min(k[0] for k in keep)
                idx = np.array([k[1] for k in keep])
                heapq.heappush(heap, (worst, a, (a + b) / 2, idx))
                heapq.heappush(heap, (worst, (a + b) / 2, b, idx))
        for worst, _, _, idx in heap:          # budget ran out, keep the honest bound
            for k in {kind[i] for i in idx}:
                out[k]['floor'] = min(out[k]['floor'], worst)
        for o in out.values():
            low, floor = o.pop('low'), o.pop('floor')
            o['bound'] = None if o['hit'] else round(float(max(0., min(floor, low))), 4)
            o['gap'] = round(o['gap'], 4)
        return out, count

    # ---- pose limits ------------------------------------------------------
    # slim.profile owns the only rules: motion_warnings judges, feasible_pose repairs.
    def finger_margin(self, p):
        """Smallest gap the finger rules see, for smooth fits."""
        return min(*self.P.finger_gaps(p).values(), *self.P.curl_gaps(p).values())

    def allowed(self, q, tol=1e-6):
        """Empty text when the published rules accept the command and leave it unchanged."""
        p = dict(zip(self.P.JOINTS, map(float, q)))
        flags = self.P.motion_warnings(p)
        if flags:
            return '; '.join(flags)
        r = self.P.feasible_pose(p)
        j = max(p, key=lambda n: abs(r[n] - p[n]))
        return f'{j} {p[j]:.2f} -> {r[j]:.2f}' if abs(r[j] - p[j]) > tol else ''

    def limit(self, q):
        """One pass changes bends, then spread. A second confirms nothing else moves."""
        p = dict(zip(self.P.JOINTS, map(float, q)))
        for _ in range(3):
            p = self.P.feasible_pose(p)
        return np.array([p[n] for n in self.P.JOINTS])

    # ---- exact solids -----------------------------------------------------
    def shape(self, name):
        import cadquery as cq
        if name not in self._shape:
            i = next(i for i, b in enumerate(self.bodies) if b['name'] == name)
            self._shape[name] = cq.Shape.importBin(str(self.cache / f'{i}.bin')), self.bodies[i]['link']
        return self._shape[name]

    def exact(self, q, pair, volume=False):
        """OpenCASCADE distance, closest points and optional common volume."""
        from handcad.core import place
        from OCP.BRepExtrema import BRepExtrema_DistShapeShape
        D = self.P.delta(dict(zip(self.P.JOINTS, map(float, q))))
        A, B = (place(s, D[l]) for s, l in map(self.shape, pair))
        e = BRepExtrema_DistShapeShape()
        e.SetMultiThread(False)
        e.LoadS1(A.wrapped)
        e.LoadS2(B.wrapped)
        e.Perform()
        pts = [np.array(f(1).Coord()) for f in (e.PointOnShape1, e.PointOnShape2)]
        out = dict(gap=float(e.Value()), points=pts)
        if volume:
            out['common_mm3'] = float(A.intersect(B).Volume()) if e.Value() < 1e-6 else 0.
        return out


class _None:
    parent = None


_NONE = _None()
