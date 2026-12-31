"""Broad satin nail plates, inset flush in the cover. Every surface is an offset of the finger's own surface."""
from __future__ import annotations
import numpy as np
from contour.layout import frames as fr
from contour.glove import field as fd, sections as sc


class Nail:
    """Plan outline in the last bone's canonical frame, plus the surface height finder."""

    def __init__(self, F: fd.Field, d, cfg=None):
        c = cfg or sc.shape(); n = c['nails']; self.d = d; self.F = F; self.c = n; k = n['thumb' if d == 'thumb' else 'finger']; L = fr.lengths(d)[2]
        r = 1. if d == 'thumb' else L/sc.PA_L3; self.y0, self.y1 = (v*r for v in k['y']); s0, T = sc.table(d, c); self.s0, self.T = s0, T; self.dip = sum(fr.lengths(d)[:2])
        w = c['digits'][d]['plan']; m = sc.shape()['digits']['middle']['plan']; self.hw = k['half_width']*(1. if d == 'thumb' else w[4]/m[4]); self.n = k['n']; self.shift = k.get('shift', 0.)
        i = fr.DIGITS.index(d); self.pack = F.b['digits'][i]; E = np.eye(4) if d == 'thumb' else fr.embed(d); self.M = fr.frames(F.p)[f'{d}_{fr.SUFFIX[d][3]}']@E; self.flip = np.linalg.det(self.M[:3, :3]) < 0

    def x0(self, y): return self.shift+np.interp(y+self.dip, self.s0+np.arange(len(self.T))*sc.STEP, self.T[:, 0])

    def plan(self, rho, t, grow=0.):
        """rho 0..1 across the plate, t the angle: 0 distal, 90 deg gear side."""
        a, b = np.cos(t), np.sin(t); n = np.where(a > 0, self.n[1], self.n[0]); r = (np.abs(a)**n+np.abs(b)**n)**(-1/n); yc, hl = (self.y0+self.y1)/2, (self.y1-self.y0)/2
        y = yc+(hl+grow)*rho*r*a; return self.x0(y)+(self.hw+grow)*rho*r*b, y

    def world(self, q): return q@self.M[:3, :3].T+self.M[:3, 3]

    def height(self, x, y, level):
        """z on the back of the finger where the surface distance equals level."""
        lo, hi = np.full(len(x), 0.), np.full(len(x), 13.); zm = np.interp(y+self.dip, self.s0+np.arange(len(self.T))*sc.STEP, self.T[:, 2]); lo = np.maximum(zm, -2.); o = np.empty(len(x))
        for _ in range(34):
            z = (lo+hi)/2; fd.digit(*self.pack, self.world(np.stack([x, y, z], 1)), o); up = o > level; hi = np.where(up, z, hi); lo = np.where(up, lo, z)
        return z

    def solid(self, top, bottom, grow=0., edge=0., rings=26, m=180, stage=None):
        """Closed plate between two offsets. `edge` rounds the upper rim down by that width."""
        t = np.linspace(0, 2*np.pi, m, endpoint=False); R = np.sin(np.linspace(0, 1, rings)[1:]*np.pi/2); R[-1] = 1.
        if edge: e = edge/self.hw; R = np.r_[R[R < 1-e*1.2], 1-e*(1-np.sin(np.linspace(0, 1, 9)*np.pi/2))]
        def sheet(level, rr):
            r, tt = np.meshgrid(rr, t, indexing='ij'); x, y = self.plan(r.ravel(), tt.ravel(), grow); lv = np.broadcast_to(np.asarray(level(rr))[:, None], r.shape).ravel()
            c = self.plan(np.zeros(1), np.zeros(1), grow); x, y, lv = np.r_[c[0], x], np.r_[c[1], y], np.r_[level(np.zeros(1)), lv]
            return np.stack([x, y, self.height(x, y, lv)], 1)
        rim = (lambda r: top-(edge*.45*(1-np.sqrt(np.clip(1-np.clip((r-(1-edge/self.hw))/(edge/self.hw), 0, 1)**2, 0, 1))) if edge else 0*r))
        A = sheet(rim, R); B = sheet(lambda r: np.full(np.shape(r), bottom), R[R <= 1])
        nA, nR = len(A), len(R); f = []
        for o, s in ((0, 1), (nA, -1)):
            i = np.arange(m); j = (i+1) % m; tri = [np.stack([np.full(m, o), o+1+i, o+1+j], 1)]
            for k in range(nR-1): a, b = o+1+k*m, o+1+(k+1)*m; tri += [np.stack([a+i, b+i, b+j], 1), np.stack([a+i, b+j, a+j], 1)]
            tri = np.concatenate(tri); f.append(tri if s < 0 else tri[:, ::-1])
        a, b = 1+(nR-1)*m, nA+1+(nR-1)*m; f += [np.stack([a+i, b+j, b+i], 1), np.stack([a+i, a+j, b+j], 1)]
        f = np.concatenate(f); v = np.concatenate([A, B]); q = v[f]
        if np.einsum('ij,ij->', q[:, 0], np.cross(q[:, 1], q[:, 2])) < 0: f = f[:, ::-1]
        return self.world(v), (f[:, ::-1] if self.flip else f)

    def plate(self): n = self.c; return self.solid(n['proud'], n['proud']-n['thickness'], edge=n['edge'])
    def pocket(self): n = self.c; return self.solid(2.2, n['proud']-n['thickness']-n['gap'], grow=n['sulcus'])

    def inside(self, X):
        """Smooth 0..1 weight, 1 under the plate, fading 2 mm outside it."""
        q = (X-self.M[:3, 3])@np.linalg.inv(self.M[:3, :3]).T; yc, hl = (self.y0+self.y1)/2, (self.y1-self.y0)/2; a = (q[:, 1]-yc)/hl; b = (q[:, 0]-self.x0(q[:, 1]))/self.hw; n = 2.5
        r = (np.abs(a)**n+np.abs(b)**n)**(1/n); return sc.smoother((1.36-r)/.26)*sc.smoother(q[:, 2]/2.5)
