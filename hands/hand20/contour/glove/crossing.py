"""Does a triangle mesh pass through itself? Every hit is confirmed in exact arithmetic on the stored numbers.

    python -m contour.glove.crossing FILE.stl FILE.glb ... [--all] [--json out.json]        exit 1 if anything crosses

A closed, 2-manifold, genus 0 mesh can still cross itself, so `verify.solidity` cannot see this. There is no depth
cut-off: any edge that strictly passes through another facet counts, however shallow.
1. Corners are numbered by exact stored position. Zero-area facets are dropped.
2. A 0.5 mm grid lists every pair whose boxes meet. A float test widened by 1e-6 mm keeps all possible hits.
3. Each one is decided with rational numbers, so rounding can neither hide nor invent a crossing.
Pairs with one shared corner are tested. Pairs with a shared edge can only overlap when folded flat: see `folds`.
Not covered: facets that only touch, or that lie in exactly the same plane.
"""
from __future__ import annotations
import argparse, json, sys
from fractions import Fraction
from pathlib import Path
import numpy as np
from numba import njit
from scipy.spatial import cKDTree
from contour.glove.surface import normals

FOLD = 175.                                    # degrees between neighbouring normals


def weld(v, f):
    """Number corners by exact stored position and drop facets that vanish."""
    u, i = np.unique(np.asarray(v, float), axis=0, return_inverse=True); g = i.ravel()[f]; k = (g[:, 0] != g[:, 1]) & (g[:, 1] != g[:, 2]) & (g[:, 2] != g[:, 0]); return u, g[k], np.flatnonzero(k)


@njit(cache=True)
def _hit(P, Q, tol, own):
    """An edge of P passes through Q. tol widens the test so rounding can only add candidates. own: corner of P shared with Q, or -1."""
    ax, ay, az = Q[1]-Q[0]; bx, by, bz = Q[2]-Q[0]; n = np.array([ay*bz-az*by, az*bx-ax*bz, ax*by-ay*bx]); m = np.sqrt((n*n).sum())
    if m < 1e-14: return True
    n = n/m; h = np.array([((P[i]-Q[0])*n).sum() for i in range(3)])
    if h.min() > tol or h.max() < -tol: return False
    for i in range(3):
        j = (i+1) % 3
        if own >= 0 and (i == own or j == own): continue      # an edge from the shared corner already touches there
        if (h[i] > tol and h[j] > tol) or (h[i] < -tol and h[j] < -tol): continue
        d = h[i]-h[j]; t = .5 if abs(d) < 1e-12 else min(max(h[i]/d, 0.), 1.); x = P[i]+t*(P[j]-P[i]); ok = True
        for k in range(3):
            e = Q[(k+1) % 3]-Q[k]; w = x-Q[k]; c = (n[0]*(e[1]*w[2]-e[2]*w[1])+n[1]*(e[2]*w[0]-e[0]*w[2])+n[2]*(e[0]*w[1]-e[1]*w[0]))/np.sqrt((e*e).sum())
            if c < -tol: ok = False; break
        if ok: return True
    return False


@njit(cache=True)
def _pairs(V, F, lo, hi, order, start, cells, n, h, org, cap, tol):
    out = np.empty((cap, 2), np.int64); m = 0
    for c in range(len(start)-1):
        a, b = start[c], start[c+1]; cz = cells[c] % n[2]; cy = cells[c]//n[2] % n[1]; cx = cells[c]//(n[2]*n[1])
        for p in range(a, b):
            i = order[p]
            for q in range(p+1, b):
                j = order[q]; skip = False
                for k in range(3):
                    if lo[i, k] > hi[j, k] or lo[j, k] > hi[i, k]: skip = True; break
                if skip: continue
                # each pair counts once, in the cell holding the low corner of its overlap
                if int((max(lo[i, 0], lo[j, 0])-org[0])/h) != cx or int((max(lo[i, 1], lo[j, 1])-org[1])/h) != cy or int((max(lo[i, 2], lo[j, 2])-org[2])/h) != cz: continue
                s = 0; ci = cj = -1
                for k in range(3):
                    for l in range(3):
                        if F[i, k] == F[j, l]: s += 1; ci = k; cj = l
                if s > 1: continue
                if _hit(V[F[i]], V[F[j]], tol, ci) or _hit(V[F[j]], V[F[i]], tol, cj):
                    if m < cap: out[m, 0] = i; out[m, 1] = j
                    m += 1
    return out[:min(m, cap)], m


@njit(cache=True)
def _bins(lo, hi, n, h, org, count_only, total):
    k = np.empty(0 if count_only else total, np.int64); t = np.empty(0 if count_only else total, np.int64); m = 0
    for i in range(len(lo)):
        a = [int((lo[i, d]-org[d])/h) for d in range(3)]; b = [int((hi[i, d]-org[d])/h) for d in range(3)]
        for x in range(a[0], b[0]+1):
            for y in range(a[1], b[1]+1):
                for z in range(a[2], b[2]+1):
                    if not count_only: k[m] = (x*n[1]+y)*n[2]+z; t[m] = i
                    m += 1
    return k, t, m


def exact(A, B):
    """Points where an edge of one triangle strictly passes through the other. Rational arithmetic, no tolerance."""
    A, B = ([[Fraction(float(x)) for x in p] for p in T] for T in (A, B)); sub = lambda a, b: [x-y for x, y in zip(a, b)]; dot = lambda a, b: sum(x*y for x, y in zip(a, b)); cross = lambda a, b: [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]; out = []
    for T, U in ((A, B), (B, A)):
        n = cross(sub(U[1], U[0]), sub(U[2], U[0])); h = [dot(n, sub(p, U[0])) for p in T]
        for i in range(3):
            j = (i+1) % 3
            if h[i]*h[j] < 0:
                t = h[i]/(h[i]-h[j]); x = [p+t*(q-p) for p, q in zip(T[i], T[j])]; e = [dot(n, cross(sub(U[(k+1) % 3], U[k]), sub(x, U[k]))) for k in range(3)]
                if min(e) > 0 or max(e) < 0: out.append([float(c) for c in x])
    return out


def crossings(v, f, h=.5, tol=1e-6):
    """[(face, face, point, depth mm)] with depth the shallower side's reach through the other plane."""
    u, g, src = weld(v, f); t = u[g]; lo, hi = t.min(1)-tol, t.max(1)+tol; org = lo.min(0)-h; n = np.ceil((hi.max(0)-org)/h).astype(np.int64)+1
    _, _, m = _bins(lo, hi, n, h, org, True, 0); k, i, _ = _bins(lo, hi, n, h, org, False, m); o = np.argsort(k, kind='stable'); k, i = k[o], i[o]; s = np.r_[0, np.flatnonzero(np.diff(k))+1, len(k)]
    P, m = _pairs(u, g, lo, hi, i, s, k[s[:-1]], n, h, org, 4_000_000, tol)
    if m > len(P): raise ValueError('too many candidate pairs')
    out = []
    for a, b in P:
        x = exact(t[a], t[b])
        if x: out.append((int(src[a]), int(src[b]), np.mean(x, 0).round(3).tolist(), round(min(_reach(t[a], t[b]), _reach(t[b], t[a])), 4)))
    return sorted(out, key=lambda r: -r[3]), m


def _reach(A, B):
    n = np.cross(B[1]-B[0], B[2]-B[0]); d = (A-B[0])@n/max(np.linalg.norm(n), 1e-30); return float(min(max(d.max(), 0), max(-d.min(), 0)))


def folds(v, f, limit=FOLD):
    """[(angle, point)] for neighbouring facets folded back on each other."""
    u, g, _ = weld(v, f); t = u[g]; n = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]); n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-30); e = np.concatenate([g[:, [0, 1]], g[:, [1, 2]], g[:, [2, 0]]]); w = np.tile(np.arange(len(g)), 3); q = np.sort(e, 1)
    o = np.lexsort((q[:, 1], q[:, 0])); q, w = q[o], w[o]; k = np.flatnonzero((q[1:] == q[:-1]).all(1)); a = np.degrees(np.arccos(np.clip((n[w[k]]*n[w[k+1]]).sum(1), -1, 1))); b = np.flatnonzero(a >= limit)
    return sorted(((round(float(a[i]), 2), u[q[k[i]]].mean(0).round(3).tolist()) for i in b), key=lambda r: -r[0])


def report(v, f):
    c, m = crossings(v, f); d = folds(v, f)
    return dict(triangles=len(f), candidate_pairs=int(m), crossing_pairs=len(c), deepest_mm=c[0][3] if c else 0., crossings=[dict(faces=[a, b], at=x, depth_mm=z) for a, b, x, z in c[:20]], folds=len(d), sharpest_folds=[dict(deg=a, at=x) for a, x in d[:20]])


def control(v, f):
    """The same mesh with one outer corner pushed through the knit. Still closed, so only a crossing test can object."""
    u, g, _ = weld(v, f); n = normals(u, g); k = np.random.default_rng(3).permutation(len(u))[:4000]; w = u.copy(); t = cKDTree(u)
    for i in k:                                                                    # a corner with the facing wall 0.4 to 0.7 mm behind it
        near = np.array(t.query_ball_point(u[i], .8)); d = u[near]-u[i]; b = -(d@n[i]); q = (n[near]@n[i] < -.9) & (b > .4) & (b < .7) & (np.linalg.norm(d+b[:, None]*n[i], axis=1) < .25)
        if q.any(): w[i] = u[i]-1.1*n[i]; return w, g
    raise ValueError('no thin wall to test')


def load(path, every=False):
    """{name: (v, f)} in mm. A GLB gives the cover parts, or every mesh if asked."""
    if Path(path).suffix == '.glb':
        from contour.glove import glb
        return {k: m for k, m in glb.meshes(path).items() if every or k.startswith(('contour_cover_', 'contour_nail_'))}
    b = Path(path).read_bytes(); n = int.from_bytes(b[80:84], 'little')
    if len(b) != 84+50*n: raise ValueError('not a binary STL')
    t = np.frombuffer(b, np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), n, 84)['v'].astype(float); return {Path(path).stem: (t.reshape(-1, 3), np.arange(3*n).reshape(-1, 3))}


if __name__ == '__main__':
    p = argparse.ArgumentParser(); p.add_argument('mesh', nargs='+'); p.add_argument('--all', action='store_true', help='every mesh of a GLB, not only the cover'); p.add_argument('--json'); a = p.parse_args(); r = {}
    for m in a.mesh:
        for k, q in load(m, a.all).items(): q = r[f'{Path(m).name}:{k}'] = report(*q); print(f'{Path(m).name}:{k}', {x: q[x] for x in ('triangles', 'crossing_pairs', 'deepest_mm', 'folds')}, q['crossings'][:3], q['sharpest_folds'][:3], flush=True)
    if a.json: Path(a.json).write_text(json.dumps(r, indent=1)+'\n')
    if not r: sys.exit('no mesh found')
    sys.exit(any(q['crossing_pairs'] for q in r.values()))
