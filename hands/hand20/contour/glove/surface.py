"""Triangulate the field and pull every vertex onto it."""
from __future__ import annotations
import numpy as np
from skimage.measure import marching_cubes


def normals(v, f):
    t = v[f]; c = np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]); n = np.stack([np.bincount(f[:, 0], c[:, j], len(v))+np.bincount(f[:, 1], c[:, j], len(v))+np.bincount(f[:, 2], c[:, j], len(v)) for j in range(3)], 1)
    return n/np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)


def extract(F, lo, hi, h, level=0., project=4):
    """Coarse pass finds the active blocks, fine pass runs only there."""
    B = 8; lo = np.asarray(lo, float); n = np.ceil((np.asarray(hi)-lo)/(h*B)).astype(int); H = h*B
    g = np.stack(np.meshgrid(*[lo[i]+H*(np.arange(n[i])+.5) for i in range(3)], indexing='ij'), -1).reshape(-1, 3)
    act = np.abs(F(g)-level) < H*1.35+1.; act = act.reshape(n); vol = np.full(tuple(n*B+1), 20., np.float32)
    I = np.argwhere(act); off = np.stack(np.meshgrid(*[np.arange(B+1)]*3, indexing='ij'), -1).reshape(-1, 3)
    sg = F(g).reshape(n)
    for i, j, k in np.argwhere(~act & (sg < level)): vol[i*B:i*B+B+1, j*B:j*B+B+1, k*B:k*B+B+1] = -20.
    for s in range(0, len(I), 400):
        J = (I[s:s+400, None]*B+off[None]); vol[J[..., 0], J[..., 1], J[..., 2]] = F(lo+h*J.reshape(-1, 3)).reshape(J.shape[:2])
    v, f, *_ = marching_cubes(vol, level); v = lo+h*v.astype(float)
    f = f[:, ::-1] if _outward(v, f) < 0 else f
    raw = v
    for _ in range(project):
        e = .01; d = F(v)-level; gr = np.stack([(F(v+e*np.eye(3)[i])-F(v-e*np.eye(3)[i]))/(2*e) for i in range(3)], 1); m = np.maximum((gr**2).sum(1), .05)
        v = v-np.clip(d/m, -h*.6, h*.6)[:, None]*gr
    return (untangle(raw, v, f) if project else v), f


def untangle(raw, v, f, fold=150., rounds=12):
    """Back off the few corners whose pull made the surface cross or fold.

    Marching cubes never crosses itself. Pulling each corner onto the field on its own can, in a gap about as wide
    as a cell. Around each hit, corners go part of the way back towards `raw`, in the end all the way.
    """
    from scipy.spatial import cKDTree
    from contour.glove import crossing as cx
    w = np.ones(len(v)); T = None; part = np.arange(len(f))
    for k in range(rounds):
        p = raw+w[:, None]*(v-raw); q = f[part]; c, _ = cx.crossings(p, q); at = [x[2] for x in c]+[x[1] for x in cx.folds(p, q, fold)]
        # a sharp fold already in `raw` is geometry, not damage
        if at and not c and all(w[i].max() == 0 for i in cKDTree(p).query_ball_point(np.array(at), .3) if len(i)): at = []
        if not at:
            if len(part) == len(f): return p
            part = np.arange(len(f)); continue                                      # quiet around the hits: look at everything once more
        T = cKDTree(raw); d, _ = cKDTree(np.array(at)).query(raw, distance_upper_bound=1.6); a = np.clip((1.6-d)/.8, 0, 1); w = np.where(np.isfinite(d), np.minimum(w, w*(1-a*(.5 if k < 3 else 1.))), w); w[w < .1] = 0.
        near = np.unique(np.concatenate(T.query_ball_point(np.array(at), 4.))); m = np.zeros(len(v), bool); m[near.astype(int)] = True; part = np.flatnonzero(m[f].any(1))
    raise ValueError(f'surface still crosses itself near {at[:3]}')


def _outward(v, f):
    t = v[f]; return np.einsum('ij,ij->', t[:, 0], np.cross(t[:, 1], t[:, 2]))
