"""How long a closed line of cloth must be to go over the unpowered hand, from beyond the fingertips to the wrist, thumb tip included.

    python -m qualification.cuff_release.retention.entry --cache DIR --out data/entry.json

A flat loop keeps one turn and tilt and moves over the whole hand. At every place the hand's section has a shortest string round it. The
longest of these is what has to pass. Hard mechanism only: nails, wires, cloth thickness and friction are left out, so it reads a few
percent low. donning154 found 289 mm for the rest pose with those parts, and that figure is the one to design to.
"""
from __future__ import annotations
import argparse, json
from pathlib import Path
import numpy as np
from scipy.spatial import ConvexHull

PIVOT = np.array([-15., 45., 0.])                     # planes turn about a point in the palm
TURN, TILT, STEP = np.arange(-24, 25, 12), np.arange(-36, 37, 12), 3.       # degrees about Z, degrees about the turned X, mm
END = 28.                                              # the sweep ends here, where the openings begin to take over
THUMB = ('thumb_opposition', 'thumb_cmc', 'thumb_mcp', 'thumb_ip')
# Thumb angles on the resting hand. All other joints stay as in `rest`.
SETTINGS = {'thumb straight out': (0, 0, 0, 0), 'thumb folded in at its base 20': (23, 20, 29, 0), 'thumb across the palm 35': (35, 6, 29, 0), 'thumb across the palm 60': (60, 6, 29, 0), 'donning139 mild tuck': (45, 25, 25, 20)}


def bodies(parts):
    """Hull edges of every hard part in its link's frame at neutral. A long part is split along its length, so a hollow is not bridged."""
    out = {}
    for n, (link, v, f) in parts.items():
        if any(k in n for k in ('screw', 'insert', 'magnet', 'loom', 'tap', 'pin', 'interposer', 'contacts')): continue        # inside other parts, or soft
        v = np.unique(np.round(v, 3), axis=0); a = int(np.ptp(v, axis=0).argmax()); lo, hi = v[:, a].min(), v[:, a].max(); k = max(1, int(np.ceil((hi - lo) / 15.))); cuts = np.linspace(lo, hi, k + 1); t = np.asarray(f)
        w = np.array(parts[n][1]); e = np.unique(np.sort(np.r_[t[:, :2], t[:, 1:], t[:, [0, 2]]], axis=1), axis=0); p, q = w[e[:, 0]], w[e[:, 1]]
        for c0, c1 in zip(cuts[:-1], cuts[1:]):
            s = [w[(w[:, a] >= c0 - 1e-6) & (w[:, a] <= c1 + 1e-6)]]
            for c in (c0, c1):
                m = (p[:, a] - c) * (q[:, a] - c) < 0; r = ((c - p[m, a]) / (q[m, a] - p[m, a]))[:, None]; s.append(p[m] + r * (q[m] - p[m]))
            s = np.concatenate(s)
            if len(s) < 5: continue
            try: h = ConvexHull(s)
            except Exception: continue
            g = np.unique(np.sort(np.r_[h.simplices[:, :2], h.simplices[:, 1:], h.simplices[:, [0, 2]]], axis=1), axis=0); out.setdefault(link, []).append((s[g[:, 0]], s[g[:, 1]]))
    return {k: (np.concatenate([a for a, _ in v]), np.concatenate([b for _, b in v])) for k, v in out.items()}


def posed(body, pose):
    from slim import profile
    F0, T = profile.frames('neutral'), profile.frames(pose); a, b = [], []
    for link, (p, q) in body.items():
        M = T[link] @ np.linalg.inv(F0[link]); a.append(p @ M[:3, :3].T + M[:3, 3]); b.append(q @ M[:3, :3].T + M[:3, 3])
    return np.concatenate(a), np.concatenate(b)


def normal(turn, tilt):
    a, t = np.radians((turn, tilt)); return np.array([np.sin(a) * np.cos(t), np.cos(a) * np.cos(t), np.sin(t)])


def string(p, n):
    """Shortest string round points in a plane with normal n."""
    u = np.cross(n, (0, 0, 1.)); u /= np.linalg.norm(u); q = np.c_[p @ u, p @ np.cross(n, u)]
    try: return float(ConvexHull(q).area)
    except Exception: return 0.


def field(a, b, turn=TURN, tilt=TILT, step=STEP):
    """String length for every turn, tilt and distance from the pivot. 0 where the plane misses the hand on the finger side."""
    d = np.arange(-60., 181., step); G = np.zeros((len(turn), len(tilt), len(d)))
    for i, x in enumerate(turn):
        for j, y in enumerate(tilt):
            n = normal(x, y); ha, hb = (a - PIVOT) @ n, (b - PIVOT) @ n; lo, hi = np.minimum(ha, hb), np.maximum(ha, hb)
            for k, c in enumerate(d):
                m = (lo < c) & (hi > c)
                if m.sum() > 2: w = ((c - ha[m]) / (hb[m] - ha[m]))[:, None]; G[i, j, k] = string(a[m] + w * (b[m] - a[m]), n)
    return d, G


def sweep(d, G, turn=TURN, tilt=TILT, end=END):
    """Longest string on the way to `end`, for a level loop and for the best fixed turn and tilt."""
    S = np.array([[G[i, j][d >= (end - PIVOT[1]) * normal(x, y)[1]].max() for j, y in enumerate(tilt)] for i, x in enumerate(turn)]); i, j = np.unravel_index(S.argmin(), S.shape)
    return dict(level_mm=round(float(S[list(turn).index(0), list(tilt).index(0)]), 1), best_mm=round(float(S[i, j]), 1), turn_deg=int(turn[i]), tilt_deg=int(tilt[j]))


def main():
    from slim import profile
    from .. import check as K
    a = argparse.ArgumentParser(); a.add_argument('--cache', required=True); a.add_argument('--out', type=Path, required=True); o = a.parse_args(); body = bodies(K.mechanism(o.cache)); rest = profile.pose('rest')
    hands = {p: p for p in ('rest', 'neutral', 'open')} | {n: {**rest, **dict(zip(THUMB, map(float, q)))} for n, q in SETTINGS.items()}
    r = dict(schema='cuff_release.entry.v1', status='Geometry of the hard parts only. Not a donning test.', sources=K.digest((*K.HARD, 'qualification/cuff_release/retention/entry.py')), loops={n: sweep(*field(*posed(body, p))) for n, p in hands.items()})
    o.out.write_text(json.dumps(r, indent=1) + '\n'); print(json.dumps(r['loops'], indent=0))


if __name__ == '__main__': main()
