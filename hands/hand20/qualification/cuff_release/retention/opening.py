"""How far the cloth of a finished Seam sewing pattern must stretch to go over the hand, for several wrist openings.

    python -m qualification.cuff_release.retention.opening --pattern KIT --out data/opening.json

KIT is the folder written by the sewing pattern's own tool. Lengths are taken on its flat BACK and PALM, so its ease is already in them.

A closed line of cloth runs over BACK from the thumb-side seam to the little-finger seam and returns over PALM. It stays inside the cloth and goes
round the thumb web. Below the end of an opening it also gains the gap between the two edges THERE: at a distance d below the end, a V of angle v
gives 2 d sin(v / 2). A gap does not stretch, so the cloth has to bring the rest: (loop - gap) / cloth - 1. The line that needs most decides, and
the skirt's cord edge is held to the same limits. Lengths only, no fabric, force or friction.
"""
from __future__ import annotations
import argparse, hashlib, json
from pathlib import Path
import numpy as np
import shapely
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from . import layout as L
from ..pattern import GUARD, LOOP

HANDS = dict(relaxed=LOOP['target'], straight=350.)    # string loops. Straight: 337.49 for `neutral` from donning159, plus 3 %, rounded up
LIMITS = dict(closed=15., at_60=25.)                   # % of stretch the sewing pattern allows above its openings, and anywhere with both spread to 60 degrees
ANGLES = (60., 70., 80., 90., 120.)
SEAMS = dict(thumb=('E2', 'S2'), little=('E3', 'S3'))
STEP, UP = 1., dict(thumb=120., little=60.)            # sampling along the seams, and how far above an opening lines are tried, mm
THUMB_TIP = (-108.5, 97., -15.)                        # beyond this place on the seam a line no longer holds the thumb
# Where each opening ends: a height Y on the hand or a mark of the pattern, mm of seam added to it, and the number of skirt strips.
DESIGNS = {'Y 40': (40., 0, 40., 0, 2), 'Y 45': (45., 0, 45., 0, 2), 'Y 45, four skirt strips': (45., 0, 45., 0, 4),
           'S2.4': ('S2.4', 0, 45., 0, 2), 'S2.4, four skirt strips': ('S2.4', 0, 45., 0, 4), 'S2.4 and little finger 10 mm more, four skirt strips': ('S2.4', 0, 45., 10, 4)}


def _walk(p): return np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
def _at(p, s): u = _walk(p); return np.c_[[np.interp(s, u, c) for c in p.T]].T


def read(folder):
    """Seam lines of both pieces from the hem upward, flat, with the height Y each point has on the hand."""
    d = Path(folder); m = json.loads((d / 'pattern_manifest.json').read_text()); f = {}
    for q in m['files']:
        if q['role'] in ('pattern_data', 'skin_to_cloth_net'):
            if hashlib.sha256((d / q['path']).read_bytes()).hexdigest() != q['sha256']: raise ValueError(f"{q['path']}: file does not match its manifest")
            f[q['role']] = d / q['path']
    data = json.loads(f['pattern_data'].read_text()); net = np.load(f['skin_to_cloth_net'], allow_pickle=False); names = list(net['names']); out = {}
    if data['kit_id'] != m['kit_id']: raise ValueError('data and manifest are from different kits')
    from scipy.spatial import cKDTree
    for part in ('BACK', 'PALM'):
        k = names.index(part); ids = np.unique(net['faces'][net['panel'] == k]); U = net['flat'][net['flat_start'][k]:net['flat_start'][k + 1]]; tree = cKDTree(U); p = data['pieces'][part]; ring = np.array(p['stitch'], float); ring = np.r_[ring, ring[:1]]; u = _walk(ring)
        for side, (low, high) in SEAMS.items():
            def cut(n): a, b = p['edges'][n]; return np.r_[_at(ring, [a]), ring[(u > a) & (u < b)], _at(ring, [b])]
            e, s = cut(low), cut(high); e = e if min(np.linalg.norm(e[-1] - s[i]) for i in (0, -1)) < min(np.linalg.norm(e[0] - s[i]) for i in (0, -1)) else e[::-1]; s = s if np.linalg.norm(s[0] - e[-1]) < np.linalg.norm(s[-1] - e[-1]) else s[::-1]
            q = np.r_[e, s[1:]]; q = q[np.r_[True, np.linalg.norm(np.diff(q, axis=0), axis=1) > 1e-6]]; out[part, side] = dict(line=q, y=net['hand'][ids][tree.query(q)[1], 1], sewn_from=float(_walk(e)[-1]))
        out[part, 'outline'] = ring; out[part, 'marks'] = {m[0]: np.array(m[1], float) for m in p['marks']}; out[part, 'tip'] = U[np.linalg.norm(net['hand'][ids] - THUMB_TIP, axis=1).argmin()]
    return out, dict(kit_id=m['kit_id'], revision=m['revision'], skin_sha256=m['source_stl_sha256'], data_sha256=hashlib.sha256(f['pattern_data'].read_bytes()).hexdigest(), openings_end_y=data['entry']['open_from_hem_to_y'], tool_says_above_mm=data['entry']['shortest_closed_line_above_mm'])


def _up_to(q, y):
    """Distance along a seam from the hem to the first point at height y on the hand."""
    i = int(np.argmax(q['y'] >= y)); return float(_walk(q['line'])[i])


def _paths(outline, A, B):
    """Shortest ways from each point of A to each point of B that stay inside a flat piece."""
    ring = np.array(shapely.geometry.polygon.orient(shapely.Polygon(outline).buffer(0).simplify(.08)).exterior.coords)[:-1]; a, b = ring - np.roll(ring, 1, 0), np.roll(ring, -1, 0) - ring; corner = ring[a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0] < 0]
    room = shapely.Polygon(outline).buffer(.12); shapely.prepare(room); q = np.vstack([A, B, corner]); i, j = np.triu_indices(len(q), 1); keep = j >= len(A); i, j = i[keep], j[keep]
    ok = shapely.covers(room, shapely.linestrings(np.stack([q[i], q[j]], 1))); i, j = i[ok], j[ok]
    return dijkstra(csr_matrix((np.linalg.norm(q[i] - q[j], axis=1), (i, j)), (len(q),) * 2), directed=False, indices=np.arange(len(A)))[:, len(A):len(A) + len(B)]


def _stop_at(pat, part, side, stop):
    k = pat[part, side]
    if not isinstance(stop, str):
        return _up_to(k, stop)
    if stop == 'open' or (stop == 'S2.4' and stop not in pat[part, 'marks']):
        return float(k['sewn_from'])
    return float(_walk(k['line'])[np.linalg.norm(k['line'] - pat[part, 'marks'][stop], axis=1).argmin()])


class Wrist:
    """Both pieces with an opening at the thumb and one at the little finger. `guard` mm of each are lost at the end."""
    def __init__(s, pat, thumb=45., little=45., more=(0., 0.), strips=2, guard=GUARD):
        s.n, s.x, s.strips = {}, {}, strips
        for side, stop, add in zip(SEAMS, (thumb, little), more):
            q = [pat[p, side] for p in ('BACK', 'PALM')]; at = [_stop_at(pat, p, side, stop) for p in ('BACK', 'PALM')]
            end = [a + add - guard for a in at]; n = np.arange(-int(min(end) / STEP), int(min(UP[side], *(_walk(k['line'])[-1] - e for k, e in zip(q, end))) / STEP) + 1) * STEP; x = [_at(k['line'], e + n) for k, e in zip(q, end)]
            if side == 'thumb': c = int(np.linalg.norm(x[0] - pat['BACK', 'tip'], axis=1).argmin()) + 1; n, x = n[:c], [v[:c] for v in x]
            s.n[side], s.x[side] = n, x
        s.cloth = sum(_paths(pat[p, 'outline'], s.x['thumb'][k], s.x['little'][k]) for k, p in enumerate(('BACK', 'PALM')))
        deep = lambda side, q: np.mean([np.linalg.norm(x - x[s.n[side] == 0], axis=1) if q is None else np.linalg.norm(_at(pat[p, side]['line'], [_up_to(pat[p, side], q)])[0] - x[s.n[side] == 0][0]) for x, p in zip(s.x[side], ('BACK', 'PALM'))], axis=0)
        s.deep = sum(np.where(s.n[k] < 0, deep(k, None), 0.)[(slice(None), None) if k == 'thumb' else (None, slice(None))] for k in SEAMS)
        s.bond = float(sum(deep(k, L.BOND_Y) for k in SEAMS))              # from the ends of both openings down to the skirt's bond line

    def closed(s):
        """Shortest closed line that crosses no opening. No angle changes it."""
        return float(s.cloth[np.ix_(s.n['thumb'] >= 0, s.n['little'] >= 0)].min())

    def glove(s, loop, v):
        """Largest stretch of the glove's cloth, in %, with both openings spread to a V of angle v."""
        return float(100 * ((loop - 2 * np.sin(np.radians(v / 2)) * s.deep) / s.cloth - 1).max())

    def skirt(s, loop, v):
        """The same for the skirt's cord edge. Every split of the skirt opens over its free height, the glove's openings add theirs."""
        return float(100 * ((loop - 2 * np.sin(np.radians(v / 2)) * (s.strips * (L.BOND_Y - L.Y_CORD) + s.bond)) / float(L.groove()[0][-1]) - 1))

    def angle(s, loop, limit):
        """Smallest V angle at which glove and skirt both stay within a stretch limit, None if there is none."""
        f = lambda v: max(s.glove(loop, v), s.skirt(loop, v)) - limit
        if f(150.) > 0: return None
        a, b = 20., 150.
        while b - a > .05: a, b = ((a + b) / 2, b) if f((a + b) / 2) > 0 else (a, (a + b) / 2)
        return round(b, 1)


def study(pat, designs=None):
    out = {}
    if designs is None:
        designs = dict(DESIGNS)
        if 'S2.4' not in pat['BACK', 'marks']:
            designs['as cut (E2/E3), four skirt strips'] = ('open', 0, 'open', 0, 4)
    for name, (thumb, a, little, b, strips) in designs.items():
        w = Wrist(pat, thumb, little, (a, b), strips); rows = {}
        for hand, loop in HANDS.items():
            closed = 100 * max(loop / w.closed() - 1, 0); at = {f'{v:g}': [round(max(w.glove(loop, v), 0), 1), round(max(w.skirt(loop, v), 0), 1)] for v in ANGLES}
            rows[hand] = dict(closed_pct=round(closed, 1), glove_and_skirt_pct_at=at, smallest_angle_for_25_pct=w.angle(loop, LIMITS['at_60']), within_limits=bool(closed <= LIMITS['closed'] and max(at['60']) <= LIMITS['at_60']))
        out[name] = dict(closed_line_mm=round(w.closed(), 1), without_guard_mm=round(Wrist(pat, thumb, little, (a, b), strips, 0.).closed(), 1), skirt_strips=strips, **rows)
    return out


def main():
    a = argparse.ArgumentParser(); a.add_argument('--pattern', required=True); a.add_argument('--out', type=Path, required=True); o = a.parse_args(); pat, ident = read(o.pattern)
    r = dict(schema='cuff_release.opening.v2', status='Lengths on a flat pattern that is on hold. Not sewn, worn or pulled.', source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), pattern=ident, loops_mm=HANDS, limits_pct=LIMITS, guard_mm=GUARD, results=study(pat))
    o.out.write_text(json.dumps(r, indent=1) + '\n')
    for n, q in r['results'].items():
        for h in HANDS: print(f"{n:55s} {q['closed_line_mm']:6.1f} {h:8s}", q[h])


if __name__ == '__main__': main()
