"""Build the sewing pattern: cut the skin, lay each panel flat, add marks, laps and labels.

Both sides of every seam come from one 3D line. A mark with the same name on two
pieces is therefore the same point of the hand, not the same distance along two
separately drawn edges. All flat coordinates are mm, seen from OUTSIDE the glove.

Layers, bottom to top: strips, BACK, PALM. BACK has no room for laps in its
narrow finger slits, so the strips carry them. Beside a nail that would put two
layers under it, so there the lap changes over to BACK, at a marked switch point.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from itertools import product
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import trimesh
from scipy.ndimage import gaussian_filter1d
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree
from shapely import LinearRing, LineString, Point, Polygon, covers, linestrings, prepare
from shapely.ops import unary_union
from shapely.validation import explain_validity

from slim import profile

from . import flatten, seams
from .surface import DIGITS, END, FINGERS, keep_clear, outer_skin, sha256_file

OUTPUT_TAG, REVISION = 'p58', 7
SOURCE_PLAN = 'poses62'
EASE_CIRC, EASE_AXIAL, SEAM_MM = .945, .97, 3.
TIP_LAP, WEB_LAP, HEM_TURN = 2., 2., 6.       # narrower laps round the fingertips and in the webs; hem turned inside once
STEP, SMOOTH = .5, 1.0           # spacing of the shared line and the smoothing of its zigzag, mm
MARK_EVERY = 20.
DOT_CLEAR = 1.5                  # grip dots with a centre closer than this to a seam are left off
BOND_Y = 8.                      # skirt bond line on the hand, from cuff_release
COUPON = (100., 50.)
CORD, CORD_CUT = .8, 285.        # one open elastic cord, drawn in after the glove is seated (cuff owner, like the four numbers below)
TO_KNOT, CORD_END, TAIL = 25., 60., 15.     # both ways from the groove to the knot together; each end to thread and tie with; what is left of it after tying
SPACER = 1.                      # the zigzag is sewn over this, so that the cord and its joint to the pull thread both pass
RAW_Y, ROWS = -3.5, (-3.2, -2.)  # raw lower edge of the skirt on the hand, and the two needle rows of the zigzag over the cord (cuff owner)
CORD_ENDS = dict(BACK=3.65, PALM=-4.2)      # Z at the thumb side where the zigzag stops, so that both cord ends can leave
CORD_WAY = -11.                  # above the slot, the palm half is cut back to this Z: clear of both cord ends and of the knot
FIRM_FROM = 28.                  # the palm side of the thumb seam is held to its length from this Y up
BARE = 4.                        # cord left bare between the halves at the little-finger side
NAIL_CLEAR = .5                  # least distance from the edge of a strip lap to a nail
NO_NAIL = 13.                    # without nail files, the switch point is this far from the tip end of a finger seam
NOTCH_STOP, SNIP_STOP = .8, .8   # uncut cloth left between the stitch line and a notch or a snip
LAP_SLACK = .05                  # a lap edge may differ this much from the line it lies on before it is notched or snipped
NOTCH, SNIP = 1.4, 1.9           # widest notch, and widest gap one snip may open
NOTCH_MOST = 1.7                 # a notch may be this wide when more notches would leave less than MOUTHS of cloth between two
SNIP_MOST, MOUTHS = 2.7, 2.6     # a snip may open this far when more snips would leave less than MOUTHS of cloth between two at the outer edge
OPENINGS = {'S2': 'E2', 'S3': 'E3'}        # both side seams stay open at the wrist, under these names
ENTRY_TOP = {'S2': (45., 40.), 'S3': (62., 0.)}      # each stays open from the hem to this Y on the hand, and so many mm of seam further
FLAP = 8.                        # cloth of BACK that lies under PALM along an opening, at the hem
FLAP_HIGH, HIGH_FROM = 6.4, 3.5  # narrower above the collar: 8 mm would lie in the moving thumb yoke and on the palm (cuff owner, cord159)
THUMB_FLAP = 45., 8.              # the thumb opening's flap narrows to a sewn seam's lap from this Y on, over so many mm: the last thumb wires run beside it
BAR = 2.5                        # of each opening the bar at its top may use up
PASS_GIRTHS = {'relaxed rest pose': 300.}  # loop over the whole thumb. Bare hand 273 to 285 mm by two methods, CAD skin 289 mm, plus 3 %, rounded up. Must pass WITHOUT stretch
STRAIGHT_THUMB = 350.            # the same loop when the thumb stands straight out: bare hand 333 to 338 mm, plus 3 %, rounded up. May stretch the cloth, within the limits
V_SPREAD = (60., 70., 90., 180.)      # angle to which the cloth beside an opening is spread while the hand passes
EASE_MM, EASE_PCT = .4, 3.       # a longer edge between two marks is written on the piece from here up


@dataclass
class Panel:
    """One panel of the net: the same triangles on the hand (V) and flat (U)."""
    name: str
    ids: np.ndarray
    V: np.ndarray
    F: np.ndarray
    U: np.ndarray
    W: np.ndarray

    def __post_init__(self):
        self.tree3, self.tree2 = cKDTree(self.V[self.F].mean(1)), cKDTree(self.U[self.F].mean(1))

    def _nearest(self, X, tree, q, k=24):
        q = np.atleast_2d(q)
        i = tree.query(q, k=min(k, len(self.F)))[1]
        n, k = i.shape
        T = X[self.F[i.ravel()]]
        T = np.concatenate([T, np.zeros((*T.shape[:2], 3 - T.shape[2]))], axis=2)
        Q = np.repeat(np.c_[q, np.zeros((n, 3 - q.shape[1]))], k, axis=0)
        c = trimesh.triangles.closest_point(T, Q)
        d = np.linalg.norm(c - Q, axis=1).reshape(n, k)
        j = d.argmin(1) + np.arange(n) * k
        b = np.nan_to_num(trimesh.triangles.points_to_barycentric(T[j], c[j]), nan=1 / 3)
        f, d = self.F[i.ravel()[j]], d.ravel()[j]
        far = d > .005                                       # a long thin triangle can hide behind many small ones
        if k == 24 and far.any():
            f[far], b[far], d[far] = self._nearest(X, tree, q[far], 400)
        return f, b, d

    def down(self, p):
        """Flat position of points on the hand, and how far they were from the skin."""
        f, b, d = self._nearest(self.V, self.tree3, p)
        return np.einsum('ij,ijk->ik', b, self.U[f]), d

    def up(self, u):
        """Point of the hand under a flat position, and how far outside the panel it was."""
        f, b, d = self._nearest(self.U, self.tree2, u)
        return np.einsum('ij,ijk->ik', b, self.V[f]), d


@dataclass
class Piece:
    name: str
    title: str
    outline: np.ndarray                    # stitch line, cloth on the left
    edges: dict[str, tuple[float, float]]  # seam name -> start and end along the outline
    cut: np.ndarray                        # cutting line, laps included
    marks: list = field(default_factory=list)   # (label, xy, inward unit vector)
    lines: list = field(default_factory=list)   # (kind, points, text)
    dots: list = field(default_factory=list)    # (xy, radius, keep)
    notes: list = field(default_factory=list)   # (text, xy, size)
    grain: tuple = ()
    laps: dict = field(default_factory=dict)
    holes: list = field(default_factory=list)
    lap_runs: list = field(default_factory=list)   # (seam, start, end) in mm along the outline
    relief: list = field(default_factory=list)     # (notch | snip, points): notches are cut out, snips are cut in
    points: list = field(default_factory=list)     # (label, web | tip | switch | stop, xy, point of the hand)
    ease: list = field(default_factory=list)       # (text, xy): this piece is longer here
    caption: str = ''                      # printed below the piece when there is no room on it


def _length(p):
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


def _runs(panels, lab, F):
    """Split every panel's edge into seams. Returns {(panel, neighbour, k): vertex ids in panel order}."""
    side = {}
    for t, l in zip(F.tolist(), lab.tolist()):
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            side[a, b] = l
    out = {}
    for k, p in enumerate(panels):
        rim = p.ids[flatten.loop(p.F)]
        n = np.array([side.get((b, a), -1) for a, b in zip(rim, np.roll(rim, -1))])
        turn = np.flatnonzero(n != np.roll(n, 1))
        for a, b in zip(turn, np.r_[turn[1:], turn[0] + len(rim)]):
            out[k, int(n[a]), len(out)] = rim[np.arange(a, b + 1) % len(rim)]
    return out


def _seam_name(a, b, ids, V):
    """Names say what is joined: S outline, T fingertip, B and P strip to BACK or PALM, W web."""
    if b >= 2:
        if a >= 2:
            return f'W{(a - 2) // 2 + 1}'
        return f'{"BP"[a]}{b - 1}'
    if a < 2:
        frames = profile.frames('neutral')
        for d in DIGITS:
            T = frames[END[d]]
            tip = T[:3, 3] + T[:3, 1] * profile.lengths(d)[2]
            if np.linalg.norm(V[ids] - tip, axis=1).min() < 6.:
                return {'index': 'S1', 'thumb': 'S2', 'little': 'S3', 'middle': 'T1', 'ring': 'T2'}[d]
    raise ValueError(f'Unexpected seam between {seams.PANELS[a]} and {seams.PANELS[b]}')


def _even(ids, X, where):
    """Values X at even steps of STEP along the shared line `where`, smoothed, ends fixed."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(where[ids], axis=0), axis=1))]
    n = max(int(round(s[-1] / STEP)), 4)
    at = np.linspace(0, s[-1], n + 1)
    p = np.stack([np.interp(at, s, c) for c in X.T], axis=1)
    m = min(int(6 * SMOOTH / STEP), n)                       # odd mirror keeps each end where it is
    q = np.vstack([2 * p[0] - p[m:0:-1], p, 2 * p[-1] - p[-2:-m - 2:-1]])
    return gaussian_filter1d(q, SMOOTH / STEP, axis=0)[m:m + n + 1]


def _girth(panels, y, which=(0, 1)):
    """Length on the hand and in flat cloth of the line at height y round the wrist."""
    hand = flat = 0.
    for k in which:
        p = panels[k]
        h = p.V[p.F][:, :, 1] - y
        t = np.flatnonzero((h.min(1) < 0) & (h.max(1) > 0))
        for X, add in ((p.V, 0), (p.U, 1)):
            C, H = X[p.F[t]], h[t]
            ends = []
            for i, j in ((0, 1), (1, 2), (2, 0)):
                hit = H[:, i] * H[:, j] < 0
                w = np.where(hit, H[:, i] / np.where(hit, H[:, i] - H[:, j], 1.), np.nan)[:, None]
                ends.append(C[:, i] + w * (C[:, j] - C[:, i]))
            E = np.stack(ends, axis=1)
            ok = np.isfinite(E[..., 0])
            two = ok.sum(1) == 2
            q = E[two][ok[two]].reshape(-1, 2, X.shape[1])
            d = float(np.linalg.norm(q[:, 0] - q[:, 1], axis=1).sum())
            hand, flat = (hand, flat + d) if add else (hand + d, flat)
    return hand, flat


def _level(panel, y, away=1.):
    """Flat polyline of the points of a panel at height y, in order."""
    h = panel.V[panel.F][:, :, 1] - y
    t = np.flatnonzero((h.min(1) < 0) & (h.max(1) > 0))
    f = panel.F[t]
    pts = panel.U[f].mean(1)
    pts = pts[np.argsort(pts[:, 0])]
    x = np.arange(pts[0, 0] + away, pts[-1, 0] - away, 2.)
    return np.c_[x, gaussian_filter1d(np.interp(x, pts[:, 0], pts[:, 1]), 2.)]


def _room(line, stitch, want, share=.5):
    """Lap width along an edge: as asked, but never past the middle of the slit it faces (or `share` of it)."""
    ring = LineString(np.vstack([stitch, stitch[:1]]))
    t = np.gradient(line, axis=0)
    n = np.c_[t[:, 1], -t[:, 0]] / np.linalg.norm(t, axis=1, keepdims=True)      # outward, cloth is on the left
    w = np.broadcast_to(want, len(line)).astype(float).copy()
    for i, (q, d) in enumerate(zip(line, n)):
        for turn in (-.5, 0., .5):
            c, s = np.cos(turn), np.sin(turn)
            e = np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])
            hit = ring.intersection(LineString([q + .05 * e, q + 2.2 * w.max() * e]))
            if not hit.is_empty:
                w[i] = min(w[i], hit.distance(Point(q)) * np.cos(turn) * share - .2)
    return gaussian_filter1d(np.clip(w, .3, None), 2., mode='nearest')


def _lap(stitch, parts):
    """Cutting outline: stitch line plus a strip of the given width along each lapped edge."""
    P = Polygon(stitch)
    strips, ends = [], []
    for line, w in parts:
        t = np.gradient(line, axis=0)
        t = gaussian_filter1d(t, 20. if w.max() >= HEM_TURN else 1., axis=0, mode='nearest')      # the hem turns up straight, wide flaps run smooth
        far = line + np.c_[t[:, 1], -t[:, 0]] / np.linalg.norm(t, axis=1, keepdims=True) * w[:, None]
        band = [Polygon([line[i], line[i + 1], far[i + 1], far[i]]).buffer(.01) for i in range(len(line) - 1)]
        strips.append(unary_union(band).difference(P))
        ends.append((line[0], far[0], line[-1], far[-1]))
    for i, a in enumerate(ends):                             # fill the wedge where one lapped edge runs into the next
        for b in ends[:i] + ends[i + 1:]:
            if np.linalg.norm(a[2] - b[0]) < .01:
                strips.append(Polygon([a[2], a[3], b[1]]).buffer(.03).difference(P))
    U = unary_union([P.buffer(.01), *strips]).buffer(.05).buffer(-.05)
    if U.geom_type != 'Polygon' or U.interiors:
        raise ValueError('Two laps run into each other')
    return np.array(U.simplify(.02).exterior.coords)[:-1]


def _right(line, smooth=3.):
    """Unit vector to the right of a line. That is outward on a piece, and inward on its partner walked the same way."""
    t = np.gradient(gaussian_filter1d(line, smooth, axis=0, mode='nearest'), axis=0)
    return np.c_[t[:, 1], -t[:, 0]] / np.linalg.norm(t, axis=1, keepdims=True)


def _relief(q, o, w, cut, avoid, flap=False):
    """Notches where the outer edge of a lap is longer than the line of the upper piece it lies on, snips where it is shorter.

    `q` is the lapped edge, `o` the same points on the upper piece. Up to LAP_SLACK is left to the cloth.
    A loose flap gets one snip where a sewn lap would get several.
    """
    n, m = _right(q), _right(o)
    Q, O = (gaussian_filter1d(x, 3., axis=0, mode='nearest') for x in (q, o))
    own, upper = (gaussian_filter1d(np.linalg.norm(np.diff(x + v * w[:, None], axis=0), axis=1), 6., mode='nearest') for x, v in ((Q, n), (O, m)))
    ring, out, made = LinearRing(cut), [], []
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    for kind, rate, widest, stop in (('notch', own - upper * (1 + LAP_SLACK), NOTCH, NOTCH_STOP), ('snip', upper / (1 + LAP_SLACK) - own, SNIP, SNIP_STOP)):
        need = np.clip(rate, 0, None)
        need[(s[1:] < 1.5) | (s[1:] > s[-1] - 1.5)] = 0.
        turn = np.flatnonzero(np.diff(np.r_[0, need > 0, 0]))
        for a, b in turn.reshape(-1, 2):
            total = need[a:b].sum()
            if total < .5:
                continue
            if flap and kind == 'notch':
                continue
            count = 1 if flap else int(np.ceil(total / widest))
            at = None
            if kind == 'snip' and count > 1:
                count, at = _even_snips(q, n, w, ring, need, a, b, avoid, count, stop)
            spread = lambda c: np.interp((np.arange(c) + .5) * total / c, np.cumsum(need[a:b]), np.arange(a, b))
            crowd = False
            if kind == 'notch' and count > 1:                        # do they leave too little cloth between two at the outer edge?
                i = np.round(spread(count)).astype(int)
                crowd = (np.linalg.norm(np.diff((q + n * w[:, None])[i], axis=0), axis=1) - total / count).min() < MOUTHS
                count -= int(crowd and total / (count - 1) <= NOTCH_MOST)
            each = total / count
            if at is None:
                at = spread(count)
            apart = each + .83 * MOUTHS if kind == 'notch' else 2.2      # between centres on the stitch line, the outer edge is longer
            for x in at:
                free = [i for i in range(3, len(q) - 3) if all(np.linalg.norm(q[i] - p) > r for p, r in (*((p, 1.6) for p in avoid), *((p, apart) for p in made)))]
                i = min(free, key=lambda i: abs(i - x))
                far = w[max(i - 20, 0):i + 21].max() + 1.5       # a flap may be wider just beside the cut
                hit = ring.intersection(LineString([q[i] + n[i] * stop, q[i] + n[i] * far]))
                if hit.is_empty:
                    raise ValueError('A relief cut does not reach the edge of its lap')
                c = ring.project(hit if hit.geom_type == 'Point' else hit.geoms[0])
                tip = q[i] + n[i] * stop
                made.append(q[i])
                if kind == 'snip':
                    out.append((kind, np.array([ring.interpolate(c).coords[0], tip])))
                else:
                    ends = [np.array(ring.interpolate((c + d) % ring.length).coords[0]) for d in (-each / 2, each / 2)]
                    out.append((kind, np.array([ends[0], tip, ends[1]])))
    return out


def _even_snips(q, n, w, ring, need, a, b, avoid, count, stop):
    """Places for several snips in one lap, each as near as possible to the middle of its share of the missing length,
    with MOUTHS of cloth or more between them at the outer edge. One snip fewer is used when they would crowd."""
    free, mouth, total = [], [], need[a:b].sum()
    for i in range(max(a, 3), min(b, len(q) - 3)):
        hit = ring.intersection(LineString([q[i] + n[i] * stop, q[i] + n[i] * (w[i] + 1.5)]))
        if not hit.is_empty and all(np.linalg.norm(q[i] - p) > 1.6 for p in avoid):
            free.append(i)
            mouth.append(ring.project(hit if hit.geom_type == 'Point' else hit.geoms[0]))
    if len(free) > 1:
        mouth = np.array(mouth)
        mouth = np.abs((mouth - mouth[0] + ring.length / 2) % ring.length - ring.length / 2)
        for c in range(count, 0, -1):
            if total / c > SNIP_MOST:
                break
            want = np.interp(np.interp((np.arange(c) + .5) * total / c, np.cumsum(need[a:b]), np.arange(a, b)), free, mouth)
            near = [np.argsort(np.abs(mouth - x))[:15] for x in want]
            sets = np.array(list(product(*near)))
            at = mouth[sets]
            gap = np.diff(at, axis=1).min(1) if c > 1 else np.full(len(sets), np.inf)
            off = np.abs(at - want).sum(1)
            good = gap >= MOUTHS
            if good.any():
                return c, [free[j] for j in sets[np.argmin(np.where(good, off, np.inf))]]
    raise ValueError(f'No room for {count} snips with {MOUTHS} mm of cloth between them')


def _switch(q, web_last, nails, seam_mm):
    """Index on a finger seam, counted along `q`, where its lap changes from the strip to BACK so that none lies under a nail."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    s = s[-1] - s if web_last else s
    N = [Polygon(n) for n in nails.values() if n is not None]
    if N:
        near = np.array([min(n.distance(Point(p)) for n in N) for p in q]) < seam_mm + NAIL_CLEAR
        if not near.any():
            return None
        limit = s[near].min()
    else:
        limit = s.max() - NO_NAIL
    return int(np.abs(np.where(s < limit, s, -np.inf) - limit).argmin())


def _inside(outline, A, B):
    """Shortest ways from each point of A to each point of B that stay on a flat piece. They bend only round its hollow corners."""
    ring = np.array(Polygon(outline).simplify(.08).exterior.coords)[:-1]
    a, b = ring - np.roll(ring, 1, 0), np.roll(ring, -1, 0) - ring
    turn = (a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) * np.sign(np.sum(ring[:, 0] * np.roll(ring[:, 1], -1) - np.roll(ring[:, 0], -1) * ring[:, 1]))
    q = np.vstack([A, B, ring[turn < 0]])
    room = Polygon(outline).buffer(.12)
    prepare(room)
    i, j = np.triu_indices(len(q), 1)
    i, j = i[j >= len(A)], j[j >= len(A)]
    ok = covers(room, linestrings(np.stack([q[i], q[j]], 1)))
    i, j = i[ok], j[ok]
    way = dijkstra(csr_matrix((np.linalg.norm(q[i] - q[j], axis=1) + 1e-9, (i, j)), (len(q),) * 2), directed=False, indices=np.arange(len(A)))
    return way[:, len(A):len(A) + len(B)]


def _entry(outlines, at, joins, frames):
    """How far the cloth must stretch to pass the hand with both openings spread, from flat lengths.

    A closed line of cloth runs over BACK from the thumb seam to the little-finger seam and back over PALM. It stays on
    the pieces, so it goes round the thumb web and not across the air beside it. Where it crosses an opening it also has the
    gap there: at a distance d below the end of the opening a V of angle v gives 2 d sin(v / 2). A gap does not stretch, so the
    cloth of that line brings the rest: (loop - gap) / cloth - 1. The line that needs most counts.
    Both ends count from BAR below the stop mark, as if the bar there had used that much up.
    """
    tip = frames[END['thumb']][:3, 3] + frames[END['thumb']][:3, 1] * profile.lengths('thumb')[2]
    side = {}
    for n in OPENINGS:
        low, high = OPENINGS[n], n
        q = {}
        for m in (low, high):
            q[m] = [joins[m][2], at[0, m], at[1, m][::-1]]
        if q[low][0][0, 1] > q[low][0][-1, 1]:               # upward from the hem
            q[low] = [x[::-1] for x in q[low]]
        if np.linalg.norm(q[high][0][0] - q[low][0][-1]) > .01:
            q[high] = [x[::-1] for x in q[high]]
        hand, back, palm = (np.vstack([a, b[1:]]) for a, b in zip(q[low], q[high]))
        run = np.r_[0, np.cumsum(np.linalg.norm(np.diff(back, axis=0), axis=1))]
        end = int(np.argmax(run >= run[len(q[low][0]) - 1] - BAR))
        last = int(np.linalg.norm(hand - tip, axis=1).argmin()) if n == 'S2' else min(end + 160, len(hand) - 1)      # past its tip a line no longer holds the thumb
        keep = np.r_[np.arange(end % 2, last + 1, 2)]
        deep = (np.linalg.norm(back - back[end], axis=1) + np.linalg.norm(palm - palm[end], axis=1)) / 2
        side[n] = back[keep], palm[keep], np.where(np.arange(len(back)) < end, deep, 0.)[keep], keep >= end
    (b2, p2, d2, up2), (b3, p3, d3, up3) = side.values()
    cloth = _inside(outlines[0], b2, b3) + _inside(outlines[1], p2, p3)
    above = float(cloth[np.ix_(up2, up3)].min())
    gap = {v: 2 * np.sin(np.radians(v / 2)) * (d2[:, None] + d3[None]) for v in V_SPREAD}
    most = lambda loop, v: round(float(100 * ((loop - gap[v]) / cloth - 1).max()), 1)
    pct = lambda have: {k: round(100 * (g / have - 1), 1) for k, g in PASS_GIRTHS.items()}
    return dict(seams=list(OPENINGS.values()), open_from_hem_to_y={OPENINGS[n]: round(float(joins[OPENINGS[n]][2][np.argmax([np.linalg.norm(joins[OPENINGS[n]][2][i] - [0, -23, 0]) for i in (0, -1)]) * -1, 1]), 1) for n in OPENINGS}, open_length_mm={}, flap_mm=FLAP,
                flap_above_collar_mm=FLAP_HIGH, flap_beside_the_thumb_mm=SEAM_MM, bar_mm=BAR, shortest_closed_line_above_mm=round(above, 1),
                must_pass_mm=PASS_GIRTHS, stretch_above_openings_pct=pct(above), stretch_with_openings_spread_deg_pct={f'{v:g}': {k: most(g, v) for k, g in PASS_GIRTHS.items()} for v in V_SPREAD},
                stretch_if_wrist_were_closed_pct=pct(float(cloth.min())),
                second_check=dict(pose='thumb straight out, not moved', loop_mm=STRAIGHT_THUMB, stretch_above_openings_pct=round(100 * (STRAIGHT_THUMB / above - 1), 1),
                                  stretch_with_openings_spread_deg_pct={f'{v:g}': most(STRAIGHT_THUMB, v) for v in V_SPREAD}),
                girths_from='Tightest place of a loop that travels over the whole thumb. Bare hand, current parts: 273 mm relaxed, 333 mm straight (284.5 and 337.5 mm by donning159). CAD skin relaxed: 289.4 mm. Measure the real hand with a string loop.')


def _nails_and_dots(folder, panels, frames):
    """Nail outlines and grip dots laid on the panels they belong to."""
    KC = keep_clear(folder, frames)
    nails, dots = {}, []
    for d in DIGITS:
        if f'{d}_nail' in KC:
            q, dist = panels[0].down(KC[f'{d}_nail'])
            on = dist < 1.2                                  # the underside, not the curved free face
            nails[d] = np.array(Polygon(q[on]).convex_hull.exterior.coords) if on.sum() > 2 else None
        for zone in ('pad', 'flank'):
            D = KC.get(f'{d}_{zone}_dots', [])
            if not D:
                continue
            hits = [p.down(np.array([c for c, _ in D])) for p in panels[:2]]
            k = np.argmin([h[1] for h in hits], axis=0)
            dots += [(d, zone, int(j), hits[j][0][i], D[i][1]) for i, j in enumerate(k)]
    return nails, dots


def build_full_seam_pattern(glove_stl, nail_dir=None, *, ease_circ=EASE_CIRC, ease_axial=EASE_AXIAL, seam_mm=SEAM_MM):
    """The whole kit as a dict: pieces, joins, the 3D net and every measured number."""
    glove_stl = Path(glove_stl)
    frames = profile.frames('neutral')
    skin = outer_skin(glove_stl)
    V, F, lab = seams.cut(skin, frames)
    shells = []
    for k in range(len(seams.PANELS)):
        ids, g = np.unique(F[lab == k], return_inverse=True)
        shells.append(SimpleNamespace(ids=ids, F=g.reshape(-1, 3)))
    runs = _runs(shells, lab, F)
    thumb = next(ids for (a, b, _), ids in runs.items() if (a, b) == (0, 1) and _seam_name(a, b, ids, V) == 'S2')
    panels = []
    for k, (name, s) in enumerate(zip(seams.PANELS, shells)):
        firm = np.isin(s.ids, thumb[V[thumb, 1] > FIRM_FROM]) if k == 1 else None      # PALM curls round the thumb end and would grow there
        U, W = flatten.lay_flat(V[s.ids], s.F, ease_axial, ease_circ, firm=firm)
        panels.append(Panel(name, s.ids, V[s.ids], s.F, U, W))

    at = {}                                                  # (panel, seam) -> smoothed flat line in panel order
    joins, mate, back = {}, {}, {}
    for (a, b, _), ids in runs.items():
        if b < 0:
            pos = np.searchsorted(panels[a].ids, ids)
            at[a, 'HEM'] = _even(np.arange(len(ids)), panels[a].U[pos], V[ids])
        elif a < b:
            n = _seam_name(a, b, ids, V)
            if n in joins:
                raise ValueError(f'Seam {n} appears twice')
            line = _even(np.arange(len(ids)), V[ids], V[ids])
            ease = []
            for k in (a, b):
                p = panels[k]
                pos = np.searchsorted(p.ids, ids)
                at[k, n] = _even(np.arange(len(ids)), p.U[pos], V[ids])
                ease.append(_edge_ease(p, pos))
            joins[n] = (a, b, line)
            raw = np.linalg.norm(np.diff(V[ids], axis=0), axis=1)
            mate[n] = float(np.mean(ease) * _length(line) / raw.sum())       # wanted length of this seam in cloth
            at[b, n] = at[b, n][::-1]
    for n, (a, b, line) in list(joins.items()):              # strip marks count up from the web
        if n[0] in 'BP':
            web = joins[f'W{(b - 2) // 2 + 1}'][2]
            back[n] = np.linalg.norm(web - line[-1], axis=1).min() < np.linalg.norm(web - line[0], axis=1).min()

    order = {k: [] for k in range(len(panels))}
    for (a, b, _), ids in runs.items():
        n = 'HEM' if b < 0 else next(q for q, (i, j, line) in joins.items() if {i, j} == {a, b} and
                                     min(np.linalg.norm(line[0] - V[ids[0]]) + np.linalg.norm(line[-1] - V[ids[-1]]),
                                         np.linalg.norm(line[-1] - V[ids[0]]) + np.linalg.norm(line[0] - V[ids[-1]])) < .01)
        order[a].append(n)

    # Both side seams stay open at the wrist. The open part is the same line under its own name, closed by a flap instead of stitches.
    for n, new in OPENINGS.items():
        a, b, line = joins[n]
        A, B, whole = at[a, n], at[b, n][::-1], _length(line)
        hem_last = line[-1, 1] < line[0, 1]
        low = line[::-1, 1] if hem_last else line[:, 1]
        top, more = ENTRY_TOP[n]
        run = np.r_[0, np.cumsum(np.linalg.norm(np.diff(line[::-1] if hem_last else line, axis=0), axis=1))]
        i = int(np.argmax(run >= run[int(np.argmax(low >= top))] + more))
        cut_at = len(line) - 1 - i if hem_last else i
        shut, open_ = (slice(0, cut_at + 1), slice(cut_at, None)) if hem_last else (slice(cut_at, None), slice(0, cut_at + 1))
        for name, part in ((n, shut), (new, open_)):
            joins[name] = (a, b, line[part])
            at[a, name], at[b, name] = A[part], B[part][::-1]
        mate[new] = mate[n] * _length(joins[new][2]) / whole
        mate[n] -= mate[new]
        for k in (a, b):
            i = order[k].index(n)
            order[k][i:i + 1] = [n, new] if hem_last == (k == a) else [new, n]

    folder = Path(nail_dir) if nail_dir else glove_stl.parent
    nails, dots = _nails_and_dots(folder, panels, frames)
    switch = {n: _switch(at[0, n], back[n], nails, seam_mm) for n in joins if n[0] == 'B' and int(n[1:]) <= 6}      # along the shared line
    pieces, checks, lapped = {}, [], {}
    for k, p in enumerate(panels):
        outline, edges, s = [], {}, 0.
        for n in order[k]:
            q = at[k, n]
            outline.append(q[:-1])
            edges[n] = (s, s + _length(q))
            s += _length(q)
        outline = np.vstack(outline)
        if not Polygon(outline).is_valid:
            raise ValueError(f'{p.name}: the stitch line crosses itself near {explain_validity(Polygon(outline))}')
        laps, parts, runs_ = {}, [], []
        for n in order[k]:
            q = at[k, n]
            i, j, w, share = 0, len(q), None, .5
            if n == 'HEM':
                w = HEM_TURN
            elif k == 0 and n[0] in 'ST':
                w = seam_mm - (seam_mm - TIP_LAP) * np.max([_ease_in(joins[n][2], frames[END[d]]) for d in DIGITS], axis=0)
            elif k == 0 and n[0] == 'E':
                line = joins[n][2]
                w = np.where(line[:, 1] < HIGH_FROM, FLAP, FLAP_HIGH)
                if n == OPENINGS['S2']:
                    up = np.r_[0, np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1))]
                    if line[-1, 1] < line[0, 1]:
                        up = up[-1] - up
                    start = up[line[:, 1] >= THUMB_FLAP[0]].min()
                    w = w + (seam_mm - FLAP_HIGH) * _ramp((up - start) / THUMB_FLAP[1])
            elif k >= 2 and (n[0] == 'P' or n[0] == 'W' and k % 2):         # INNER strip goes under OUTER at the web
                w = min(WEB_LAP, seam_mm) if n[0] == 'W' else seam_mm
            elif n[0] == 'B' and k != 1:                     # web to switch point: strip under BACK. From there to the tip: BACK under strip
                x = switch.get(n)
                w, share = (TIP_LAP, .9) if k == 0 else (seam_mm, .5)
                if x is None:
                    w = None if k == 0 else w
                else:
                    x, web_last = (x, back[n]) if k == 0 else (len(q) - 1 - x, not back[n])
                    i, j = (0, x + 1) if web_last == (k == 0) else (x, len(q))
            if w is None:
                laps[n] = [0., 0.]
                continue
            w = _room(q, outline, w, share)[i:j]
            laps[n] = [round(float(w.min()), 2), round(float(np.median(w)), 2)]
            parts.append((q[i:j], w))
            runs_.append((n, i, j, w))
        cut = _lap(outline, parts)
        pieces[p.name] = Piece(p.name, _title(p.name), outline, edges, cut, laps=laps)
        along = lambda n, i: edges[n][0] + _length(at[k, n][:i + 1])
        pieces[p.name].lap_runs = [(n, along(n, i), along(n, j - 1)) for n, i, j, _ in runs_]
        lapped[k] = runs_

    for n, (a, b, line) in joins.items():                    # marks: one 3D point, two flat places
        s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1))]
        count = max(int(round(s[-1] / MARK_EVERY)), 1)
        idx = [int(np.abs(s - s[-1] * i / count).argmin()) for i in range(1, count)] or [len(s) // 2]
        for j, i in enumerate(idx[::-1] if back.get(n) else idx, 1):
            for k, q in ((a, at[a, n]), (b, at[b, n][::-1])):
                t = q[min(i + 2, len(q) - 1)] - q[max(i - 2, 0)]
                t = t / np.linalg.norm(t) * (1 if k == a else -1)
                pieces[panels[k].name].marks.append((f'{n}.{j}', q[i], np.array([-t[1], t[0]]), line[i]))
        la, lb = _length(at[a, n]), _length(at[b, n])
        checks.append(dict(seam=n, pieces=[panels[a].name, panels[b].name], hand_mm=round(_length(line), 2), wanted_mm=round(mate[n], 2),
                           flat_mm=[round(la, 2), round(lb, 2)], differ_pct=round(100 * abs(la - lb) / min(la, lb), 2),
                           off_wanted_pct=[round(100 * (l / mate[n] - 1), 2) for l in (la, lb)]))

    ease = _ease_marks(pieces, panels, joins, at)
    _points(pieces, panels, joins, at, back, switch)
    for k, runs_ in lapped.items():                          # after the marks, so no cut lands on one
        piece = pieces[panels[k].name]
        avoid = [m[1] for m in piece.marks] + [q for _, _, q, _ in piece.points]
        for n, i, j, w in runs_:
            if n == 'HEM':
                continue
            a, b, _ = joins[n]
            other = at[b if k == a else a, n][::-1][i:j]
            piece.relief += _relief(at[k, n][i:j], other, w, piece.cut, avoid, flap=n[0] == 'E')

    line3 = np.vstack([j[2] for j in joins.values()])
    seam_tree = cKDTree(line3)
    left_off = 0
    near = np.empty(len(dots))
    for k in {d[2] for d in dots}:
        on = np.array([d[2] == k for d in dots])
        near[on] = seam_tree.query(panels[k].up(np.array([d[3] for d in dots if d[2] == k]))[0])[0]
    for (d, zone, k, q, r), gap in zip(dots, near):
        keep = bool(gap >= DOT_CLEAR)
        left_off += not keep
        pieces[panels[k].name].dots.append((q, r, keep))
    nail_gap = {}
    for d, q in nails.items():
        if q is not None:
            pieces['BACK'].lines.append(('nail', q, d))
            nail_gap[d] = round(float(LineString(np.vstack([pieces['BACK'].outline, pieces['BACK'].outline[:1]])).distance(LineString(q))), 2)
    girths = {y: _girth(panels, y) for y in (-20., -10., 0., BOND_Y)}
    for k in (0, 1):
        pieces[panels[k].name].lines.append(('bond', _level(panels[k], BOND_Y), f'INSIDE: orange line of {("SKIRT_BACK", "SKIRT_PALM")[k]} lies here'))
    _dress(pieces, panels, frames)
    stretch = _stretch(panels)
    *extra, skirt_info = _collar_skirt([_girth(panels, BOND_Y, (k,))[1] for k in (0, 1)])
    pieces.update({p.name: p for p in extra})
    area = {p.name: dict(hand_mm2=round(float(trimesh.triangles.area(p.V[p.F]).sum()), 1),
                         wanted_mm2=round(float(_area2(p.W).sum()), 1), flat_mm2=round(float(_area2(p.U[p.F]).sum()), 1),
                         outline_mm2=round(float(Polygon(pieces[p.name].outline).area), 1)) for p in panels}
    worst = min(girths.items(), key=lambda g: g[1][1])
    entry = _entry([pieces[n].outline for n in ('BACK', 'PALM')], at, joins, frames)
    entry['open_length_mm'] = {n: round(_length(joins[n][2]), 1) for n in OPENINGS.values()}
    return dict(
        kit_type='hand20_seam_full_right_hand_experimental', release=OUTPUT_TAG, revision=REVISION, source_plan=SOURCE_PLAN, hand='right',
        source_stl_name=glove_stl.name, source_stl_sha256=sha256_file(glove_stl), profile_sha256=sha256_file(Path(profile.__file__).parent / 'architecture/profile.json'),
        ease_circumferential=ease_circ, ease_axial=ease_axial, seam_allowance_mm=seam_mm,
        pieces=pieces, panels=panels, joins=joins, ease=ease, openings=list(OPENINGS.values()), faces=F, vertices=V, label=lab, skin_area_mm2=float(skin.area),
        seam_checks=checks, area=area, stretch=stretch,
        dots=dict(total=len(dots), left_off=left_off), nail_to_stitch_mm=nail_gap,
        wrist=dict(flat_girth_mm={str(int(y)): round(g[1], 1) for y, g in girths.items()}, hand_girth_mm={str(int(y)): round(g[0], 1) for y, g in girths.items()},
                   narrowest_mm=round(worst[1][1], 1), at_y=worst[0]),
        entry=entry, thumb_end_mark=_thumb_end_mark(pieces['PALM'], frames),
        skirt=skirt_info)


def _thumb_end_mark(palm, frames):
    """The mark of the thumb seam nearest the thumb end: pinned first."""
    T = frames[END['thumb']]
    tip = T[:3, 3] + T[:3, 1] * profile.lengths('thumb')[2]
    return min((m for m in palm.marks if m[0].startswith('S2.')), key=lambda m: np.linalg.norm(m[3] - tip))[0]


def _ramp(t):
    t = np.clip(t, 0, 1)
    return t * t * (3 - 2 * t)


def _ease_in(p, T):
    """1 round the end of a digit, 0 elsewhere."""
    q = (p - T[:3, 3]) @ T[:3, :3]
    t = np.clip((q[:, 1] - 4.) / 6., 0, 1) * (np.hypot(q[:, 0], q[:, 2]) < 17.)
    return t * t * (3 - 2 * t)


def _ease_marks(pieces, panels, joins, at):
    """Between two marks one edge can be longer although the whole seam agrees. Write it on the longer piece."""
    out = []
    for n, (a, b, line) in joins.items():
        if n[0] == 'E':                                      # not sewn
            continue
        A, B = at[a, n], at[b, n][::-1]
        stops = sorted((int(np.linalg.norm(line - h, axis=1).argmin()), m) for m, _, _, h in pieces[panels[a].name].marks if m.split('.')[0] == n)
        stops = [(0, 'end'), *stops, (len(line) - 1, 'end')]
        for (i, m), (j, o) in zip(stops, stops[1:]):
            la, lb = _length(A[i:j + 1]), _length(B[i:j + 1])
            if abs(la - lb) < EASE_MM or 100 * abs(la - lb) / min(la, lb) < EASE_PCT:
                continue
            k, q = (a, A) if la > lb else (b, B)
            c, v = (i + j) // 2, _right(q)
            piece = pieces[panels[k].name]
            piece.ease.append((f'+{abs(la - lb):.1f}', q[c] + v[c] * (-3. if k == a else 3.)))
            out.append(dict(seam=n, between=[m, o], longer=panels[k].name, by_mm=round(abs(la - lb), 2), over_mm=round(min(la, lb), 1),
                            pct=round(100 * abs(la - lb) / min(la, lb), 1)))
    return out


def _points(pieces, panels, joins, at, back, switch):
    """Points where three pieces meet, where a lap changes over, and where the wrist opening stops."""
    def put(label, kind, hand, *where):
        for k, q in where:
            pieces[panels[k].name].points.append((label, kind, np.asarray(q, float), np.asarray(hand, float)))
    for j in range(4):                                       # a pair of strips meets BACK at one end of its web seam, PALM at the other
        a, b, line = joins[f'W{j + 1}']
        for k, letter in ((0, 'B'), (1, 'P')):
            s = joins[f'{letter}{a - 1}']
            i = -1 if back[f'{letter}{a - 1}'] else 0
            e = 0 if np.linalg.norm(line[0] - s[2][i]) < np.linalg.norm(line[-1] - s[2][i]) else -1
            put(f'W{j + 1}', 'web', line[e], (k, at[k, f'{letter}{a - 1}'][i]), (a, at[a, f'W{j + 1}'][e]), (b, at[b, f'W{j + 1}'][::-1][e]))
    for k in range(2, len(panels)):
        i, p = (0 if back[f'{c}{k - 1}'] else -1 for c in 'BP')
        put(f'tip {k - 1}', 'tip', joins[f'B{k - 1}'][2][i], (0, at[0, f'B{k - 1}'][i]), (1, at[1, f'P{k - 1}'][p]), (k, at[k, f'B{k - 1}'][::-1][i]))
    for n, x in switch.items():
        if x is not None:
            a, b, line = joins[n]
            put(f'X{n[1:]}', 'switch', line[x], (0, at[0, n][x]), (b, at[b, n][::-1][x]))
    for n, e in OPENINGS.items():
        i = int(np.linalg.norm(joins[n][2][0] - joins[e][2], axis=1).min() > .01) * -1       # the end it shares with its opening
        put(f'STOP {e}', 'stop', joins[n][2][i], (0, at[0, n][i]), (1, at[1, n][::-1][i]))


def _edge_ease(p, pos):
    """Wanted flat length of a run of rim edges."""
    want = {}
    for (a, b, c), w in zip(p.F.tolist(), p.W):
        for i, j, u, v in ((a, b, 0, 1), (b, c, 1, 2), (c, a, 2, 0)):
            want[i, j] = (w[u], w[v])
    q = pos.tolist()
    return sum(float(np.hypot(*np.subtract(*(want.get((i, j)) or want[j, i])))) for i, j in zip(q, q[1:]))


def _area2(T):
    a, b = T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]
    return np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) / 2


def _stretch(panels):
    """How far the knit has to stretch once on the hand, per panel. 1.10 is 10 % longer than its flat length."""
    out = {}
    for p in panels:
        P, Q = p.V[p.F], p.U[p.F]
        e1 = P[:, 1] - P[:, 0]
        l = np.maximum(np.linalg.norm(e1, axis=1, keepdims=True), 1e-12)
        x = e1 / l
        e2 = P[:, 2] - P[:, 0]
        u = (e2 * x).sum(1)
        v = np.linalg.norm(e2 - u[:, None] * x, axis=1)
        H = np.stack([np.stack([l[:, 0], np.zeros(len(l))], 1), np.stack([u, v], 1)], axis=2)
        A = np.stack([Q[:, 1] - Q[:, 0], Q[:, 2] - Q[:, 0]], axis=2)
        area = trimesh.triangles.area(P)
        det = np.linalg.det(A)
        good = det > 1e-7
        D = np.zeros((len(P), 2, 2))
        D[good] = H[good] @ np.linalg.inv(A[good])
        # average the metric over 3 mm, about the length of a few knit loops, before asking how far it stretches
        C = np.einsum('nki,nkj->nij', D, D)
        c = p.U[p.F].mean(1)
        near = cKDTree(c).query_ball_point(c[::4], 1.5)
        big, small, w = [], [], []
        for i, j in zip(range(0, len(c), 4), near):
            j = np.asarray(j)
            j = j[good[j]]
            if len(j) == 0:
                continue
            M = np.average(C[j], axis=0, weights=np.abs(det[j]))
            e = np.linalg.eigvalsh(M)
            small.append(np.sqrt(max(e[0], 0)))
            big.append(np.sqrt(e[1]))
            w.append(area[i])
        big, small, w = map(np.asarray, (big, small, w))
        o = np.argsort(big)
        cum = np.cumsum(w[o]) / w.sum()
        pct = lambda f: round(100 * (float(np.interp(f, cum, big[o])) - 1), 1)
        out[p.name] = dict(median_pct=pct(.5), p95_pct=pct(.95), p99_pct=pct(.99), max_pct=round(100 * (float(big.max()) - 1), 1),
                           over_30_pct_mm2=round(float(w[big > 1.30].sum() / w.sum() * area.sum()), 1),
                           slack_over_3_pct_mm2=round(float(w[small < .97].sum() / w.sum() * area.sum()), 1),
                           turned_over_mm2=round(float(area[~good].sum()), 3))
    return out


def _title(name):
    if name in ('BACK', 'PALM'):
        return f'{name} of RIGHT hand'
    _, d, s = name.split('_')
    return f'{d} strip, {"little-finger" if s == "OUTER" else "thumb"} side'


def _dress(pieces, panels, frames):
    """Labels, grain and finger names. Places are wishes, the renderer moves them clear of the marks."""
    for k in (0, 1):
        p, piece = panels[k], pieces[panels[k].name]

        def on(x, y):
            return p.U[np.linalg.norm(p.V[:, :2] - [x, y], axis=1).argmin()]
        a, b = on(28., 24.), on(28., 60.)
        piece.grain = (a, b)
        piece.notes += [(piece.name, on(-6., 62.), 9.), ('RIGHT hand', on(-6., 54.), 4.), ('This side OUTSIDE', on(-6., 48.), 4.), ('Cut 1. Wales run along the arrow', on(-6., 42.), 2.8),
                        ('Lies on the strips, under PALM' if k == 0 else 'Top layer: cut on the stitch line', on(-6., 37.), 2.8)]
        for d in FINGERS:
            T = frames[f'{d}_mcp']
            piece.notes.append((d.upper(), on(*(T[:3, 3] + T[:3, 1] * 30.)[:2]), 2.4))
        T = frames['thumb_mcp']
        piece.notes.append(('THUMB', p.down((T[:3, 3] + T[:3, 1] * 8. + T[:3, 2] * (9. if k == 0 else -9.))[None])[0][0], 2.4))
    for k, name in enumerate(seams.SIDES, 2):
        p, piece = panels[k], pieces[name]
        c = np.array(Polygon(piece.outline).centroid.coords[0])
        digit, side = name.split('_')[1:]
        small = digit == 'THUMB' or k == len(panels) - 1
        piece.grain = (c + [0., -5.], c + [0., 4. if small else 7.])
        names = []
        L = LineString(np.vstack([piece.outline, piece.outline[:1]]))
        for seam, text in ((f'B{k - 1}', 'BACK'), (f'P{k - 1}', 'PALM')):          # which edge joins what
            q = np.array(L.interpolate(sum(piece.edges[seam]) / 2).coords[0])
            names.append((text, q + (c - q) / np.linalg.norm(c - q) * 2. - [0, 0. if small else 8.], 1.6 if small else 1.8, 90 if q[0] < c[0] else -90))
        words = [(digit, c + [0., 16.], 2.6), (f'strip {k - 1}', c + [0., 9.], 1.9), ('OUTSIDE', c + [0., -9.], 1.9)]
        piece.caption = f'strip {k - 1}, {digit}' if small else f'{digit}, {"little" if side == "OUTER" else "thumb"} side'
        if small:                                            # little room: the edges come first, the circle shows the tip
            piece.notes += names + [(t, q, 1.7) for t, q, _ in words[1:]]
        else:
            piece.notes += [words[2], *words[:2], ('TIP', p.U[p.U[:, 1].argmax()] - [0, 9.], 1.6), *names]


def _collar_skirt(bond):
    """The cuff_release collar skirt in two halves, so that neither crosses an opening, with one raw lower edge instead of a fold.

    Length, bond band and screw openings are those of cuff_release. The 5 mm it folds round the cord is left off:
    two layers and stitches do not go through the collar's 0.55 mm slot. The cord lies on the raw edge under a zigzag.
    The thumb-side key opening becomes a notch at the thumb end of each half.
    `bond` is the flat length of the bond line on BACK and on PALM.
    """
    from qualification.cuff_release import pattern as CR
    q = CR.strip()
    L, H, half, low = q['length'], q['height'] - CR.WRAP, q['length'] / 2, CR.WRAP
    s, P = CR.around()
    thumb = np.flatnonzero(P[:, 0] < 0)
    at_z = lambda z: float(s[thumb[np.abs(P[thumb, 1] - z).argmin()]]) * CR.EASE         # place along the strip of a height Z at the thumb side
    box = lambda x0, x1, y0, y1: np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)
    key = next(r for w, *r in q['holes'] if w == 'key')
    if not key[0] < half < key[1]:
        raise ValueError('The key opening is not at the thumb end of both skirt halves')
    y1, top, mid = key[3] - low, CR.RUN, float(np.mean(ROWS)) - RAW_Y
    away = at_z(CORD_WAY)
    A = np.array([[0., 0.], [key[0], 0.], [key[0], y1], [half, y1], [half, H], [0., H]])       # below the slot there is nothing to sew the ends to
    B = np.array([[key[1], 0.], [L, 0.], [L, H], [away, H], [away, y1], [key[1], y1]])
    out = []
    for name, title, ring, x0, x1, sewn, first in (('SKIRT_BACK', 'Collar skirt, back half', A, 0., half, (BARE / 2 * CR.EASE, min(at_z(CORD_ENDS['BACK']), key[0])), 0),
                                                   ('SKIRT_PALM', 'Collar skirt, palm half', B, half, L, (max(at_z(CORD_ENDS['PALM']), key[1]), L - BARE / 2 * CR.EASE), 2)):
        move, W = np.array([x0, 0.]), x1 - x0
        s = Piece(name, title, ring - move, {}, ring - move)
        s.holes = [(w, box(a - x0, b - x0, c - low, d - low)) for w, a, b, c, d in q['holes'] if w == 'screw' and x0 < a < x1]
        at = [sewn[0] - x0, *(x for _, h in s.holes for x in (h[0, 0], h[1, 0])), sewn[1] - x0]          # no cloth above a screw opening to hold there
        s.lines = [*(('cord', np.array([[a, mid], [b, mid]]), '') for a, b in zip(at[::2], at[1::2])), ('bond', np.array([[0. if first == 0 else away - x0, top], [W, top]]), 'bond this band inside')]
        s.marks = [(f'Q{first + i}', np.array([x, H]), np.array([0., -1.]), None) for i, x in enumerate((0., W / 2, W)) if first == 0 or i]
        thumb_x = W - 11. if first == 0 else 13.
        s.notes = [(name, np.array([W * (.3 if first == 0 else .8), 9.]), 2.), ('THIS SIDE TO THE HAND', np.array([W * (.3 if first == 0 else .8), 6.]), 1.5),
                   ('SLOT', np.array([thumb_x, 6.]), 1.5)]
        s.caption = 'Cut 1. Stretch runs lengthwise'
        out.append(s)
    c = Piece('FIT_COUPON', 'Fabric test', box(0, COUPON[0], 0, COUPON[1]), {}, box(0, COUPON[0], 0, COUPON[1]))
    c.lines = [('gauge', np.array([[25., 8.], [25., 42.]]), ''), ('gauge', np.array([[75., 8.], [75., 42.]]), '')]
    c.notes = [('FABRIC TEST PIECE. Cut 3: along, across and diagonal to the wales', np.array([50., 44.5]), 2.3),
               ('The two lines are 50 mm apart. Stretch until they are 85 mm apart, hold 1 min, let go', np.array([50., 3.]), 1.7)]
    each = [round(100 * (b / half - 1), 1) for b in bond]
    info = dict(strip_mm=[round(half, 2), round(H, 2)], strips=2, palm_half_short_of_thumb_end_mm=round(away - half, 1), both_end_to_end_mm=round(L, 2), cord_round_wrist_mm=round(q['cord'], 1), cord_mm=CORD, cord_cut_mm=CORD_CUT, cord_to_knot_mm=TO_KNOT, cord_end_mm=CORD_END, tail_after_tying_mm=TAIL, sew_over_mm=SPACER, pull_threads=2, layers_at_the_cord=1,
                glove_line_flat_mm=[round(b, 1) for b in bond], stretch_while_bonding_pct=dict(BACK=each[0], PALM=each[1]), source='qualification/cuff_release')
    return *out, c, info


def seam_plan(kit) -> dict:
    """The glove as a plain sewing graph: outlines, edges, joins and openings."""
    pieces = {n: dict(outline=np.round(p.outline, 5).tolist(), holes=[], outside='print', edges={e: [0, *r] for e, r in p.edges.items()})
              for n, p in kit['pieces'].items() if p.edges}
    P = kit['panels']
    pair = lambda n, a, b: [f'{P[a].name}.{n}', f'{P[b].name}.{n}', 'start-end', 3.]
    J = kit['joins']
    return dict(pieces=pieces, joins=[pair(n, a, b) for n, (a, b, _) in J.items() if n not in kit['openings']],
                flaps=[pair(n, *J[n][:2]) for n in kit['openings']],      # the same line on both pieces, but not sewn
                open=['BACK.HEM', 'PALM.HEM', *(f'{P[k].name}.{n}' for n in kit['openings'] for k in J[n][:2])])
