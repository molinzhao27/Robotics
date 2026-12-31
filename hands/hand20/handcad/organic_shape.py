"""Pearl silhouette: anatomical targets, drive envelope and a fairing solve.

World millimetres. One closed cage describes the *outer* skin. Its limit
vertices are pulled toward styled stations along each finger, blended by a
thin plate energy at the webs and thenar, and pushed off the rigid mechanism.
Nothing here is sculpted by hand or read from a scan.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from functools import cached_property, lru_cache
from types import ModuleType

import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import splu
from scipy.spatial import ConvexHull

from .organic_surface import Cage, solve_limits

FINGERS = ("index", "middle", "ring", "little")
DIGITS = (*FINGERS, "thumb")
RING = 16                       # points per digit ring, 4 per side
COLS = 5 * len(FINGERS)         # palm columns across, dorsal and palmar
LOOP = 2 * COLS + 6             # one palm row
ANGLE = np.radians(135 - 22.5 * np.arange(RING))
HINGE = (-8.5, 0., 8.5)
SLIDE = (12., 26., 38., 44., 34.)    # extra lean of the thumb root rings, degrees
FLAT = .80                      # height to width of the drives the corners follow
NOSE = .56                      # size of the inner cap square against the last ring
EASE = .3                       # how far the web side lets go of its target
STEP = .4                       # largest contact move per pass, mm. Larger can fold the web
HOLD = 300.                     # contact stiffness against the fairing
DENSE = 5                       # contact samples along each patch side

# Skin thickness, mm. Fabric backed dip, not a poured overmould.
# T_TIP = 0.95 keeps a clean, non-self-intersecting inner offset inside the R_lip ~ 1.48 mm rollover.
T_BODY, T_HINGE, T_PAD, T_TIP = .65, .60, 1.10, .95
CLEAR = .25                     # nominal air over rigid parts


@dataclass(frozen=True, eq=False)
class Shape:
    """A fitted skin: cage, control points and limit data for one pose."""
    hand: "Hand"
    layout: "Layout"
    control: np.ndarray
    thickness: np.ndarray
    report: dict


@dataclass(frozen=True, eq=False)
class Hand:
    """What the skin must know about one mechanism. Sizes are drive local mm.

    ``palm`` rows are y, half width -X, +X, dorsal, palmar, exponent.
    ``thenar`` rows are offset along and above the CMC, lean, roll, half width,
    palmar and web side half heights, share of the opposition motion, weight.
    """
    skeleton: ModuleType
    rear: float                 # flat loom or wire zone, local X
    front: float                # outermost screw head or root, local X
    depth: float                # half height of the stator plate
    side_wall: float            # skin at the drive ends
    side_air: float
    tight_wall: float           # between ring and little, where little room is left
    section: Callable           # (hand, digit, bone, s) -> half sizes, exponent
    tip_rings: tuple            # share of the distance from ring 8.5 to the tip
    web: tuple                  # crotch Y at the five finger borders
    palm: np.ndarray
    thenar: tuple
    drives: Callable            # () -> [(drive local sdf, moves with rotor, lateral)]
    parts: Callable             # () -> [Part] of the moving links
    palm_solids: Callable       # () -> [Shape] in the palm
    cuff: Callable              # () -> tongue, bore (w, h, r), screws, land, lane
    pose_solids: Callable | None = None  # (pose) -> [(joint, T, sdf, lateral)] for posed wires/looms
    relief: Callable | None = None       # (side, x, y) -> outward mm added to the palm rows
    row_y: tuple | None = None           # palm row heights, default ROW_Y
    hem: float = .9                      # centre of the rolled wrist edge
    mid_ring: bool = True                # extra ring halfway along the middle phalanx
    hinge: tuple = HINGE                 # ring positions about a bend
    palm_hold: float = 0.                # how firmly the palm keeps its own form, 0 for a free drape
    drape: tuple = ()                    # fairing stiffness of the first thumb rings
    shaft: tuple | None = None           # (target weight, stiffness) of the finger shafts
    cap: float = 0.                      # tip cap rides the section this far into the last ring
    facing: float = 0.                   # hold where ring and little pass each other
    pad: float = T_PAD                   # wall under the fingertip pads
    unfold: int = 0                      # extra solves that open too tight creases
    slices: bool = False                 # keep-outs follow each part's waist and hollow
    wrist: float = 0.                    # hold on the hem, one printed ring serves every pose
    fill: Callable | None = None         # (digit, y) -> extra wall inside a fingertip pad, mm
    crown: dict | None = None            # digit -> tip centre this far out, where fairing flattens a round end
    finish: Callable | None = None       # (shape, pose) -> final fit on the real parts

    @property
    def sides(self):
        """Outer half widths to -X and +X at a drive."""
        air = self.side_air + self.side_wall + .15
        return -self.rear + air, self.front + air

    @cached_property
    def rest(self):
        """Neutral frames, parents, and each child's axes seen by its parent."""
        F, joints = self.skeleton.frames(), self.skeleton.JOINTS
        up = {j: joints[k - 1] for k, j in enumerate(joints) if k % 4}
        return F, up, {j: F[p][:3, :3].T @ F[j][:3, :3] for j, p in up.items()}

    @cached_property
    def hulls(self):
        """Convex keep-outs of the live links, in neutral world coordinates."""
        parts = [q for q in self.parts()
                 if not any(t in q.name for t in ("rotor_screw", "ear_screw"))]
        if not self.slices:
            return [(q.link, q.name, *_hull(q.shape)) for q in parts]
        F = self.rest[0]
        return [(q.link, q.name, *h) for q in parts for h in _cuts(q.shape, F[q.link])]

    @cached_property
    def slabs(self):
        """Convex slices of the open palm, wrist excluded."""
        out = []
        for shape in self.palm_solids():
            v, f = shape.tessellate(.2, .5)
            out.append(_dense(np.array([a.toTuple() for a in v])[np.array(f)],
                              1.2 if self.slices else 2.5))
        points = np.concatenate(out)
        if not self.slices:
            return _slices(points)
        # Narrow columns keep the hollow of the palm open.
        out = []
        for x in np.arange(-48., 56., 10.):
            i = (points[:, 0] > x - .7) & (points[:, 0] < x + 10.7)
            if i.any():
                out += _slices(points[i], first=self.hem - .8)
        return out


class Layout:
    """Pose independent connectivity and labels for the outer closed cage."""

    def __init__(self, hand):
        self.hand, self.count = hand, 0
        self.quads, self.kind = [], []
        self.station = {}       # vertex -> (digit, along, ring index)
        self.rows, self.rings, self.caps, self.webs = [], {}, {}, {}
        for _ in range(ROWS):
            self.rows.append(self.new(LOOP))
        dorsal = lambda row, c: row[c]
        palmar = lambda row, c: row[COLS + 3 + (COLS - 1 - c)]
        self.dorsal = np.array([[dorsal(r, c) for c in range(COLS)] for r in self.rows])
        self.palmar = np.array([[palmar(r, c) for c in range(COLS)] for r in self.rows])
        self.ulnar = np.array([r[COLS:COLS + 3] for r in self.rows])
        self.radial = np.array([r[-3:] for r in self.rows])     # palmar to dorsal
        # The thumb leaves through a 4 x 4 window in the radial palm.
        around = [2 * COLS + 3 + k for k in (-3, -2, -1, 0, 1)]
        window = {(j, i) for j in range(HOLE, HOLE + 4) for i in around[:-1]}
        for j in range(ROWS - 1):
            for i in range(LOOP):
                if (j, i) not in window:
                    a, b = self.rows[j], self.rows[j + 1]
                    k = (i + 1) % LOOP
                    self.quads.append((a[i], a[k], b[k], b[i]))
        r = self.rows
        self.hole = ([r[HOLE][i] for i in around[:-1]]
                     + [r[HOLE + j][around[-1]] for j in range(4)]
                     + [r[HOLE + 4][i] for i in around[:0:-1]]
                     + [r[HOLE + 4 - j][around[0]] for j in range(4)])
        for f, digit in enumerate(FINGERS):
            base = [self.dorsal[-1][5*f + k] for k in range(5)]
            base += list(self.ulnar[-1]) if f == 3 else list(self.new(3))
            base += [self.palmar[-1][5*f + k] for k in range(4, -1, -1)]
            base += list(self.radial[-1]) if f == 0 else list(self.new(3))
            self._tube(digit, base)
        for f in range(3):
            a, b = self.rings[FINGERS[f]][0], self.rings[FINGERS[f + 1]][0]
            right = a[4:9]
            left = [b[0], b[15], b[14], b[13], b[12]]
            self.webs[f] = (right, left)
            for k in range(4):
                self.quads.append((right[k], left[k], left[k + 1], right[k + 1]))
        # Start at the radial, proximal corner, the least twist to the MCP.
        self.hole = self.hole[4:] + self.hole[:4]
        self._tube("thumb", self.hole)
        # Closed proximal end. It is discarded for the glove, kept for formers.
        first = list(self.rows[0])
        prev = first
        self.stub = []
        for _ in range(2):
            ring = list(self.new(LOOP))
            self.stub.append(ring)
            for i in range(LOOP):
                k = (i + 1) % LOOP
                self.quads.append((ring[i], ring[k], prev[k], prev[i]))
            prev = ring
        self.end = self._cap(prev, COLS - 1, 4, flip=True)
        self._compact()
        self.cage = Cage(self.quads, self.count)

    def _compact(self):
        """Drop the nine palm points inside the thumb window. Labels that still
        mention them point at one scratch row after the last real vertex."""
        used = np.unique(np.array(self.quads))
        new = np.full(self.count, len(used))
        new[used] = np.arange(len(used))
        self.count = len(used)
        take = lambda x: new[np.asarray(x, dtype=int)]
        self.quads = [tuple(take(q)) for q in self.quads]
        self.rows = [take(r) for r in self.rows]
        self.stub = [take(r) for r in self.stub]
        self.dorsal, self.palmar = take(self.dorsal), take(self.palmar)
        self.ulnar, self.radial = take(self.ulnar), take(self.radial)
        self.hole, self.end = take(self.hole), take(self.end)
        self.rings = {d: [take(r) for r in v] for d, v in self.rings.items()}
        self.caps = {d: take(g) for d, g in self.caps.items()}
        self.webs = {f: (take(a), take(b)) for f, (a, b) in self.webs.items()}

    def new(self, n):
        ids = np.arange(self.count, self.count + n)
        self.count += n
        return ids

    def _tube(self, digit, base):
        rings = [list(base)]
        for _ in range(len(stations(self.hand, digit)) - 1):
            ring = list(self.new(RING))
            for i in range(RING):
                k = (i + 1) % RING
                self.quads.append((rings[-1][i], rings[-1][k], ring[k], ring[i]))
            rings.append(ring)
        self.rings[digit] = rings
        self.caps[digit] = self._cap(rings[-1], 4, 4)

    def _cap(self, loop, m, n, flip=False):
        """Fill a loop by an m x n grid. Returns the vertex grid."""
        g = np.full((m + 1, n + 1), -1)
        g[:, 0] = loop[:m + 1]
        g[m, :] = loop[m:m + n + 1]
        g[:, n] = loop[m + n:2*m + n + 1][::-1]
        g[0, :] = [loop[0], *loop[:-n:-1], loop[2*m + n]]
        for a in range(1, m):
            g[a, 1:n] = self.new(n - 1)
        for a in range(m):
            for b in range(n):
                q = (g[a, b], g[a + 1, b], g[a + 1, b + 1], g[a, b + 1])
                self.quads.append(q[::-1] if flip else q)
        return g


# Rows across the palm, wrist to finger roots. The thumb leaves after HOLE rows.
ROW_Y = np.array([2.6, 6.8, 13., 22., 32., 42., 52., 63., 74., 86., 100.])
ROWS, HOLE = len(ROW_Y), 2


def palm_rows(hand):
    return ROW_Y if hand.row_y is None else np.asarray(hand.row_y, float)


@lru_cache(maxsize=None)
def stations(hand, digit):
    """(bone, distance from its proximal hinge) per ring. Bone 0 leaves the MCP
    or CMC. Independent of pose, so every pose shares one topology."""
    a, b, c = hand.skeleton.lengths(digit)
    if digit == "thumb":
        out = [(0, float(k)) for k in range(5)]    # placed by hand.thenar
        out += [(1, h) for h in (-4., 4.)] + [(1, 13.)]
    else:
        start = {"index": 16., "middle": 14.5, "ring": 13., "little": 15.}[digit]
        out = [(0, start)]
        n = max(1, round((a + hand.hinge[0] - start) / 10.))
        out += [(0, start + (a + hand.hinge[0] - start) * k / n) for k in range(1, n)]
        out += [(1, h) for h in hand.hinge] + [(1, b / 2)] * hand.mid_ring
    out += [(2, h) for h in hand.hinge]
    out += [(2, c - (c - 8.5) * f) for f in hand.tip_rings]
    return tuple(out)


def _ring(section, roll=0.):
    """Soft round-flat superellipse points at even angles, rolled about +Y.

    The exponent may be one number, a -X/+X pair, or four corners starting at
    +X dorsal and running through -X dorsal, -X palmar and +X palmar.
    Optional 6th/7th elements shift the section center in Z (dorsal/palmar) and
    X (subtle lateral lean) so distal fingertips can carry a dorsal-biased apex.
    """
    left, right, up, down, n, *rest = section
    zc = rest[0] if len(rest) > 0 else 0.0
    xc = rest[1] if len(rest) > 1 else 0.0
    a = ANGLE + np.radians(roll)
    if np.ndim(n) and len(n) == 4:      # one exponent per corner, faired between them
        a = np.arctan2(FLAT * np.sin(a), np.cos(a))     # samples sit on the drive corners
        t = (a / (np.pi / 2) - .5) % 4
        k, w = np.floor(t).astype(int) % 4, t % 1
        w = w * w * (3 - 2 * w)
        n = np.asarray(n)[k] * (1 - w) + np.asarray(n)[(k + 1) % 4] * w
    elif np.ndim(n):            # exponent for the -X and the +X half
        n = np.where(np.cos(a) < 0, *n)
    c, s = np.cos(a), np.sin(a)
    r = (np.abs(c / np.where(c < 0, left, right))**n
         + np.abs(s / np.where(s > 0, up, down))**n)**(-1 / n)
    return xc + r * c, zc + r * s


def _bend_frame(rest, F, names, L, bone, s, half=8.):
    """Frame at a station, turning gradually through the nearest hinge."""
    _, up, static = rest
    base = F[names[bone]]
    nxt = names[bone + 1] if bone + 1 < len(names) else None
    if s < half and names[bone] in up:
        # Turn from the parent's axes to the child's over +/- half.
        w = np.clip((s + half) / (2 * half), 0, 1)
        w = w * w * (3 - 2 * w)
        R0 = F[up[names[bone]]][:3, :3] @ static[names[bone]]
        return _between(R0, base[:3, :3], w), base[:3, 3], s
    if nxt is not None and L[bone] - s < half:
        return _bend_frame(rest, F, names, L, bone + 1, s - L[bone], half)
    return base[:3, :3], base[:3, 3], s


def _between(A, B, w):
    from scipy.spatial.transform import Rotation as Q
    return A @ Q.from_rotvec(w * Q.from_matrix(A.T @ B).as_rotvec()).as_matrix()


def _finger_targets(layout, p, T, W):
    hand = layout.hand
    JOINTS, WEB, F = hand.skeleton.JOINTS, hand.web, hand.skeleton.frames(p)
    for d, digit in enumerate(FINGERS):
        names = JOINTS[4*d + 1:4*d + 4]
        L = hand.skeleton.lengths(digit)
        mcp = hand.rest[0][names[0]][:3, 3]
        for r, (bone, s) in enumerate(stations(hand, digit)):
            x, z = _ring(hand.section(hand, digit, bone, s))
            ids = layout.rings[digit][r]
            if r == 0:
                # The first ring follows both neighbouring web heights.
                yl, yr = WEB[d] - mcp[1], WEB[d + 1] - mcp[1]
                along = np.interp(x, [-11, 11], [yl, yr])
                side = 1 - np.abs(z) / 11.
                along = along - 6.5 * (1 - np.clip(side, 0, 1))**1.5
            else:
                fade = {1: .45, 2: .12}.get(r, 0.) if bone == 0 else 0.
                slope = np.interp(x, [-11, 11], [WEB[d] - mcp[1], WEB[d + 1] - mcp[1]])
                along = s + fade * (slope - slope.mean())
            for i, v in enumerate(ids):
                R, o, y = _bend_frame(hand.rest, F, names, L, bone, float(along[i]))
                T[v] = o + R @ (x[i], y, z[i])
            blend = r == 0
            W[ids] = .05 if blend else (.5 if bone == 0 else 1.)
            if hand.shaft and not blend and (bone < 2 and s < L[bone] - 1.):
                # Free to breathe up and down, held where fingers pass each other.
                W[ids] = np.where(np.abs(x) > 9., 2., hand.shaft[0])
            tight = {"ring": x > 7., "little": x < -7.}.get(digit)
            if hand.facing and tight is not None and not blend and (bone < 2 or s < 1.):
                W[ids[tight]] = hand.facing
            if r < 3:           # facing sides keep the narrow gap at a crotch
                inner = (x > 9.) & (d < 3) | (x < -9.) & (d > 0)
                W[ids[inner]] = np.maximum(W[ids[inner]], 3.)
        _cap_targets(layout, digit, F[names[2]], L[2], T, W)


def _cap_targets(layout, digit, frame, c, T, W):
    """Close the tip by a smooth rollover dome whose apex honors dorsal Z bias."""
    g, hand = layout.caps[digit], layout.hand
    s = stations(hand, digit)[-1][1]
    x, z = _ring(hand.section(hand, digit, 2, s))
    apex_sec = hand.section(hand, digit, 2, c)
    ring = {v: k for k, v in enumerate(layout.rings[digit][-1])}
    z_apex = apex_sec[5] if len(apex_sec) > 5 else .5 * (z.max() + z.min())
    x_apex = apex_sec[6] if len(apex_sec) > 6 else .5 * (x.max() + x.min())
    if hand.cap:
        y = c - (c - s) * hand.cap
        xi, zi = _ring(hand.section(hand, digit, 2, y))
    for a in range(1, 4):
        for b in range(1, 4):
            if hand.cap and not a == b == 2:    # exactly on the designed surface
                k = ring[g[2*a - 2, 2*b - 2]]
                T[g[a, b]] = (frame @ (xi[k], y, zi[k], 1))[:3]
                W[g[a, b]] = 1.
                continue
            # Inner cap points follow the last ring smoothly into the dorsal-biased lip.
            f = 0. if a == b == 2 else NOSE
            k = ring[g[2*a - 2, 2*b - 2]] if f else 0
            z_pt = z_apex + f * (z[k] - z_apex)
            T[g[a, b]] = (frame @ (x_apex + f * (x[k] - x_apex),
                                   c + (f == 0.) * (hand.crown or {}).get(digit, 0.) - (c - s) * (1 - np.sqrt(1 - f * f)) * 1.15,
                                   z_pt, 1))[:3]
            W[g[a, b]] = 1.


def _thumb_targets(layout, p, T, W):
    hand = layout.hand
    F, F0 = hand.skeleton.frames(p), hand.rest[0]
    names, L = hand.skeleton.JOINTS[17:20], hand.skeleton.lengths("thumb")
    cmc, mcp = F[names[0]], F[names[1]]
    # The neutral child basis includes the lift of the carrier followed by
    # the seat roll. Neither belongs to the moving MCP flexion. Take both
    # from the actual skeleton so the crotch and nail share the same frame.
    seat = hand.rest[2][names[1]]
    twist = np.arctan2(seat[0, 2], seat[0, 0])
    carrier = seat @ _rot(1, -twist)
    # As the thumb opposes, its base sinks into the palm. The web crotch then
    # slides out along the thumb instead of wrapping the buried joint.
    sink = float(np.interp(hand.skeleton.pose(p)[names[0].replace("cmc", "opposition")], [8., 42.], [0., 1.]))
    for r, (bone, s) in enumerate(stations(hand, "thumb")):
        ids = layout.rings["thumb"][r]
        if bone == 0:
            # Unrolled beam frame. Root rings lean back to face the palm and
            # follow only part of the opposition travel.
            y, z, lean, roll, rx, rz, up, share, w, *power = hand.thenar[r]
            a = cmc.copy()
            a0 = F0[names[0]]
            a[:3, :3] = _between(a0[:3, :3], cmc[:3, :3], share)
            a[:3, 3] = a0[:3, 3] * (1 - share) + cmc[:3, 3] * share
            q = _ring((rx, rx, up, rz, power[0] if power else 2.3), -roll)
            # Only the beam downstream of CMC rises. Its base and the
            # opposition motor remain on their original axes.
            beam = a[:3, :3] @ carrier if y > 0 else a[:3, :3]
            R = beam @ _rot(0, np.radians(lean - sink * SLIDE[r]))
            T[ids] = a[:3, 3] + beam @ (0, y, z) + np.stack([q[0], 0*q[0], q[1]], 1) @ R.T
            W[ids] = w * np.where(np.sin(ANGLE) > .3, 1 - EASE * sink, 1.)
            continue
        x, z = _ring(hand.section(hand, "thumb", bone, s))
        if bone == 1 and s < 8:
            a0 = cmc[:3, :3] @ seat
            w = np.clip((s + 9.) / 13., 0, 1)
            R = _between(a0 @ _rot(1, -.18 * twist * (1 - w)), mcp[:3, :3], w)
            o, y = mcp[:3, 3], s
        else:
            R, o, y = _bend_frame(hand.rest, F, names, L, bone, s)
        T[ids] = o + (np.stack([x, np.full(RING, y), z], 1)) @ R.T
        W[ids] = (.12 if hand.drape else .7) if bone == 1 and s < 8 else 1.
    _cap_targets(layout, "thumb", F[names[2]], L[2], T, W)


def _rot(axis, a):
    c, s = np.cos(a), np.sin(a)
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    R = np.eye(3)
    R[i, i] = R[j, j] = c
    R[i, j], R[j, i] = -s, s
    return R


def _palm_targets(layout, p, T, W):
    PALM, relief = layout.hand.palm, layout.hand.relief
    ROW_Y = palm_rows(layout.hand)
    base = T[layout.rows[-1]].copy()
    rim = T[layout.hole].copy()
    xb = np.stack([T[layout.dorsal[-1]], T[layout.palmar[-1]]])
    b0 = xb[0][:, 0]
    for j in range(ROWS - 1):
        _, wl, wr, up, down, n, *heel = PALM[j]
        power = {1: n, -1: heel[0] if heel else n}
        span = np.where(b0 < 0, wl / PALM[-1, 1], wr / PALM[-1, 2])
        top = ROW_Y[-1]
        t = ROW_Y[j] / top
        near = np.clip((t - .42) / .58, 0, 1)
        near = near * near * (3 - 2 * near)
        ue = np.linspace(-1, 1, COLS)
        for side, h, row, b in ((1, up, layout.dorsal[j], xb[0]), (-1, down, layout.palmar[j], xb[1])):
            n = power[side]
            corner = .5**(1 / n)
            xu = np.where(ue < 0, wl, wr) * ue * corner
            xk = b[:, 0] * span
            x = xu + (xk - xu) * np.clip(t * 1.9 - .1, 0, 1)
            limit = np.where(x < 0, wl, wr) * .97
            z = side * h * (1 - np.minimum(np.abs(x) / limit, .985)**n)**(1 / n)
            if relief is not None:
                z = z + side * relief(side, x, ROW_Y[j])
            # Rows start parallel to the wrist and finish on the web line.
            y = ROW_Y[j] + (b[:, 1] - b[:, 1].max()) * near * 1.
            y = ROW_Y[j] * (1 - near) + near * (b[:, 1] - (top - ROW_Y[j]) * .95)
            z = z * (1 - near**2) + near**2 * (b[:, 2] + side * (top - ROW_Y[j]) * .16)
            T[row] = np.stack([x, y, z], 1)
        for ids, a, b, w, sgn in ((layout.ulnar[j], layout.dorsal[j][-1], layout.palmar[j][-1], wr, 1),
                                  (layout.radial[j][::-1], layout.dorsal[j][0], layout.palmar[j][0], wl, -1)):
            for k, v in enumerate(ids):
                f = (k + 1) / 4
                q = T[a] * (1 - f) + T[b] * f
                bulge = 4 * f * (1 - f)
                q[0] = q[0] * (1 - bulge**.7) + sgn * w * bulge**.7
                T[v] = q
    W[np.concatenate(layout.rows[:-1])] = .07
    W[np.concatenate(layout.rows[:3])] = .6
    # The thumb root owns this area, let it fair through the window rim.
    for j in range(HOLE - 1, HOLE + 6):
        W[layout.palmar[j][:7]] = .004
        W[layout.radial[j]] = .02 if j > HOLE + 4 else .004
    if layout.hand.palm_hold:
        W[_kept(layout)] = layout.hand.palm_hold
    W[layout.hole] = layout.hand.thenar[0][8]
    T[layout.rows[-1]] = base
    T[layout.hole] = rim


def _kept(layout):
    """Palm points far enough from the thumb and the crotches to hold a design."""
    keep = np.zeros(layout.count + 1, bool)
    for j in range(1, ROWS - 1):
        keep[layout.dorsal[j][3 if 1 < j < HOLE + 6 else 0:]] = True
        keep[layout.palmar[j][8 if j < HOLE + 7 else 0:]] = True
        keep[layout.ulnar[j]] = True
    return np.flatnonzero(keep[:-1])


def _stub_targets(layout, T, W):
    first = T[layout.rows[0]]
    for k, ring in enumerate(layout.stub):
        T[ring] = first + (0, -7. - 9. * k, 0)
        W[ring] = 1.
    g = layout.end
    m, n = g.shape[0] - 1, g.shape[1] - 1
    for a in range(1, m):
        for b in range(1, n):
            up, down = T[g[a, 0]], T[g[a, n]]
            q = up + (down - up) * b / n
            q[1] -= 2.
            T[g[a, b]] = q
            W[g[a, b]] = 1.


def targets(layout, p):
    T, W = np.zeros((layout.count + 1, 3)), np.zeros(layout.count + 1)
    _finger_targets(layout, p, T, W)
    _thumb_targets(layout, p, T, W)
    _palm_targets(layout, p, T, W)
    _stub_targets(layout, T, W)
    if layout.hand.wrist:
        W[np.concatenate([*layout.stub, layout.rows[0]])] = layout.hand.wrist
        W[layout.rows[1]] = .1 * layout.hand.wrist
    return T[:-1], W[:-1]


# ---------------------------------------------------------------- envelope
def _box(q, lo, hi, r=0.):
    lo, hi = np.asarray(lo, float) + r, np.asarray(hi, float) - r
    d = np.maximum(lo - q, q - hi)
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0) - r


def _disc(q, x0, x1, r):
    d = np.stack([np.hypot(q[:, 1], q[:, 2]) - r, np.maximum(x0 - q[:, 0], q[:, 0] - x1)], 1)
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0)


def _wrap(v):
    """Hull half spaces about its own centre, that centre, and the radius."""
    c = .5 * (v.min(0) + v.max(0))
    try:
        hull = ConvexHull(v - c)
    except Exception:
        hull = ConvexHull(v - c, qhull_options="QJ")
    e = np.unique(hull.equations.round(3), axis=0)
    return e / np.linalg.norm(e[:, :3], axis=1)[:, None], c, np.linalg.norm(v - c, axis=1).max()


def _hull(shape):
    return _wrap(np.array([q.toTuple() for q in shape.tessellate(.15, .5)[0]]))


def _dense(tri, pitch=2.5):
    """Points over triangles, so a long thin facet still reaches each slice."""
    tri = np.asarray(tri, float)
    edge = np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2).max(1)
    n = np.maximum(np.ceil(edge / pitch).astype(int), 1)
    out = []
    for k in np.unique(n):
        a, b, c = np.swapaxes(tri[n == k], 0, 1)
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1))
        i, j = i[i + j <= k][:, None, None] / k, j[i + j <= k][:, None, None] / k
        out.append((a + (b - a) * i + (c - a) * j).reshape(-1, 3))
    points = np.concatenate(out)
    # One point per small cell is enough for clearance work.
    _, keep = np.unique((points / (.15 * pitch)).round().astype(int), axis=0, return_index=True)
    return points[keep]


def _cuts(shape, frame, step=4.):
    """Hulls of a link cut across its own bone, so a waist stays a waist."""
    v, f = shape.tessellate(.1, .4)
    p = _dense(np.array([a.toTuple() for a in v])[np.array(f)], 1.)
    y = (p - frame[:3, 3]) @ frame[:3, 1]
    n = max(1, round(np.ptp(y) / step))
    if n < 3:
        return [_wrap(p)]
    e = np.linspace(y.min(), y.max(), n + 1)
    bins = [p[(y >= a - .5) & (y <= b + .5)] for a, b in zip(e, e[1:])]
    return [_wrap(q) for q in bins if len(q) > 12 and np.ptp(q, axis=0).min() > .05]


def _slices(points, step=6., first=.6):
    out = []
    for y in np.arange(first, points[:, 1].max(), step):
        v = points[(points[:, 1] >= y - .1) & (points[:, 1] <= y + step + .1)]
        if len(v) > 20 and np.ptp(v, axis=0).min() > .5:
            out.append(("palm", "palm_slice", *_wrap(v)))
    return out


def _planes(e, c, r, D):
    """Distance to a hull after a rigid move. Exact on faces, low near edges."""
    n, o = e[:, :3] @ D[:3, :3].T, D[:3, :3] @ c + D[:3, 3]

    def sdf(q):
        q = q - o
        s = np.linalg.norm(q, axis=1) - r
        near = s < 6.
        s[near] = (q[near] @ n.T + e[:, 3]).max(1)
        return s
    return sdf


def solids(hand, p="neutral"):
    """Keep-outs as (joint, T, sdf, lateral)."""
    k, inv, eye = hand.skeleton, np.linalg.inv, np.eye(4)
    D, out = k.delta(p), []
    for j in k.JOINTS:
        T = k.drive_frame(j)
        A, B = inv(k.drive_frame(j, p)), inv(D[j] @ T)
        out += [(j, B if moves else A, sdf, lat) for sdf, moves, lat in hand.drives()]
    for link, name, e, c, r in (*hand.hulls, *hand.slabs):
        joint = "_".join(name.split("_")[:2])
        out.append((joint, eye, _planes(e, c, r, D[link]), name.endswith("_arm")))
    if hand.pose_solids is not None:
        out.extend(hand.pose_solids(p))
    return out


@lru_cache(maxsize=8)
def _posed_solids(hand, key):
    """One set of transformed hull planes for every iteration of a drape."""
    return solids(hand, key if isinstance(key, str) else dict(key))


def distance(hand, points, p="neutral", keep=None):
    """Smallest signed distance and gradient, plus lateral and thumb flags."""
    best = np.full(len(points), 1e9)
    lateral = np.zeros(len(points), bool)
    owner = np.zeros(len(points), int)
    key = p if isinstance(p, str) else tuple(sorted(p.items()))
    items = [s for s in _posed_solids(hand, key) if keep is None or keep(s[0])]
    h = np.concatenate([points, np.ones((len(points), 1))], 1)
    for k, (_, A, sdf, lat) in enumerate(items):
        d = sdf((h @ A.T)[:, :3])
        # A lateral cap asks for less air, compare on equal terms.
        hit = d + (.5 if lat else 0) < best + np.where(lateral, .5, 0)
        best[hit], lateral[hit], owner[hit] = d[hit], lat, k
    grad = np.zeros_like(points)
    for k in np.unique(owner):
        i = owner == k
        _, A, sdf, _ = items[k]
        q = (h[i] @ A.T)[:, :3]
        g = np.stack([(sdf(q + e) - sdf(q - e)) / 2e-4 for e in np.eye(3) * 1e-4], 1)
        grad[i] = g @ A[:3, :3]
    n = np.linalg.norm(grad, axis=1)[:, None]
    thumb = np.array([j.startswith("thumb") for j, *_ in items])
    return best, grad / np.maximum(n, 1e-9), lateral, thumb[owner]


@lru_cache(maxsize=4)
def layout(hand) -> Layout:
    return Layout(hand)


def _labels(lay):
    """Digit index per vertex, -1 for palm and webs shared by two digits."""
    lab = np.full(lay.count, -1)
    for d, digit in enumerate(DIGITS):
        for ring in lay.rings[digit][1:]:
            lab[ring] = d
        lab[lay.caps[digit][1:-1, 1:-1].ravel()] = d
    return lab


def _wears(own):
    """Which joints' hardware a skin region covers. -1 is the palm and webs."""
    if own >= 0:
        return lambda j: j.startswith(DIGITS[own]) and j != "thumb_opposition"
    return lambda j: j.startswith("palm") or j.endswith(("spread", "opposition", "cmc", "pip")) \
        or (j.endswith("mcp") and j != "thumb_mcp")


def thickness(lay):
    """Local wall. Thin at the drive ends, fuller only on contact pads."""
    t, hand = np.full(lay.count, T_BODY), lay.hand
    c, s = np.cos(ANGLE), np.sin(ANGLE)
    for digit in DIGITS:
        c3 = hand.skeleton.lengths(digit)[2]
        for r, (bone, y) in enumerate(stations(hand, digit)):
            if bone == 0 and (r == 0 or digit == "thumb"):
                continue
            ids = np.array(lay.rings[digit][r])
            if bone == 2 and y > 9.:
                f = (c3 - y) / (c3 - 8.5)
                t[ids] = np.where(s < -.3, hand.pad, np.interp(f, [.13, .62], [1.0, T_BODY]))
                if hand.fill:           # inward only, fading out up the sides
                    t[ids] += hand.fill(digit, y) * np.clip((-s - .3) / .5, 0., 1.)
                if digit == "thumb":        # grip wraps on to the index side
                    t[ids] = np.where((c > .3) & (s < .5), hand.pad, t[ids])
            else:
                t[ids] = np.where(np.abs(c) > .8, hand.side_wall, T_HINGE)
                facing = {"ring": c > .8, "little": c < -.8}.get(digit)
                if facing is not None:
                    t[ids[facing]] = hand.tight_wall
                if digit == "thumb" and bone == 1:      # its lead crosses this corner, the pocket goes inside
                    t[ids[(c < -.6) & (s > .6)]] = hand.side_wall
        t[lay.caps[digit][1:-1, 1:-1].ravel()] = T_TIP
    return t


FINE = 9                       # samples per side of a patch round the thumb root or over a sharp corner
SLIP = .25                      # mm short between the samples, more than the solve itself leaves
TOUCH = .1                      # mm of spare clearance that still counts as resting on the hardware
STUCK = .25                     # mm short, the solve did not find its way out
EDGE_ON = .6                    # cosine between skin and hardware normals
UNFOLD = .05                    # added skin tension per turn at a crease


def creased(shape, m=5):
    """Vertices of patches whose wall would fold: the true normal offset by one
    local thickness turns over, or keeps under a fifth of its area."""
    lay, C = shape.layout, shape.control
    S, Su, Sv = lay.cage.sampler(m)
    P, N = S @ C, np.cross(Su @ C, Sv @ C)
    N /= np.maximum(np.linalg.norm(N, axis=1)[:, None], 1e-9)
    grid = lambda v: v.reshape(-1, m, m, v.shape[-1])
    face = lambda v: np.cross(v[:, 1:, :-1] - v[:, :-1, 1:], v[:, 1:, 1:] - v[:, :-1, :-1])
    out, into = face(grid(P)), face(grid(P - (S @ shape.thickness)[:, None] * N))
    size = np.einsum("fabk,fabk->fab", out, out)
    keep = np.einsum("fabk,fabk->fab", out, into) / np.maximum(size, 1e-12)
    # Orientation of a patch is one sign, so the ratio needs no normal at all.
    ends = np.isin(lay.cage.quads, np.r_[np.concatenate(lay.stub), lay.end.ravel(), lay.rows[0],
                                         *(g.ravel() for g in lay.caps.values())]).any(1)
    bad = (keep.reshape(len(keep), -1).min(1) < .2) & ~ends
    return np.unique(lay.cage.quads[bad])


@lru_cache(maxsize=8)
def fit(hand, pose_key="neutral", steps=75, tol=.045) -> Shape:
    """Drape on hulls first. Then allow for the finished wall at real corners."""
    s = _drape(hand, pose_key, steps, tol)
    # Preserve the uncorrected geometry for diagnostics of an infeasible pose.
    if hand.finish is None or s.report["envelope_shortfall_mm"] > STUCK or s.report["crossed"]:
        return s
    return hand.finish(s, pose_key if isinstance(pose_key, str) else dict(pose_key))


def _drape(hand, pose_key, steps=75, tol=.045) -> Shape:
    """Solve the drape. Where a crease is too tight for the wall or closes on itself, the skin is
    given some tension there and the whole pose is solved again against the hardware. So is a patch
    where a sharp corner stands between the contact samples, with a finer grid."""
    from .organic import crossed            # needs the closed skin, built on top of this
    lay, extra, best, stuck, start = layout(hand), None, None, False, None
    fine = np.zeros(len(lay.cage.quads), bool)
    for turn in range(hand.unfold + 5 if hand.unfold else 1):
        s = _solve(hand, pose_key, steps, tol, extra, stuck, fine, start)
        fold, cross = (creased(s), crossed(s)) if hand.unfold else ((), ())
        slip = _between_samples(s, pose_key) > SLIP if hand.unfold else fine
        s.report.update(creased=len(fold), crossed=len(cross), slipped=int(slip.sum()), turns=turn)
        short = s.report["envelope_shortfall_mm"]
        rank = (short <= STUCK, not len(cross), not slip.any(), not len(fold),
                short < 2 * tol, -len(fold), -len(cross))
        bad = np.union1d(fold, cross).astype(int)
        if best is None or rank > best[0]:
            best = rank, s
        if turn == 0 and hand.finish and len(cross) and short <= STUCK + CLEAR:
            bridged = _bridge(s, pose_key, bad, tol)
            if bridged is not None:
                return bridged
        if hand.unfold and not stuck and short > STUCK:
            stuck = True                    # its creases mean nothing yet, leave the thumb crease sideways
            continue
        if not len(bad):
            if not slip.any():
                break
            fine, start = fine | slip, s.control    # refine a skin that is free of creases, from where it is
            continue
        near = np.zeros(lay.count)
        near[bad] = 1.
        for k in (.6, .3):                  # fade over two rings of neighbours
            q = near[lay.cage.quads].max(1)
            for c in lay.cage.quads.T:
                np.maximum.at(near, c, k * (q > k))
        extra = near if extra is None else np.maximum(1.25 * extra, near)
    return best[1]


def _bridge(s, pose_key, patch, tol):
    """Untrap a local fold without moving the boundary or reducing any air gap.

    At a bent knuckle the first contact solve can push two sides of the web
    through one another. Start those vertices near a harmonic continuation of
    the rim. Push the patch back over the actual obstacles, then repeat all
    ordinary contact, fold and closed-surface checks on the whole hand.
    """
    from dataclasses import replace
    from .organic import crossed
    lay, hand, cage = s.layout, s.hand, s.layout.cage
    pose = pose_key if isinstance(pose_key, str) else dict(pose_key)
    C = s.control.copy()
    L = cage.laplacian(cage.limit @ C)
    C[patch] -= .8 * splu(L[patch][:, patch].tocsc()).solve((L @ C)[patch])

    # A control displacement reaches beyond its incident quads. Keep the
    # entire bicubic support, on each grid used by the normal contact solve.
    on = np.asarray(cage.bezier[:, patch].sum(1)).reshape(-1, 16).max(1) > 0
    label = _labels(lay)[cage.quads].max(1)[on]
    grids = DENSE, 7, FINE
    parts = [[B[np.repeat(on, m*m)] for B in cage.sampler(m)] for m in grids]
    S, Su, Sv = (sp.vstack(A).tocsr() for A in zip(*parts))
    quad = np.concatenate([np.repeat(label, m*m) for m in grids])
    groups = [(own, np.flatnonzero(quad == own)) for own in np.unique(quad)]
    ts, offset = S @ s.thickness, S[:, patch]

    # Share a point contact across neighbours with a bending penalty.
    smooth = np.eye(len(patch)) + 2. * (L[:, patch].T @ L[:, patch]).toarray()
    relax = np.linalg.inv(smooth)
    for turn in range(32):
        P = S @ C
        N = np.cross(Su @ C, Sv @ C)
        N /= np.maximum(np.linalg.norm(N, axis=1)[:, None], 1.e-9)
        g, miss = np.empty_like(P), np.empty(len(P))
        for own, i in groups:
            dist = distance(hand, P[i], pose, _wears(own))
            miss[i] = _short(hand, ts[i], P[i], N[i], quad[i], *dist)[0]
            g[i] = dist[1]
        if miss.max() < .15:
            break
        hit, at = [], 0
        for m in grids:
            a = miss[at:at + len(label)*m*m].reshape(-1, m*m)
            i = np.flatnonzero(a.max(1) > .06)
            hit.extend(at + i*m*m + a[i].argmax(1))
            at += a.size
        V, grad, residual = offset[hit].toarray(), g[hit], miss[hit]
        gain = V @ relax
        w = (V * gain).sum(1)
        dx = np.zeros_like(C[patch])
        for j in np.argsort(-residual):
            gap = residual[j] - .025 - (V[j] @ dx) @ grad[j]
            if gap > 0 and w[j] > .003:
                dx += gain[j, :, None] * grad[j] * (min(.34, gap) / w[j])
        C[patch] += dx / max(1., np.linalg.norm(dx, axis=1).max() / .47)

    # Ease an offset that turns over at the last projection. No result is
    # accepted until the original clearance tests pass again.
    C = _project_crotch(lay, C)
    C = _fair_thumb_root(lay, C)
    probe = replace(s, control=C)
    for _ in range(12):
        fold = np.unique(np.concatenate([creased(probe, m) for m in grids]))
        if not len(fold):
            break
        C[fold] -= .05 * (cage.laplacian(cage.limit @ C) @ C)[fold]
    else:
        return None
    verified = _solve(hand, pose_key, 0, tol, None, start=C)
    if verified.report["envelope_shortfall_mm"] > STUCK or len(crossed(verified)):
        return None
    if np.any(_between_samples(verified, pose_key) > SLIP):
        return None
    verified.report.update(creased=0, crossed=0, slipped=0, turns=1,
                           bridge_passes=turn + 1, bridge_vertices=len(patch),
                           first_shortfall_mm=s.report["envelope_shortfall_mm"])
    return verified


def _project_crotch(lay, C):
    """Ease the web over the shared root of two bent fingers.

    Root patches meet the web at different angles. If one wall turns in under
    the other, adjust the local tangent as well as the vertex positions. Check
    both directions to keep the transition fair as either finger bends.
    """
    from scipy.spatial import cKDTree
    from .organic import _bernstein
    cage = lay.cage
    roots = np.concatenate([lay.rings[d][0] for d in FINGERS])
    owner = _labels(lay)[cage.quads].max(1)
    root = np.isin(cage.quads, roots).any(1) & (owner >= 0) & (owner < len(FINGERS))
    B = cage.bezier[np.repeat(root, 16)]
    side = owner[root]
    for _ in range(8):
        worst = .04
        net = (B @ C).reshape(-1, 16, 3).transpose(0, 2, 1)
        for m in (DENSE, 7, FINE, 15):
            b, d = _bernstein((np.arange(m) + .5) / m)
            maps = [np.einsum("ai,bj->abij", u, v).reshape(-1, 16) for u, v in ((b, b), (d, b), (b, d))]
            P, U, V = ((net @ w.T).transpose(0, 2, 1).reshape(-1, 3) for w in maps)
            N = np.cross(U, V)
            N /= np.maximum(np.linalg.norm(N, axis=1)[:, None], 1.e-9)
            labels = np.repeat(side, m*m)
            for target in range(len(FINGERS)):
                j = np.flatnonzero(labels == target)
                i = np.flatnonzero(np.abs(labels - target) == 1)
                r, k = cKDTree(P[j]).query(P[i])
                j = j[k]
                opposed = ((N[i] * N[j]).sum(1) < -.5) & (r < 15.)
                if not opposed.any():
                    continue
                i, j = i[opposed], j[opposed]
                gap = ((P[i] - P[j]) * N[j]).sum(1)
                h = gap.argmin()
                if gap[h] >= worst:
                    continue
                worst, a, z = gap[h], i[h], j[h]
                # Differential of the signed distance to the tangent plane.
                u, v = np.linalg.lstsq(np.stack((U[z], V[z]), 1), P[a]-P[z], rcond=None)[0]
                f, q = divmod(a, m*m)
                g, t = divmod(z, m*m)
                grad = B[f*16:f*16+16].T @ maps[0][q]
                grad -= B[g*16:g*16+16].T @ (maps[0][t] + u*maps[1][t] + v*maps[2][t])
                normal = N[z]
        if worst >= .04:
            break
        step = min(.18, (.12 - worst) / max(grad @ grad, 1.e-8))
        C = C + step * grad[:, None] * normal
    return C


def _fair_thumb_root(lay, C):
    """Open a pinched root before fitting the inside wall.

    A turn can close almost to a cusp between contact samples without the
    outer and inner sheets intersecting. Look for both area collapse and
    reversal of the patch normal. Ease only the palm side of that turn,
    keeping the thumb stations and the prescribed joint angles fixed.
    """
    from .organic_nails import _bernstein
    cage = lay.cage
    base, first = lay.rings["thumb"][:2]
    seam = (np.isin(cage.quads, base).sum(1) == 2) & (np.isin(cage.quads, first).sum(1) == 2)
    net = (cage.bezier @ C).reshape(-1, 4, 4, 3)[seam]
    B, D = _bernstein(np.linspace(0., 1., 29))
    u = np.einsum("ai,bj,fijk->fabk", D, B, net)
    v = np.einsum("ai,bj,fijk->fabk", B, D, net)
    jac = np.cross(u, v).reshape(len(net), -1, 3)
    area = np.linalg.norm(jac, axis=2)
    reversed_normal = np.einsum("fik,fk->fi", jac, jac.mean(1)).min(1) < 0.
    pinched = reversed_normal & (area.min(1) < .06 * area.mean(1))
    if not np.any(pinched):
        return C
    patch = np.intersect1d(base, cage.quads[seam][pinched])
    L = cage.laplacian(cage.limit @ C)
    delta = splu(L[patch][:, patch].tocsc()).solve((L @ C)[patch])
    fixed = C.copy()
    fixed[patch] -= delta / max(1., np.linalg.norm(delta, axis=1).max() / 1.4)
    return fixed


def _short(hand, need, P, N, quad, d, g, lat, other):
    """How far each sample is short of its clearance, and which leave on the far side."""
    miss = need + np.where(lat, hand.side_air, CLEAR) - d
    along = np.einsum("ij,ij->i", g, N)
    # Fingers and palm always wrap their own hardware. Where the thumb folds
    # over the palm its tube and the palm back off instead of passing through.
    behind = along < -.2
    yields = (quad == 4) | ((quad < 0) & other)
    miss[behind & ~yields & (d > 0)] = -1.
    behind &= yields
    miss[behind] = np.where(d[behind] < CLEAR, CLEAR - d[behind], -1.)
    # Below the crease the closed end is not part of the glove.
    miss[P[:, 1] < hand.hem - .4] = -1.
    return miss, along, behind, yields


def _between_samples(shape, pose_key):
    """Worst shortfall of every patch on a fine grid. Patches well clear of everything stay at -1."""
    lay, hand, C = shape.layout, shape.hand, shape.control
    p = pose_key if isinstance(pose_key, str) else dict(pose_key)
    lab, near = _labels(lay)[lay.cage.quads].max(1), np.ones(len(lay.cage.quads), bool)
    for m in (3, FINE):                     # a coarse look finds the patches worth the fine one
        rows = np.flatnonzero(np.repeat(near, m * m))
        S, Su, Sv = (A[rows] for A in lay.cage.sampler(m))
        P, N, quad = S @ C, np.cross(Su @ C, Sv @ C), np.repeat(lab[near], m * m)
        N /= np.maximum(np.linalg.norm(N, axis=1)[:, None], 1e-9)
        miss = np.empty(len(P))
        for own in range(-1, 5):
            i = np.flatnonzero(quad == own)
            miss[i] = _short(hand, (S @ shape.thickness)[i], P[i], N[i], quad[i],
                             *distance(hand, P[i], p, _wears(own)))[0]
        worst = np.full(len(near), -1.)
        worst[near] = miss.reshape(-1, m * m).max(1)
        near = worst > -.9
    return worst


def _solve(hand, pose_key, steps, tol, extra, stuck=False, fine=False, start=None) -> Shape:
    p = pose_key if isinstance(pose_key, str) else dict(pose_key)
    hand.skeleton.pose(p, check_limits=True)
    lay = layout(hand)
    cage = lay.cage
    T, W = targets(lay, p)
    t = thickness(lay)
    # Use denser (7x7) sampling ONLY on the middle, ring & little DORSAL distal palm knuckle
    # quads (from column 5 on, replacing their 5x5 samples) so sharp dorsal spread-yoke
    # ears cannot slip between samples in rest/hero without perturbing the index-thumb web.
    knuckle_verts = set(lay.dorsal[-2][5:]) | set(lay.dorsal[-1][5:])
    knuckle_q = np.array([all(v in knuckle_verts for v in q) for q in cage.quads], bool)
    if hand.unfold:                         # long bent patches at the finger roots
        for sets in (*lay.webs.values(), *((lay.rings[f][0], lay.rings[f][1]) for f in FINGERS)):
            knuckle_q |= np.isin(cage.quads, np.concatenate(sets)).all(1)
    # Patches of 12 to 14 mm round the thumb root need more still, over the corners of its seat.
    fine = fine | np.isin(cage.quads, lay.rings["thumb"][0]).any(1) & bool(hand.unfold)
    grids = [(DENSE, ~knuckle_q & ~fine), (7, knuckle_q & ~fine), (FINE, fine)]
    parts = [[A[np.flatnonzero(np.repeat(on, m * m))] for A in cage.sampler(m)] for m, on in grids if on.any()]
    S, Su, Sv = (sp.vstack(A).tocsr() for A in zip(*parts))
    M = cage.limit

    ts = S @ t
    L = cage.laplacian(T)
    stiff = np.full(lay.count, 5.)
    for digit in DIGITS:
        for r, ring in enumerate(lay.rings[digit]):
            stiff[ring] = .35 if r > 1 else .8
        stiff[lay.caps[digit].ravel()] = .05
    if hand.drape:                          # the thumb root hangs as one fair surface
        for ring, k in zip(lay.rings["thumb"], hand.drape):
            stiff[ring] = k
    long = np.zeros(lay.count, bool)
    if hand.shaft:                          # contact lifts a whole phalanx, not a patch
        for digit in FINGERS:
            for ring, (bone, y) in zip(lay.rings[digit], stations(hand, digit)):
                if bone == 1 or bone == 0 and ring is not lay.rings[digit][0]:
                    stiff[ring], long[ring] = hand.shaft[1], True
    stiff[np.concatenate(lay.stub)] = .1
    G = sp.diags(np.sqrt(stiff)) @ L @ L * 6.
    # Keep the design's own curvature inside digits, blend only the changes.
    rigid = np.where((stiff < .4) | long, 1., 0.)
    if hand.palm_hold:
        rigid[_kept(lay)] = 1.
    if extra is not None:
        rigid = rigid * (1 - np.minimum(extra, 1.))
        W = W * (1 - .9 * np.minimum(extra, 1.))
    H0 = M.T @ sp.diags(W) @ M + G.T @ G * .25
    if extra is not None:                   # stretched skin bridges the crease
        e = np.array([k for k in cage.edge if k[0] < k[1]])
        w = np.sqrt(UNFOLD * extra[e].min(1))
        i = np.tile(np.arange(len(e)), 2)
        B = sp.csr_matrix((np.r_[w, -w], (i, e.T.ravel())), shape=(len(e), lay.count))
        H0 = H0 + B.T @ B
    rhs0 = M.T @ (W[:, None] * T)
    # Shafts keep the exact section. Tips keep the softer cage curvature.
    shaft = np.zeros(lay.count)
    for digit in DIGITS:
        for r, (bone, y) in enumerate(stations(hand, digit)):
            if bone < 2 or y < 1.:
                shaft[lay.rings[digit][r]] = 1.
    shaft = shaft[:, None]
    bend = shaft * (G @ solve_limits(cage, T, T)) + (1 - shaft) * (G @ T)
    rhs0 = rhs0 + (G.T * .25) @ (rigid[:, None] * bend)
    lu = splu(H0.tocsc())
    C0 = lu.solve(rhs0)
    C = C0 if start is None else start
    lab = _labels(lay)[cage.quads].max(1)
    quad = np.concatenate([np.repeat(lab[on], m * m) for m, on in grids])
    groups = [(own, np.flatnonzero(quad == own)) for own in range(-1, 5)]
    # Contact as an active set: a sample below its clearance is held exactly at
    # it, and let go once the fairing would lift it off by itself.
    trace, check = [], True
    d, g, lat = np.empty(len(quad)), np.empty((len(quad), 3)), np.empty(len(quad), bool)
    other = np.empty(len(quad), bool)
    active = np.zeros(S.shape[0], bool)
    goal = np.zeros((S.shape[0], 3))
    best_worst, best_C = float("inf"), C
    for it in range(steps + 1):
        P = S @ C
        N = np.cross(Su @ C, Sv @ C)
        N /= np.maximum(np.linalg.norm(N, axis=1)[:, None], 1e-9)
        # Far samples cannot reach contact in a few steps. Revisit every fifth.
        full = it % 5 == 0 or check
        for own, i in groups:
            i = i if full else i[d[i] < 3.5]
            d[i], g[i], lat[i], other[i] = distance(hand, P[i], p, _wears(own))
        miss, along, behind, yields = _short(hand, ts, P, N, quad, d, g, lat, other)
        worst = float(miss.max())
        trace.append(round(worst, 3))
        if full and worst < best_worst:
            best_worst, best_C = worst, C.copy()
        if it == steps or (worst < tol and full):
            break
        check = worst < tol
        if start is not None and it == 0:   # what the given skin rests on keeps holding it
            active = miss > -TOUCH
            goal = np.where(active[:, None], P + np.where(behind, -.01, .01)[:, None] * N, goal)
        pull = np.einsum("ij,ij->i", goal - P, N)
        # Keep what still pushes, add only the worst new sample per quad (zero duplicates).
        fresh, at = [], 0
        for m, on in grids:
            patch = miss[at:at + on.sum() * m * m].reshape(-1, m * m)
            at += patch.size
            new = np.zeros_like(patch, bool)
            new[np.arange(len(patch)), patch.argmax(1)] = patch.max(1) > 0
            fresh.append(new.ravel())
        fresh = np.concatenate(fresh)
        pull = np.where(behind, -pull, pull)
        active = (active & (pull > 0)) | fresh
        hit = np.flatnonzero(active)
        step = STEP if it < 35 else 0.20
        move = np.clip(miss[hit] / np.maximum(np.abs(along[hit]), .5), -step, step)
        move = np.where(behind[hit], -move, move)
        way = N[hit]
        if stuck:
            # In the thumb crease the skin can stand edge on to the hardware, and its own
            # normal leads nowhere. Leave along the hardware's normal instead. Elsewhere
            # that would only spread the samples round a thin ear.
            edge = yields[hit] & (np.abs(along[hit]) < EDGE_ON)
            way = np.where(edge[:, None], np.where(behind[hit], -1., 1.)[:, None] * g[hit], way)
        goal[hit] = P[hit] + (move + .01)[:, None] * way
        # The fairing matrix is fixed, so each step is one small dense solve.
        Sh = S[hit]
        reach = lu.solve(Sh.T.toarray())
        C = C0 + reach @ np.linalg.solve(Sh @ reach + np.eye(len(hit)) / HOLD, goal[hit] - Sh @ C0)
    touched = int(active.sum())
    if best_worst < worst:
        C, worst = best_C, best_worst
    return Shape(hand, lay, C, t, {"pose": pose_key if isinstance(pose_key, str) else "custom",
                             "envelope_shortfall_mm": worst, "contacts": touched, "trace": trace})
