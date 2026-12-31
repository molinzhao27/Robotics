"""A Seam silhouette: one taut knit skin over the HAND20 drives.

World millimetres. The cage connectivity and the fairing solve are forked from
the Pearl cover (organic_shape.py). Proportions, wall and clearances here are
those of a knit: straight tension lines between joints, no swell or fold at a
hinge, an oval section and one thin, even gauge.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from functools import cached_property, lru_cache
from pathlib import Path
from typing import Any, Callable

import numpy as np
import scipy.sparse as sp
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree

from .balanced_surface import Cage

DIGITS = ("index", "middle", "ring", "little", "thumb")
FINGERS = DIGITS[:4]
RING = 16                       # points per digit ring, 4 per side
COLS = 5 * len(FINGERS)         # palm columns across, dorsal and palmar
LOOP = 2 * COLS + 6             # one palm row
ANGLE = np.radians(135 - 22.5 * np.arange(RING))
HINGE = (-8.5, 0., 8.5)

# Knit wall, mm. One gauge everywhere, finer beside the two drive faces.
KNIT, KNIT_SIDE = .70, .50
CLEAR_SIDE = .05                # over screw heads and flat loom, near contact
CLEAR_THUMB = .30               # over thumb corners, which have no neighbour to spare
CLEAR = .25                     # elsewhere over rigid parts
SETTLE = 4                      # solve steps before real parts join the envelope
WEB_GAP = .40                   # and between the two walls of a folded thumb web
GAP = .60                       # least designed air between neighbouring fingers

# offset along and above the CMC, lean, roll, half sizes, share of motion, weight
THENAR = ((-9.5, 12.5, -64, -45, 19.5, 20.0, .35, .02),
          (-5.5, 6.0, -52, -45, 16.8, 16.6, .7, .05),
          (-1.5, 1.6, -34, -48, 14.6, 13.6, 1., .10),
          (4.0, 0., -14, -53, 13.9, 12.3, 1., .3),
          (10.5, 0., 0, -57, 13.2, 11.4, 1., .4))


@dataclass(frozen=True)
class Profile:
    """Finger envelope about the bone line. Refit here for a slimmer drive."""

    left: float
    right: float
    back: float
    pad: float
    bow: float = .45            # drawn in per side, half way along a bone
    inset: float = 0.           # drawn in on first bones, between neighbours only
    tip: float = 1.             # fingertip width factor
    power: float = 2.15         # dorsal arch exponent (organic soft ellipse, no boxy corners)
    pad_power: float = 2.45     # palmar contact pad exponent (gently flatter, convex)


@dataclass(frozen=True, eq=False)
class Rig:
    """Everything that depends on one mechanism release."""

    name: str
    sk: Any                     # skeleton module, handcad.skeleton or slim.profile
    rear: float                 # hard drive stack in drive X
    front: float
    boss: tuple[float, float, float]        # rotor land x0, x1 and radius
    heads: tuple[float, float]              # screw head start in X and radius
    seat_flat: float
    profile: Profile
    web: tuple[float, ...]      # crotch Y at the five finger borders
    palm: np.ndarray
    contacts: Path              # points sampled on the real mechanism, see fit_check.py
    fixed: tuple                # palm keep-outs as (kind, *numbers)
    part: Any                   # Part class whose posed() uses these frames
    cuff: Callable
    knit: float = KNIT
    side: float = KNIT_SIDE
    clear: float = CLEAR
    hem: float = -3.2           # knit edge Y, past the cuff tongue
    thenar: tuple = THENAR
    web_fill: tuple = ()        # thumb web core, CMC bone Y, palm point, radii to try
    tip_floor: float | None = None      # palmar face of the hard fingertip, bone Z
    wrist: np.ndarray | None = None     # cuff sections below the palm, same columns
    local: tuple = ()           # more side keep-outs as (joint, low, high, radius)
    # Fingertips longer than drawn, digit: (extra length, nail root y, nail width share)
    long_tips: dict = field(default_factory=dict)
    thumb_contacts: Path | None = None
    loom: Callable | None = None
    thumb_panel: Callable | None = None
    relief: Callable | None = None     # optional final fit to a particular stack and loom

    @cached_property
    def rest(self):
        """Neutral frames, parents and fixed joint rotations."""
        F0 = self.sk.frames()
        J = self.sk.JOINTS
        parent = {J[4*d + k]: J[4*d + k - 1] for d in range(5) for k in (1, 2, 3)}
        still = {j: F0[q][:3, :3].T @ F0[j][:3, :3] for j, q in parent.items()}
        return F0, parent, still


@dataclass(frozen=True)
class Shape:
    """A fitted skin: cage, control points and limit data for one pose."""
    layout: "Layout"
    control: np.ndarray
    thickness: np.ndarray
    report: dict
    pattern: np.ndarray | None = None   # control points before local relief, for fixed trim
    lining: np.ndarray | None = None    # fitted inner control points for the knit


class Layout:
    """Pose independent connectivity and labels for the outer closed cage."""

    def __init__(self, rig):
        self.rig = rig
        self.count = 0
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
        for _ in range(2 if rig.wrist is None else len(rig.wrist)):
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
        for _ in range(len(stations(self.rig, digit)) - 1):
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


ROW_Y = np.array([2.6, 6.8, 13., 22., 32., 42., 52., 63., 74., 86., 100.])
ROWS, HOLE = len(ROW_Y), 2


@lru_cache(maxsize=None)
def stations(rig, digit):
    """(bone, distance from its proximal hinge) per ring. Bone 0 leaves the MCP
    or CMC. Independent of pose, so every pose shares one topology."""
    a, b, c = rig.sk.lengths(digit)
    if digit == "thumb":
        out = [(0, float(k)) for k in range(5)]    # placed by THENAR
        out += [(1, h) for h in (-4., 4.)] + [(1, 13.)]
    else:
        start = {"index": 16., "middle": 14.5, "ring": 13., "little": 15.}[digit]
        out = [(0, start)]
        n = max(1, round((a + HINGE[0] - start) / 10.))
        out += [(0, start + (a + HINGE[0] - start) * k / n) for k in range(1, n)]
        out += [(1, h) for h in HINGE]      # too short for a ring between its hinges
    out += [(2, h) for h in HINGE]
    out += [(2, c - (c - SEAT_END) * f) for f in TIP_AT]
    return tuple(out)


# --- Fingertip ----------------------------------------------------------------
# Medial section of the approved middle fingertip (Panel A), dorsal and palmar
# heights in the DIP frame against sqrt(1 - y / 26.187). Sampled from
# verification/fingertips/data/middle.csv, tests/test_balanced.py compares both.
PANEL_L = 26.187
PANEL_Q = np.array([0, 0.08, 0.16, 0.24, 0.32, 0.4, 0.48, 0.56, 0.64, 0.7, 0.76, 0.82, 0.88, 0.94, 1])
PANEL_UP = np.array([4, 4.669, 5.297, 5.901, 6.411, 6.824, 7.163, 7.447, 7.608, 7.819, 7.943, 8.209, 8.483, 8.902, 9.5])
PANEL_DOWN = np.array([4, 3.243, 2.29, 0.893, -0.779, -2.571, -4.385, -6.067, -7.723, -8.616, -9.124, -9.36, -9.455, -9.591, -9.7])
PANEL_HALF = np.array([0, 1.331, 2.799, 4.277, 5.572, 6.698, 7.577, 8.176, 8.854, 9.379, 9.891, 10.321, 10.684, 11.042, 11.4])
_PANEL = CubicSpline(PANEL_Q, np.c_[PANEL_UP, PANEL_DOWN])
_PLAN = CubicSpline(PANEL_Q, PANEL_HALF)

FINE = 4                        # clearance samples along a cage face
SEAT_END = 8.5                  # last station still over the DIP drive and its link
TIP_HOLD = 8.                   # tip rings nearly interpolate the approved line
TIP_RINGS = 6                   # rings past the seat, the cap closes the last one
TIP_AT = (.80, .60, .42, .265, .14, .055)       # share of the free tip still ahead
# scale of the approved section, rise of the nail root, lean of the apex, plan half
# widths at the seat (-X, +X). The middle finger is the approved line itself.
TIP = {"index": (.98, .70, .30, 11.0, 11.81), "middle": (1., 0., 0., 11.0, 11.81),
       "ring": (.98, .70, -.30, 11.0, 11.71), "little": (.96, 1.0, -.45, 11.0, 11.7),
       "thumb": (1., 1.4, .80, 11.4, 12.7)}
# The seat is wider than the approved plan. How much of that is left on the way to
# the apex, -X and +X. The rotor link corner on +X reaches y = 10.4, so that side
# comes in later. Following the plan sooner leaves a square shoulder there.
SEAT_LEFT = PchipInterpolator((0., .2, .4, .58, .8), np.c_[(1., .54, .30, .09, 0.), (1., .80, .54, .20, 0.)])
# Long tips, see _tip. The stretch starts at the drive, the pad keeps the depth it has
# BELLY mm further back, and OVAL is how far the sides start out from the drawn cone to an
# oval. That fades out before the middle of the nail, which stays as slim as drawn.
STRETCH_FROM, BELLY, OVAL = 8., 1.5, .45
# The square edges of the motor run out along the whole tip. Seen from the back corners
# the outline then swells a little from the apex to the motor. When they end at once it
# dips there, and the tip looks like a hood on wide shoulders.
EDGE, THUMB_EDGE, EDGE_RUN, EDGE_POW = 3.6, 2.2, 20., 1.2
BACK_RUN = .30                  # rise of the back on the same way
THUMB_NOSE = .90                # more pulp before the thumb's apex, it was hollow there
CROWN, KNUCKLE = 1.35, 2.3      # arch across a hinge, and its rise at a deep bend
LINK = 7.45                     # half height of the skin at the square rotor link corner
WIRE = 9.25                     # and its depth at the loom on the other side
# The loose wires cross high on the back of that side, on the short middle bone and half
# way along the first one. Ring points from the back corner down the side turn outside
# them there, on the first bone, then the middle one, and are held firmer than the rest.
BACK_WIRE = (((-10.8, 9.4), (-12.1, 6.6)),
             ((-9.8, 8.8), (-11.4, 6.9), (-11.2, 0.)),
             ((-9.3, 8.9), (-11.7, 6.8), (-11.5, -.5)))
BACK_HOLD = 3.5
WIRE_AT = {"middle": 26.}        # y of that crossing on the first bone, else 24
THUMB_WIRE_AT = 15.             # the same on the thumb, which only has one
FLAT_REAR = 1.15                 # and on the -X side, where only the can end reaches
FLAT = .55                      # taken off half way up the flat sides
SHOULDER = 1.0                  # drop beside that rise, down to the round motor can
ROUND = .75                     # taken off the free diagonal corners at an axle
ROUND_BESIDE = .95              # and more a few mm beside it, where parts are half as high
HARD_SIDE = .30                 # share of that beside the rotor link and the loom
ROUND_CROWN = .60               # and off the brow either side of a bent knuckle


def panel(y):
    """Approved (dorsal, palmar) heights at distance y from the middle DIP."""
    return _PANEL(np.sqrt(np.clip(1 - np.asarray(y, float) / PANEL_L, 0., 1.)))


def plan(y):
    """Approved half width there."""
    return _PLAN(np.sqrt(np.clip(1 - np.asarray(y, float) / PANEL_L, 0., 1.)))


def _tip(rig, digit, y):
    """-X, +X, dorsal, palmar half sizes, exponents and centre x, z at y."""
    c = rig.sk.lengths(digit)[2]
    if digit not in rig.long_tips:
        (left, right, up, down, exp), x, z = _drawn_tip(rig, digit, y, c)
        if digit == "thumb" and y > SEAT_END - .01:
            exp = _run_out(exp, THUMB_EDGE, y)
            w = float(np.clip(((y - SEAT_END) / (c - SEAT_END) - .70) / .30, 0., 1.))
            down += THUMB_NOSE * 6.75 * w * w * (1 - w)
        return (left, right, up, down, exp), x, z
    # Shape C. The drawn section stretched along the tip, most of it behind the end
    # contour, with a fuller pad and sides that leave the drive in an oval.
    c0 = c - rig.long_tips[digit][0]
    ys = np.linspace(STRETCH_FROM, c0, 400)
    u = (ys - STRETCH_FROM) / (c0 - STRETCH_FROM)
    y0 = min(float(np.interp(y, np.r_[0., ys + (c - c0) * u * (1.5 - .5 * u)], np.r_[0., ys])), c0)
    (left, right, up, down, exp), x, z = _drawn_tip(rig, digit, y0, c0)
    m = y0 * PANEL_L / c0
    back = BELLY * _ease((m - 7.) / 9.) * (1 - _ease((m - 15.5) / 10.)) * c0 / PANEL_L
    if back > 0.:
        (_, _, _, deep, _), _, z1 = _drawn_tip(rig, digit, max(y0 - back, min(y0, SEAT_END)), c0)
        down = deep + z - z1
    # The back comes down from the motor as slowly as its edges.
    exp = _run_out(exp, EDGE, y)
    run = _ease((y - SEAT_END) / 14.)
    up += BACK_RUN * 4 * run * (1 - run)
    t = float(np.clip((y0 - SEAT_END) / (c0 - SEAT_END), 0., 1.))
    round_ = max(1 - (max(y - SEAT_END, 0.) / (c - SEAT_END))**2.15, 0.)**.5
    near = OVAL * (1 - _ease((t - .10) / .55))
    left, right = (w + near * max(seat * round_ - w, 0.) for w, seat in zip((left, right), TIP[digit][3:]))
    return (left, right, up, down, exp), x, z


def _run_out(exp, edge, y):
    """Exponents that keep some of the motor's square section along the tip."""
    left = edge * float(np.clip(1 - (y - SEAT_END) / EDGE_RUN, 0., 1.))**EDGE_POW
    return (max(exp[0], 2.2 + left), max(exp[1], 2.1 + left), *exp[2:])


def _ease(v):
    v = float(np.clip(v, 0., 1.))
    return v * v * (3 - 2 * v)


def _drawn_tip(rig, digit, y, c):
    """The section at y of a tip of length c, as drawn, see TIP."""
    P = rig.profile
    k, rise, lean, wl, wr = TIP[digit]
    t = float(np.clip((y - SEAT_END) / (c - SEAT_END), 0., 1.))
    near = SEAT_END + t * (PANEL_L - SEAT_END)
    up, down = (float(v) * k for v in panel(near))
    # Room for the seat, on top of the approved plan. Its corner is at the same y in
    # every finger, so a short tip needs it for longer.
    share = SEAT_LEFT(min(t * ((c - SEAT_END) / (PANEL_L - SEAT_END))**1.5, .8)) * (1 - t**4)
    left, right = k * plan(near) + share * (np.array([wl, wr]) - k * plan(SEAT_END))
    up += rise * (1 - t * t)
    if digit == "thumb":
        # The cast thumb pad is deeper than a finger core, keep its pulp fuller.
        up, down = up - .5 * t, down - 2.3 * np.sin(np.pi * t**1.3) * (1 - .25 * t)
        # Its nose lies below the approved line and is flat. Follow it down, or it
        # pushes the skin out on both sides and leaves a groove between.
        u = float(np.clip((t - .45) / .35, 0., 1.))
        down -= 1.1 * u * u * (3 - 2 * u) * float(np.sqrt(max(1 - t**6, 0.)))
        # It also fills +X beside the nail, and slimming -X alone puts the nail off centre.
        left, right = np.array([wl, wr]) * np.sqrt(max(1 - t**2.12, 0.))
    # The motor seat stands proud of the approved line up to y = 6.8. The skin
    # comes off it early and joins the line under the root of the nail.
    ease = 1 - float(np.clip(t / .22, 0., 1.))
    ease = ease * ease * (3 - 2 * ease)
    up += max(P.back - 1.0 - up, 0.) * ease
    # The pad has 1 mm to spare there. Starting it low keeps a kink out, any lower and
    # the ring finger's grip pad gets narrower than 8 mm on -X.
    down -= max(P.pad - .10 + down, 0.) * ease
    z = .5 * (up + down) * float(np.clip(t / .35, 0., 1.))
    soft = float(np.clip(t / .33, 0., 1.))
    soft = soft * soft * (3 - 2 * soft)
    arch = .35 * (1 - soft)
    # Skin held out at the rotor link corner. Higher on the two fingers used most, for
    # .25 mm of knit over it, which the outline from above does not show.
    link = LINK + (.25 if digit in ("index", "middle") else -.95) if t < .01 else 0.
    n_pad = 3.0 - .9 * float(np.clip((t - .35) / .4, 0., 1.)) if digit == "thumb" else 2.1
    return ((float(left), float(right), up - z - arch, z - down - arch,
             (2.9 - .7 * soft, 3.0 - (3.0 - n_pad) * soft, 6. * (1 - soft), arch, arch, link)),
            lean * t**1.5, z)


def _near(s, inner, outer):
    w = float(np.clip((outer - abs(s)) / (outer - inner), 0., 1.))
    return w * w * (3 - 2 * w)


def _back_wire(rig, digit, bone, s):
    """Share of the squared wire corner at a station, fingers only."""
    middle = rig.sk.lengths(digit)[1]
    if digit == "thumb":
        return _near((s if bone == 1 else s + middle) - THUMB_WIRE_AT, 3., 14.) if bone else 0.
    if bone == 0:
        # Not on the ring that joins the palm. The little finger's bone is too short
        # for a high loop.
        return 0. if digit == "little" or s < 18. else _near(s - WIRE_AT.get(digit, 24.), 3., 13.)
    return _near((s if bone == 1 else s + middle) - .56 * middle, 6., 13.)


def _bends(rig, digit, p):
    """How far each hinge of a digit is bent, 0 straight to 1 from 60 degrees."""
    names, pose = rig.sk.JOINTS, rig.sk.pose(p)
    own = [n for n in names if n.startswith(digit)][-2:]
    return (0., *(float(np.sin(np.radians(np.clip(1.5 * pose[n], 0., 90.)))) for n in own))


def _section(rig, digit, bone, s, bend=(0., 0., 0.)):
    """Half width -X, +X, dorsal, palmar and (dorsal, palmar) exponents at one station.

    The drive discs are flat ended, 8.9 deep and reach x = 11.2 at every hinge.
    The shafts between only hold side plates and leads. Both sections are drawn
    around the measured hull, so the solver has little left to push. Over a drive
    a low shoulder clears the square corner of the disc and a crown arches across
    it. The crown rises with the bend, because the square motor frame turns a
    corner outward there, 11.2 from the axle over |x| < 2.3.
    """
    P, L = rig.profile, rig.sk.lengths(digit)
    if bone == 0 and digit == "thumb":
        return 12.8, 13.2, 11.2, 11.4, (2.15, 2.35)
    # 1 over a drive, 0 half way along a bone. The next link starts distal of it.
    j = (_near(s, 6., 16.) if s > 0 else _near(s, 4., 14.)) if bone else 0.
    if bone < 2:
        j = max(j, _near(min(s - L[bone], 0.), 4., 14.))
    if bone == 1:
        j = .88 + .12 * j       # too short to dip, taut knit spans both drives
    run = (0., L[0], L[0] + L[1])[bone] + s
    t = float(np.clip(run / (L[0] + L[1]), 0., 1.)) if digit != "thumb" else 1.
    back, pad = P.back + .75 * (1 - t), P.pad + .55 * (1 - t)
    if digit == "thumb" and bone == 1:          # full where it leaves the thenar
        root = float(np.clip(1 - (s + 4.) / 22., 0., 1.))**1.5
        back, pad = back + 1.3 * root, pad + .8 * root

    def mix(shaft, hinge):
        return shaft + (hinge - shaft) * j

    # Only the disc itself is square and deep. A few mm beside its axle the parts
    # are half as high, so the skin necks in there and turns round.
    h = _near(s, 2., 10.) if bone else 0.
    if bone < 2:
        h = max(h, _near(s - L[bone], 2., 10.))
    knuckle = _near(s, 3., 15.) * bend[bone]
    if bone < 2:
        knuckle = max(knuckle, _near(s - L[bone], 3., 15.) * bend[bone + 1])
    # A straight finger stays one even line, necks show only as it bends.
    curl = bend[bone] if s < 9. else 0.
    if bone < 2 and L[bone] - s < 9.:
        curl = max(curl, bend[bone + 1])
    neck = j * (1 - h) * (bone > 0 or s > L[0] - 12.) * curl * (.35 if digit == "thumb" else 1.)
    crown = CROWN * (j + (h - j) * curl)
    # Between the last two axles a straight finger keeps the line of its knuckles.
    fill = (1 - curl) * (digit != "thumb" and (bone == 1 or (bone == 2 and s < 0.)))
    # The link is a disc around the axle with a straight arm on its far side.
    reach = 0.
    if bone and s < 9.:
        reach = LINK - .11 * s if s >= 0 else 5.4
    if bone < 2 and -9. < s - L[bone] < -1.:
        reach = 5.4

    def deep(shaft, hinge, beside):
        return mix(shaft, hinge) + (beside - hinge) * neck

    inner = s < 0 if bone else True             # no rotor link on this side
    return (mix(P.left - 2. * P.bow, P.left - .05) - .20 * neck,
            mix(P.right - 2.8 * P.bow, P.right - .10) - (-.20 if inner else .05) * neck,
            deep(back + .30, back + .10 - CROWN - SHOULDER * knuckle, back - .25), deep(pad + .35, pad + .15 - CROWN, pad - .40),
            (deep(2.6, 5.5 - 1.2 * knuckle, 2.4), deep(2.8, 5.5, 2.6), 8. * j * (1 - .6 * neck),
             crown + (KNUCKLE + SHOULDER) * knuckle, crown,
             reach,
             WIRE if bone and abs(s) < 1. else 0.,
             # The corners between hold no parts, least of all beside the axle.
             (ROUND * (1 - .5 * fill) + ROUND_BESIDE * (1 - h) * (1 - fill)) * j if bone or s > L[0] - 12. else 0.,
             ROUND_CROWN * knuckle,
             (_near(s, 0., 16.) if bone else _near(s - L[0], 0., 30.)) * (1 - fill) + (1 + min(abs(s) / 8.5, 1.)) * fill,
             (2 if digit == "thumb" else bone > 0, _back_wire(rig, digit, bone, s))))


def _ring(section, roll=0.):
    """Asymmetric soft-ellipse points at even angles, rolled about +Y."""
    left, right, up, down, exp = section
    exp = exp if isinstance(exp, tuple) else (exp, exp)
    n_back, n_pad, flank, crown, sole, link, wire, soft, brow, loom = (*exp, *[0.] * 8)[:10]
    vein = exp[10] if len(exp) > 10 else (0, 0.)
    # Over a drive the points beside +/-X spread to hold its flat, square end.
    a = ANGLE + np.radians(flank) * np.sin(4 * ANGLE) * (np.abs(np.cos(ANGLE)) > .75) + np.radians(roll)
    c, s = np.cos(a), np.sin(a)
    n = np.where(s >= 0, n_back, n_pad)
    # The rotor link on +X ends in a real corner, the wire side is a round can.
    n = np.where((c > 0) & (n > 3.), n + 1.2, n)
    r = (np.abs(c / np.where(c < 0, left, right))**n
         + np.abs(s / np.where(s > 0, up, down))**n)**(-1 / n)
    x, z = r * c, r * s
    arch = 1 - np.abs(x / np.where(x < 0, left, right))**1.7
    z = z + np.where(s >= 0, crown, -sole) * arch
    # Take the free corners off, and the brow beside a bent knuckle's crown.
    d = np.abs(np.sin(2 * ANGLE))
    cut = soft * (np.isclose(d, 1.) + .4 * (np.isclose(d, np.sqrt(.5)) & (np.abs(s) > .8)))
    cut = cut + brow * ((s > .8) & np.isclose(d, np.sqrt(.5)))
    # The link corner is close on +X, and the wire loom low on -X.
    cut = np.where((c > .01) | ((c < -.01) & (s < 0)), HARD_SIDE * cut, cut)
    if loom:
        # Between the axles the loom's edge fades in and out as one line. Past 1 it is
        # held as far out as at the axle.
        k = np.isclose(d, 1.) & (c < 0) & (s < 0)
        more, loom = max(loom - 1., 0.), min(loom, 1.)
        x, z = np.where(k, x + loom * (-10.3 - .90 * more - x), x), np.where(k, z + loom * (-8.9 - .65 * more - z), z)
        cut = np.where(k, 0., cut)
    x, z = x - cut * c, z - cut * s
    if link:
        # One control point sits right on each corner of the link.
        k = np.isclose(np.abs(np.sin(ANGLE)), np.sin(np.pi / 8)) & (np.cos(ANGLE) > 0)
        x, z = np.where(k, np.maximum(x, right), x), np.where(k, np.sign(s) * np.maximum(np.abs(z), link), z)
    if flank:
        # The sides of a drive are flat, a curve through its corners would bow out.
        x = x - np.where(c > 0, FLAT, -FLAT_REAR) * flank / 8. * np.isclose(np.abs(np.cos(ANGLE)), 1.)
    if vein[1]:
        row, share = vein
        # From the back corner down the side. Only ever outward.
        for k, (x_, z_) in zip((0, -1, -2), BACK_WIRE[row]):
            x[k], z[k] = x[k] + share * min(x_ - x[k], 0.), z[k] + share * max(z_ - z[k], 0.)
    if wire:
        # And one outside the bend of the flat loom, low on the -X side.
        k = np.argmin(np.hypot(np.cos(ANGLE) + np.sqrt(.5), np.sin(ANGLE) + np.sqrt(.5)))
        x[k], z[k] = min(x[k], -10.95), min(z[k], -wire)
        z[k + 1] = min(z[k + 1], 1.7 - wire)    # its neighbour up the side follows
    return x, z


def _bend_frame(rig, F, names, L, bone, s, half=8.):
    """Frame at a station, turning gradually through the nearest hinge."""
    base = F[names[bone]]
    nxt = names[bone + 1] if bone + 1 < len(names) else None
    if s < half and names[bone] in rig.rest[1]:
        # Turn from the parent's axes to the child's over +/- half.
        w = np.clip((s + half) / (2 * half), 0, 1)
        w = w * w * (3 - 2 * w)
        R0 = F[rig.rest[1][names[bone]]][:3, :3] @ rig.rest[2][names[bone]]
        return _between(R0, base[:3, :3], w), base[:3, 3], s
    if nxt is not None and L[bone] - s < half:
        return _bend_frame(rig, F, names, L, bone + 1, s - L[bone], half)
    return base[:3, :3], base[:3, 3], s


def _between(A, B, w):
    from scipy.spatial.transform import Rotation as Q
    return A @ Q.from_rotvec(w * Q.from_matrix(A.T @ B).as_rotvec()).as_matrix()


def _finger_targets(rig, layout, p, T, W):
    F = rig.sk.frames(p)
    for d, digit in enumerate(FINGERS):
        names = rig.sk.JOINTS[4*d + 1:4*d + 4]
        L, bend = rig.sk.lengths(digit), _bends(rig, digit, p)
        mcp = rig.rest[0][names[0]][:3, 3]
        for r, (bone, s) in enumerate(stations(rig, digit)):
            x, z = _outline(rig, digit, bone, s, bend)
            ids = layout.rings[digit][r]
            if r == 0:
                # The first ring follows both neighbouring web heights.
                yl, yr = rig.web[d] - mcp[1], rig.web[d + 1] - mcp[1]
                along = np.interp(x, [-11, 11], [yl, yr])
                side = 1 - np.abs(z) / 11.
                along = along - 6.5 * (1 - np.clip(side, 0, 1))**1.5
            else:
                fade = {1: .45, 2: .12}.get(r, 0.) if bone == 0 else 0.
                slope = np.interp(x, [-11, 11], [rig.web[d] - mcp[1], rig.web[d + 1] - mcp[1]])
                along = s + fade * (slope - slope.mean())
            for i, v in enumerate(ids):
                R, o, y = _bend_frame(rig, F, names, L, bone, float(along[i]))
                T[v] = o + R @ (x[i], y, z[i])
            blend = r == 0
            W[ids] = .05 if blend else (.6 if bone == 0 else 2.)
            if bone == 2 and s > SEAT_END + .01:
                W[ids] = TIP_HOLD
            W[ids[[0, -1, -2][:len(BACK_WIRE[bone > 0])]]] += BACK_HOLD * _back_wire(rig, digit, bone, s)
        _cap_targets(rig, layout, digit, F[names[2]], L[2], T, W)


def _outline(rig, digit, bone, s, bend=(0., 0., 0.)):
    """Ring points x, z of one station in its bone frame."""
    if bone == 2 and s > SEAT_END - .01:
        section, x0, z0 = _tip(rig, digit, s)
        x, z = _ring(section)
        return x + x0, z + z0
    return _ring(_section(rig, digit, bone, s, bend))


def _cap_targets(rig, layout, digit, frame, c, T, W):
    """Close the tip on the same surface as its rings, whose sizes fall as the
    square root of the distance left to the apex."""
    g = layout.caps[digit]
    s = stations(rig, digit)[-1][1]
    for a in range(1, 4):
        for b in range(1, 4):
            u, v = (a - 2) / 2, (2 - b) / 2
            rho = 1.1 * max(abs(u), abs(v))
            y = min(c - (c - s) * rho**2, c - 1e-6)
            (left, right, up, down, exp), x0, z0 = _tip(rig, digit, y)
            x = z = 0.
            if rho:
                h, n = np.hypot(u, v), exp[0] if v >= 0 else exp[1]
                w, e = (left if u < 0 else right), (up if v > 0 else down)
                r = (abs(u / h / w)**n + abs(v / h / e)**n)**(-1 / n)
                x, z = r * u / h, r * v / h
            T[g[a, b]] = (frame @ (x + x0, y, z + z0, 1))[:3]
            W[g[a, b]] = TIP_HOLD


def _thumb_targets(rig, layout, p, T, W):
    F = rig.sk.frames(p)
    names = rig.sk.JOINTS[17:20]
    L, bend = rig.sk.lengths("thumb"), _bends(rig, "thumb", p)
    cmc, mcp = F[names[0]], F[names[1]]
    twist = np.radians(-70)
    seat = _rot(1, twist)
    if rig.thumb_contacts is not None:
        # Transport the actual fixed MCP mount before blending the live flexion.
        twist = np.radians(rig.sk.CONFIG["digits"]["thumb"]["roll"])
        seat = rig.rest[2][names[1]]
    for r, (bone, s) in enumerate(stations(rig, "thumb")):
        ids = layout.rings["thumb"][r]
        if bone == 0:
            # Unrolled beam frame. Root rings lean back to face the palm and
            # follow only part of the opposition travel.
            y, z, lean, roll, rx, rz, share, w = rig.thenar[r]
            a = cmc.copy()
            a0 = rig.rest[0][names[0]]
            a[:3, :3] = _between(a0[:3, :3], cmc[:3, :3], share)
            a[:3, 3] = a0[:3, 3] * (1 - share) + cmc[:3, 3] * share
            q = _ring((rx, rx, rz, rz, 2.3), -roll)
            R = a[:3, :3] @ _rot(0, np.radians(lean))
            T[ids] = a[:3, 3] + a[:3, :3] @ (0, y, z) + np.stack([q[0], 0*q[0], q[1]], 1) @ R.T
            W[ids] = w
            continue
        x, z = _outline(rig, "thumb", bone, s, bend)
        if bone == 1 and s < 8:
            a0 = cmc[:3, :3] @ seat
            w = np.clip((s + 9.) / 13., 0, 1)
            R = _between(a0 @ _rot(1, -.18 * twist * (1 - w)), mcp[:3, :3], w)
            o, y = mcp[:3, 3], s
        else:
            R, o, y = _bend_frame(rig, F, names, L, bone, s)
        T[ids] = o + (np.stack([x, np.full(RING, y), z], 1)) @ R.T
        W[ids] = .7 if bone == 1 and s < 8 else TIP_HOLD if bone == 2 and s > SEAT_END + .01 else 1.5
        W[ids[[0, -1, -2]]] += BACK_HOLD * _back_wire(rig, "thumb", bone, s)
    if rig.thumb_panel is not None:
        rig.thumb_panel(rig, layout, p, F, T)
    _cap_targets(rig, layout, "thumb", F[names[2]], L[2], T, W)


def _rot(axis, a):
    c, s = np.cos(a), np.sin(a)
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    R = np.eye(3)
    R[i, i] = R[j, j] = c
    R[i, j], R[j, i] = -s, s
    return R


def _palm_targets(rig, layout, p, T, W):
    base = T[layout.rows[-1]].copy()
    rim = T[layout.hole].copy()
    xb = np.stack([T[layout.dorsal[-1]], T[layout.palmar[-1]]])
    for j in range(ROWS - 1):
        _, wl, wr, up, down, n = rig.palm[j]
        t = ROW_Y[j] / 100.
        near = np.clip((t - .42) / .58, 0, 1)
        near = near * near * (3 - 2 * near)
        # Columns crowd toward the edges and reach round the corner, so the few
        # side points do not have to turn it alone.
        ue = np.sin(np.linspace(-1.15, 1.15, COLS)) / np.sin(1.15)
        for side, h, row, b in ((1, up, layout.dorsal[j], xb[0]), (-1, down, layout.palmar[j], xb[1])):
            corner = .90
            xu = np.where(ue < 0, wl, wr) * ue * corner
            xk = b[:, 0] * (wl / rig.palm[-2, 1])
            x = xu + (xk - xu) * np.clip(t * 1.9 - .1, 0, 1)
            limit = np.where(x < 0, wl, wr) * .97
            z = side * h * (1 - np.minimum(np.abs(x) / limit, .985)**n)**(1 / n)
            # Rows start parallel to the wrist and finish on the web line.
            y = ROW_Y[j] + (b[:, 1] - b[:, 1].max()) * near * 1.
            y = ROW_Y[j] * (1 - near) + near * (b[:, 1] - (100. - ROW_Y[j]) * .95)
            z = z * (1 - near**2) + near**2 * (b[:, 2] + side * (100 - ROW_Y[j]) * .16)
            T[row] = np.stack([x, y, z], 1)
        for ids, a, b, w, sgn in ((layout.ulnar[j], layout.dorsal[j][-1], layout.palmar[j][-1], wr, 1),
                                  (layout.radial[j][::-1], layout.dorsal[j][0], layout.palmar[j][0], wl, -1)):
            for k, v in enumerate(ids):
                f = (k + 1) / 4
                q = T[a] * (1 - f) + T[b] * f
                bulge = 4 * f * (1 - f)
                q[0] = q[0] * (1 - bulge**.7) + sgn * w * bulge**.7
                T[v] = q
    W[np.concatenate(layout.rows[:-1])] = .10
    W[np.concatenate(layout.rows[:4])] = .35
    # The thumb root owns this area, let it fair through the window rim.
    for j in range(HOLE - 1, HOLE + 6):
        W[layout.palmar[j][:7]] = .015
        W[layout.radial[j]] = .025 if j > HOLE + 4 else .015
    W[layout.hole] = rig.thenar[0][-1]
    T[layout.rows[-1]] = base
    T[layout.hole] = rim


def _stub_targets(rig, layout, T, W):
    first = T[layout.rows[0]]
    for k, ring in enumerate(layout.stub):
        if rig.wrist is None:
            T[ring] = first + (0, (rig.hem - 11.) * (.45 + .55 * k), 0)
        else:
            # Keep each point's bearing around the wrist, change only the oval.
            y, wl, wr, up, down, n = rig.wrist[k]
            x, z = first[:, 0], first[:, 2]
            r = (np.abs(x / np.where(x < 0, wl, wr))**n + np.abs(z / np.where(z > 0, up, down))**n)**(-1 / n)
            T[ring] = np.stack([x * r, np.full(len(x), y), z * r], 1)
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


def targets(rig, layout, p):
    T, W = np.zeros((layout.count + 1, 3)), np.zeros(layout.count + 1)
    _finger_targets(rig, layout, p, T, W)
    _thumb_targets(rig, layout, p, T, W)
    _palm_targets(rig, layout, p, T, W)
    _stub_targets(rig, layout, T, W)
    return T[:-1], W[:-1]


# ---------------------------------------------------------------- envelope
def _box(q, lo, hi, r=0.):
    lo, hi = np.asarray(lo, float) + r, np.asarray(hi, float) - r
    d = np.maximum(lo - q, q - hi)
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0) - r


def _post(q, x, y, r, z0, z1):
    d = np.stack([np.hypot(q[:, 0] - x, q[:, 1] - y) - r,
                  np.maximum(z0 - q[:, 2], q[:, 2] - z1)], 1)
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0)


def _capsule(q, a, b, r):
    t = np.clip((q - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
    return np.linalg.norm(q - a - t[:, None] * (b - a), axis=1) - r


def _disc(q, x0, x1, r):
    d = np.stack([np.hypot(q[:, 1], q[:, 2]) - r, np.maximum(x0 - q[:, 0], q[:, 0] - x1)], 1)
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0)


@lru_cache(maxsize=None)
def contact_samples(rig):
    """Load the rigid contact seeds and replace the complete thumb as one set."""
    with np.load(rig.contacts) as source:
        data = {k: source[k] for k in source.files
                if rig.thumb_contacts is None or not k.startswith("thumb_")}
    if rig.thumb_contacts is not None:
        with np.load(rig.thumb_contacts) as thumb:
            data.update({k: thumb[k] for k in thumb.files})
    return data


@lru_cache(maxsize=None)
def _contacts(rig):
    """{link: neutral world points} on the hard parts that come near the knit.

    Between fingers only link corners count, the drive envelope covers the flat
    faces. Wire looms bend with the pose, so theirs are kept as "link@pose".
    """
    out, F = {}, rig.rest[0]
    d = contact_samples(rig)
    for link in d:
        q, digit = d[link].astype(float), link.split("_")[0]
        if digit in FINGERS and "@" not in link:
            x, _, z = ((q - F[link][:3, 3]) @ F[link][:3, :3]).T
            corner = (np.abs(z) > 5.5) & (x > rig.rear - .02) & (x < rig.front + .02)
            keep = np.ones(len(q), bool)
            if digit != "index":
                keep &= (x > -10.5) | corner
            if digit != "little":
                keep &= (x < 10.5) | corner
            q = q[keep]
        out[link] = q
    return out


def sheets(lay, crotch=True):
    """Face masks a link may touch: its own digit plus the palm, or the palm
    with the finger roots. Keeps a bent finger off its neighbour's skin."""
    ring = np.full(lay.count, 0)
    owner = np.full(lay.count, -1)
    for d, digit in enumerate(DIGITS):
        for r, ids in enumerate(lay.rings[digit][1:], 1):
            owner[ids], ring[ids] = d, r
        ids = lay.caps[digit][1:-1, 1:-1].ravel()
        owner[ids], ring[ids] = d, 99
    q = np.asarray(lay.cage.quads)
    o, r = owner[q].max(1), ring[q].max(1)
    use = np.ones(len(q), bool)
    if not crotch:
        for a, b in lay.webs.values():
            use &= ~np.isin(q, np.concatenate([a, b])).all(1)
    return {**{d: ((o == i) | (o < 0)) & use for i, d in enumerate(DIGITS)},
            "palm": ((o < 0) | (r <= 1)) & use}


def solids(rig, p="neutral", web=0):
    """Keep-outs as (joint, T, sdf, lateral)."""
    sk = rig.sk
    D, inv, eye = sk.delta(p), np.linalg.inv, np.eye(4)
    I = sk.CONFIG["interface"]
    half, can = I["motor_length"] / 2, I["motor_diameter"] / 2
    x0, x1, boss = rig.boss
    a = np.radians(I["output_angles"])
    rotor = np.c_[0 * a, np.cos(a), np.sin(a)] * I["output_pcd"] / 2
    flat = rig.seat_flat
    out = []
    for j in sk.JOINTS:
        A, B = inv(sk.drive_frame(j, p)), inv(D[j] @ sk.drive_frame(j))
        out += [
            (j, A, lambda q: _disc(q, -half, half, can), False),
            (j, A, lambda q: _box(q, (rig.rear, -4., -6.1), (-half, 4., 6.1)), True),
            # Local rear tap/loom envelope (slim/electronics.py reaches X=-10.80, Z=±7.85).
            (j, A, lambda q: _box(q, (max(rig.rear, -10.80), -4.5, -7.85), (-half, 4.5, 7.85)), True),
            (j, B, lambda q: _disc(q, x0, x1, boss), True),
            *[(j, B, lambda q, o=o: _disc(q - o, x1 - .6, rig.front, rig.heads[1]), True)
              for o in rotor],
            (j, A, lambda q: _box(q, (-1.75, -flat, -flat), (.75, flat, flat), 2.9), False),
        ]
        if j.endswith("_dip"):
            # Palmar rear wire channel, without widening the finger at z = 0.
            out.append((j, A, lambda q: _box(q, (max(rig.rear, -10.80), -5., -8.95), (-half, 1.5, -5.5)), True))
        if j.endswith(("_mcp", "_pip", "_dip")):
            # Arm of the rotor link, square ended 8.6 past the axle.
            r = .4 if j.endswith("_mcp") else 1.6
            out.append((j, B, lambda q, r=r: _box(q, (x0, -4.5, -6.80), (rig.front, 8.60, 6.80), r), True))
        if j.endswith("_pip"):          # the flat loom turns the joint low on -X
            out.append((j, A, lambda q: _box(q, (max(rig.rear, -10.80), -3., -8.75), (-half, 1.5, -5.5)), True))
    for joint, lo, hi, r in rig.local:
        out.append((joint, inv(sk.frames(p)[joint]), lambda q, v=(lo, hi, r): _box(q, *v), True))
    if rig.web_fill and sk.pose(p)["thumb_opposition"] > 30.:
        y, end, r = *rig.web_fill[:2], rig.web_fill[2][web]
        # The knit bunches only at deep thumb opposition (> 30 deg, e.g. pinches).
        r *= float(np.clip((sk.pose(p)["thumb_opposition"] - 30.) / 30., 0., 1.))
        a, b = (sk.frames(p)["thumb_cmc"] @ (0, y, 0, 1))[:3], np.asarray(end, float)
        out.append(("palm", eye, lambda q: _capsule(q, a, b, r), False))
    for kind, *v in rig.fixed:
        f = (lambda q, v=v: _box(q, *v)) if kind == "box" else (lambda q, v=v: _post(q, *v))
        out.append(("palm", eye, f, False))
    return out


def distance(rig, points, p="neutral", keep=None, web=0):
    """Smallest signed distance and gradient, plus the lateral flag."""
    best = np.full(len(points), 1e9)
    lateral = np.zeros(len(points), bool)
    owner = np.zeros(len(points), int)
    items = [s for s in solids(rig, p, web) if keep is None or keep(s[0])]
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
    return best, grad / np.maximum(n, 1e-9), lateral


def tip_faces(lay, digit):
    """Cage faces past the last hinge of one digit."""
    ids = np.unique(np.concatenate([*lay.rings[digit][-TIP_RINGS - 2:], lay.caps[digit].ravel()]))
    return np.flatnonzero(np.isin(np.asarray(lay.cage.quads), ids).all(1))


@lru_cache(maxsize=1)
def layout(rig) -> Layout:
    return Layout(rig)


def _labels(lay):
    """Digit index per vertex, -1 for palm and webs shared by two digits."""
    lab = np.full(lay.count, -1)
    for d, digit in enumerate(DIGITS):
        for ring in lay.rings[digit][1:]:
            lab[ring] = d
        lab[lay.caps[digit][1:-1, 1:-1].ravel()] = d
    return lab


def thickness(rig, lay):
    """Even knit gauge, finer on the two faces of each finger hinge."""
    t = np.full(lay.count, rig.knit)
    side = np.abs(np.cos(ANGLE)) > .65
    for digit in DIGITS:
        for r, (bone, y) in enumerate(stations(rig, digit)):
            if bone and abs(y) < 9.:
                t[np.array(lay.rings[digit][r])[side]] = rig.side
    return t


@lru_cache(maxsize=8)
def fit(rig, pose_key="neutral", steps=10, web=0) -> Shape:
    p = pose_key if isinstance(pose_key, str) else dict(pose_key)
    rig.sk.pose(p, check_limits=True)
    lay = layout(rig)
    cage = lay.cage
    T, W = targets(rig, lay, p)
    t = thickness(rig, lay)
    S, Su, Sv = cage.sampler(FINE)
    M = cage.limit
    lab = _labels(lay)
    qlab = np.repeat(np.array([max(lab[q]) for q in cage.quads]), FINE**2)
    ts = S @ t
    L = cage.laplacian(T)
    # Keep lateral overshoot over the J1506 drive faces within 24.4 mm by
    # capping outward step along +/-X when a sample already clears the lateral stack.
    stiff = np.full(lay.count, .9)
    hold = np.zeros(lay.count)
    for digit in DIGITS:
        for r, ring in enumerate(lay.rings[digit]):
            stiff[ring] = 4. if (digit == "thumb" and r <= 3) else (.6 if r > 1 else .9)
            hold[ring] = float(r > 2)
        stiff[lay.caps[digit].ravel()] = .05
    stiff[np.concatenate(lay.stub)] = .1
    stiff[lay.hole] = 6.
    G = sp.diags(np.sqrt(stiff)) @ L @ L * 6.
    H0 = M.T @ sp.diags(W) @ M + G.T @ G * .25
    rhs0 = M.T @ (W[:, None] * T)
    # Keep the design's own curvature inside digits, blend only the changes.
    rigid = np.maximum(hold, stiff < .4)
    rhs0 = rhs0 + (G.T * .25) @ (rigid[:, None] * (G @ T))
    C = splu(H0.tocsc()).solve(rhs0)
    hinge = {d: tuple(n for n in DIGITS if n != d and (n == "thumb") == (d == "thumb"))
             for d in DIGITS}
    D, F, face = rig.sk.delta(p), rig.sk.frames(p), np.repeat(np.arange(len(cage.quads)), FINE**2)
    parts = []
    for who, mask in sheets(lay, crotch=False).items():
        for name, q in _contacts(rig).items():
            k, _, only = name.partition("@")
            if k.split("_")[0] == who and len(q) and only in ("", pose_key):
                q = q @ D[k][:3, :3].T + D[k][:3, 3]
                r = (q - F[k][:3, 3]) @ (np.eye(3) - np.outer(F[k][:3, 1], F[k][:3, 1]))
                r = 0 * r if who == "palm" else r / np.linalg.norm(r, axis=1)[:, None]
                parts.append((np.flatnonzero(mask[face]), q, r, CLEAR_THUMB if who == "thumb" else CLEAR_SIDE))
    if rig.loom is not None and isinstance(pose_key, str):
        # Bring the jacket to the web before the settled contact planes are
        # chosen. A fixed turn at the CMC is not a rotating rigid wire.
        masks = sheets(lay, crotch=False)
        for link, centres, radius in rig.loom(pose_key):
            who = link.split("_")[0]
            if not (link.startswith("thumb_") or who == "palm" or f"{link}@{pose_key}" not in _contacts(rig)):
                continue
            owner = np.flatnonzero(masks[who][face])
            r = centres - F[link][:3, 3]
            r -= (r @ F[link][:3, 1])[:, None] * F[link][:3, 1]
            r = np.zeros_like(r) if who == "palm" else r / np.maximum(np.linalg.norm(r, axis=1)[:, None], 1.e-9)
            parts.append((owner, centres, r, radius + (CLEAR_THUMB if who == "thumb" else CLEAR_SIDE)))
    near_hole = np.linalg.norm(cage.limit @ C - (cage.limit @ C)[lay.hole].mean(0), axis=1) < 26.
    web_walls = np.flatnonzero(np.isin(qlab, (-1, 4)) & np.repeat(near_hole[cage.quads].any(1), FINE**2))
    worst, touched = 0., 0
    for it in range(steps + 1):
        P = S @ C
        N = np.cross(Su @ C, Sv @ C)
        N /= np.maximum(np.linalg.norm(N, axis=1)[:, None], 1e-9)
        lift = np.zeros(len(P))
        free = P[:, 1] > rig.hem
        for own in range(-1, 5):
            i = np.flatnonzero((qlab == own) & free)
            # Each wall of the web clears its own side. An opposed thumb folds one
            # over the other, and clearing both would let the walls chase apart.
            near = {-1: lambda j: not j.endswith(("thumb_mcp", "_ip", "_pip", "_dip")),
                    4: lambda j: j == "palm" or j.startswith("thumb")}.get(own)
            d, g, lat = distance(rig, P[i], p, near, web=web)
            miss = ts[i] + np.where(lat, CLEAR_SIDE, rig.clear) - d
            swap, slack = np.zeros(len(i), bool), np.maximum(-miss, 0.)
            if own >= 0 and hinge[DIGITS[own]]:
                # Leave room for the neighbour's own skin as well.
                d2, g2, lat2 = distance(rig, P[i], p, lambda j: j.split("_")[0] in hinge[DIGITS[own]]
                                        and not j.endswith(("spread", "mcp")))
                miss2 = np.where(lat2, CLEAR_SIDE + rig.side + GAP, rig.clear + rig.knit + GAP) - d2
                swap = miss2 > np.maximum(miss, 0)
                miss = np.where(swap, miss2, miss)
                g = np.where(swap[:, None], g2, g)
            # Move the skin along its own normal, so a buried sample cannot
            # leave a part through the far side.
            along = np.einsum("ij,ij->i", g, N[i])
            step = miss / np.maximum(np.abs(along), .75)
            # Only a neighbour may press the skin inward, into room it really has.
            inward = swap & (along < -.3)
            step = np.where(inward, -np.minimum(step, slack), np.minimum(step, 3.))
            if it >= SETTLE and own in (-1, 4):
                # In the floor of the web a part lies beside the sheet, not under
                # it. Pushing on along the normal would only roll up a fold.
                step = step * np.clip((along + .1) / .5, 0., 1.)
            lift[i] = np.where(miss > 0, step, 0.)
        # Facing walls of the thumb web keep apart where no part needs the room.
        i = web_walls[lift[web_walls] == 0]
        d, j = cKDTree(P[web_walls]).query(P[i], k=16, distance_upper_bound=2.5)
        j = web_walls[np.where(np.isfinite(d), j, 0)]
        faces = np.isfinite(d) & (np.einsum("ij,ikj->ik", N[i], N[j]) < -.4)
        room = np.where(faces, np.einsum("ikj,ij->ik", P[j] - P[i][:, None], N[i]), np.inf).min(1)
        lift[i] = -np.clip(.5 * (WEB_GAP - room), 0., 1.)
        move = lift[:, None] * N
        if it == SETTLE:
            # Match hard points to the settled envelope once. Matching again
            # on a moving sheet lets opposite walls of a web chase each other.
            rest_n, floor = N.copy(), np.full(len(P), -np.inf)
            for own, q, r, room in parts:
                d, i = cKDTree(P[own]).query(q)
                i = own[i]
                h = np.einsum("ij,ij->i", q, N[i]) + ts[i] + room
                # A part only pushes skin that faces away from its own bone;
                # palm contacts stay on the palm sheet (qlab < 0) so they do
                # not yank opposed thumb ring 1 across the thumb web.
                is_palm = not r.any()
                faces = (qlab[i] < 0) if is_palm else (np.einsum("ij,ij->i", r, N[i]) > .35)
                ok = faces & (h - np.einsum("ij,ij->i", P[i], N[i]) < 4.) & (d < 5.) & free[i]
                np.maximum.at(floor, i[ok], h[ok])
        if it >= SETTLE:
            need = floor - np.einsum("ij,ij->i", P, rest_n)
            more = need > np.maximum(lift, 0.)
            move[more] = need[more, None] * rest_n[more]
            lift = np.where(more, need, lift)
        hit = np.flatnonzero(lift)
        worst, touched = float(np.abs(lift).max(initial=0.)), len(hit)
        if it == steps:
            break
        A = S[hit]
        w = 6.
        K = (H0 + w * (A.T @ A)).tocsc()
        goal = P[hit] + (1.05 if it < SETTLE else 1.) * move[hit]
        C = splu(K).solve(rhs0 + w * (A.T @ goal))
    shape = Shape(lay, C, t, {"pose": pose_key if isinstance(pose_key, str) else "custom",
                              "envelope_shortfall_mm": worst, "contacts": touched})
    if rig.relief is not None and isinstance(pose_key, str):
        return rig.relief(shape, pose_key, H0)
    return shape
