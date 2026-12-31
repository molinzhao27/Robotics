"""B Pearl on the Slim hand. Same surface engine, Slim frames and hardware.

``build(pose)`` returns posed world geometry, re-solved for that pose. It
raises on a pose without a verified drape, never a rigidly moved skin.
"""
from __future__ import annotations

from dataclasses import replace
from functools import lru_cache
from types import SimpleNamespace

import numpy as np
from scipy.interpolate import PchipInterpolator

from handcad import organic as pearl
from handcad.organic_hand import box, disc
from handcad.organic_shape import Hand, _dense, _planes, _wrap

from . import profile
from .architecture import stack

POSED_WORLD = True
SUPPORTED_POSES = tuple(
    p for p in ("neutral", "personal", "spread", "open", "hero", "rest") if p in profile.POSES
)
# The bare thumb-to-index contact pose needs its own covered-hand fit.
NO_DRAPE = ("pinch", "pinch_index")
WRIST = 30.                     # the hem may not follow the thumb, its ring is one rigid part
LEADS = -10.90                  # outermost modelled lead at a drive, local X
_HALF = profile.CONFIG["interface"]["motor_length"] / 2


def _drives():
    """Reserved cylinders of slim.architecture.stack, tail and root included."""
    f = stack.I["seat_flat"]
    seat = lambda q: np.maximum(box(q, (stack.SEAT_BACK, -f, -f), (2.25, f, f)),
                                disc(q, stack.SEAT_BACK, 2.25, stack.I["seat_radius"]))
    return [
        (lambda q: disc(q, -_HALF, _HALF, stack.I["motor_diameter"] / 2), False, False),
        # The bent leads are solved on their own, this is the lead exit under them.
        (lambda q: disc(q, LEADS, stack.REAR, 7.), False, True),
        (lambda q: disc(q, stack.ROOT_BACK, stack.FRONT, stack.FLANGE_R), True, True),
        (seat, False, False),
    ]


# Approved Panel A middle-finger medial profile (drive-local mm, +Z dorsal UP).
# Frozen control stations. Other digits scale Y to their own L3 and move the lip.
_MID_L3 = 26.187
_OUTER_U = np.array([0.0, 5.0, 10.5, 14.5, 17.5, 20.6, 22.5, 24.3, 25.4, _MID_L3]) / _MID_L3
_OUTER_ZD = np.array([9.5, 8.6, 8.0, 7.7, 7.5, 7.1, 6.7, 6.1, 5.4, 4.0])
_OUTER_ZP = np.array([-9.7, -9.5, -9.2, -8.2, -6.4, -4.0, -2.0, 0.3, 2.1, 4.0])
_TIP_APEX_Z = {"index": 3.85, "middle": 4.00, "ring": 3.80, "little": 3.50}
# The thumb carries a deeper cast pad, so it has its own fuller pulp under the same raised lip.
_THUMB_L3 = 28.396
_THUMB_U = np.array([0., 7., 10., 12., 16., 20., 22., 24., 26., 27.5, _THUMB_L3]) / _THUMB_L3
_THUMB_ZD = np.array([9.7, 9.45, 8.85, 8.50, 7.95, 7.40, 7.05, 6.50, 5.70, 4.90, 4.05])
_THUMB_ZP = np.array([-10.0, -10.1, -10.0, -9.8, -9.1, -8.1, -7.15, -5.7, -3.4, -0.1, 4.05])
# Option C grows the tip past the hinge zone and moves the knuckle row back by as much.
_PANEL_L3 = {"index": 24.610, "middle": 26.187, "ring": 23.857, "little": 21.455}
_PANEL_MCP = {"index": 92.55, "middle": 94.76, "ring": 90.24, "little": 79.40}
HINGE_ZONE = 8.                 # mm past the last joint that keep their shape
SEAT_SKIN = .62                 # skin and air over the DIP stator plate on the midline
BACK = 9.55, 7.5, 3.77          # back over that plate: height, where it ends, fall to the tip end


# The chosen longer tips also carry a fuller pad: extra depth, and how far back from the end it runs.
PULP = {"index": (.95, 16.), "middle": (.8, 17.), "ring": (1.1, 16.), "little": (1.25, 13.5)}


def _pulp(digit, back):
    """Extra pad depth at a distance back from the end of the finger, mm."""
    deep, run = PULP.get(digit, (0., 1.))
    return deep * np.sin(np.pi * np.clip(back / run, 0., 1.))**1.2


def _panel(digit, s, c):
    """The approved panel's station and length for distance s on a tip of length c."""
    c0 = _PANEL_L3.get(digit, c)
    if c - c0 < .01 or s <= HINGE_ZONE:
        return s, c0
    y = np.linspace(HINGE_ZONE, c0, 200)
    u = (y - HINGE_ZONE) / (c0 - HINGE_ZONE)
    return float(np.interp(s, y + (c - c0) * u * (1.5 - .5 * u), y)), c0


def _back(digit):
    """How far this finger's knuckle moved toward the wrist, mm."""
    return profile.CONFIG["digits"][digit]["mcp"][1] - _PANEL_MCP[digit]


def _line(digit, s, c):
    """Approved dorsal and palmar Z at distance s past the last joint."""
    u = float(np.clip(s / c, 0., 1.))
    if digit == "thumb":
        k, hi, lo = _THUMB_U, _THUMB_ZD, _THUMB_ZP
    else:
        k, lift = _OUTER_U, (_TIP_APEX_Z[digit] - 4.) * _OUTER_U**1.5
        hi, lo = _OUTER_ZD + lift, _OUTER_ZP + lift
    # Interpolate the mean line and the half depth over its own square root end.
    root = np.sqrt(1. - k[:-1])
    half = .5 * (hi - lo)[:-1] / root
    half = np.r_[half, half[-1] * .92]
    mid = float(PchipInterpolator(k, .5 * (hi + lo))(u))
    dz = float(PchipInterpolator(k, half)(u)) * np.sqrt(max(0., 1. - u))
    return mid + dz, mid - dz


def _medial(digit, s, c):
    """The approved line, lifted only where the joint hardware is taller."""
    up, down = _line(digit, s, c)
    # The square stator plate ends at Y=6.8. The skin lies on it, then drops to
    # the approved line and becomes the proximal nail fold.
    r, flat = stack.I["seat_radius"] + SEAT_SKIN, stack.I["seat_flat"] + SEAT_SKIN
    plate = min(flat, np.sqrt(r * r - s * s)) if s < r else -30.
    soft = lambda a, b, w=.22: b + .5 * (a - b + np.hypot(a - b, w))
    top = soft(up, plate)
    if digit != "thumb" and s > 6.8:        # leave the plate on one straight line, no dip behind the nail
        high, start, fall = BACK
        top = soft(top, high - fall * (s - start) / (c - start))
    return top, -soft(-down, plate)


def _corners(ends, tip, s, start, c, rate=1.):
    """Corner exponents easing evenly to the round tip. A sooner change hollows the diagonal outline."""
    u = np.clip((s - start) / (c - start), 0., 1.)
    return [tip + (k - tip) * (1. - u)**rate for k in ends]


def _ease(x):
    x = np.clip(x, 0., 1.)
    return x * x * (3 - 2 * x)


def _oval(s, start, c, p):
    """Superelliptic plan from full width at start to a round end at c."""
    return float((1. - np.clip((s - start) / (c - start), 0., 1.)**p)**(1. / p))


def _section(hand, digit, bone, s):
    """Half width -X, +X, dorsal, palmar, corner exponents, [z centre, x centre].

    The section already clears the drives, so the contact solve has little left
    to do. Shafts are near elliptic. A joint is squarer over its rotor flange and
    slightly crowned, the way a knuckle is. Pads fill between the creases.
    """
    a, b, c = hand.skeleton.lengths(digit)
    near = lambda y, w=10.5: _ease(1.2 - abs(y) / w * 1.2)
    # Ring and little pass each other with no spare room.
    tight_l, tight_r = .16 * (digit == "little"), .30 * (digit == "ring")
    if bone == 0:
        pip, dip, shaft = near(a - s, 18.), 0., s / a      # a long run up, not a bump
    elif bone == 1:
        pip, dip, shaft = near(s), near(b - s), 1. + s / b
    else:
        pip, dip, shaft = 0., near(s), 2.
    j = max(pip, dip) if bone == 0 else 1.
    # One quiet line from the first bend to the nail. Only the long first bone
    # draws in, by less than half a millimetre.
    slim = np.sin(np.pi * np.clip(shaft, 0., 1.))**2
    root = 1 - _ease((s - 10.) / 8.) if bone == 0 else 0.
    left, right = 11.46 - .10 * slim - tight_l, 11.86 - .45 * slim - tight_r
    here = max(near(a - s, 9.) if bone == 0 else near(s, 9.) if bone == 1 else 0.,
               1.6 * near(b - s, 9.) if bone == 1 else 0.)
    n = [3.3 + 1.0 * max(j, root) + 1.2 * here, 3.8 + .4 * max(j, 1 - _ease((shaft - .3) / .5)) + 1.0 * here,
         3.5 + 1.6 * j + 1.2 * here, 3.2 + 2.0 * max(j, root) + 1.2 * here]
    # The two sides that pass each other follow the drive corners exactly.
    face = 4. * (1. if bone < 2 else max(0., 1. - s / 9.))
    for k in {"ring": (0, 3), "little": (1, 2)}.get(digit, ()):
        n[k] += face
    if bone < 2:
        pad = np.sin(np.pi * np.clip(shaft % 1., 0., 1.))**2
        up = 10.95 - .55 * shaft if bone == 0 else 10.45 - .5 * s / b
        down = 10.55 + .35 * pad + (.35 * (1 - shaft) if bone == 0 else -.75 * dip)
        if digit == "thumb":
            # Between the two clocked drives the section needs a round
            # shoulder to clear the rotor and the rear lead.
            turn = 1 - _ease((s + 3.) / 17.)
            up, down = 10.4 - .6 * _ease(s / b) + 2.5 * turn, 10.6 + .2 * pad - .5 * dip + 2.3 * turn
            left, right = left + 1.6 * turn, right + 1.3 * turn
            n = [k - 1.9 * turn for k in n]
        return left, right, up, down, n
    pulp = _pulp(digit, c - s)
    s, c = _panel(digit, s, c)
    zd, zp = _medial(digit, s, c)
    zp -= pulp
    lean = 0.
    if digit == "thumb":        # broad pad, crest on +X where it meets the index
        lean = 1.1 * _ease(s / 12.)
        left = (left + lean) * _oval(s, 7., c, 2.2)
        right = (right + 1.05 * _ease(s / 10.) - lean) * _oval(s, 9., c, 2.2)
        n = _corners((6.4, 5.6, 5.6, 6.6), 2.1, s, 3., c, 1.8)
    else:
        left *= _oval(s, 3., c, 2.0)
        right = (right + .12 * _ease(s / 6.)) * _oval(s, 6.6, c, 1.88)
        inner, outer = 6.6 - 2.4 * _ease(s / 6.), 7.2 - 1.0 * _ease(s / 6.)
        n = _corners((outer, inner, inner, outer), 2.4, s, 4., c)
    zc = .5 * (zd + zp) * _ease(s / 9.)
    return left, right, max(zd - zc, 0.), max(zc - zp, 0.), n, zc, lean


@lru_cache(maxsize=1)
def _parts():
    from . import fingers, thumb
    return [*fingers.build(), *thumb.build()]


@lru_cache(maxsize=1)
def _palm_parts():
    from . import palm
    return palm.build()


@lru_cache(maxsize=1)
def _rigid_samples():
    """Surface samples in neutral world mm. Mesh copies to leave the mechanism untouched."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from . import drives
    rows = []
    for q in (*_palm_parts(), *_parts(), *drives.build()):
        body = q.shape.copy()
        BRepMesh_IncrementalMesh(body.wrapped, .012, False, .16, False)
        v, f = body.tessellate(.012, .16)
        rows.append((q.link, _dense(np.array([a.toTuple() for a in v])[np.array(f)], .8)))
    # The fixed feeds and taps share the palm frame. The long little-finger
    # feed runs behind the heel and the opposition tap reaches the thumb root.
    # Sample the actual swept jackets and clamp envelopes, including the
    # nominally stationary sections outside the drive keep-outs.
    from . import electronics
    for q in electronics.build("neutral"):
        if q.link == "palm":
            v, f = q.shape.copy().tessellate(.045, .2)
            rows.append((q.link, _dense(np.array([a.toTuple() for a in v])[np.array(f)], .65)))
    return tuple(rows)


def _rigid_points(pose):
    T = profile.delta(pose)
    p = np.concatenate([v @ T[key][:3, :3].T + T[key][:3, 3] for key, v in _rigid_samples()])
    return p[p[:, 1] > 3.]       # seat and retaining lip are checked by cuff_release


def _finish(s, pose):
    """Roll the free edge down off the straight nail bed before the final fit.

    The fairing over a DIP plate carries the back straight on past the end
    of the nail. Ease it down to the Option C lip, keeping reach and pulp.
    The thumb has its own crown. Nails use the resulting surface.
    """
    control = s.control.copy()
    frames, angles = profile.frames(pose), profile.pose(pose)
    for digit in PULP:
        frame = frames[f"{digit}_dip"]
        ids = np.unique(np.r_[np.ravel(s.layout.rings[digit][-4:]), s.layout.caps[digit].ravel()])
        q = (control[ids] - frame[:3, 3]) @ frame[:3, :3]
        back = profile.lengths(digit)[2] - q[:, 1]
        drop = .60 * _ease(1. - back / 4.75) * _ease((q[:, 2] - .5) / 3.)
        control[ids] -= drop[:, None] * frame[:3, 2]

        # Flexion raises the fixed stator in the moving tip frame. Carry
        # that slope through the proximal nail fold and ease the last two
        # rows down. Full roll at 22 degrees, in mm along the dorsal axis.
        flex = np.clip(angles[f"{digit}_dip"] / 22., 0., 1.25)
        if flex:
            rows = np.array(s.layout.rings[digit][-4:])
            z = (control[rows] - frame[:3, 3]) @ frame[:3, 2]
            rise = flex * np.array([.66, .49, -.21, -.35])[:, None] * _ease((z - 2.) / 4.)
            control[rows] += rise[:, :, None] * frame[:3, 2]
    return pearl.clear_hardware(replace(s, control=control), _rigid_points(pose))


def _palm():
    from . import palm
    hard = [q.shape for q in _palm_parts() if q.process != "buy" or "cuff" in q.name]
    return [*hard, palm.cuff_tongue()]      # worn by this cover, so not in the palm


def _cuff():
    from . import palm
    w, h, r = palm.WRIST
    t = palm.CUFF_T
    # Bore matches the tongue's inner wall so the ring fuses solidly with no grazing sliver.
    return SimpleNamespace(tongue=palm.cuff_tongue(), bore=(w - 2 * t, h - 2 * t, r - t),
                           screws=palm.CUFF_XY, land=-h / 2, lane=2.6)


# y, -X, +X, dorsal, palmar, exponent. The back dips behind the knuckles and the
# hollow of the palm is real room, the tray under it is flat.
ROW_Y = (-3.0, 3.6, 11., 21., 31.5, 42., 52., 63., 74., 86., 100.)
PALM = np.array([
    [-3.0, 31.0, 31.0, 15.5, 15.6, 4.4, 4.4],
    [3.6, 31.8, 32.7, 14.2, 16.0, 4.2, 4.4],
    [11., 34.6, 36.2, 12.6, 14.6, 3.8, 4.4],
    [21., 39.6, 40.6, 11.9, 12.6, 3.5, 4.4],
    [31.5, 42.2, 45.4, 11.9, 12.0, 3.3, 4.4],
    [42., 42.8, 48.9, 12.2, 12.0, 3.4, 4.4],
    [52., 43.2, 50.3, 12.7, 12.0, 3.6, 4.2],
    [63., 43.9, 51.0, 13.3, 12.0, 3.7, 3.8],
    [74., 43.9, 51.2, 13.4, 12.0, 3.5, 3.4],
    [86., 43.7, 51.4, 12.8, 11.8, 3.2, 3.1],
    [100., 43.4, 50.9, 11.8, 11.2, 2.8, 2.8],
])


_ROOTS = np.array([_back(f) for f in ("index", "middle", "ring", "little")])


def _shift(y):
    """Palm heights follow the knuckle row, the wrist and thumb stay."""
    t = np.clip((np.asarray(y, float) - 52.) / 34., 0., 1.)
    return y + _ROOTS.mean() * t * t * (3 - 2 * t)


def _relief(side, x, y):
    """Soft forms laid over the palm rows, outward mm."""
    bump = lambda cx, cy, wx, wy: np.exp(-((x - cx) / wx)**2 - ((y - cy) / wy)**2)
    if side < 0:                # heel of the hand on the little finger side
        return 5.9 * bump(41., 48., 15., 24.) + 1.2 * bump(34., 82., 14., 14.) - .4 * bump(-4., 44., 16., 22.)
    # Falls toward the little finger like a relaxed hand, one low crown per knuckle.
    knuckles = sum(h * bump(cx, cy, 8., 13.) for cx, cy, h in
                   ((-35., 70. + _ROOTS[0], 1.9), (-8., 77. + _ROOTS[1], .8),
                    (16., 73. + _ROOTS[2], .4), (39., 66. + _ROOTS[3], .2)))
    return knuckles - 2.0 * _ease((x - 20.) / 26.) * _ease((y - 30.) / 40.)


# Smooth anatomical thenar transition: eases gently at the wrist-palm rim (row 0)
# to avoid a sharp thumb elbow while keeping full clearance around the opposed CMC drive.
THENAR = ((-9.0, 2.5, -38, -45, 13.8, 13.8, 18.0, .35, .06, 2.4),
          (-5.2, 1.4, -31, -45, 13.4, 13.2, 16.6, .70, .10, 2.6),
          (-1.5, .4, -23, -48, 13.1, 12.8, 15.0, 1., .12, 2.8),
          (4.0, 0., -11, -53, 13.0, 12.6, 13.6, 1., .12, 3.0),
          (10.5, 0., 0, -57, 13.0, 12.8, 12.8, 1., .12, 3.0))
# Keep the angular indexing of the palm window. Spread the twist through
# the five root rows so the last ring meets the lifted carrier just before
# the MCP blend. Avoid a single large twist at the fold.
def _thenar(rows, seat_roll):
    start = rows[0][3]
    for i, row in enumerate(rows):
        roll = start + (.82 * seat_roll - start) * _ease(i / (len(rows) - 1))
        yield (*row[:3], float(roll), *row[4:])


THENAR = tuple(_thenar(THENAR, profile.CONFIG["digits"]["thumb"]["roll"]))
DRAPE = (4., 4., 4., 4., 4., 2., 1.)
SHAFT = (.4, 1.)
PAD = .95                       # a thicker pad would push the skin off the approved line
ROW_Y = tuple(map(float, _shift(ROW_Y)))
PALM[:, 0] = _shift(PALM[:, 0])
WEB = tuple(np.array((97.0, 106.5, 105.5, 101.0, 88.0))
            + (_ROOTS[0], *(.5 * (_ROOTS[1:] + _ROOTS[:-1])), _ROOTS[3]))
LAP = .6                        # mm, wire slices overlap so no strip is left bare
WIRE_AIR = .22                  # mm around wires, for solver tolerance and dips between samples


@lru_cache(maxsize=8)
def _pose_wires_cached(pose_key):
    """Cached pose-specific 412-part moving loom keep-outs in world coordinates.

    Slices each digit loom/tap solid into short ~12 mm segments anchored to its
    link centerline so the active-set solver always pushes the skin outward over
    the real bent wires without concave convex-hull bloat.
    """
    from . import electronics
    pose = pose_key if isinstance(pose_key, str) else dict(pose_key)
    F = profile.frames(pose)
    eye = np.eye(4)
    out = []
    for q in electronics.build(pose):
        if q.link == "palm":
            continue  # fixed electronics are checked on the finished inner surface
        if not any(t in q.name for t in ("loom", "tap")):
            continue
        T = F.get(q.link)
        if T is None:
            continue
        # Points all over the surface. Mesh corners alone leave the wire bare
        # between slices, by 1.5 mm on a tap.
        v, f = q.shape.tessellate(0.1, 0.35)
        pts = _dense(np.array([a.toTuple() for a in v], float)[np.array(f)], 1.)
        pts = pts[pts[:, 1] > 4.0]
        if len(pts) < 8:
            continue
        invT = np.linalg.inv(T)
        y = pts @ invT[1, :3] + invT[1, 3]
        edges = np.linspace(y.min(), y.max(), max(1, int(np.ceil(np.ptp(y) / 12.))) + 1)
        for a, b in zip(edges[:-1], edges[1:]):
            seg = pts[(y >= a - LAP) & (y <= b + LAP)]
            if len(seg) < 4:
                continue
            ym = 0.5 * (a + b)
            axis_pt = (T @ np.array([[0.0, 0.0], [ym - 1.5, ym + 1.5], [0.0, 0.0], [1.0, 1.0]]))[:3].T
            e, c, r = _wrap(np.vstack([seg, axis_pt]))
            e[:, 3] -= WIRE_AIR
            out.append((q.link, eye, _planes(e, c, r + WIRE_AIR, eye), True))    # lies flat, thin air
    return tuple(out)


def _pose_wires(pose):
    key = pose if isinstance(pose, str) else tuple(sorted(pose.items()))
    return _pose_wires_cached(key)



# A longer tip leaves air between the pad and the printed core. Extra wall on the inside only
# takes up part of it, so the pad pushes back sooner. The outside and the fold stay as they were.
PAD_FILL = {"index": .6, "middle": .6, "ring": .6, "little": .4}


def _fill(digit, y):
    """Extra inside wall under a fingertip pad at distance y past the last joint, mm."""
    if digit not in PAD_FILL:
        return 0.
    c = profile.CONFIG["digits"][digit]["lengths"][2]
    extra = PAD_FILL[digit] * (1 - _ease((y / c - .55) / .27)) + .85 * _pulp(digit, c - y)
    # Keep the full Option C outside. Saturate the extra inner pad smoothly
    # so the wall through the pad still meets the thin-skin specification.
    return .30 * np.tanh(extra / .30) * _ease((y - 9.5) / 4.)


@lru_cache(maxsize=1)
def hand() -> Hand:
    return Hand(profile, LEADS, stack.FRONT, stack.I["seat_flat"], .45, .05, .35, _section,
                (.74, .50, .28, .12), WEB, PALM, THENAR,
                _drives, _parts, _palm, _cuff, _pose_wires, _relief, ROW_Y, -3.05, False, (-7.6, 0., 7.2), .5, DRAPE, SHAFT, .22, 10.,
                PAD, 4, True, WRIST, _fill, {"thumb": .13}, _finish)


def build(pose="neutral") -> list[profile.Part]:
    """Skin and wrist ring, posed world mm. A joint mapping must already pass
    profile.motion_warnings, a silently repaired pose would hide the difference."""
    if not isinstance(pose, str):
        profile.pose(pose, check_limits=True)
        flags = profile.motion_warnings(pose)
        if flags:
            raise ValueError("; ".join(flags))
    return pearl.parts(hand(), pose, SUPPORTED_POSES, profile.Part)
