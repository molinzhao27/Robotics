"""A Seam on the HAND20 Slim skeleton. One knit skin, solved per pose.

Uses the Slim drive stack, seats and frames from slim.profile, the wrist and
guard numbers of slim-palm v1.0, and contact points sampled on the released
finger, thumb, palm and drive solids. gloves/balanced/fit_check.py measures the
result against those solids.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from handcad import balanced as _cover
from handcad.balanced_rig import DATA
from handcad.balanced_shape import CLEAR_SIDE, Profile, Rig

from . import profile
from .balanced_relief import loom, relieve

POSED_WORLD = True
# Contact pinches and the separate Round OK inspection pose lack room for
# the fitted knit. Keep the pinch exclusion independent of opposition.
OPPOSITION = 27.
NO_DRAPE = _cover.NO_DRAPE | {p for p in profile.POSES
                               if p.startswith("pinch") or profile.pose(p)["thumb_opposition"] > OPPOSITION}
SUPPORTED_POSES = tuple(p for p in profile.POSES if p not in NO_DRAPE)
KNIT, SIDE, CLEAR = .60, .40, .15

# y, -X, +X, dorsal, palmar half sizes, exponent. The two rows round the wrist
# collar are squarer, so its corners do not press into the knit.
PALM = np.array([
    [2.6, 33.8, 34.0, 17.6, 17.8, 3.1],
    [6.8, 34.8, 35.2, 16.9, 17.5, 2.7],
    [13., 36.6, 37.6, 16.0, 17.0, 2.7],
    [22., 38.8, 41.6, 15.2, 16.4, 2.7],
    [32., 40.4, 46.1, 14.7, 16.0, 2.9],
    [42., 42.0, 48.2, 14.4, 15.5, 2.7],
    [52., 43.2, 49.6, 14.0, 15.1, 2.7],
    [63., 43.6, 50.4, 13.8, 14.4, 2.8],
    [74., 43.7, 50.8, 13.1, 13.4, 2.8],
    [86., 43.4, 51.0, 12.0, 12.2, 2.8],
    [100., 43.4, 51.0, 10.9, 11.1, 2.8],
])
# The same columns for the glove cuff, a soft oval flare around the wrist hoop.
WRIST = np.array([
    [-6., 33.7, 33.7, 18.1, 18.2, 3.1],
    [-15., 34.2, 34.2, 19.2, 19.2, 2.7],
    [-24., 34.9, 34.9, 20.2, 20.2, 2.7],
    [-35., 35.9, 35.9, 21.2, 21.2, 2.7],
])
# Blend the wrist into the CMC and distribute the rotation along the web.
# Root sections keep the palm seam fixed. Distal sections track the raised seat.
THENAR = ((-7.5, 6.0, -52, -45, 15.6, 16.2, .40, .06),
          (-2.5, 2.5, -40, -54, 14.0, 14.2, .65, .14),
          ( 1.8, 1.0, -26, -68, 13.2, 13.0, .85, .25),
          ( 6.0, -.5, -15, -81, 13.0, 12.5, .97, .45),
          (10.5,-1.4,  -8, -95, 13.5, 12.3, 1.0, .60))
_I = profile.CONFIG["interface"]
# Finger section reference. The thumb uses the actual yoke and loom witnesses.
REAR, FRONT, SEAT = -10.80, _I["head_limit_x"], _I["seat_flat"]
HOOP, BOARD_X = (60., 29., 9.5), 3.     # slim-palm v1.0, slim-electronics


def _cuff():
    from .palm import cuff_tongue
    return cuff_tongue()


def _fixed():
    """Wrist, board guard, tray floor and the frame corner beside the thumb web."""
    w, d = HOOP[0] / 2, HOOP[1] / 2
    return (("box", (-w, -30., -d), (w, 3.4, d), HOOP[2]),
            ("box", (-w, -30., -15.6), (w, -12., 15.6), 7.),
            ("box", (BOARD_X - 26., 4., 3.), (BOARD_X + 26., 45., 10.2), 1.5),
            ("box", (-31., 3., -10.5), (31., 42., -8.3), 1.),
            ("box", (-40.5, 50., -7.1), (-36., 58.5, .2), .3))       # index root of the frame


def thumb_panel(rig, layout, pose, frames, targets):
    """Knit a gusset over the T18 to T19 turn, before fitting either wall.

    The long turn is stationary in the raised seat plane even as the MCP
    flexes. Use its support in that plane at the two rings spanning the
    seat and taper towards the web and shaft. Keep station heights fixed.
    """
    origin = frames["thumb_mcp"][:3, 3]
    seat = frames["thumb_cmc"][:3, :3] @ rig.rest[2]["thumb_mcp"]
    plane = seat[:, [0, 2]]
    cable, radius = next((x, r) for link, x, r in rig.loom(pose) if link == "thumb_cmc")
    turn = (cable - origin) @ plane
    seam = radius + rig.knit + .60
    for i, fraction in ((4, .25), (5, 1.), (6, 1.), (7, .20)):
        ring = layout.rings["thumb"][i]
        ray = (targets[ring] - origin) @ plane
        reach = np.linalg.norm(ray, axis=1)
        direction = ray / reach[:, None]
        support = (turn @ direction.T).max(0) + seam
        added = fraction * np.maximum(0., support - reach)
        targets[ring] += added[:, None] * (direction @ plane.T)


RIG = Rig(
    name="slim_s0.2", sk=profile, rear=REAR, front=FRONT, relief=relieve, loom=loom,
    thumb_panel=thumb_panel,
    thumb_contacts=Path(__file__).with_name("balanced_thumb.npz"),
    boss=(9.55, FRONT, _I["boss_diameter"] / 2), heads=(FRONT, 1.3), seat_flat=SEAT,
    profile=Profile(left=-REAR + CLEAR_SIDE + SIDE, right=FRONT + CLEAR_SIDE + SIDE,
                    back=SEAT + CLEAR + KNIT, pad=SEAT + CLEAR + KNIT, bow=.30, inset=1.25,
                    power=2.15, pad_power=2.45),
    web=(90.5, 101.3, 100.1, 97.85, 80.), palm=PALM, contacts=DATA / "contacts_slim.npz", fixed=_fixed(),
    part=profile.Part, cuff=_cuff, knit=KNIT, side=SIDE, clear=CLEAR, thenar=THENAR,
    web_fill=(8., (-33., 62., -3.), (6., 5., 7., 4.)), tip_floor=-6.2, hem=-23., wrist=WRIST,
    # Outer ear of the thumb yoke, and the loom where it leaves the thumb root.
    local=(("thumb_cmc", (8.5, 0., -7.1), (11.2, 15.8, 7.1), .3),
           ("thumb_opposition", (-9.3, 14.5, 6.), (-7.6, 19.5, 9.4), .5)),
    # Fingertip shape C. The nail starts further forward, with skin behind it.
    long_tips={"index": (3.5, 12.0, .78), "middle": (3.5, 12.3, .80),
               "ring": (3.75, 12.0, .77), "little": (4.0, 11.8, .69)})


def build(pose="neutral") -> list:
    if isinstance(pose, str) and pose not in SUPPORTED_POSES:
        raise ValueError(f"unsupported pose {pose!r}")
    q = profile.pose(pose)
    if q["thumb_opposition"] > OPPOSITION:
        raise ValueError(f"the knit folds through itself past {OPPOSITION:g} degrees of thumb opposition")
    if not isinstance(pose, str):
        # Expanding an alias to twenty numbers must retain the same guards,
        # wire samples and corrections as the named pose.
        for name in profile.POSES:
            if profile.pose(name) == q:
                return build(name)
        # A custom drape would otherwise skip both posed contacts and relief.
        raise ValueError("no fitted Seam contacts for those custom angles")
    return _cover.cover(RIG, pose)
