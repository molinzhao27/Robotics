"""Shot list and the rules that take the assembly apart for the service views.

az, el: camera, degrees. Azimuth 0 faces the back, negative the thumb side.
fit: what the camera frames. Portraits frame the skeleton, so the same pose
gives the same camera for every cover, whatever the cover's own size.
"""

import re

import numpy as np

import finishes
from release import CHAINS, COVERS

SKINS = (*COVERS, "contour_glove")
# "working" is the mechanism with its soft fingertip cups on, no other cover.
BONES = ("mechanism", "working", "contour")
PORTRAIT = (2000, 2500)
WIDE = (2400, 1600)
TALL = (1800, 3000)  # a straight hand with its wrist fills it to about 8 % on every side

FINGERS = ("index", "middle", "ring", "little")


# Close-up fits: a joint name, or (link, point, radius) in mm.
TIP_OF_MIDDLE = ("middle_dip", (0, 23, 0), 4)


def detail_lights(az, face, wide, tall, low):
    """Softboxes placed by picture angle: 0 at the camera, negative left, 180 behind.

    The face sheet stands where the flat link faces (CAD +X) mirror the camera.
    """
    warm, cool, plain = (1, 0.975, 0.945), (0.89, 0.95, 1), (0.97, 0.985, 1)
    rows = (("Key rake", -78, 38, 0.42, (0.16, 0.36), 2.4, warm, None, 0.22, 0),
            ("Rim right", 140, 22, 0.36, (0.05, 0.42), 4.5, cool, "hand", 0.22, 0),
            ("Rim left", -142, 30, 0.38, (0.05, 0.40), 3.4, cool, "hand", 0.22, 0),
            ("Face sheet", 190 - 2 * az, low, 0.55, (wide, tall), 5.0 * face, plain, "hand", 0.5, 0),
            ("Top strip", 0, 80, 0.42, (0.30, 0.10), 1.8, (1, 1, 1), None, 0.22, 0),
            ("Paper glow", -25, 30, 1.0, (0.7, 0.7), 60.0, (1, 1, 1), "paper", 0.5, 1.25))
    keys = ("name", "az", "el", "distance", "size", "watts", "tint", "only", "feather", "back")
    return [dict(zip(keys, row)) for row in rows]


def accents(wrist, thumb, side=1, face=0.0):
    """Lights for what stands low in the picture, linked to the parts they are for.

    Linked to the whole hand they would also be mirrored in the bare steel above.

    Azimuth from the camera, positive right. A broad low card grazes the wrist housing from
    the far side and a strip draws its near edge. `face` is watts for a card that the flat
    front of the housing mirrors, a little past square so it grades. The thumb gets a card for its pivots, a rim
    from behind and a low card for its root, which the palm shades.
    """
    cool, plain = (0.94, 0.97, 1.0), (1.0, 0.99, 0.975)
    keys = ("name", "at", "az", "el", "distance", "size", "watts", "tint", "feather", "only")
    rows = (("Wrist graze", ("palm", (0, 6, 0)), 62 * side, 6, 0.42, (0.22, 0.34), 3.0 * wrist, plain, 0.5, "housing"),
            ("Wrist edge", ("palm", (0, 0, 0)), -112 * side, 10, 0.40, (0.07, 0.34), 3.4 * wrist, cool, 0.3,
             "housing"),
            ("Housing face", ("palm", (0, 14, 0)), None, -9, 0.55, (0.36, 0.42), face, plain, 0.5, "housing"),
            ("Thumb pivots", ("thumb_cmc", (0, 10, 0)), -48 * side, 12, 0.40, (0.26, 0.30), 2.6 * thumb,
             plain, 0.5, "thumb"),
            ("Thumb rim", ("thumb_cmc", (0, 0, 0)), -132 * side, 16, 0.42, (0.08, 0.36), 2.2 * thumb, cool, 0.3,
             "thumb"),
            ("Thumb root", ("thumb_opposition", (0, 0, 0)), 14 * side, -14, 0.44, (0.30, 0.22), 1.1 * thumb, plain, 0.5,
             "thumb"))
    return [one for one in (dict(zip(keys, row)) for row in rows) if one["watts"]]


VIEWS = {
    "portrait": dict(az=-15, el=9, roll=6, lens=125, size=(2000, 2300), fstop=29, fit="hand"),
    "palm": dict(az=-148, el=7, lens=125, size=PORTRAIT, fstop=32, fit="hand", flip=True,
                 turn=-168, roll=-8, light=dict(key=0.85)),
    "side": dict(az=90, el=0, lens=135, size=PORTRAIT, fstop=45, fit="hand", turn=44,
                 light=dict(key=1.25, front=1.25)),
    # True side isolated telephoto of extended index with curled fingers behind.
    "profile": dict(az=-90, el=0, lens=135, size=(2400, 1800), fstop=45, turn=-58, mood="graphite",
                    light=dict(key=1.20, edge=2.0, front=1.5),
                    fit=[("index_mcp", (0, 0, 0), 12), ("index_pip", (0, 0, 0), 11),
                         ("index_dip", (0, 24, 0), 10), ("middle_pip", (0, 0, 0), 11),
                         ("middle_dip", (0, 18, 0), 10), ("ring_pip", (0, 0, 0), 10),
                         ("thumb_ip", (0, 20, 0), 10)],
                    focus_at=("index_dip", (0, 10, 0)), margins=(0.07, 0.08, 0.06)),
    "thumb": dict(az=-86, el=5, lens=125, size=PORTRAIT, fstop=32, fit="hand"),
    "back": dict(az=0, el=4, lens=135, size=PORTRAIT, fstop=32, fit="hand"),
    # Dorsal-oblique five-nail proof across thumb and all four fingers.
    "nails": dict(az=-14, el=22, lens=135, size=WIDE, fstop=45, turn=2,
                  light=dict(key=1.15, edge=1.45, front=1.2),
                  fit=[("thumb_ip", (0, 22, 0), 10), ("index_pip", (0, 0, 0), 9),
                       ("index_dip", (0, 22, 0), 9), ("middle_dip", (0, 24, 0), 9),
                       ("ring_dip", (0, 22, 0), 9), ("little_pip", (0, 0, 0), 8),
                       ("little_dip", (0, 20, 0), 8)],
                  focus_at=("middle_dip", (0, 16, 8)), margins=(0.05, 0.05, 0.03)),
    # Surface close-ups: fingertip pads, then the finger line from the back.
    "pads": dict(az=-158, el=8, lens=135, size=WIDE, fstop=32, flip=True, turn=-172, focus=0.006,
                 fit=("index_dip", "middle_dip", "ring_dip", TIP_OF_MIDDLE), margins=(0.10, 0.05, 0.16)),
    "fingers": dict(az=-40, el=14, lens=135, size=WIDE, fstop=32, focus=0.006, turn=-34, light=dict(key=0.95),
                    fit=("index_dip", "index_pip", "middle_dip", "ring_dip", TIP_OF_MIDDLE),
                    margins=(0.16, 0.06, 0.02)),
    # One fingertip, nail and pad line in the same picture.
    "tip": dict(az=-52, el=16, roll=-24, lens=135, size=WIDE, fstop=40, turn=-30,
                light=dict(key=0.95, front=1.1),
                fit=[("{}_dip", (0, 3, 0), 9), ("{}_dip", (0, 21, 2), 6)], digit="index",
                focus_at=("{}_dip", (-5, 15, 6)), margins=(0.20, 0.15, 0.04), only=SKINS),
    # The posed hand's index fingertip large in the frame, the other digits falling away behind it.
    "closeup": dict(az=-60, el=13, roll=-10, lens=135, size=(2700, 2000), fstop=45, turn=-42, mood="slate",
                    light=dict(key=0.46, edge=1.5, front=0.62, nail=0.85),
                    fit=[("index_dip", (0, 2, 0), 10), ("index_dip", (0, 24, 0), 6), ("middle_dip", (0, 20, 0), 9)],
                    focus_at=("index_dip", (-5, 14, 4)), margins=(0.17, 0.09, 0.05), only=SKINS),
    # The outline itself, square from the thumb side. The key comes over the back of the hand, so the
    # nails are lit and the palm turns away, and rims from behind draw both edges.
    "silhouette": dict(az=-90, el=0, lens=135, size=(1900, 2800), fstop=45, fit="solid", margins=(0.075,) * 3,
                       flip=True, turn=-120, light=dict(key=0.62, edge=3.4, back=4.2, front=0.35, nail=0.5),
                       only=SKINS),
    # One fingertip square from the side: the arc from knuckle over nail to pad.
    "arc": dict(az=-90, el=0, roll=-40, lens=135, size=WIDE, fstop=64, flip=True, turn=-120, digit="index",
                light=dict(key=0.7, edge=2.4, back=2.6, front=0.5, nail=0.5),
                fit=[("{}_dip", (0, 0, 0), 8), ("{}_dip", (0, 22, 0), 5)], focus_at=("{}_dip", (-6, 14, 0)),
                margins=(0.16, 0.20, 0.08), only=SKINS),
    # One nail, seen along its own normal and upright, whatever way the digit points.
    "nail": dict(az=0, el=0, lens=135, size=(2000, 2000), fstop=64, square=True, flip=True, digit="index",
                 light=dict(key=0.62, edge=1.6, back=1.6, front=1.1, nail=0.5),
                 fit=[("{}", (0, 9, 0), 9), ("{}", (0, 22, 0), 6)], focus_at=("{}", (0, 16, 8)),
                 margins=(0.17, 0.12, 0.05), only=SKINS),
    # The fingertip raised and laid over, from a little under the side: nail line above, the long pad below.
    "sweep": dict(az=-98, el=-6, roll=-64, lens=135, size=(2700, 1500), fstop=64, flip=True, turn=-140, digit="index",
                  light=dict(key=0.75, edge=2.6, back=2.6, front=0.9, nail=0.5),
                  fit=[("{}_pip", (0, 4, 0), 10), ("{}_dip", (0, 0, 0), 9), ("{}_dip", (0, 22, 0), 5)],
                  focus_at=("{}_dip", (-6, 10, 0)), margins=(0.06, 0.16, 0.16), only=SKINS),
    # Output side: bronze pivots. Rear side: contacts and flex.
    "pivots": dict(az=52, el=12, lens=135, size=WIDE, fstop=25, turn=74, focus=0.012, light=dict(metal=0.6),
                   fit=("little_mcp", "little_pip", "ring_pip"), margins=(0.02, 0.02, 0.02)),
    "flex": dict(az=-62, el=14, lens=135, size=WIDE, fstop=25, focus=0.012,
                 fit=("index_mcp", "index_pip", "middle_pip"), margins=(0.02, 0.02, 0.02)),
    "cutaway": dict(az=-24, el=8, lens=125, size=PORTRAIT, fstop=32, fit="hand", only=SKINS),
    "service": dict(az=-52, el=16, lens=125, size=PORTRAIT, fstop=45, fit="parts",
                    only=("mechanism", "mechanical"), mood="graphite"),
    "module": dict(az=-34, el=14, lens=125, size=(2000, 2000), fstop=64, fit="parts",
                   only=("mechanism",), mood="graphite"),
    # Close-ups of the bare mechanism, output side, on a charcoal sweep.
    "fan": dict(az=38, el=10, roll=-13, lens=125, size=(3000, 2250), fstop=45, margins=(0.04, 0.06, 0.0),
                fit=[(f"{d}_{j}", (0, 0, 0), 11) for d in FINGERS for j in ("pip", "dip")]
                + [(f"{d}_dip", (0, 20, 0), 6) for d in FINGERS],
                digits=FINGERS, focus_at=("ring_pip", (11, 0, 0)), only=("mechanism",), mood="detail",
                lights=detail_lights(38, face=2.7, wide=0.26, tall=0.95, low=-12)),
    "macro": dict(az=58, el=12, roll=-34, lens=135, size=(3000, 2000), fstop=36, margins=(0.05, 0.04, 0.04),
                  digit="middle", alone=True, fit=[("{}_pip", (0, 0, 0), 13), ("{}_pip", (0, 14, 0), 9)],
                  focus_at=("{}_pip", (11, 0, 0)), only=("mechanism",), mood="detail",
                  lights=detail_lights(58, face=1.3, wide=0.34, tall=0.46, low=2)),
    # Close-up on one finger's MCP/PIP/fingertip wiring route, paired metal and resin.
    "route": dict(az=-52, el=16, roll=-12, lens=135, size=WIDE, fstop=36, turn=-30, mood="graphite",
                  light=dict(key=1.15, edge=1.9, back=1.8, front=1.45, top=1.4),
                  fit=[("{}_mcp", (0, 0, 0), 13), ("{}_pip", (0, 0, 0), 12),
                       ("{}_dip", (0, 18, 0), 11)],
                  digit="index", focus_at=("{}_pip", (-8, 0, 0)), margins=(0.07, 0.07, 0.06)),
    # The signature pose seen into the palm, where all five tips stand clear of each other.
    # Lit from the thumb side only, so the curled fingers turn into shadow.
    "poise": dict(az=-160, el=10, roll=-8, lens=125, size=PORTRAIT, fstop=29, fit="hand", flip=True,
                  turn=-174, light=dict(front=0.6, top=0.8)),
    # The whole design with the wrist in frame, fitted to the parts themselves.
    "whole": dict(az=-15, el=7, roll=3, lens=125, size=(2100, 2800), fstop=36, fit="solid",
                  margins=(0.075,) * 3, accents=accents(0.5, 0.4)),
    "whole_palm": dict(az=-148, el=5, roll=-4, lens=125, size=TALL, fstop=36, fit="solid", flip=True,
                       turn=-168, margins=(0.075,) * 3, light=dict(key=0.85), accents=accents(0.5, 0.5, -1)),
    # Two hands at one scale: a cover beside its bare mechanism, or Slim beside Contour.
    "pair": dict(az=20, el=7, lens=135, size=(2920, 2100), fstop=45, fit="solid", margins=(0.075,) * 3,
                 turn=4, flip=True, light=dict(key=1.1), accents=accents(0.8, 0.8)),
    # Two or more exports of one pose in one light: the covers, or a cover beside its hardware.
    "lineup": dict(az=-18, el=6, lens=135, size=(3600, 1350), fstop=45, fit="hand",
                   light=dict(key=1.15, front=0.75, metal=0.75)),
}
# Bare, the arms sit on the output side. Only from there do they visibly carry
# each next drive and the fingertip, so the mechanism is not shot at the cover angle.
BARE = {"portrait": dict(az=30, el=10, roll=-7, flip=True, turn=14),
        "palm": dict(exposure=0.0),
        "whole": dict(size=TALL, az=30, el=7, roll=-3, flip=True, turn=14, accents=accents(2.1, 2.6)),
        "whole_palm": dict(light={}, accents=accents(0.75, 3.8, -1)),
        "pair": dict(az=27, turn=11, accents=accents(2.8, 2.8, face=1.5)),
        "service": dict(az=44, el=18, flip=True, turn=28, light=dict(key=1.1), accents=accents(2.0, 0, face=3.0)),
        "poise": dict(accents=accents(1.0, 1.8, -1)),
        # The thumb stands between camera and finger here, or burns out of focus behind it.
        "pivots": dict(digits=FINGERS, size=PORTRAIT), "flex": dict(digits=FINGERS, size=PORTRAIT),
        "route": dict(digits=FINGERS, size=PORTRAIT)}
# White covers. The key comes over the back of the hand: from the palm side white nails mirror the
# dark room like chrome, and the palm is lit from its own side.
WHITE = {"nails": dict(turn=48, light=dict(key=0.72, edge=1.45, front=1.2, nail=0.6)),
         "portrait": dict(turn=40, light=dict(key=0.85, nail=0.7)),
         "whole": dict(turn=40, light=dict(key=0.85, nail=0.7)),
         "palm": dict(turn=-190, light=dict(key=1.15, front=1.3)),
         "whole_palm": dict(turn=-190, light=dict(key=1.15, front=1.3)),
         "poise": dict(turn=-200, light=dict(key=1.1, front=1.0, top=0.8)),
         "pads": dict(turn=-188, light=dict(key=0.95, front=1.4)),
         "fingers": dict(flip=True, turn=-78, light=dict(key=0.8, front=1.1, nail=0.5)),
         "tip": dict(flip=True, turn=-90, light=dict(key=0.8, edge=1.6, front=0.8, nail=0.5)),
         "pair": dict(turn=-26, light=dict(key=1.0))}
# A posed hand from the back, where its nails are.
NAIL_SIDE = dict(az=-50, el=10, roll=0, turn=8, flip=False, light=dict(key=0.9))
# Contour stands differently: its drives face the little side and its palm is white.
CONTOUR = {("contour", "side"): dict(light=dict(key=1.1, front=1.1, metal=0.6)),
           ("contour", "portrait"): dict(mood="night", az=24, el=12, roll=-7, flip=True, turn=10),
           # Its yokes and caps are bare steel, and under the full card they turn to flat white.
           ("contour", "whole"): dict(az=24, turn=10, light=dict(metal=0.75), accents=accents(4.0, 3.2, face=2.2)),
           ("contour", "whole_palm"): dict(light=dict(metal=0.55), accents=accents(0.8, 3.6, -1)),
           # Ring and little are curled and the thumb crosses the palm: only from here do five digits read.
           ("contour", "poise"): dict(az=152, el=14, roll=-5, turn=128, flip=False, light={}),
           ("contour_glove", "poise"): dict(az=152, el=14, roll=-5, turn=172, flip=False, light=dict(key=1.05)),
           ("contour_glove", "pair"): {**BARE["pair"], "turn": -12, "light": dict(key=0.95)}}
# Poses that need their own side or light, over all of the above.
POSES = {**{(look, "hero", "whole"): {**NAIL_SIDE, "az": -20, "el": 22, "turn": 12} for look in COVERS},
         ("contour_glove", "graceful", "whole"): NAIL_SIDE,
         ("contour_glove", "rest", "whole"): dict(az=-50, el=10, roll=0, turn=0),
         ("contour_glove", "graceful", "pair"): dict(az=-42, el=9, roll=0, turn=6, flip=False,
                                                     light=dict(key=1.1), accents=accents(2.0, 2.4, face=1.5))}
# Straight hands on slate: a camera and light of their own for the view, over all of the above.
SLATE = {"pair": dict(az=-18, el=11, roll=0, turn=-14, flip=False, size=(3000, 2160), margins=(0.05, 0.055, 0.07),
                      pitch=0.178, light=dict(key=0.56, metal=0.95, front=0.86, edge=1.25, nail=1.45),
                      accents=accents(1.4, 0.35, face=0.8))}
# Relaxed, the nails lie flat under the lamps.
REST_LIGHT = dict(key=0.8, top=0.5, nail=0.35)
DEFAULT = {"mechanism": ("portrait", "palm", "whole", "whole_palm", "side", "profile", "route", "pivots",
                         "flex", "service", "module"),
           "working": ("portrait", "whole", "whole_palm", "side"),
           "balanced": ("portrait", "palm", "whole", "side", "nails", "tip", "pads", "fingers", "cutaway"),
           "organic": ("portrait", "palm", "whole", "side", "nails", "tip", "pads", "fingers", "cutaway"),
           "mechanical": ("portrait", "palm", "whole", "side", "nails", "tip", "fingers", "pivots", "cutaway",
                          "service"),
           "contour": ("portrait", "palm", "whole", "whole_palm", "side", "route"),
           "contour_glove": ("portrait", "palm", "whole", "silhouette", "nails", "tip", "arc", "fingers", "cutaway")}
# The set used when --set is auto. Cutaway reads on the pale sweep; service and module use graphite.
STUDIO_VIEWS = ("cutaway",)
# Setup scenes worth keeping. The rest differ only in camera, at up to 170 MB each.
ROWS = ("lineup", "pair")  # several hands in one picture
NATIVE_VIEWS = ("portrait", "poise", "tip", "nails", "profile", "route", "fan", "macro", "module", "lineup",
                "whole", "pair")

# Graphite and nickel need more edge and front reflection than white covers do.
BARE_LIGHT = dict(studio=dict(key=1.15, edge=2.4, back=2.6, front=2.2, top=1.7),
                  graphite=dict(key=1.45, edge=2.6, back=2.8, front=2.4, top=2.1, metal=0.8),
                  slate=dict(key=1.45, edge=2.6, back=2.8, front=2.4, top=2.1, metal=0.8),
                  night=dict(key=1.2, edge=1.8, back=1.8, front=1.2, top=1.6))
# White cups among bare metal: under the full bare light they burn out flat. The metal keeps its own cards.
CUPS_LIGHT = dict(key=0.85, front=1.1, top=1.2)
# Watts for the reflection-only card over the nails.
NAIL_CARD = 5.5
# And for the narrow one that draws the far rim of a satin PETG nail.
NAIL_RIM = 2.2

# Assembly stations along a drive axis, rear to front.
STATIONS = ((r"^loom_|^tap_", -3.4), (r"ear_screw|seat_screw", -2.0), (r"_seat$", -1.0),
            (r"^drive_", 0.0), (r"rotor_adapter", 1.0), (r"rotor_screw", 3.0), (r"_arm$|_root$", 2.0))
# Slim: cheeks come off to the side, tips off the end, their screws out of the back.
DETAILS = ((r"_cheek_screw", (-0.036, 0, 0)), (r"_cheek$", (-0.014, 0, 0)),
           (r"_tip_screw", (0, 0.012, 0.018)), (r"_tip$", (0, 0.012, 0)))


POSED = ("hero", "graceful")


def default(look, pose):
    """The posed exports exist for one picture. The straight hand carries the full list."""
    return ("poise", "whole") if pose in POSED else DEFAULT[look]


def of(name, look, pose="neutral"):
    spec = {**VIEWS[name], **(BARE if look in BONES else WHITE).get(name, {}),
            **CONTOUR.get((look, name), {})}
    if name in ("whole", "whole_palm", "pair") and pose in POSED:  # from the side the pose was made for
        signature = of("poise", look)
        spec.update({k: signature[k] for k in ("az", "el", "roll", "turn", "flip", "light")})
        spec["accents"] = accents(2.6, 3.4, -1, face=2.2) if look in BONES else accents(0.5, 0.5, -1)
    spec.update(POSES.get((look, pose, name), {}))
    if look == "organic":  # Pearl ends at the wrist collar, so the graphite housing below it is in view
        spec["accents"] = [{**a, "watts": 3.2 * a["watts"]} if a["only"] == "housing" else a
                           for a in spec.get("accents", ())]
    if look == "working":
        spec["light"] = {**spec.get("light", {}), **CUPS_LIGHT}
    if look == "contour_glove" and pose == "rest":
        light = spec.get("light", {})
        spec["light"] = {**light, **{k: v * light.get(k, 1) for k, v in REST_LIGHT.items()}}
    return spec


def on(mood, name, spec, pose="neutral"):
    """The view on this set. Posed hands keep the camera of their pose."""
    return {**spec, **SLATE.get(name, {})} if mood == "slate" and pose == "neutral" else spec


def helped(row, key):
    """Which low accent lights a part: the dark wrist housing, the dark parts of the thumb, or none.

    White never gets one. It is bright enough beside dark metal, and flat nails would burn out."""
    if key == "shell":
        return "housing"
    return "thumb" if owner(row) == "thumb" and key not in finishes.WHITES else None


def nails(export, rows):
    """{digit: (centre, dorsal direction)} for the nails among these parts, CAD world metres."""
    out = {}
    for row in rows:
        digit = next((d for d in CHAINS if d in row["name"].split("_")), None)
        if "nail" in row["name"] and digit:
            tip = CHAINS[digit][-1]
            out[digit] = export.point(tip, (0, 17, 8)), export.frame(tip)[:3, 2]
    return out


def owner(row):
    return row["meta"].get("digit") or str(row["meta"].get("joint") or row["link"]).split("_")[0]


def shown(row, view, digit):
    """Close-ups leave whole digits out. Nothing else is ever hidden here."""
    whose = owner(row)
    if view.get("alone"):
        return whose == digit
    return whose not in ("thumb", *FINGERS) or whose in view.get("digits", ("thumb", *FINGERS))


def _unit(v):
    return v / np.linalg.norm(v)


def _station(name):
    return next((s for pattern, s in STATIONS if re.search(pattern, name)), None)


def _detail(name):
    """Slim parts screwed onto a link come off square to their seat, link frame, metres."""
    return next((np.array(v) for pattern, v in DETAILS if re.search(pattern, name)), np.zeros(3))


def _axis(export, joint):
    kind = joint.rsplit("_", 1)[1]
    axis = {"spread": (0, 0, 1), "opposition": (0, 0, -1)}.get(kind, (1, 0, 0))
    return export.frame(joint)[:3, :3] @ axis


def module_offsets(export, digit="index", step=0.0135, gap=0.007):
    """One finger along its true assembly axes, CAD world metres, None to hide."""
    joints = [f"{digit}_{j}" for j in ("spread", "mcp", "pip", "dip")]
    base, chain = {"palm": np.zeros(3)}, np.zeros(3)
    parent = "palm"
    for j in joints:
        distal = export.frame(j)[:3, 1]
        # The spread stage turns the assembly direction, so give it more room.
        chain = chain + 2 * step * _axis(export, j) + (gap if parent != "palm" else 0.026) * distal
        base[j], parent = chain, j
    out = {}
    for row in export.manifest["parts"]:
        name, link, joint = row["name"], row["link"], row["meta"].get("joint")
        out[name] = None
        if joint not in joints and link not in joints:
            continue
        if link == "palm" and row["group"] == "palm" and _station(name) is None:
            continue
        s = _station(name)
        if s is None or joint not in joints:
            out[name] = base[link] + export.frame(link)[:3, :3] @ _detail(name)
            continue
        before = ("palm", *joints)[joints.index(joint)]
        out[name] = base[before] + s * step * _axis(export, joint)
    return out


def service_offsets(export):
    """Lid and board lifted off the palm; hard shells lifted off their bones."""
    up = np.array([0, 0, 1.0])
    out = {}
    for row in export.manifest["parts"]:
        name, group = row["name"], row["group"]
        shift = np.zeros(3)
        if "insert" in name and "screw" not in name:
            pass  # heat-set inserts stay in the frame
        elif row["link"] == "palm" and "screw" in name and re.search(r"lid|guard", name):
            shift = 0.082 * up
        elif row["link"] == "palm" and re.search(r"lid|guard", name):
            shift = 0.060 * up
        elif re.search(r"board.*screw|pcb.*screw", name):
            shift = 0.044 * up
        elif group == "electronics" and re.search(r"interposer|pcb|board", name):
            shift = 0.030 * up
        elif group in COVERS:
            link = export.frame(row["link"])
            centre = np.mean(row["bounds_mm"], 0) * 1e-3
            away = centre - link[:3, 3]
            bone = np.array([0, 1.0, 0]) if row["link"] == "palm" else link[:3, 1]
            away = away - bone * (away @ bone)
            size = np.linalg.norm(away)
            shift = 0.030 * (_unit(away) if size > 0.002 else up)
        out[name] = shift
    return out


def cut_plane(export):
    """Web between middle and ring, so no covered finger is split lengthwise."""
    a, b = export.point("middle_mcp"), export.point("ring_mcp")
    return (a + b) / 2, np.array([-1.0, 0, 0])
