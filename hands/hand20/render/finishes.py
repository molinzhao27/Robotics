"""Which finish a released part gets. Text rules only, no Blender.

Slim manifests say material, process and colour, and that decides. The Contour
GLB says neither, so its parts go by name against the list its BOM uses.
"""

import re

if __package__:
    from . import hand20_white
else:  # Blender runs studio.py as a script
    import hand20_white

KEYS = frozenset("""nickel rotor gear bronze bronze_flat aluminium brass gold screw screw_t4 screw_t4_plain
screw_steel rope anodise oxide steel structure flex tap splice board connector rubber pad silicone paint
sintered shell petg petg_nail tpu elastomer urethane warm_white grip nail pivot_dark section knit knit_dots twill""".split())
# Finishes lit by the key. The rest is hardware, which also gets its own reflection cards.
WHITES = frozenset("""knit knit_dots twill silicone sintered petg petg_nail tpu elastomer urethane paint grip nail
pad section warm_white""".split())
NAILS = frozenset(("nail", "petg_nail"))
FABRIC = re.compile(r"knit|fabric|textile|twill|microfib|yarn")


def textile(process, stuff):
    """Cloth on the outside. "Silicone dip on seamless knit liner" shows silicone."""
    outside = re.split(r"\b(?:on|over|lined with|backed by|with)\b", stuff)[0]
    return process == "textile" or process not in ("cast", "print") and bool(FABRIC.search(outside))


# First match wins, and agrees() holds each line against the BOM. Rope is bare 316, gears are
# hardened steel: neither is bronze. The rods are 7075, and every printed part is graphite.
CONTOUR = tuple((re.compile(p), key) for p, key in (
    (r"_contacts$", "gold"),
    (r"_(stator|motor)$|^motor_", "nickel"),
    (r"_rotor$|_bearing$", "rotor"),
    (r"_bush(_[np])?$", "bronze_flat"),
    (r"_(pinion|joint_gear|hub)$|_drum$|_wheel$", "gear"),
    (r"_strand_[DP]$", "rope"),
    (r"_screws?(_\d+)?$|_grub$", "screw_steel"),
    (r"_shim$|_dowel$|_axle$|_pin(_gear|_wire)?$|_stop_|_eyelet_|_lip$|_slider$|_side_plate$", "steel"),
    (r"_cap$|_bridge_|^yoke_|^crank_|^pin_carrier_|^lane_guard$", "steel"),
    (r"_body$|_fork$|^bracket_|^rod_|^board_tray$|^thumb_seat$|^thumb_\w+_(yoke|blade)$", "anodise"),
    (r"_distal_tip$|^thumb_ip_(tip|pad)$", "structure"),
    (r"^palm_(frame|lid)$", "shell"),
    (r"^plug_J\d+$", "connector"),
    (r"^pcb$", "board"),
    (r"^lead_", "tap"),
    (r"^loom_\d+$|^wire_harness_", "flex"),
))


# Words of the BOM material each hardware finish may stand for.
STUFF = dict(anodise=r"7075|alumin", steel=r"steel|17-4", gear=r"hardened|17-4", rotor=r"J01506|MR106|steel|SUS304",
             nickel=r"J01506|SUS304", gold=r"J01506|copper", bronze_flat=r"bronze", rope=r"316",
             screw_steel=r"stainless|SUSXM7", structure=r"PETG|PA12|\bPET\b", shell=r"PETG|PA12",
             connector=r"plug|header|connector",
             board=r"FR-?4", flex=r"wire|loom", tap=r"J01506|tap",
             knit=r"knit|textile|nylon", petg=r"PETG", petg_nail=r"PETG", tpu=r"TPU",
             elastomer=r"elastomer", urethane=r"polyurethane",
             warm_white=r"^(?:" + "|".join(map(re.escape, hand20_white.SUBSTRATES)) + r")$")


def contour(name):
    return next((key for pattern, key in CONTOUR if pattern.search(name)), None)


def agrees(key, material):
    """Whether a finish may stand for this BOM material. Finishes without a rule pass."""
    return key not in STUFF or bool(re.search(STUFF[key], material, re.I))


def recoloured(row, key):
    """A soft or printed part that the CAD colours white and the picture shows in graphite."""
    channels = [int(row["color"][i : i + 2], 16) for i in (1, 3, 5)]
    return key in ("rubber", "structure", "shell") and min(channels) >= 200


def glove(row):
    """Contour glove parts, by the words their names share with the Slim covers."""
    name = row["name"]
    for pattern, key in ((r"nail", "nail"), (r"dot|pad|grip", "grip"), (r"cuff|band|ring_seat", "sintered")):
        if re.search(pattern, name):
            return key
    return "knit"


WHITE = {"balanced": "knit", "organic": "silicone", "mechanical": "petg"}


# Cover finishes that take the colour of their part.
TINTED = frozenset(("knit", "knit_dots", "twill", "silicone", "petg", "petg_nail", "tpu", "elastomer",
                    "grip", "nail"))


def own_colour(row, key):
    """Slim covers, coated structures and the matching cast thumb pad take their CAD colour."""
    if key == "warm_white" or (key == "urethane" and hand20_white.fingertip(row)):
        return row["color"].upper()
    return row["color"].upper() if row["group"] in WHITE and key in TINTED else None


def classify(row):
    """Finish key for a manifest row. A builder may set meta["render"] directly."""
    group, process = row["group"], row["process"]
    if group == "contour":
        return contour(row["name"])
    if group == "glove":
        return glove(row)
    asked = row["meta"].get("render")
    # The structural coating is reserved for the named CAD roles, even on a stray render hint.
    if asked in KEYS and asked != "warm_white":
        return asked
    if hand20_white.coated(row):
        return "warm_white"
    name, stuff = row["name"], row["material"].lower()
    red, green, blue = (int(row["color"][i : i + 2], 16) for i in (1, 3, 5))
    light, chroma = max(red, green, blue), max(red, green, blue) - min(red, green, blue)
    if group == "palm" and process == "print" and light < 110:
        return "shell"
    metal = re.search(r"alumin|7075|6061|steel|sus\d|susxm|stainless|brass|bronze|copper|titan", stuff)
    steel = re.search(r"steel|17-4|sus\d|susxm|stainless", stuff)
    soft = re.search(r"elastomer|tpe|tpu|rubber|silicone|foam|polyurethane", stuff)
    if group == "drive":
        return {"stator": "nickel", "rotor": "rotor", "contacts": "gold"}.get(row["meta"].get("role"))
    if re.search(r"screw|bolt|fastener", name) and light < 90:
        return "screw"
    if red - blue > 45 and light > 120:
        if "brass" in stuff:
            return "brass"
        return "bronze" if row["meta"].get("joint") else "bronze_flat"
    if group in WHITE and light >= 200 and chroma < 30:
        if "nail" in name:
            return "petg_nail" if group == "mechanical" else "nail"
        if textile(process, stuff):
            return "knit" if group == "balanced" else "twill"
        if group == "mechanical":  # Plate says which parts are soft: printed TPU or cast elastomer, the rest matte PETG
            return ("tpu" if "tpu" in stuff else "elastomer") if soft else "petg"
        if process == "print" and not soft:  # the wrist collar under Seam and Pearl is rigid PETG
            return "petg"
        return "grip" if soft and group != "organic" else WHITE[group]
    if 110 < light < 200 and chroma < 20 and (soft or group in WHITE):
        return "pad"
    if soft and light >= 200 and chroma < 30:
        # The Slim thumb pad is cast in its CAD colour, on the bare hand too.
        return "grip" if group in WHITE else "urethane" if "polyurethane" in stuff else "rubber"
    if group == "electronics":
        for word, key in (("fr-4", "board"), ("fr4", "board"), ("connector", "connector"),
                          ("splice", "splice"), ("tap", "tap")):
            if word in stuff:
                return key
    if green - red > 40 and blue - red > 40:
        return "flex"
    if light < 110:
        if soft:
            return "rubber"
        if re.search(r"\bpet\b", stuff):  # board insulators, cut from sheet but not metal
            return "structure"
        if group in WHITE and re.search(r"pivot|cap", name):
            return "pivot_dark"
        return "oxide" if steel else "anodise" if metal or process == "machine" else "structure"
    return "steel" if steel else "aluminium" if metal else None
