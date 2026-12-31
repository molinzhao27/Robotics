"""The Slim fingertip finish, shared by the studio and the staged rig.

Blender runs the scripts by filename. Resolve the CAD role map relative to this
source tree, independent of the launch directory and the user's Python path.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
try:
    from white_finish.role_map import EXISTING_FINGERTIP_WHITE, STRUCTURAL_WARM_WHITE
finally:
    sys.path.pop(0)


COLOUR = "#E6E5E0"
SUBSTRATES = {"PETG": "print", "7075-T6 aluminium": "machine", "17-4PH H900 stainless steel": "machine"}


def structural(name, group, material, process):
    """Exact CAD ownership plus substrate. A white PCB, screw or insulator never qualifies."""
    if name not in STRUCTURAL_WARM_WHITE or SUBSTRATES.get(material) != process or not process:
        return False
    owner = name.split("_", 1)[0]
    return group == (owner if owner in ("palm", "thumb") else "finger")


def contact(name, group, material, process):
    if name not in EXISTING_FINGERTIP_WHITE or process != "cast":
        return False
    if name == "thumb_ip_pad":
        return group == "thumb" and material.lower().startswith("polyurethane elastomer")
    return group == "mechanical" and material.lower().startswith("cast elastomer")


def coated(row):
    """Keep uncoated or older graphite exports on their original shaders."""
    return (structural(row["name"], row["group"], row["material"], row["process"])
            and row["color"].upper() == COLOUR
            and str(row["meta"].get("finish", "")).startswith("Warm white."))


def fingertip(row):
    return (contact(row["name"], row["group"], row["material"], row["process"])
            and row["color"].upper() == COLOUR)
