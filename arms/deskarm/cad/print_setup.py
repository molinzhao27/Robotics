"""Object-specific Kobra X settings. Never change the model vertices or the part list."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from xml.dom import minidom
from zipfile import ZipFile

# Each of these screw heads faces the bed. Let the nozzle lay straight lines
# on opposite sides of the bore before it starts tracing the small circular hole.
# Angles are in the plate frame. Both handed meshes need their own test.
# A shared 90-degree rule intrudes on a left-side M2 path in the Kobra slice.
BRIDGES = {
    "06_upper_L": 135,
    "06_upper_R": 90,
    "07_forearm_L": 45,
    "07_forearm_R": 90,
    "08_wrist": 30,
    "37_hook": 45,
}
NO_SUPPORT = {"11_yoke", "12_roll_cup", "29_band"}
CUSTOM = {"03_black_joints", "06_white_channels", "04_black_claw", "04_claw_only"}


def _settings(data, expected, overrides=None):
    tree = ET.fromstring(data)
    objects = tree.findall("object")
    # The slicer gives duplicate instances a new object ID but reuses the
    # original part ID. Only the first instance carries a name.
    names = {}
    for obj in objects:
        label = obj.find("./metadata[@key='name']")
        if label is not None:
            names[obj.find("part").get("id")] = label.get("value")
    seen = []
    for obj in objects:
        label = names[obj.find("part").get("id")]
        seen.append(label)
        options = {}
        if label in NO_SUPPORT:
            # No support columns inside blind tapping holes or case reliefs.
            options["enable_support"] = "0"
        if label in BRIDGES:
            options["counterbore_hole_bridging"] = "partiallybridge"
            options["bridge_angle"] = str(BRIDGES[label])
        options.update((overrides or {}).get(label, {}))
        for key, value in options.items():
            for old in obj.findall(f"./metadata[@key='{key}']"):
                obj.remove(old)
            obj.insert(0, ET.Element("metadata", key=key, value=value))
    if sorted(seen) != sorted(expected):
        raise ValueError(f"Slicer objects {seen} do not match the plate {expected}")
    return ET.tostring(tree, encoding="utf-8", xml_declaration=True)


def _hook(data):
    """Block support only on the four coplanar M2 counterbore roofs at 2.05 mm.

    Keep the XML namespace declarations, UUIDs and other slicer attributes.
    A missing or changed roof must stop the export, not paint the whole finger.
    """
    with minidom.parseString(data) as doc:
        vertices = [
            tuple(float(v.getAttribute(k)) for k in "xyz")
            for v in doc.getElementsByTagName("vertex")
        ]
        level = min(v[2] for v in vertices) + 2.05
        area = 0.0
        for face in doc.getElementsByTagName("triangle"):
            a, b, c = [vertices[int(face.getAttribute(k))] for k in ("v1", "v2", "v3")]
            if any(abs(v[2] - level) > 0.002 for v in (a, b, c)):
                continue
            det = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
            if det >= 0:
                continue
            area -= det / 2
            face.setAttribute("paint_supports", "8")  # Anycubic blocker on one whole triangle
        target = 4 * math.pi * (2.6**2 - (2.45 / 2) ** 2)
        if abs(area - target) > 0.15:
            raise ValueError(f"Expected four hook roof annuli, found {area:.2f} mm²")
        return doc.toxml(encoding="utf-8")


def customize(path, plate, items, *, overrides=None):
    if plate not in CUSTOM and overrides is None:
        return
    changed = path.with_suffix(".staged.3mf")
    names = [name for name, _, _ in items]
    hook = settings = 0
    with ZipFile(path) as src, ZipFile(changed, "w") as dest:
        for entry in src.infolist():
            data = src.read(entry)
            if entry.filename == "Metadata/model_settings.config":
                data = _settings(data, names, overrides)
                settings += 1
            elif entry.filename.startswith("3D/Objects/37_hook_"):
                data = _hook(data)
                hook += 1
            dest.writestr(entry, data)
    if hook != names.count("37_hook") or settings != 1:
        raise ValueError(f"Unexpected configured 3MF structure for {plate}")
    changed.replace(path)
