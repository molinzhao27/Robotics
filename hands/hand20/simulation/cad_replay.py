"""Replay commands with external contacts on independent CAD part hulls.

The hand's internal contacts still use the same reduced proxies. The free
object and its supports interact exclusively with CAD hulls in this run.
"""
from pathlib import Path
from xml.etree import ElementTree as ET
import json

import numpy as np

from .model import ALL, quat, vec
from .mass import MM


def hulls(manifest):
    path = Path(manifest).resolve()
    parts = json.loads(path.read_text())["parts"]

    def apply(tree):
        cad = ALL + 1
        world = tree.find("worldbody")
        palm = world.find(".//body[@name='palm']")
        bodies = {b.get("name"): b for b in palm.iter("body")}
        for g in world.iter("geom"):
            if g.get("name") in ("object", "table", "stand"):
                g.set("conaffinity", str(1 | cad))
            else:
                g.set("conaffinity", str(int(g.get("conaffinity")) & ~1))
        assets = ET.SubElement(tree, "asset")
        for p in parts:
            if p["process"] == "reference" and p["group"] != "drive":
                continue
            t = np.asarray(p["body_from_stl"])
            name = "cad_" + p["name"]
            ET.SubElement(assets, "mesh", name=name, file=str(path.parent / p["stl"]),
                          scale=vec(np.full(3, MM)))
            ET.SubElement(bodies[p["body"]], "geom", type="mesh", name=name, mesh=name,
                          pos=vec(t[:3, 3] * MM), quat=quat(t[:3, :3]), mass="0",
                          contype=str(cad), conaffinity="1")
    return apply
