"""Section view of the compact yaw base, made from the actual assembly at zero yaw.

Only the illustration is cut. Section meshes live in scratch space and never
enter the fabrication, physics or exchange files.
"""

from pathlib import Path

import numpy as np
import trimesh

from deskarm.geometry import ROOT

COLORS = {
    "01_deck": "555e69",
    "HM_belt": "444b55",
    "BusLinker_V3": "4f735d",
    "connector": "bdc3c6",
    "30_bus_lid": "a1a8ab",
    "04_turntable": "f19b48",
    "02_ring": "2a9b96",
}
RISE = {"02_ring": 48, "keeper_head": 48, "04_turntable": 23, "disc_head": 23, "30_bus_lid": 28}
SECTION_Y = -0.08


def cutaway(parts, path: Path = ROOT / ".work" / "section"):
    """Slice the printed housing and leave the purchased items recognizable."""
    path.mkdir(exist_ok=True, parents=True)
    half = trimesh.creation.box(bounds=[[-140, SECTION_Y, -4], [110, 90, 170]])
    result = []
    for i, part in enumerate(parts):
        key = part["name"]
        if part["body"] != "base" and not (
            part["body"] == "turret" and key in ("J1_horn", "shaft", "04_turntable", "disc_head")
        ):
            continue
        if key.startswith(
            (
                "30_",
                "31_",
                "32_",
                "33_",
                "34_",
                "35_",
                "saddle_",
                "pod_",
                "39_",
                "40_",
                "pad_",
                "jack_",
                "BusLinker",
                "connector",
            )
        ):
            continue
        obj = trimesh.load_mesh(ROOT / part["file"]).apply_transform(part["pose"])
        rec = dict(part, color=COLORS.get(key, part["color"]), rise=RISE.get(key, 0))
        if key in COLORS or key in ("keeper_head", "disc_head", "03_yaw_strap", "strap_head"):
            if obj.bounds[1, 1] < SECTION_Y:
                continue
            if obj.bounds[0, 1] < SECTION_Y:
                section = obj.intersection(half, engine="manifold")
                if not section.is_volume or section.volume >= obj.volume:
                    raise ValueError(f"Bad section through {key}")
                file = path / f"{key}_{i}.stl"
                section.export(file)
                rec.update(file=file.relative_to(ROOT).as_posix(), pose=np.eye(4).tolist())
        result.append(rec)
    return result
