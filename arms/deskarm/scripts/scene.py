"""Stage exact print meshes for the studio renders and the exploded assembly guide."""

from __future__ import annotations

import json

import numpy as np

from deskarm.geometry import EXAMPLE, PROFILE, ROOT, frames, translate

STUDIO = (
    "profile",
    "matched",
    "roll",
    "claw",
    "front",
    "hero",
    "edge",
    "saddle",
    "base",
    "arm",
    "hand",
    "swap",
    "tip",
    "check",
)


def staged(part, mode):
    """Each return value maps the part's body frame into the studio in mm."""
    body, name = part["body"], part["name"]
    if mode == "front":
        q = EXAMPLE.copy()
        q[4] = np.radians(69)
        return frames(q)[body]
    if mode == "matched":
        q = EXAMPLE.copy()
        q[4] = np.radians(42)
        return frames(q)[body]
    if mode == "profile":
        return frames(PROFILE)[body]
    if mode == "hero":
        return frames(EXAMPLE)[body]
    if mode == "edge":
        if body == "base" or (
            body == "turret" and name in ("04_turntable", "shaft", "disc_head", "J1_horn")
        ):
            return translate()
        return None
    if mode == "saddle":
        if body != "base":
            return None
        if name.startswith(("01_", "02_", "03_", "H", "keeper", "J1", "5264")):
            return None
        if name == "30_bus_lid":
            return translate(x=-75)
        if name == "31_bus_tray":
            return translate(x=-20)
        if name in ("BusLinker_V3", "connector"):
            return translate(x=-44)
        if name == "pod_screw":
            return translate(x=-108)
        if name == "39_upper_liner":
            return translate(z=-5)
        if name.startswith("saddle_bolt") or name.startswith("saddle_washer"):
            return translate(z=10)
        if name.startswith("saddle_nut"):
            return translate(z=-2)
        if name == "40_lower_liner":
            return translate(x=90, z=16)
        if name == "33_pad" or name.startswith("pad_"):
            return translate(x=90, z=9)
        if name == "35_wheel" or name.startswith("jack_"):
            return translate(x=90, z=0)
        if name == "34_riser":
            return translate(x=90, z=-8)
        return translate()
    if mode == "base":
        if body not in ("base", "turret"):
            return None
        if name.startswith(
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
            return None
        h = 0
        if body == "turret":
            h = 30 if name in ("04_turntable", "J1_horn", "shaft", "disc_head") else 87
        elif name in ("02_ring", "keeper_head"):
            h = 59
        elif name in ("03_yaw_strap", "strap_head"):
            h = 11
        return translate(z=h)
    if mode == "arm":
        if body != "upper" or name in ("fork_heads",):
            return None
        side = np.sign(part["pose"][1][3])
        if name == "25_crown":
            return translate(x=28)
        shift = 30 if name.startswith("06_upper_") else 0.0
        return translate(y=shift * side)
    if mode in ("hand", "claw", "roll", "swap", "tip"):
        from deskarm.pivot import swing

        if body not in ("hand", "hook", "wrist"):
            return None
        if body == "wrist" and name.startswith(("08", "J4", "fork")):
            return None
        if body == "wrist" and name == "shaft" and part["pose"][0][3] < 4:
            return None
        j6 = name in ("J6_HX-35H", "back_heads", "5264") and part["pose"][0][3] > 80
        frame = translate()
        if mode == "swap":
            if body == "hook":
                frame = translate(
                    z=52 if name in ("37_hook", "hook_head", "38_round_tip_TPU") else 28
                )
            elif j6:
                frame = translate(z=28)
            elif name.startswith(("36_", "tap_", "grip_", "claw_")):
                frame = translate(z=-19)
            else:
                frame = translate(x=-28, z=-19)
        elif mode == "roll":
            if name in ("11_yoke", "flange_head"):
                return translate(-48)
            if name == "23_collar":
                return translate(-19)
            if name == "12_roll_cup":
                return translate(59)
            if name == "29_band":
                return translate(82)
            if name.startswith(("36_", "tap_", "grip_", "claw_")) or j6 or body == "hook":
                return None
            return translate(10)
        elif body == "hook" and mode != "hand":
            frame = swing(9 if mode == "claw" else 14)
        return frame
    return None


def scene():
    parts = json.loads((ROOT / "sim/parts.json").read_text())
    result = {}
    for mode in STUDIO:
        items = []
        for part in parts:
            mat = staged(part, mode)
            if mat is None:
                continue
            source = part["file"]
            name = part["name"]
            items.append(
                dict(
                    file=source,
                    name=name,
                    body=part["body"],
                    pose=(mat @ part["pose"]).tolist(),
                    color=part["color"],
                )
            )
        result[mode] = items
    for prefix, x, y in [
        ("00a_horn", -33, 8),
        ("00b_back", 12, 12),
        ("00c_gauge", -20, -20),
        ("00d_wire", 26, -20),
        ("00g_tip_fit", 54, 2),
    ]:
        result["check"].append(
            dict(
                file=f"print/stl/{prefix}.stl",
                name=prefix,
                body="test",
                pose=translate(x, y).tolist(),
                color="272a2e",
            )
        )
    from .section import cutaway

    result["section"] = cutaway(parts)
    (ROOT / ".work").mkdir(exist_ok=True)
    (ROOT / ".work/scenes.json").write_text(json.dumps(result))


if __name__ == "__main__":
    scene()
