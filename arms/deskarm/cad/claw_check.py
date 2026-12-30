"""Contact-free bench sweeps of the two-piece direct-drive claw."""

from __future__ import annotations

import json

import numpy as np
from manifold3d import Manifold

from deskarm.geometry import ROOT
from deskarm.pivot import LIMITS, nominal_gap, swing

from .hand import MID_END, POSTS
from .verify import Check, solid


def audit():
    choices = json.loads((ROOT / "sim/parts.json").read_text())
    parts = [
        (p, solid(p["file"]).transform(np.array(p["pose"])[:3]))
        for p in choices
        if p["body"] in ("hand", "claw", "hook", "wrist")
    ]
    cradle = next(obj for p, obj in parts if p["name"] == "36_cradle")
    from .claw import CX, ECC
    from .claw import ROOT as seat

    mover = next(obj for p, obj in parts if p["name"] == "37_hook")
    from .common import BLACK, TPU, Item
    from .talon import coupon, print_cap, tip_pose

    caps = {p["body"]: g for p, g in parts if p["name"] == "38_round_tip_TPU"}
    assert set(caps) == {"hand", "hook"}
    # Reconstruct the original free pocket from the actual print file.
    raw = Item("38_round_tip_TPU", "hook", print_cap(), np.eye(4), TPU, "+Z", None, "claw", "")
    sample = Item("00g_tip_fit", "test", coupon(), np.eye(4), BLACK, "+Z", None, "check", "")
    gauge = solid("print/stl/00g_tip_fit.stl").transform(np.linalg.inv(sample.bed_pose())[:3])
    assert (gauge - cradle).volume() < 0.02
    free = solid("print/stl/38_round_tip_TPU.stl")
    for name, rigid in (("hand", cradle), ("hook", mover)):
        actual = free.transform((tip_pose(name == "hand") @ np.linalg.inv(raw.bed_pose()))[:3])
        contact = (actual ^ rigid).volume()
        assert 9 < contact < 10
        assert abs(free.volume() - caps[name].volume() - contact) < 0.02
        assert (caps[name] ^ rigid).volume() < 0.02
    # In a section through the contact centres, the tip in plan is
    # circular. Confirm the aperture with independent triangulated solids.
    for angle in np.linspace(*LIMITS, 9):
        moving = caps["hook"].transform(swing(angle)[:3]).simplify(0.004)
        observed = moving.min_gap(caps["hand"].simplify(0.004), 55)
        assert abs(observed - nominal_gap(angle)) < 0.015
    print("Both TPU sleeves, free pockets, coupon and nine tip gaps checked.", flush=True)
    for dx, dy in ((-7, 0), (7, 0), (0, -7), (0, 7), (0, 0)):
        r = 2.2 if (dx or dy) else 3.5
        start = seat + 3.51 if (dx or dy) else seat + 0.01
        driver = Manifold.cylinder(70, r, r, 48).translate((CX + dx, ECC + dy, start))
        assert (driver ^ mover).volume() < 0.02
    # Fit the four low button screws before dropping in J6 from above.
    for y, z in POSTS:
        path = (
            Manifold.cylinder(102, 2.9, 2.9, 48)
            .rotate([0, 90, 0])
            .translate([MID_END + 3.501, y, z])
        )
        assert (cradle ^ path).volume() < 0.02
    inside = [g for p, g in parts if p["name"] in ("claw_tie", "36_cradle")]
    case = next(g for p, g in parts if p["name"] == "J6_HX-35H")
    for dz in np.arange(0, 50, 0.5):
        for piece in inside:
            assert (case.translate((0, 0, dz)) ^ piece).volume() < 0.02, dz
    # Use actual meshes and include both hardware and cap.
    proxy = Check.__new__(Check)
    proxy.names = [p["name"] for p, _ in parts]
    proxy.group = np.array(["hook" if p["body"] == "hook" else "hand" for p, _ in parts])
    proxy.shapes = [obj for _, obj in parts]
    proxy.different = proxy.group[:, None] != proxy.group[None, :]
    height = np.eye(4)
    height[2, 3] = 140.0
    positions = np.linspace(*LIMITS, 149)
    for i, value in enumerate(positions):
        hits = proxy.overlaps_at({"hook": height @ swing(value), "hand": height}, static=i == 0)
        if hits:
            raise ValueError(f"{value}: {hits}")
    print(
        f"{len(positions)} hook positions, {len(inside) * 100} motor insertion checks and 9 screw paths. Nominal tip opening {nominal_gap(LIMITS[0]):.2f} to {nominal_gap(LIMITS[1]):.2f} mm."
    )
    return len(positions)


if __name__ == "__main__":
    audit()
