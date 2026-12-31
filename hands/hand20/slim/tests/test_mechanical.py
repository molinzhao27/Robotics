"""Slim Plate cover contract, printability, nail proportions, and fit tests.

Full watertight interference & pose sweep: gloves/mechanical/check_slim.py.
"""
from __future__ import annotations

import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from handcad.core import place  # noqa: E402
from slim import mechanical, palm  # noqa: E402
from slim.mechanical_shell import NAIL_T, WALL  # noqa: E402
from slim.mechanical_sweep import CLEAR, SEAT_Z  # noqa: E402
from slim.profile import CONFIG, DIGITS, FINGERS, LINKS, Part, drive_frame, joints, lengths  # noqa: E402

BED = 260.0
DRIVE_STACK_W = CONFIG["interface"]["head_limit_x"] - CONFIG["interface"]["rear_keepout_x"][0]  # 22.45 mm


@pytest.fixture(scope="module")
def parts():
    return {p.name: p for p in mechanical.build()}


def _local_box(part: Part, joint: str):
    return place(part.shape, np.linalg.inv(drive_frame(joint))).BoundingBox()


def test_contract(parts):
    assert len(parts) == 31
    for p in parts.values():
        assert isinstance(p, Part), p.name
        assert p.group == "mechanical", p.name
        assert p.link in LINKS, p.name
        assert p.name.startswith("plate_"), p.name
    assert len({p.name for p in parts.values()}) == len(parts)


def test_every_part_is_one_valid_solid(parts):
    for p in parts.values():
        assert p.shape.isValid(), p.name
        assert len(p.shape.Solids()) == 1, p.name
        assert p.shape.Volume() > 15.0, p.name


def test_prints_fit_the_bed_and_wall_minimums(parts):
    assert WALL >= 1.20
    assert NAIL_T >= 1.20
    for p in parts.values():
        if p.process == "print":
            b = p.shape.BoundingBox()
            assert max(b.xlen, b.ylen, b.zlen) < BED, p.name
            if "wall_mm" in p.meta:
                assert p.meta["wall_mm"] >= 1.20, p.name


DRIVE_ZONE = 9.4      # the panel saddles the next drive from this far before its axis
CROWN_BONE = 9.75
SADDLE_WALL = 1.10    # least panel over the seat flat, the highest hard point under it
CROWN_DRIVE = SEAT_Z + CLEAR + SADDLE_WALL + 0.07          # 10.35


def _crown_errors(shape: cq.Shape, joint: str, knee: float, seat_y: float) -> list[str]:
    """Height limits of a dorsal panel in its drive frame. Empty when it is inside them."""
    out = []
    for name, y0, y1, limit in (("bone", -20.0, knee, CROWN_BONE), ("drive", knee, 90.0, CROWN_DRIVE)):
        top = shape.intersect(cq.Solid.makeBox(80.0, y1 - y0, 80.0, (-40.0, y0, -40.0))).BoundingBox().zmax
        if top > limit:
            out.append(f"{joint} {name}: {top:.2f} > {limit:.2f}")
    # A lower crown must not be bought with a thin wall over the motor seat.
    core = shape.intersect(cq.Solid.makeBox(1.0, 1.0, 40.0, (-1.0, seat_y - 0.5, 0.0))).BoundingBox()
    if core.zmax - core.zmin < SADDLE_WALL:
        out.append(f"{joint} saddle wall: {core.zmax - core.zmin:.2f} < {SADDLE_WALL:.2f}")
    return out


def _split(part: Part, joint: str, y: float):
    """Boxes of a cover before and after the station `y`, None where it is empty."""
    shape = place(part.shape, np.linalg.inv(drive_frame(joint)))
    out = []
    for y0, y1 in ((-20.0, y), (y, 90.0)):
        piece = shape.intersect(cq.Solid.makeBox(80.0, y1 - y0, 80.0, (-40.0, y0, -40.0)))
        out.append(piece.BoundingBox() if piece.Volume() > 1e-6 else None)
    return out


def test_phalanx_shells_stay_narrower_than_drive_stack(parts):
    """Phalanx covers must never exceed the 22.45 mm drive stack width."""
    axis = {j.name: float(j.origin[1, 3]) for j in joints()}
    for digit in FINGERS:
        for seg, following in (("mcp", "pip"), ("pip", "dip")):
            joint = f"{digit}_{seg}"
            knee = axis[f"{digit}_{following}"] - DRIVE_ZONE
            b = _local_box(parts[f"plate_{joint}_back"], joint)
            width = b.xmax - b.xmin
            assert width < DRIVE_STACK_W, f"{joint}: width {width:.2f} >= {DRIVE_STACK_W:.2f}"
            local = place(parts[f"plate_{joint}_back"].shape, np.linalg.inv(drive_frame(joint)))
            assert not _crown_errors(local, joint, knee, knee + DRIVE_ZONE)
            bone, _ = _split(parts[f"plate_{joint}_back"], joint, knee)
            if f"plate_{joint}_clamp" in parts:
                bc = _local_box(parts[f"plate_{joint}_clamp"], joint)
                assert bc.xmax - bc.xmin < DRIVE_STACK_W, joint
                pad_bone, pad_drive = _split(parts[f"plate_{joint}_clamp"], joint, knee)
                if pad_bone and not pad_drive:
                    assert bone.zmax - pad_bone.zmin <= 19.3, f"{joint}: depth {bone.zmax - pad_bone.zmin:.2f} > 19.3"
                else:
                    assert b.zmax - bc.zmin <= 20.7, f"{joint}: depth over drive {b.zmax - bc.zmin:.2f} > 20.7"


def test_palm_pads_sit_on_the_first_phalanx_only(parts):
    """The fingertip wraps the last can and folds through that space, so no PIP link carries a pad."""
    for digit in FINGERS:
        assert f"plate_{digit}_pip_clamp" not in parts, digit
        assert f"plate_{digit}_pip_back" in parts, digit
    assert {n for n in parts if n.endswith("_clamp")} == {f"plate_{d}_mcp_clamp" for d in (*FINGERS, "thumb")}


def test_finger_cups_are_cast_soft_pads(parts):
    """One material for mass, contact class and BOM. The thumb cap stays a printed TPU part and no grip pad."""
    from slim.simulation.audit import classify_contact_part
    from slim.simulation.inertia import density

    for digit in FINGERS:
        cup, nail = (parts[f"plate_{digit}_dip_{k}"] for k in ("cup", "nail"))
        assert (cup.process, cup.material) == ("cast", "Cast elastomer, nominal Shore A 40, soft warm white")
        assert "bed" not in cup.meta and "Shore 40A to 60A" in cup.meta["manufacturing_note"]
        assert density({"material": cup.material, "process": cup.process}) == (1.15, False)       # the same as printed TPU had
        assert classify_contact_part(cup.name, cup.material) == "soft_elastomer_pad"
        assert nail.process == "print" and nail.material.startswith("PETG")
    cap = parts["plate_thumb_ip_shell"]
    assert cap.process == "print" and cap.material.startswith("TPU 95A")
    assert classify_contact_part(cap.name, cap.material) == "clearance_hood"


def _tip_faults(v: np.ndarray) -> list[str]:
    """What a fingertip cup, given as points in its drive frame, does wrong around the fixed motor."""
    out, r = [], np.hypot(v[:, 1], v[:, 2])
    if r.min() < 8.5:
        out.append(f"can: {r.min():.2f}")                       # R8 motor can, 0.5 running gap
    seat = r[np.abs(v[:, 0]) < 2.3]
    if seat.min() < 11.6:
        out.append(f"ears: {seat.min():.2f}")                   # seat ears reach R11.2
    wire_side = v[v[:, 0] < -2.3]
    lane = min(np.hypot(wire_side[:, 1] - 6.788, wire_side[:, 2] - z).min() for z in (6.788, -6.788))
    if lane < 1.25:
        out.append(f"driver: {lane:.2f}")                       # 2.5 mm driver to the front ear screws
    return out


def test_longer_tips_wrap_the_can_and_stay_clear(parts):
    for digit in FINGERS:
        joint = f"{digit}_dip"
        inv = np.linalg.inv(drive_frame(joint))
        cup, nail = (place(parts[f"plate_{joint}_{k}"].shape, inv) for k in ("cup", "nail"))
        v = np.array([p.toTuple() for p in cup.tessellate(0.02, 0.12)[0]])
        assert not _tip_faults(v), f"{joint}: {_tip_faults(v)}"
        assert v[:, 1].min() < 7.8, f"{joint}: the cup starts at {v[:, 1].min():.2f} and leaves the neck bare"
        assert len(cup.Solids()) == len(nail.Solids()) == 1 and cup.isValid() and nail.isValid()
        assert 0.03 <= cup.distance(nail) <= 0.10, joint
        # Negative control: half a millimetre toward the motor must be caught.
        assert _tip_faults(v - (0.0, 0.5, 0.0)), joint


def test_crown_limits_reject_a_taller_or_thinner_panel(parts):
    """Negative control: the drive allowance is not a general one."""
    joint, span = "middle_mcp", next(float(j.origin[1, 3]) for j in joints() if j.name == "middle_pip")
    local = place(parts[f"plate_{joint}_back"].shape, np.linalg.inv(drive_frame(joint)))
    knee = span - DRIVE_ZONE
    assert not _crown_errors(local, joint, knee, span)
    raised = _crown_errors(local.translate((0.0, 0.0, 0.25)), joint, knee, span)
    assert any("bone" in e for e in raised) and any("drive" in e for e in raised)
    # The drive height reaching 5 mm back over the bone must fail as well.
    assert any("bone" in e for e in _crown_errors(local.translate((0.0, -5.0, 0.0)), joint, knee, span - 5.0))
    shaved = local.cut(cq.Solid.makeBox(80.0, 90.0, 9.0, (-40.0, -20.0, 10.0)))
    assert any("saddle wall" in e for e in _crown_errors(shaved, joint, knee, span))


def test_natural_wuji_nail_proportions_and_tip_reach(parts):
    """Verify broad natural nails (80-86% fingers, 78-84% thumb) and <= 0.9 mm setback."""
    for digit in FINGERS:
        joint = f"{digit}_dip"
        cup = parts[f"plate_{joint}_cup"]
        nail = parts[f"plate_{joint}_nail"]
        bc = _local_box(cup, joint)
        bn = _local_box(nail, joint)
        tip_len = lengths(digit)[2]
        assert tip_len - 0.35 <= bc.ymax <= tip_len + 0.15, f"{joint}: cup ymax={bc.ymax:.2f} vs {tip_len:.2f}"
        setback = bc.ymax - bn.ymax
        assert 0.30 <= setback <= 0.95, f"{joint}: distal nail setback {setback:.2f} mm out of [0.30, 0.95]"
        ratio = nail.meta["nail_width_ratio"]
        assert 0.80 <= ratio <= 0.86, f"{joint}: nail width ratio {ratio:.3f} out of [0.80, 0.86]"

    # Thumb nail
    tnail = parts["plate_thumb_ip_nail"]
    tshell = parts["plate_thumb_ip_shell"]
    bt_s = _local_box(tshell, "thumb_ip")
    bt_n = _local_box(tnail, "thumb_ip")
    assert 0.78 <= tnail.meta["nail_width_ratio"] <= 0.84
    assert 0.30 <= bt_s.ymax - bt_n.ymax <= 1.00


def test_palm_retention_and_thumb_clearance(parts):
    shield = parts["plate_shield"].shape
    panel = parts["plate_palm"].shape
    grip = parts["plate_palm_grip"].shape
    assert "GUARD_XY" in parts["plate_shield"].meta["fasteners"]
    assert shield.BoundingBox().zmin >= palm.GUARD_Z + palm.GUARD_T - 0.05
    # Palmar panel leaves thumb opposition cylinder clear
    base = drive_frame("thumb_opposition")[:3, 3]
    zone = cq.Solid.makeCylinder(10.5, 16.0, (float(base[0]), float(base[1]), -18.0))
    assert panel.intersect(zone).Volume() < 0.5
    assert len(grip.Solids()) == 1


def test_no_cover_spans_a_joint(parts):
    for digit in FINGERS:
        assert parts[f"plate_{digit}_spread_cap"].link == f"{digit}_spread"
        assert parts[f"plate_{digit}_mcp_back"].link == f"{digit}_mcp"
        assert parts[f"plate_{digit}_pip_back"].link == f"{digit}_pip"
        assert parts[f"plate_{digit}_dip_cup"].link == f"{digit}_dip"
        assert parts[f"plate_{digit}_dip_nail"].link == f"{digit}_dip"
    assert parts["plate_thumb_mcp_back"].link == "thumb_mcp"
    assert parts["plate_thumb_ip_shell"].link == "thumb_ip"
    assert parts["plate_thumb_ip_nail"].link == "thumb_ip"
