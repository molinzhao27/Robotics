"""HAND20 Slim DF57H cold-fit threading & lever-unmating coupon kit.

Builds a compact, 1:1 printable physical rehearsal of the two tightest Slim
wiring passages identified in assembly review c213b19:
  1. D5 little-finger palm drop + J10 board edge + dorsal palm_guard slice
  2. D6 wrist duct neck (Y = -25..1) + cable saddle + tie slot

Every structural passage is a genuine boolean intersection of the canonical
Slim palm_frame, palm_guard, and wrist_interposer solids -- no duct, drop,
or rib profile is enlarged or invented.

Usage (from hands/hand20, single-threaded):
    python qualification/loom_fit/coupon.py --out <staging_dir>
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402
from slim import electronics, palm  # noqa: E402
from slim.wiring import feeds  # noqa: E402

# Official Hirose DF57H-4S-1.2C maximum loose-plug envelope (EDC3-343901-00):
# width across 4 pins (5.9 +/- 0.15), length along wire axis (4.6 +/- 0.20),
# height (1.2 +/- 0.15).
DF57H_MAX = (6.05, 4.80, 1.35)
# 4 x 28 AWG (OD <= 0.63 mm) at 1.20 mm pitch, 3.00 mm straight exit before bend.
WIRE_OD = 0.63
WIRE_PITCH = 1.20
WIRE_EXIT = (4.23, 3.00, WIRE_OD)
# Board connector reservation keepout (slots.RESERVATION width x height) used as
# an unmistakable physical NO-GO oversize negative-test plug.
NOGO_DIMS = (7.40, 4.80, 3.00)

# Genuine boolean crop boxes in Slim hand world coordinates (mm):
# +X little finger, +Y fingertips, +Z dorsal.
# Little drop crop starts at Z = -10.5 (the genuine flat palm floor plane) so
# the coupon sits flat on the build plate without altering the drop walls.
LITTLE_CROP = (16.0, 42.0, 15.0, 52.0, -10.5, 10.0)
WRIST_CROP = (-12.0, 16.0, -25.0, 6.0, -10.5, 12.0)
GUARD_CROP = (14.0, 36.0, 15.0, 50.0, 7.0, 12.0)
BOARD_CROP = (14.0, 26.0, 15.0, 39.0, 2.0, 5.0)

# Kobra X 0.4 mm nozzle PETG plate parameters (from config/printer.json).
BED_MM = 260.0
PLATE_GAP_MM = 10.0   # >= 8.0 mm proven_cli_part_gap_mm in config/printer.json
PETG_DENSITY_G_CM3 = 1.23


@dataclass(frozen=True)
class PartSpec:
    name: str
    shape: cq.Shape           # Slim hand world frame (or local frame for dummies)
    print_rot: tuple[float, float, float]   # Euler XYZ degrees to orient flat on Z=0
    role: str
    category: str             # 'coupon_gauge', 'board_datum', 'plug_dummy', 'negative_control'
    notes: str = ""


def _box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> cq.Shape:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def _one(shape: cq.Shape, label: str) -> cq.Shape:
    cleaned = shape.clean()
    solids = cleaned.Solids()
    if len(solids) != 1:
        raise RuntimeError(f"{label}: expected 1 solid, got {len(solids)}")
    if not solids[0].isValid():
        raise RuntimeError(f"{label}: invalid B-Rep solid")
    return solids[0]


def _slim_sources() -> dict[str, cq.Shape]:
    p_parts = {p.name: p.shape for p in palm.build()}
    e_parts = {p.name: p.shape for p in electronics._board()}
    return {
        "palm_frame": p_parts["palm_frame"],
        "palm_guard": p_parts["palm_guard"],
        "palm_little_spread_seat": p_parts["palm_little_spread_seat"],
        "wrist_interposer": e_parts["wrist_interposer"],
        "interposer_j10": e_parts["interposer_j10"],
        "board_insulator_3": p_parts["palm_board_insulator_3"],
        "board_insulator_4": p_parts["palm_board_insulator_4"],
    }


def build_little_drop_base(src: dict[str, cq.Shape]) -> cq.Shape:
    """Raw genuine intersection of Slim palm_frame at the little drop + ulnar board/guard towers."""
    return _one(src["palm_frame"].intersect(_box(*LITTLE_CROP)), "little_drop_base")


def build_little_drop_support_webs(base: cq.Shape) -> list[cq.Shape]:
    """Non-testing exterior 45-deg corbels & shadow pedestals for support-free printing.

    Eliminates three mid-air cantilevers reported by the Kobra X slicer on -Z print:
      1. z=1.32 (4.27 mm): _little_tie underside at Z=-9.4 -> flush pedestal strictly
         inside _little_tie's XY shadow down to Z=-10.5 (distal of drop, Y>=43.5).
      2. z=2.92 (3.42 mm): cropped ring-beam exterior corner (X 16..21.5, Y 47..52,
         Z=-7.75) -> flush pedestal strictly inside its XY shadow down to Z=-10.5.
      3. z=7.72 (2.36 mm): flat undersides of the two board-tower cones (R=4.2 at
         Z=-3.0 overhanging the 3.6 mm ulnar rib) -> 45-deg conical corbels (R=1.6 at
         Z=-5.6 to R=4.2 at Z=-3.0).

    None of these touch any wire-test passage, board/guard datum, or working contact face.
    """
    corbels = [
        cq.Solid.makeCone(1.6, 4.2, 2.6, (x, y, -5.6))
        for x, y in (palm.BOARD_XY[2], palm.BOARD_XY[3])
    ]
    tie_y0 = float(palm.SLOT_Y) + 0.50       # 39.75 on Option C (distal of SLOT_Y=39.25)
    stub_y0 = float(palm.SLOT_Y) + 4.00      # 43.25 on Option C (ring-beam exterior corner)
    tie_pedestal = (
        palm._little_tie()
        .intersect(_box(*LITTLE_CROP))
        .translate((0, 0, -1.1))
        .intersect(_box(16.0, 42.0, tie_y0, 52.0, -10.5, -9.32))
    )
    stub_slice = base.intersect(_box(16.0, 21.5, stub_y0, 52.0, -7.75, -6.25))
    stub_pedestal = (
        stub_slice.translate((0, 0, -0.5))
        .fuse(
            stub_slice.translate((0, 0, -1.0)),
            stub_slice.translate((0, 0, -1.5)),
            stub_slice.translate((0, 0, -2.0)),
            stub_slice.translate((0, 0, -2.5)),
            stub_slice.translate((0, 0, -2.8)),
        )
        .intersect(_box(16.0, 21.5, stub_y0, 52.0, -10.5, -7.6))
    )
    # Option C ulnar exterior loft starts ~0.20 mm above Z=-10.5 outside X>=33.5, Y<=33.5;
    # flush exterior bed skirt inside its XY shadow keeps layer-2 overhang <= 0.50 mm.
    ulnar_slice = base.intersect(_box(33.5, 42.0, 15.0, 33.5, -10.35, -9.80))
    ulnar_pedestal = (
        ulnar_slice.translate((0, 0, -0.20))
        .fuse(ulnar_slice.translate((0, 0, -0.40)))
        .intersect(_box(33.5, 42.0, 15.0, 33.5, -10.5, -9.90))
    )
    return [*corbels, tie_pedestal, stub_pedestal, ulnar_pedestal]


def build_little_drop_coupon(src: dict[str, cq.Shape]) -> cq.Shape:
    """Genuine Slim palm_frame little-drop crop plus non-testing exterior support-free webs.

    Adds a uniform 0.04 mm bed-contact pad strictly inside the Z = -10.50 palmar bed
    footprint (Z = -10.54..-10.50) so palm.FLOOR[1] (Z = -8.30) sits at z_bed = 2.24 mm
    instead of 2.200 mm, eliminating exact mid-layer coplanarity with 0.16 mm / 0.20 mm
    first-layer slice plane z_mid = 2.200 mm (layer top z = 2.28 mm) without altering any
    Z >= -10.50 working passage, datum, plug, cable, or pocket geometry.
    """
    base = build_little_drop_base(src)
    webs = build_little_drop_support_webs(base)
    pre = _one(base.fuse(*webs), "little_drop_pre")
    bed_slice = pre.intersect(_box(16.0, 42.0, 15.0, 52.0, -10.50, -10.46))
    bed_pad = bed_slice.translate((0.0, 0.0, -0.04))
    return _one(pre.fuse(bed_pad), "little_drop_coupon")


def build_wrist_duct_coupon(src: dict[str, cq.Shape]) -> cq.Shape:
    """Genuine intersection of Slim palm_frame across wrist duct (Y=-25..1), saddle & tie slot.

    Trims a non-testing ulnar-palmar exterior corner sliver (X 14.0..16.5, Y -25.5..-13.0,
    Z -10.6..-3.6 with a 45-deg ramp to Y = -10.5) that otherwise forms a disconnected
    8.05 mm^2 island on Layer 1 (z = 0..9 mm, producing 14 toolpath bodies for 13 STLs).
    Preserves 100% subset identity (0.000 mm^3 outside palm_frame) and the full >= 1.20 mm
    ulnar wall around the widened Y = -5..+1 wrist duct exit (X <= +14.8 mm).
    """
    raw = src["palm_frame"].intersect(_box(*WRIST_CROP))
    corner_poly = cq.Wire.makePolygon([
        (14.0, -25.5, -10.6),
        (16.5, -25.5, -10.6),
        (16.5, -10.5, -10.6),
        (14.0, -13.0, -10.6),
    ], close=True)
    corner_cut = cq.Solid.extrudeLinear(corner_poly, [], (0.0, 0.0, 7.0))
    return _one(raw.cut(corner_cut), "wrist_duct_coupon")


def build_guard_slice(src: dict[str, cq.Shape]) -> cq.Shape:
    """Genuine intersection of Slim palm_guard over J10 and little drop."""
    return _one(src["palm_guard"].intersect(_box(*GUARD_CROP)), "guard_slice_j10")


def build_board_datum_proxy(src: dict[str, cq.Shape]) -> cq.Shape:
    """Removable printed PCB datum (genuine wrist_interposer slice) + J10 header proxy.

    Top of board sits at exact Z = 4.20 mm when mounted on the two genuine ulnar
    towers (23, 19) and (23, 29) with the two 0.50 mm board spacers. The J10
    header proxy uses the exact interposer_j10 footprint (X 15.3..22.7,
    Y 32.5..38.5, Z 4.2..7.2) with a dry-fit mating bay and inboard (-Y) lever
    access recess.
    """
    pcb = src["wrist_interposer"].intersect(_box(*BOARD_CROP))
    hdr = src["interposer_j10"]
    # Carve a dry-fit mating pocket inside the J10 keepout (keeps outer walls >= 0.65 mm)
    # plus an inboard (-Y) lever hook notch at Y = 32.5..34.0.
    jx = float(feeds.JX[4])   # 19.0
    bay = _box(jx - 3.05, jx + 3.05, 34.0, 38.7, 5.4, 7.4)
    lever_notch = _box(jx - 2.2, jx + 2.2, 32.3, 34.2, 5.8, 7.4)
    proxy = hdr.cut(bay).cut(lever_notch)
    return _one(pcb.fuse(proxy), "board_datum_proxy")


def build_board_datum_real_j10(src: dict[str, cq.Shape]) -> cq.Shape:
    """Removable printed PCB datum with flat top land & recessed J10 scribe outline.

    Allows taping an unpowered real DF57H-4P-1.2V header or small PCB sample at
    the exact J10 footprint (X 15.3..22.7, Y 32.5..38.5, Z = 4.20) for an optional
    mechanical mating/unmating check without risking a full populated board.
    """
    pcb = src["wrist_interposer"].intersect(_box(*BOARD_CROP))
    jx = float(feeds.JX[4])
    outer = _box(jx - 3.7, jx + 3.7, 32.5, 38.5, 3.95, 4.30)
    inner = _box(jx - 3.2, jx + 3.2, 33.0, 38.0, 3.90, 4.35)
    scribe = outer.cut(inner)
    # Short inboard lever tick on the -Y side of J10 (Y = 31.3..32.5)
    tick = _box(jx - 0.4, jx + 0.4, 31.3, 32.5, 3.95, 4.30)
    return _one(pcb.cut(scribe).cut(tick), "board_datum_real_j10")


def build_board_spacer(src: dict[str, cq.Shape], index: int) -> cq.Shape:
    """Genuine 0.50 mm board insulator washer (Ø5.0 x Ø2.4 x 0.50 mm) at ulnar towers."""
    key = f"board_insulator_{index}"
    return _one(src[key], f"board_spacer_{index}")


def build_plug_dummy(port_index: int) -> cq.Shape:
    """Max-size DF57H-4S-1.2C loose-plug spatial gauge (6.05 x 4.80 x 1.35 mm).

    Local frame:
      X: width across 4 pins, [-3.025, +3.025] (6.05 mm exact max)
      Y: wire axis, [-2.40, +2.40] (4.80 mm exact max; +Y = nose, -Y = wire exit)
      Z: height, [0.00, +1.35] (1.35 mm exact max)

    Features stay strictly inside the 6.05 x 4.80 x 1.35 mm envelope:
      - Recessed dorsal 4-wire tray (4.25 x 2.40 x 0.65 mm) on rear half (-Y)
        accepting 4 x Ø0.63 mm (28 AWG) wires laid flat in one layer under tape
      - Transverse strain-relief tie slot (3.20 x 0.90 mm through-slot)
      - Tactile Pin-1 chamfer at nose-left (-X, +Y)
      - Port index witness notches (1..5) along the +X side wall (0.20 mm deep)
    """
    if not 1 <= port_index <= 5:
        raise ValueError("port_index must be 1..5")
    pw, pl, ph = DF57H_MAX
    body = _box(-pw / 2, pw / 2, -pl / 2, pl / 2, 0.0, ph)

    # Dorsal 4-wire tray on rear half: 4.25 mm wide (>= 4 x 0.63 = 2.52 mm flat
    # and >= 4.23 mm at 1.2 mm pitch), 0.65 mm deep (leaves 0.70 mm floor & 0.90 mm cheeks).
    tray = _box(-2.125, 2.125, -pl / 2 - 0.1, 0.0, ph - 0.65, ph + 0.1)
    # Strain-relief lace slot through the floor inside the tray so 4 wires can loop/tie.
    lace = _box(-1.60, 1.60, -1.65, -0.75, -0.1, ph + 0.1)
    # Tactile Pin-1 chamfer at nose-left (-X, +Y), 0.45 mm diagonal cut.
    pin1 = cq.Solid.extrudeLinear(
        cq.Wire.makePolygon([
            (-pw / 2 - 0.1, pl / 2 + 0.1, -0.1),
            (-pw / 2 + 0.45, pl / 2 + 0.1, -0.1),
            (-pw / 2 - 0.1, pl / 2 - 0.45, -0.1),
        ], close=True),
        [], (0.0, 0.0, ph + 0.2),
    )
    shape = body.cut(tray).cut(lace).cut(pin1)

    # 1..5 shallow witness notches (0.20 mm deep, 0.35 mm wide, 0.70 mm pitch) on +X edge.
    for k in range(port_index):
        yc = -1.60 + k * 0.70
        notch = _box(pw / 2 - 0.20, pw / 2 + 0.1, yc - 0.175, yc + 0.175, -0.1, ph + 0.1)
        shape = shape.cut(notch)
    return _one(shape, f"plug_dummy_{port_index}")


def build_plug_nogo() -> cq.Shape:
    """Negative-test oversize spatial gauge (7.40 x 4.80 x 3.00 mm).

    Matches the board connector reservation keepout (slots.RESERVATION 7.4 x 3.0).
    Marked with a deep central X-groove on top so it cannot be confused with the
    five 6.05 x 4.80 x 1.35 mm max-size dummies. Must be rejected by the little
    drop (D5) with board installed and by the wrist duct neck (D6) when rolled 90 deg.
    """
    pw, pl, ph = NOGO_DIMS
    body = _box(-pw / 2, pw / 2, -pl / 2, pl / 2, 0.0, ph)
    g1 = _box(-0.45, 0.45, -pl / 2 - 0.1, pl / 2 + 0.1, ph - 0.60, ph + 0.1)
    g2 = _box(-pw / 2 - 0.1, pw / 2 + 0.1, -0.45, 0.45, ph - 0.60, ph + 0.1)
    return _one(body.cut(g1).cut(g2), "plug_nogo")


def build_all() -> tuple[list[PartSpec], dict[str, cq.Shape]]:
    """Build every part in the loom-fit coupon kit and return (specs, slim_sources)."""
    src = _slim_sources()
    specs = [
        PartSpec(
            name="little_drop_coupon",
            shape=build_little_drop_coupon(src),
            print_rot=(0.0, 0.0, 0.0),
            role="Genuine Slim palm_frame crop around little finger drop (D5), ulnar board & guard towers",
            category="coupon_gauge",
            notes="Print flat on Z = -10.5 mm palm floor; supports OFF.",
        ),
        PartSpec(
            name="wrist_duct_coupon",
            shape=build_wrist_duct_coupon(src),
            print_rot=(90.0, 0.0, 0.0),
            role="Genuine Slim palm_frame crop across wrist duct neck (Y=-25..1), saddle & tie slot (D6)",
            category="coupon_gauge",
            notes="Print standing on Y = -25 mm arm face (rx=+90 deg) so duct loft rises <22 deg support-free.",
        ),
        PartSpec(
            name="guard_slice_j10",
            shape=build_guard_slice(src),
            print_rot=(180.0, 0.0, 0.0),
            role="Genuine Slim palm_guard crop over J10 & little drop (S2 guard-ON block check)",
            category="coupon_gauge",
            notes="Print dorsal face (+Z) down on bed (rx=180 deg); supports OFF.",
        ),
        PartSpec(
            name="board_datum_proxy",
            shape=build_board_datum_proxy(src),
            print_rot=(0.0, 0.0, 0.0),
            role="Removable printed PCB spatial datum (wrist_interposer slice) with J10 header proxy",
            category="board_datum",
            notes="Print flat on Z = 3.0 mm board underside; mounts on towers (23,19) & (23,29) with spacers.",
        ),
        PartSpec(
            name="board_datum_real_j10",
            shape=build_board_datum_real_j10(src),
            print_rot=(0.0, 0.0, 0.0),
            role="Removable flat PCB datum with J10 alignment scribe for optional unpowered real header check",
            category="board_datum",
            notes="Print flat on Z = 3.0 mm board underside; tape real DF57H-4P-1.2V or cut PCB inside scribe.",
        ),
        PartSpec(
            name="board_spacer_1",
            shape=build_board_spacer(src, 3),
            print_rot=(0.0, 0.0, 0.0),
            role="0.50 mm standoff washer (genuine palm_board_insulator) for tower (23, 19)",
            category="board_datum",
            notes="Sets board bottom to exact Z = 3.00 mm (top Z = 4.20 mm).",
        ),
        PartSpec(
            name="board_spacer_2",
            shape=build_board_spacer(src, 4),
            print_rot=(0.0, 0.0, 0.0),
            role="0.50 mm standoff washer (genuine palm_board_insulator) for tower (23, 29)",
            category="board_datum",
            notes="Sets board bottom to exact Z = 3.00 mm (top Z = 4.20 mm).",
        ),
    ]
    for i in range(1, 6):
        specs.append(PartSpec(
            name=f"plug_dummy_{i}",
            shape=build_plug_dummy(i),
            print_rot=(0.0, 0.0, 0.0),
            role=f"Max-size DF57H-4S-1.2C loose-plug spatial gauge #{i} (6.05 x 4.80 x 1.35 mm + 4xØ0.63 tray)",
            category="plug_dummy",
            notes=f"Print flat on Z=0; {i} side notch(es) identify J{i}; 0.45 mm Pin-1 nose-left chamfer.",
        ))
    specs.append(PartSpec(
        name="plug_nogo",
        shape=build_plug_nogo(),
        print_rot=(0.0, 0.0, 0.0),
        role="Oversize NO-GO negative-test plug (7.40 x 4.80 x 3.00 mm, board reservation keepout)",
        category="negative_control",
        notes="Must FAIL D5 little-drop nose-first passage with board ON and D6 rolled-90 deg passage.",
    ))
    return specs, src


def orient_for_print(shape: cq.Shape, rot_xyz: tuple[float, float, float]) -> cq.Shape:
    """Apply print Euler XYZ rotation and translate bounding-box min to (0, 0, 0)."""
    s = shape
    rx, ry, rz = rot_xyz
    if rx:
        s = s.rotate((0, 0, 0), (1, 0, 0), rx)
    if ry:
        s = s.rotate((0, 0, 0), (0, 1, 0), ry)
    if rz:
        s = s.rotate((0, 0, 0), (0, 0, 1), rz)
    b = s.BoundingBox()
    return s.translate((-b.xmin, -b.ymin, -b.zmin))


def arrange_plate(specs: list[PartSpec], gap: float = PLATE_GAP_MM) -> tuple[cq.Compound, list[dict]]:
    """Arrange all oriented parts on a single Kobra X 260 x 260 mm plate at Z = 0."""
    oriented = [(spec, orient_for_print(spec.shape, spec.print_rot)) for spec in specs]
    # Place coupons & boards on row 1, guards/spacers/dummies on row 2 for a tight compact footprint.
    row1_names = {"little_drop_coupon", "wrist_duct_coupon", "guard_slice_j10"}
    row1 = [(sp, sh) for sp, sh in oriented if sp.name in row1_names]
    row2 = [(sp, sh) for sp, sh in oriented if sp.name not in row1_names]

    placed_shapes: list[cq.Shape] = []
    layout: list[dict] = []

    y_cursor = 0.0
    for row in (row1, row2):
        x_cursor = 0.0
        row_ymax = 0.0
        for sp, sh in row:
            b = sh.BoundingBox()
            moved = sh.translate((x_cursor, y_cursor, 0.0))
            mb = moved.BoundingBox()
            placed_shapes.append(moved)
            layout.append({
                "name": sp.name,
                "category": sp.category,
                "print_rot_deg": list(sp.print_rot),
                "plate_min_mm": [round(mb.xmin, 3), round(mb.ymin, 3), round(mb.zmin, 3)],
                "plate_max_mm": [round(mb.xmax, 3), round(mb.ymax, 3), round(mb.zmax, 3)],
                "size_mm": [round(b.xlen, 3), round(b.ylen, 3), round(b.zlen, 3)],
                "volume_cm3": round(sh.Volume() / 1000.0, 4),
            })
            x_cursor += b.xlen + gap
            row_ymax = max(row_ymax, b.ylen)
        y_cursor += row_ymax + gap

    plate = cq.Compound.makeCompound(placed_shapes)
    pb = plate.BoundingBox()
    if pb.xlen > BED_MM - 24.0 or pb.ylen > BED_MM - 24.0 or pb.zlen > BED_MM:
        raise RuntimeError(
            f"Plate {pb.xlen:.1f} x {pb.ylen:.1f} x {pb.zlen:.1f} mm exceeds Kobra X usable bed"
        )
    return plate, layout


def export_kit(out_dir: Path) -> dict:
    """Export STEP (world frame), STL (print orientation), Kobra X plate STL, and dimensions.json."""
    out_dir = out_dir.resolve()
    step_dir = out_dir / "step"
    stl_dir = out_dir / "stl"
    step_dir.mkdir(parents=True, exist_ok=True)
    stl_dir.mkdir(parents=True, exist_ok=True)

    specs, src = build_all()
    plate, layout = arrange_plate(specs)

    for sp in specs:
        cq.exporters.export(cq.Workplane(sp.shape), str(step_dir / f"{sp.name}.step"))
        pr = orient_for_print(sp.shape, sp.print_rot)
        cq.exporters.export(
            cq.Workplane(pr), str(stl_dir / f"{sp.name}.stl"),
            tolerance=0.02, angularTolerance=0.1,
        )

    plate_stl = out_dir / "plate_kobra_x_petg_0p4.stl"
    cq.exporters.export(
        cq.Workplane(plate), str(plate_stl),
        tolerance=0.02, angularTolerance=0.1,
    )

    pb = plate.BoundingBox()
    kit_vol_cm3 = sum(item["volume_cm3"] for item in layout)
    full_palm_vol_cm3 = (src["palm_frame"].Volume() + src["palm_guard"].Volume()) / 1000.0
    full_palm_b = src["palm_frame"].BoundingBox()

    dimensions = {
        "schema": "hand20.slim.loom_fit.v1",
        "target_printer": {
            "model": "Anycubic Kobra X",
            "nozzle_mm": 0.4,
            "material": "PETG",
            "bed_mm": [BED_MM, BED_MM, BED_MM],
            "part_gap_mm": PLATE_GAP_MM,
            "recommended_settings": {
                "layer_height_mm": 0.16,
                "first_layer_height_mm": 0.20,
                "first_layer_line_width_mm": 0.42,
                "plug_dummy_recommended_layer_mm": 0.12,
                "wall_loops": 4,
                "infill_percent": 40,
                "outer_brim_mm": 3.0,
                "supports": False,
                "nozzle_temp_c": 230,
                "bed_temp_c": 75,
            },
        },
        "contract_reference": {
            "df57h_max_mm": list(DF57H_MAX),
            "wire_od_mm": WIRE_OD,
            "wire_pitch_mm": WIRE_PITCH,
            "wire_exit_mm": list(WIRE_EXIT),
            "nogo_plug_mm": list(NOGO_DIMS),
            "board_z_mm": [palm.BOARD_Z, palm.BOARD_Z + palm.BOARD_T],
            "board_insulator_mm": palm.INSULATOR,
            "ulnar_board_towers_xy_mm": [list(palm.BOARD_XY[2]), list(palm.BOARD_XY[3])],
            "ulnar_guard_tower_xy_mm": list(palm.GUARD_XY[3]),
            "j10_center_xy_mm": [float(feeds.JX[4]), 35.5],
            "slot_floor_edge_y_mm": palm.SLOT_Y,
            "wrist_duct_mouth_y_mm": 1.0,
            "wrist_duct_narrow_y_mm": -1.0,
        },
        "crop_boxes_world_mm": {
            "little_drop_coupon": list(LITTLE_CROP),
            "wrist_duct_coupon": list(WRIST_CROP),
            "guard_slice_j10": list(GUARD_CROP),
            "board_datum": list(BOARD_CROP),
        },
        "worthwhile_comparison": {
            "kit_total_volume_cm3": round(kit_vol_cm3, 3),
            "kit_solid_petg_mass_g": round(kit_vol_cm3 * PETG_DENSITY_G_CM3, 1),
            "full_slim_palm_plus_guard_volume_cm3": round(full_palm_vol_cm3, 3),
            "full_slim_palm_plus_guard_solid_petg_mass_g": round(full_palm_vol_cm3 * PETG_DENSITY_G_CM3, 1),
            "volume_ratio_vs_full_palm": round(kit_vol_cm3 / full_palm_vol_cm3, 3),
            "full_palm_bbox_mm": [round(full_palm_b.xlen, 1), round(full_palm_b.ylen, 1), round(full_palm_b.zlen, 1)],
            "plate_bbox_mm": [round(pb.xlen, 1), round(pb.ylen, 1), round(pb.zlen, 1)],
            "brass_inserts_required_kit": 0,
            "brass_inserts_required_full_palm": 24,
        },
        "calibration_targets_mm": {
            "plug_dummy_width": {"nominal": 6.05, "accept_min": 5.95, "accept_max": 6.15},
            "plug_dummy_length": {"nominal": 4.80, "accept_min": 4.70, "accept_max": 4.90},
            "plug_dummy_height": {"nominal": 1.35, "accept_min": 1.30, "accept_max": 1.45},
            "plug_nogo_section": {"nominal": [7.40, 3.00], "accept_min": [7.25, 2.90], "accept_max": [7.55, 3.15]},
            "little_drop_x_slot_width": {"nominal": 5.00, "note": "Measure with calipers/pin gauge before testing"},
            "wrist_duct_mouth_height_y1": {"nominal": 6.00, "note": "17.6 x 6.0 mm at Y = -1..+1"},
            "board_datum_thickness": {"nominal": 1.20, "accept_min": 1.12, "accept_max": 1.30},
            "board_spacer_thickness": {"nominal": 0.50, "accept_min": 0.44, "accept_max": 0.58},
        },
        "plate_stl": "plate_kobra_x_petg_0p4.stl",
        "parts": [
            {
                **item,
                "step": f"step/{item['name']}.step",
                "stl": f"stl/{item['name']}.stl",
                "role": next(sp.role for sp in specs if sp.name == item["name"]),
                "notes": next(sp.notes for sp in specs if sp.name == item["name"]),
            }
            for item in layout
        ],
    }

    (out_dir / "dimensions.json").write_text(json.dumps(dimensions, indent=2) + "\n")
    manifest = {
        "schema": "hand20.slim.loom_fit.manifest.v1",
        "plate_stl": "plate_kobra_x_petg_0p4.stl",
        "dimensions_json": "dimensions.json",
        "evidence_json": "evidence.json",
        "printer": dimensions["target_printer"],
        "worthwhile_comparison": dimensions["worthwhile_comparison"],
        "parts": [
            {
                "name": p["name"],
                "category": p["category"],
                "stl": p["stl"],
                "step": p["step"],
                "size_mm": p["size_mm"],
                "volume_cm3": p["volume_cm3"],
            }
            for p in dimensions["parts"]
        ],
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return dimensions


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="Output staging directory for STEP/STL/plate/JSON")
    args = parser.parse_args(argv)
    dims = export_kit(args.out)
    w = dims["worthwhile_comparison"]
    print(
        f"Exported {len(dims['parts'])} parts + Kobra X plate "
        f"({w['plate_bbox_mm'][0]} x {w['plate_bbox_mm'][1]} x {w['plate_bbox_mm'][2]} mm, "
        f"{w['kit_total_volume_cm3']:.2f} cm3 = {w['volume_ratio_vs_full_palm']*100:.1f}% of full Slim palm+guard)"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
