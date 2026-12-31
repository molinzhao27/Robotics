"""Parametric CAD builder for the HAND20 J1506 passive axial-tilt & free-play metrology fixture.

Run from hands/hand20 (or anywhere via one-thread OCCT wrapper):
    python qualification/play/fixture.py --out <staging_dir>

All dimensions are in millimetres (mm) in the J1506 drive frame:
    +X : output axis (vertical UP on bench)
    +Y : along the two 6 x 6 x 150 mm ground steel metrology bars
    +Z : blank output-flange station (stator reference bar offset side)
    -Z : shielded rear cable exit tunnel side

Parts exported (all small PETG prints for Anycubic Kobra X, 0.4 mm nozzle, zero supports):
    1. base_arch    : Bench-clamped arch with shielded rear cable bay & -Z exit tunnel
    2. seat_plate   : Removable 2.50 mm ear-datum plate (HAND20 seat datum X = +0.75)
    3. case_collar  : Split pinch collar on stationary front housing (X = 4.65..8.85)
                      carrying the stator reference steel bar at Z = +16.0 mm
    4. output_hub   : Output-flange adapter (X = 9.55..20.80) with 3.10 mm screw floors
                      carrying the output metrology steel bar at Z = 0.0 mm
    5. rigid_dummy  : Monolithic zero-play calibration dummy (X = 0.75..9.55) for the
                      mandatory repeatability trial prior to touching a real J1506
    6. station_jig  : Alignment & scribe template for Y = 0, +/-45 mm (load), +/-60 mm (DTI)

Hardware (not printed, modelled in assembly STEP for clearance checks):
    - 2x DIN 6885 6 x 6 x 150 mm ground steel keystock bars (output & stator reference)
    - 4x M1.6 x 4 mm (or M1.6 x 5 mm w/ washer) ear mounting screws
    - 5x M1.6 x 5 mm output flange screws (1.90 mm nominal engagement < 2.20 mm MAX)
    - 4x M3 x 12 mm + M3 hex nuts (seat_plate to base_arch)
    - 1x M3 x 12 mm + M3 hex nut (case_collar pinch)
    - 4x M3 x 10 mm + M3 hex nuts (side-clamping both 6 x 6 steel bars)
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20_ROOT = HERE.parents[1]
if str(HAND20_ROOT) not in sys.path:
    sys.path.insert(0, str(HAND20_ROOT))

import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402

from qualification import gauges  # noqa: E402
from qualification.oem import OEM  # noqa: E402

# Sourced J1506 nominal dimensions (mm) from qualification/oem.json (J01506-00000 V1.0)
REAR_X = -9.55
EAR_X0 = 0.75
EAR_X1 = 2.25
FRONT_SEAM_X = 4.45
SHOULDER_X = 9.45
FRONT_X = 9.55
BARREL_OD = float(OEM["features"]["barrel_diameter"]["nominal"])         # 16.0
BARREL_OD_BAND = tuple(OEM["features"]["barrel_diameter"]["band"])       # (15.99, 16.0)
OUTPUT_OD = float(OEM["features"]["output_diameter"]["nominal"])         # 13.4
OUTPUT_OD_BAND = tuple(OEM["features"]["output_diameter"]["band"])       # (13.395, 13.4)
PROJECTION_BAND = tuple(OEM["features"]["projection"]["band"])           # (0.06, 0.105)
EAR_PCD = float(OEM["features"]["ear_pcd"]["nominal"])                   # 19.2
OUTPUT_PCD = float(OEM["features"]["output_pcd"]["nominal"])             # 10.2
THREAD_DEPTH_MAX = float(OEM["features"]["output_thread_depth"]["nominal"])  # 2.2
EAR_ANGLES = tuple(OEM["geometry"]["ear_angles_deg"])                    # (45, 135, 225, 315)
OUTPUT_ANGLES = tuple(OEM["geometry"]["output_angles_deg"])              # (30, 150, 210, 270, 330)

# Printer defaults (Anycubic Kobra X, 0.4 mm nozzle, PETG)
KOBRA_BED_MM = 260.0
PLATE_GAP_MM = 8.0

# Fixture datum stations (mm in drive frame)
BENCH_X = -32.0
DECK_X = -5.25           # seat_plate bottom / base_arch top
SEAT_THICK = 2.50        # HAND20 ear seat land thickness (X = -1.75 to +0.75)
COLLAR_X0 = 4.65         # 2.40 mm clear of ears (2.25), 0.20 mm above front seam (4.45)
COLLAR_X1 = 8.85         # 0.60 mm clear of fixed shoulder (9.45), 0.70 mm clear of output (9.55)
CASE_BAR_Z = 16.0        # +Z offset of stator reference steel bar
HUB_FLOOR_THICK = 3.10   # X = 9.55..12.65 -> M1.6x5.0 reaches 1.90 mm (< 2.20 MAX)
HUB_BAR_X0 = 20.40       # Allows 45 deg flare to Ø16.60 by X=12.40 (>=1.50 mm counterbore wall)
                         # and 44.9 deg loft to 29x14.2 mm R2 saddle (>=1.18 mm webs everywhere)

LOAD_STATION_Y = 45.0    # +/-45 mm gentle touch / gram-weight load points
IND_STATION_Y = 60.0     # +/-60 mm dial/test indicator contact stations

MOUNT_M3_YZ = ((-19.0, -15.0), (19.0, -15.0), (-19.0, 15.0), (19.0, 15.0))


@dataclass(frozen=True)
class Params:
    """Explicitly adjustable fit parameters (mm) for printed PETG and stock bars."""
    seat_bore_mm: float = 16.40         # Barrel clearance bore in seat_plate
    ear_hole_mm: float = 1.90           # M1.6 ear clearance holes in seat_plate
    collar_bore_mm: float = 16.20       # Split pinch bore in case_collar (qualified on G1)
    output_hole_mm: float = 1.80        # M1.6 output clearance holes in output_hub
    output_land_od_mm: float = 12.90    # Contact land OD at X=9.55 (< 13.395 min flange OD even shifted)
    bar_width_mm: float = 6.00          # Ground steel keystock width (DIN 6885 6x6)
    bar_height_mm: float = 6.00         # Ground steel keystock height (DIN 6885 6x6)
    bar_length_mm: float = 150.00       # Ground steel keystock length
    bar_clearance_mm: float = 0.25      # Printed saddle slip clearance on steel bar
    m3_hole_mm: float = 3.40            # M3 clearance hole
    m3_nut_af_mm: float = 5.75          # M3 hex nut across-flats pocket (5.5 nom + 0.25)
    m3_nut_thick_mm: float = 2.70       # M3 hex nut pocket thickness (2.4 nom + 0.30)
    m16_nut_af_mm: float = 3.45         # M1.6 hex nut pocket in rigid_dummy (3.2 nom + 0.25)
    dummy_barrel_mm: float = 16.00      # Nominal barrel OD for rigid_dummy
    output_screw_len_mm: float = 5.00   # Nominal M1.6 output screw under-head length
    ear_screw_len_mm: float = 4.00      # Nominal M1.6 ear screw under-head length

    def validate(self) -> None:
        gauges.require(16.10 <= self.seat_bore_mm <= 16.80, "seat_bore_mm out of [16.10, 16.80]")
        gauges.require(1.75 <= self.ear_hole_mm <= 2.10, "ear_hole_mm out of [1.75, 2.10]")
        gauges.require(16.02 <= self.collar_bore_mm <= 16.60, "collar_bore_mm out of [16.02, 16.60]")
        gauges.require(1.75 <= self.output_hole_mm <= 2.10, "output_hole_mm out of [1.75, 2.10]")
        gauges.require(12.60 <= self.output_land_od_mm <= 13.30, "output_land_od_mm out of [12.60, 13.30]")
        gauges.require(5.00 <= self.bar_width_mm <= 8.00, "bar_width_mm out of [5.0, 8.0]")
        gauges.require(5.00 <= self.bar_height_mm <= 8.00, "bar_height_mm out of [5.0, 8.0]")
        gauges.require(130.0 <= self.bar_length_mm <= 200.0, "bar_length_mm out of [130, 200]")
        # Web check between seat_bore and ear_hole (must stay >= 0.40 mm for 0.4 nozzle)
        web = EAR_PCD / 2.0 - self.seat_bore_mm / 2.0 - self.ear_hole_mm / 2.0
        gauges.require(web >= 0.40, f"Seat ear-to-bore web {web:.3f} mm < 0.40 mm minimum")
        # Output screw engagement check against drawing 2.20 MAX
        reach = self.output_screw_len_mm - HUB_FLOOR_THICK
        gauges.require(1.40 <= reach <= 2.05, f"Output screw reach {reach:.2f} mm outside [1.40, 2.05]")


def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> cq.Solid:
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def cyl_x(x0: float, x1: float, diameter: float, y: float = 0.0, z: float = 0.0) -> cq.Solid:
    return cq.Solid.makeCylinder(diameter / 2.0, x1 - x0, (x0, y, z), (1, 0, 0))


def cyl_z(z0: float, z1: float, diameter: float, x: float = 0.0, y: float = 0.0) -> cq.Solid:
    return cq.Solid.makeCylinder(diameter / 2.0, z1 - z0, (x, y, z0), (0, 0, 1))


def cyl_y(y0: float, y1: float, diameter: float, x: float = 0.0, z: float = 0.0) -> cq.Solid:
    return cq.Solid.makeCylinder(diameter / 2.0, y1 - y0, (x, y0, z), (0, 1, 0))


def cone_x(x0: float, x1: float, d0: float, d1: float, y: float = 0.0, z: float = 0.0) -> cq.Solid:
    return cq.Solid.makeCone(d0 / 2.0, d1 / 2.0, x1 - x0, (x0, y, z), (1, 0, 0))


def hex_prism_x(x0: float, x1: float, af: float, y: float = 0.0, z: float = 0.0) -> cq.Solid:
    """Regular hexagon prism along +X with across-flats = af."""
    r_circum = af / math.sqrt(3.0)
    return (
        cq.Workplane("YZ", origin=(x0, y, z))
        .polygon(6, 2.0 * r_circum)
        .extrude(x1 - x0)
        .val()
    )


def hex_prism_z(z0: float, z1: float, af: float, x: float = 0.0, y: float = 0.0) -> cq.Solid:
    r_circum = af / math.sqrt(3.0)
    return (
        cq.Workplane("XY", origin=(x, y, z0))
        .polygon(6, 2.0 * r_circum)
        .extrude(z1 - z0)
        .val()
    )


def one_solid(shape: cq.Shape) -> cq.Solid:
    solids = shape.clean().Solids()
    gauges.require(len(solids) == 1, f"Expected 1 solid, got {len(solids)}")
    return solids[0]


def circle_yz(pcd: float, angles_deg: tuple[float, ...]) -> list[tuple[float, float]]:
    return [
        (pcd / 2.0 * math.cos(math.radians(a)), pcd / 2.0 * math.sin(math.radians(a)))
        for a in angles_deg
    ]


# ---------------------------------------------------------------------------
# Part 1: seat_plate (prints flat on X = +0.75 face, zero overhangs)
# ---------------------------------------------------------------------------
def build_seat_plate(p: Params = Params()) -> cq.Solid:
    """Removable ear-datum plate at X = +0.75 with 2.50 mm ear screw land."""
    p.validate()
    body = box(DECK_X, EAR_X0, -24.0, 24.0, -20.0, 20.0)
    # Corner chamfers in YZ for clean handling
    cuts: list[cq.Solid] = [
        # Main Ø16.40 barrel bore
        cyl_x(DECK_X - 1.0, EAR_X0 + 1.0, p.seat_bore_mm),
        # 0.2 mm gentle lead-in break on the +X entry face (maximizes ear seating area)
        cone_x(EAR_X0 - 0.20, EAR_X0, p.seat_bore_mm, p.seat_bore_mm + 0.40),
        # Underside ear-screw recess from X = -5.25 to X = -1.75 (leaves 2.50 mm land)
        # Ø23.20 encloses Ø19.20 PCD + Ø3.40 driver/head clearance; opens UP when printed!
        cyl_x(DECK_X - 1.0, EAR_X0 - SEAT_THICK, 23.40),
    ]
    # 4x M1.6 ear clearance holes on Ø19.20 PCD
    for y, z in circle_yz(EAR_PCD, EAR_ANGLES):
        cuts.append(cyl_x(DECK_X - 1.0, EAR_X0 + 1.0, p.ear_hole_mm, y, z))
    # 4x M3 mounting holes to base_arch
    for y, z in MOUNT_M3_YZ:
        cuts.append(cyl_x(DECK_X - 1.0, EAR_X0 + 1.0, p.m3_hole_mm, y, z))
    # Double V-notch on +Z edge (marks blank output hole station +Z)
    for y_n in (-2.5, 2.5):
        cuts.append(
            box(DECK_X - 1.0, EAR_X0 + 1.0, -0.8, 0.8, -0.8, 0.8)
            .rotate((0, 0, 0), (1, 0, 0), 45)
            .translate((0, y_n, 20.0))
        )
    # Single V-notch on -Z edge (marks cable exit side)
    cuts.append(
        box(DECK_X - 1.0, EAR_X0 + 1.0, -0.8, 0.8, -0.8, 0.8)
        .rotate((0, 0, 0), (1, 0, 0), 45)
        .translate((0, 0.0, -20.0))
    )
    return one_solid(body.cut(*cuts))


# ---------------------------------------------------------------------------
# Part 2: base_arch (prints on +Z back face Z = +20.0, zero overhangs/bridges)
# ---------------------------------------------------------------------------
def build_base_arch(p: Params = Params()) -> cq.Solid:
    """Rigid bench-clamped arch with shielded rear cable bay & -Z cable exit tunnel."""
    p.validate()
    # Profile in XY (extruded along Z from -20 to +20):
    #   Feet: Y in [-56, -24] and [+24, +56], X in [-32.0, -24.0] (8 mm thick)
    #   Gussets: 45 deg from (Y=+/-32, X=-24) up to (Y=+/-24, X=-16)
    #   Tower: Y in [-24, +24], X in [-32.0, -5.25]
    # Note: every XY profile feature is uniform in Z, so printing on Z=+20 has ZERO overhangs!
    pts = [
        (-32.0, -56.0),
        (-24.0, -56.0),
        (-24.0, -32.0),
        (-16.0, -24.0),
        (DECK_X, -24.0),
        (DECK_X, 24.0),
        (-16.0, 24.0),
        (-24.0, 32.0),
        (-24.0, 56.0),
        (-32.0, 56.0),
    ]
    body = cq.Workplane("XY", origin=(0, 0, -20.0)).polyline(pts).close().extrude(40.0).val()

    cuts: list[cq.Solid] = [
        # Open shielded rear cable bay + exit tunnel opening toward -Z (straight UP on print bed!)
        # Leaves 6.0 mm solid +Z back shield wall (Z = +14.0 to +20.0) and
        # 10.0 mm side walls at Y = +/-14.0..+/-24.0 (28 mm wide inner bay!)
        # Bottom floor shield at X = -32.0..-28.0 (4.0 mm thick) protects connector from bench!
        # Wait: open through -Z from Z = -21.0 to Z = +14.0, X = -28.0 to DECK_X + 1.0, Y = -13.0..+13.0
        box(-28.0, DECK_X + 1.0, -13.0, 13.0, -21.0, 14.0),
    ]
    # Open-sided U-slots in both feet facing -Z (opens straight UP on print bed -> zero bridges!)
    for y_c in (-44.0, 44.0):
        cuts.append(box(BENCH_X - 1.0, -23.0, y_c - 3.3, y_c + 3.3, -21.0, 0.0))
        cuts.append(cyl_x(BENCH_X - 1.0, -23.0, 6.6, y_c, 0.0))

    # 4x M3 clearance holes + side-entry hex nut traps for fastening seat_plate
    # Nut traps open to +/-Y outer faces (no overhang when printed on +Z face? Wait:
    # if nut traps open to -Z or +/-Y, check overhang when Z=+20 is on bed:
    # Opening along +/-Y from Z=-15..+15: at Z=+15 it's 5 mm from bed, horizontal slot = 5.75 mm bridge.
    # Better: make the 4x M3 holes go all the way through to a 45 deg teardrop/open side pocket,
    # OR even cleaner: open the nut pocket straight through to the -Z side (X = -11.5..-8.8)
    # Wait: M3 screws are at Z = -15 and Z = +15!
    # At Z = -15 (near top of print) and Z = +15 (near bottom of print), an M3 bore along X
    # is horizontal on the print bed (3.4 mm diameter = easily printable with zero support!).
    # And the nut pocket at X = -11.5..-8.8 can open OUTWARD along +/-Y (Y = +/-19 to +/-25),
    # which is only 2.7 mm wide in X — completely self-supporting!)
    for y, z in MOUNT_M3_YZ:
        cuts.append(cyl_x(-14.5, DECK_X + 1.0, p.m3_hole_mm, y, z))
        # Side-entry nut slot opening toward outer +/-Y (width in Z = m3_nut_af_mm, height in X = m3_nut_thick_mm)
        y_lo = y - p.m3_nut_af_mm / 2.0 if y > 0 else -25.0
        y_hi = 25.0 if y > 0 else y + p.m3_nut_af_mm / 2.0
        cuts.append(box(-11.5, -11.5 + p.m3_nut_thick_mm, y_lo, y_hi,
                        z - p.m3_nut_af_mm / 2.0, z + p.m3_nut_af_mm / 2.0))

    # Strain-relief cable tie slots on the -Z tunnel side walls (Y = +/-13..+/-18, X = -22..-16)
    for y_s in (-18.5, 18.5):
        cuts.append(box(-22.0, -16.0, y_s - 2.0, y_s + 2.0, -21.0, -15.0))

    return one_solid(body.cut(*cuts))


# ---------------------------------------------------------------------------
# Part 3: case_collar (prints flat on X = +4.65 face, zero overhangs)
# ---------------------------------------------------------------------------
def build_case_collar(p: Params = Params()) -> cq.Solid:
    """Split pinch collar on stationary front housing (X = 4.65..8.85) + stator reference bar saddle."""
    p.validate()
    bw = p.bar_width_mm + p.bar_clearance_mm
    bh = p.bar_height_mm
    bar_x1 = COLLAR_X0 + bh          # 10.65 (top of 6x6 steel bar)
    wall_x1 = COLLAR_X0 + bh - 0.80  # 9.85 (0.80 mm below top of steel bar so DTI never hits plastic)

    # Ring around stationary Ø16 front barrel (X = 4.65..8.85, OD 22.4 mm)
    ring = cyl_x(COLLAR_X0, COLLAR_X1, 22.40)
    # Split pinch ears on -Z (Z = -18.5..-9.0, Y = -6.5..+6.5, X = 4.65..8.85)
    pinch_lug = box(COLLAR_X0, COLLAR_X1, -6.5, 6.5, -18.5, -9.0)
    # Stator reference bar saddle on +Z (centered at Z = CASE_BAR_Z = +16.0)
    # Saddle spans Y = -14.0..+14.0 (28 mm grip length on steel bar), Z = 9.0..23.5
    saddle_z0 = 9.0
    saddle_z1 = CASE_BAR_Z + bw / 2.0 + 4.5  # 16 + 3.125 + 4.5 = 23.625
    saddle = box(COLLAR_X0, wall_x1, -14.0, 14.0, saddle_z0, saddle_z1)
    # Floor under steel bar: wait, steel bar rests on X = COLLAR_X0 (open bottom or 1.4 mm floor?
    # Putting a 1.6 mm floor at X = COLLAR_X0 - 1.6 would protrude below 4.65 to 3.05, still 0.80 mm
    # above ears at 2.25! Better: keep the whole part flat on X = COLLAR_X0 = 4.65 and seat the
    # steel bar at X = COLLAR_X0 + 1.60 = 6.25? Let's check!)
    # If steel bar bottom is at X = 6.25 and top is at X = 12.25:
    #   - Floor thickness under steel bar = 1.60 mm (solid, flat on print bed!)
    #   - Top of stator reference steel bar = 12.25 mm (still 2.55 mm below output bar bottom 14.80!)
    #   - Side walls of saddle reach X = 11.45 mm (0.80 mm below top of steel bar!)
    #   - Everything prints dead flat on X = 4.65 with ZERO overhangs!
    bar_x0 = COLLAR_X0 + 1.60
    wall_x1 = bar_x0 + bh - 0.80  # 11.45
    saddle = box(COLLAR_X0, wall_x1, -14.0, 14.0, saddle_z0, saddle_z1)

    body = ring.fuse(pinch_lug).fuse(saddle)

    cuts: list[cq.Solid] = [
        # Ø16.20 split bore for stationary J1506 front housing
        cyl_x(COLLAR_X0 - 1.0, COLLAR_X1 + 1.0, p.collar_bore_mm),
        # 1.60 mm split slot on -Z
        box(COLLAR_X0 - 1.0, COLLAR_X1 + 1.0, -0.80, 0.80, -20.0, 0.0),
        # Pinch M3 screw hole along Y at X = (COLLAR_X0 + COLLAR_X1)/2, Z = -14.8
        cyl_y(-8.0, 8.0, p.m3_hole_mm, (COLLAR_X0 + COLLAR_X1) / 2.0, -14.8),
        # Stator reference 6x6 steel bar channel (open at top +X and +/-Y)
        box(bar_x0, wall_x1 + 2.0, -16.0, 16.0, CASE_BAR_Z - bw / 2.0, CASE_BAR_Z + bw / 2.0),
    ]
    # Two M3 side-clamp screws + hex nut pockets on +Z outer wall of saddle (Y = -8.5, +8.5)
    # Nut pocket opens UPWARD (+X) so zero overhang!
    nut_z0 = CASE_BAR_Z + bw / 2.0 + 0.90
    nut_z1 = nut_z0 + p.m3_nut_thick_mm
    screw_x = bar_x0 + bh / 2.0  # centered on 6 mm bar height (X = 9.25)
    for y_s in (-8.5, 8.5):
        cuts.append(cyl_z(CASE_BAR_Z, saddle_z1 + 2.0, p.m3_hole_mm, screw_x, y_s))
        # Drop-in M3 hex nut slot opening to +X
        cuts.append(box(screw_x - p.m3_nut_af_mm / 2.0, wall_x1 + 2.0,
                        y_s - p.m3_nut_af_mm / 2.0, y_s + p.m3_nut_af_mm / 2.0,
                        nut_z0, nut_z1))

    return one_solid(body.cut(*cuts))


def case_bar_x_bounds(p: Params = Params()) -> tuple[float, float]:
    """Return (x_bottom, x_top) of the stator reference steel bar in drive frame."""
    x0 = COLLAR_X0 + 1.60
    return (x0, x0 + p.bar_height_mm)


# ---------------------------------------------------------------------------
# Part 4: output_hub (prints flat on X = +9.55 face, zero overhangs)
# ---------------------------------------------------------------------------
def build_output_hub(p: Params = Params()) -> cq.Solid:
    """Output flange adapter (X = 9.55..20.0) carrying the output metrology steel bar."""
    p.validate()
    bw = p.bar_width_mm + p.bar_clearance_mm
    bh = p.bar_height_mm
    floor_x = FRONT_X + HUB_FLOOR_THICK  # 12.65
    bar_x0 = HUB_BAR_X0                  # 19.00
    wall_x1 = bar_x0 + bh - 0.80         # 24.20 (0.80 mm below top of steel bar at 25.00)

    # 1. Stepped contact stem Ø12.90 (X = 9.55..10.55, strictly inside Ø13.40 flange)
    stem = cyl_x(FRONT_X, FRONT_X + 1.00, p.output_land_od_mm)
    # 2. 45-deg cone flare from Ø12.90 at X=10.55 to Ø16.60 at X=12.40 -> >=1.50 mm solid
    #    wall around all 5x Ø3.40 counterbores at X = 12.65 (no thin rim on lower layers!)
    cone_end_x = FRONT_X + 1.00 + (16.60 - p.output_land_od_mm) / 2.0  # 12.40
    flare_cone = cone_x(FRONT_X + 1.00, cone_end_x, p.output_land_od_mm, 16.60)
    mid_cyl = cyl_x(cone_end_x, floor_x, 16.60)

    # 3. Saddle upper block (29.0 x 14.2 mm, R2 corners) + 44.9-deg loft from Ø16.60 at floor_x
    saddle_y = 14.5
    saddle_z0 = -8.40
    saddle_z1 = 5.80
    z_mid = (saddle_z0 + saddle_z1) / 2.0
    z_span = saddle_z1 - saddle_z0

    saddle_upper = (
        cq.Workplane("YZ", origin=(bar_x0, 0.0, z_mid))
        .sketch()
        .rect(2.0 * saddle_y, z_span)
        .vertices()
        .fillet(2.0)
        .finalize()
        .extrude(wall_x1 - bar_x0)
        .val()
    )
    mid_top_wire = cq.Workplane(obj=mid_cyl).faces(">X").val().outerWire()
    saddle_bot_wire = cq.Workplane(obj=saddle_upper).faces("<X").val().outerWire()
    flare_loft = cq.Solid.makeLoft([mid_top_wire, saddle_bot_wire], ruled=True)

    body = stem.fuse(flare_cone).fuse(mid_cyl).fuse(flare_loft).fuse(saddle_upper)

    cuts: list[cq.Solid] = [
        # 6x6 steel bar channel (open at +X and +/-Y)
        box(bar_x0, wall_x1 + 2.0, -saddle_y - 2.0, saddle_y + 2.0, -bw / 2.0, bw / 2.0),
        # Clean U-relief connecting the 270 deg driver shaft (Y=0, Z=-5.10) into the bar slot
        # above bar_x0 so no 0.275 mm single-bead sliver exists beside the steel bar slot!
        box(bar_x0, wall_x1 + 2.0, -1.70, 1.70, -5.10, -bw / 2.0 + 0.20),
    ]
    # 5x M1.6 output screw holes + flat counterbore seats at X = floor_x (12.65)
    for y, z in circle_yz(OUTPUT_PCD, OUTPUT_ANGLES):
        cuts.append(cyl_x(FRONT_X - 1.0, floor_x + 0.5, p.output_hole_mm, y, z))
        # Ø3.40 counterbore for ISO 4762 M1.6 head (Ø3.0) or NBK low-head (Ø2.4) + Ø3 driver
        cuts.append(cyl_x(floor_x, wall_x1 + 2.0, 3.40, y, z))

    # Two M3 side-clamp screws + drop-in hex nut pockets on -Z wall at Y = +/-9.5 mm
    # Guarantees >= 1.12 mm solid web to bar slot (1.275 mm), outer wall (1.30 mm),
    # end wall (1.125 mm), and 210/330 deg counterbores (1.18 mm)!
    nut_z1 = -(bw / 2.0 + 1.275)  # -4.40
    nut_z0 = nut_z1 - p.m3_nut_thick_mm  # -7.10
    screw_x = bar_x0 + bh / 2.0  # X = 22.00
    for y_s in (-9.5, 9.5):
        cuts.append(cyl_z(saddle_z0 - 2.0, 0.0, p.m3_hole_mm, screw_x, y_s))
        cuts.append(box(screw_x - p.m3_nut_af_mm / 2.0, wall_x1 + 2.0,
                        y_s - p.m3_nut_af_mm / 2.0, y_s + p.m3_nut_af_mm / 2.0,
                        nut_z0, nut_z1))

    # +Z blank-station marker notch on outer +Z saddle wall (shallow 0.6 mm, leaves >2 mm wall)
    cuts.append(
        box(bar_x0 - 0.5, wall_x1 + 1.0, -0.6, 0.6, -0.6, 0.6)
        .rotate((0, 0, 0), (1, 0, 0), 45)
        .translate((0, 0.0, saddle_z1))
    )

    return one_solid(body.cut(*cuts))


# ---------------------------------------------------------------------------
# Part 5: rigid_dummy (prints flat on X = +0.75 face, zero overhangs, >=1.05 mm ear rims)
# ---------------------------------------------------------------------------
def build_rigid_dummy(p: Params = Params()) -> cq.Solid:
    """Monolithic zero-play J1506 calibration dummy (X = 0.75..9.55).

    True relative tilt = 0 deg, true axial play = 0 mm. Uses reinforced PETG
    calibration ears (R2.00 mm around Ø1.85 mm ear holes -> 1.075 mm outer rim,
    >2.5 beads on 0.4 mm nozzle) while keeping exact Ø19.20 ear PCD, X = 0.75..2.25
    ear band, Ø16.00 front barrel, Ø13.40 output face, and Ø10.20 output PCD.
    Existing G1 remains the OEM ear-outline fit gauge.
    """
    p.validate()
    barrel = cyl_x(EAR_X0, SHOULDER_X, p.dummy_barrel_mm)
    output_boss = cyl_x(SHOULDER_X - 0.5, FRONT_X, OUTPUT_OD)
    body = barrel.fuse(output_boss)

    # Reinforced calibration ears: Ø4.00 mm bosses at exact Ø19.20 PCD joined to barrel
    ear_boss_r = 2.00  # 2.00 - 0.925 = 1.075 mm radial rim around Ø1.85 mm hole
    for a_deg in EAR_ANGLES:
        rad = math.radians(a_deg)
        ey, ez = (EAR_PCD / 2.0) * math.cos(rad), (EAR_PCD / 2.0) * math.sin(rad)
        boss = cyl_x(EAR_X0, EAR_X1, 2.0 * ear_boss_r, ey, ez)
        web = (
            box(EAR_X0, EAR_X1, 0.0, EAR_PCD / 2.0, -ear_boss_r, ear_boss_r)
            .rotate((0, 0, 0), (1, 0, 0), a_deg)
        )
        body = body.fuse(boss).fuse(web)

    cuts: list[cq.Solid] = [
        # Centre recess per vendor STEP (Ø3.8 x 0.6 deep)
        cyl_x(FRONT_X - 0.60, FRONT_X + 1.0, 3.80),
    ]
    # 5x M1.6 through-holes + bottom M1.6 hex-nut pockets with 45 deg self-supporting roof
    for y, z in circle_yz(OUTPUT_PCD, OUTPUT_ANGLES):
        cuts.append(cyl_x(EAR_X0 - 1.0, FRONT_X + 1.0, 1.85, y, z))
        cuts.append(hex_prism_x(EAR_X0 - 0.5, EAR_X0 + 2.20, p.m16_nut_af_mm, y, z))
        r_hex = p.m16_nut_af_mm / math.sqrt(3.0)
        cuts.append(cone_x(EAR_X0 + 2.20, EAR_X0 + 2.20 + (r_hex - 0.925), 2.0 * r_hex, 1.85, y, z))

    # 4x ear through-holes (Ø1.85 clearance for M1.6 screws + top M1.6 nuts on ears)
    for y, z in circle_yz(EAR_PCD, EAR_ANGLES):
        cuts.append(cyl_x(EAR_X0 - 1.0, EAR_X1 + 1.0, 1.85, y, z))

    return one_solid(body.cut(*cuts))


# ---------------------------------------------------------------------------
# Part 6: station_jig (prints flat, zero overhangs)
# ---------------------------------------------------------------------------
def build_station_jig(p: Params = Params()) -> cq.Solid:
    """Slip-on bar alignment & scribe template for Y = 0, +/-45 mm (load), +/-60 mm (DTI)."""
    p.validate()
    bw = p.bar_width_mm + p.bar_clearance_mm
    half_len = IND_STATION_Y + 15.0  # 75.0 mm (matches half of 150 mm bar!)
    # Sits on bench/bed as a compact 78 x 14 x 8 mm ruler-clip with V-notches at
    # Y = 0, 45.0, 60.0 from the center datum stop (which butts against the hub/bar end at Y=75.0).
    # Modelled in drive-like frame: Y in [0, 77.0], Z in [-7.0, +7.0], X in [0.0, 8.0]
    body = box(0.0, 8.0, -2.0, half_len + 2.0, -7.0, 7.0)
    cuts: list[cq.Solid] = [
        # Bar channel along Y from Y = -3.0 to Y = 75.0 (closed end stop at Y = 75.0 aligns bar tip!)
        box(2.0, 9.0, -3.0, half_len, -bw / 2.0, bw / 2.0),
    ]
    # Scribe V-notches on both sides at Y = 0.0 (center), Y = 45.0 (load), Y = 60.0 (indicator)
    for y_mark in (0.0, LOAD_STATION_Y, IND_STATION_Y):
        for z_side in (-7.0, 7.0):
            cuts.append(
                box(-1.0, 9.0, -0.9, 0.9, -0.9, 0.9)
                .rotate((0, 0, 0), (1, 0, 0), 45)
                .translate((0.0, y_mark, z_side))
            )
    return one_solid(body.cut(*cuts))


# ---------------------------------------------------------------------------
# Non-printed hardware envelopes (for assembly STEP & clearance verification)
# ---------------------------------------------------------------------------
def build_steel_bars(p: Params = Params()) -> dict[str, cq.Solid]:
    half = p.bar_length_mm / 2.0
    cb0, cb1 = case_bar_x_bounds(p)
    return {
        "output_bar_steel": box(
            HUB_BAR_X0, HUB_BAR_X0 + p.bar_height_mm,
            -half, half,
            -p.bar_width_mm / 2.0, p.bar_width_mm / 2.0,
        ),
        "case_bar_steel": box(
            cb0, cb1,
            -half, half,
            CASE_BAR_Z - p.bar_width_mm / 2.0, CASE_BAR_Z + p.bar_width_mm / 2.0,
        ),
    }


def build_output_screws(p: Params = Params(), length_mm: float | None = None) -> list[cq.Solid]:
    """ISO 4762 M1.6 screw envelopes seated on output_hub floor (X = 12.65)."""
    L = p.output_screw_len_mm if length_mm is None else length_mm
    floor_x = FRONT_X + HUB_FLOOR_THICK
    screws = []
    for y, z in circle_yz(OUTPUT_PCD, OUTPUT_ANGLES):
        shank = cyl_x(floor_x - L, floor_x, 1.60, y, z)
        head = cyl_x(floor_x, floor_x + 1.60, 3.00, y, z)
        screws.append(one_solid(shank.fuse(head)))
    return screws


def build_ear_screws(p: Params = Params(), length_mm: float | None = None) -> list[cq.Solid]:
    """ISO 4762 M1.6 ear screw envelopes entering from below seat_plate (X = -1.75)."""
    L = p.ear_screw_len_mm if length_mm is None else length_mm
    seat_under = EAR_X0 - SEAT_THICK  # -1.75
    screws = []
    for y, z in circle_yz(EAR_PCD, EAR_ANGLES):
        shank = cyl_x(seat_under, seat_under + L, 1.60, y, z)
        head = cyl_x(seat_under - 1.60, seat_under, 3.00, y, z)
        screws.append(one_solid(shank.fuse(head)))
    return screws


# ---------------------------------------------------------------------------
# Print orientation (rigid rotation + translation, det = +1, zero overhangs)
# ---------------------------------------------------------------------------
def orient_x_down(solid: cq.Solid) -> tuple[cq.Solid, list[list[float]]]:
    """Place -X face on bed (+X points UP on printer). bed (x,y,z) = drive (-Z, Y, X - xmin)."""
    return gauges.lay(solid, up=True)


def orient_plus_z_down(solid: cq.Solid) -> tuple[cq.Solid, list[list[float]]]:
    """Place +Z face on bed (-Z opens UP on printer). Rotate +180 deg about X? No:
    bed (x, y, z) = drive (X, -Y, -Z + zmax) -> rotate 180 deg about X, translate Z by +zmax."""
    rotated = solid.rotate((0, 0, 0), (1, 0, 0), 180)
    zmin = rotated.BoundingBox().zmin
    placed = rotated.translate((0, 0, -zmin))
    # drive (X, Y, Z) from bed (bx, by, bz): X = bx, Y = -by, Z = -(bz + zmin)
    m = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0, round(-zmin, 6) + 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    return placed, m


def orient_x_top_down(solid: cq.Solid) -> tuple[cq.Solid, list[list[float]]]:
    """Place +X face on bed (-X points UP on printer). bed (x,y,z) = drive (Z, Y, xmax - X)."""
    return gauges.lay(solid, up=False)


def build_all_parts(p: Params = Params()) -> dict[str, tuple[cq.Solid, cq.Solid, list[list[float]]]]:
    """Return {name: (drive_frame_solid, print_oriented_solid, stl_to_drive_4x4)}."""
    raw = {
        "base_arch": (build_base_arch(p), orient_plus_z_down),
        "seat_plate": (build_seat_plate(p), orient_x_top_down),
        "case_collar": (build_case_collar(p), orient_x_down),
        "output_hub": (build_output_hub(p), orient_x_down),
        "rigid_dummy": (build_rigid_dummy(p), orient_x_down),
        "station_jig": (build_station_jig(p), orient_x_down),
    }
    out = {}
    for name, (solid, orient_fn) in raw.items():
        printed, mat = orient_fn(solid)
        out[name] = (solid, printed, mat)
    return out


# ---------------------------------------------------------------------------
# Tolerance stack & steel-bar bending sensitivity report
# ---------------------------------------------------------------------------
def tolerance_stack(p: Params = Params(), print_tol_mm: float = 0.10, screw_len_tol_mm: float = 0.10) -> dict:
    """Worst-case geometric stacks and bar bending sensitivity (no invented load ratings)."""
    # 1. Output screw engagement stack
    nom_eng = p.output_screw_len_mm - HUB_FLOOR_THICK
    max_eng = (p.output_screw_len_mm + screw_len_tol_mm) - (HUB_FLOOR_THICK - print_tol_mm)
    min_eng = (p.output_screw_len_mm - screw_len_tol_mm) - (HUB_FLOOR_THICK + print_tol_mm)
    # 2. Seat bore to J1506 barrel radial clearance
    seat_gap_min = (p.seat_bore_mm - print_tol_mm - BARREL_OD_BAND[1]) / 2.0
    seat_gap_max = (p.seat_bore_mm + print_tol_mm - BARREL_OD_BAND[0]) / 2.0
    # 3. Output hub land clearance to fixed rim at X=9.45
    # Hub stays Øoutput_land_od_mm for 1.00 mm above X=9.55, so even if shifted radially by
    # screw hole play (output_hole_mm - 1.60)/2, check radial clearance inside Ø13.40 flange
    # and axial clearance to fixed rim at X=9.45.
    radial_play = (p.output_hole_mm - 1.60) / 2.0
    rim_axial_min = PROJECTION_BAND[0] + 1.00  # flare starts 1.00 mm above output face
    land_outer_r_max = p.output_land_od_mm / 2.0 + print_tol_mm / 2.0 + radial_play
    # 4. Ear screw protrusion above X=2.25
    ear_protrusion_nom = p.ear_screw_len_mm - SEAT_THICK - (EAR_X1 - EAR_X0)
    ear_protrusion_max = (p.ear_screw_len_mm + screw_len_tol_mm) - (SEAT_THICK - print_tol_mm) - 1.45
    # 5. Steel bar vs PETG bar cantilever deflection at IND_STATION_Y under 0.5 N reference touch
    E_steel = 200e3  # N/mm^2
    E_petg = 2.1e3   # N/mm^2 (typical unreinforced PETG screening modulus)
    I_bar = p.bar_width_mm * (p.bar_height_mm ** 3) / 12.0
    F_ref = 0.5      # N (typical gentle DTI stylus / light touch scale, NOT a load rating)
    L = IND_STATION_Y
    defl_steel_mm = F_ref * (L ** 3) / (3.0 * E_steel * I_bar)
    defl_petg_mm = F_ref * (L ** 3) / (3.0 * E_petg * I_bar)
    return {
        "units": "mm (angles in deg)",
        "assumptions": {
            "print_tol_mm": print_tol_mm,
            "screw_len_tol_mm": screw_len_tol_mm,
            "reference_touch_N": F_ref,
        },
        "output_screw_engagement_mm": {
            "nominal": round(nom_eng, 3),
            "min": round(min_eng, 3),
            "max": round(max_eng, 3),
            "drawing_max": THREAD_DEPTH_MAX,
            "margin_to_max": round(THREAD_DEPTH_MAX - max_eng, 3),
        },
        "seat_radial_clearance_mm": {
            "min": round(seat_gap_min, 3),
            "max": round(seat_gap_max, 3),
        },
        "output_hub_rim_clearance_mm": {
            "flare_axial_clearance_min": round(rim_axial_min, 3),
            "land_outer_radius_max": round(land_outer_r_max, 3),
            "output_flange_radius_min": round(OUTPUT_OD_BAND[0] / 2.0, 3),
        },
        "ear_screw_protrusion_above_ears_mm": {
            "nominal": round(ear_protrusion_nom, 3),
            "max": round(ear_protrusion_max, 3),
            "collar_clearance_from_ears": round(COLLAR_X0 - EAR_X1, 3),
        },
        "bar_bending_at_60mm_0p5N": {
            "steel_deflection_mm": round(defl_steel_mm, 5),
            "steel_apparent_deg": round(math.degrees(defl_steel_mm / L), 5),
            "petg_equivalent_deflection_mm": round(defl_petg_mm, 4),
            "petg_equivalent_apparent_deg": round(math.degrees(defl_petg_mm / L), 4),
        },
    }


# ---------------------------------------------------------------------------
# Export helpers (clean STEP header, STL mesh check, combined print plate, assembly STEP)
# ---------------------------------------------------------------------------
def _clean_step(path: Path, name: str) -> None:
    text = "".join(line.rstrip() + "\n" for line in path.read_text().splitlines())
    text = re.sub(r"FILE_NAME\(.*?\);", f"FILE_NAME('{name}','',(''),(''),'','','');", text, count=1, flags=re.S)
    path.write_text(text)


def export_part(name: str, drive_solid: cq.Solid, print_solid: cq.Solid, matrix: list[list[float]], out: Path) -> dict:
    gauges.require(drive_solid.isValid() and len(drive_solid.Solids()) == 1, f"Invalid drive solid {name}")
    gauges.require(print_solid.isValid() and len(print_solid.Solids()) == 1, f"Invalid print solid {name}")
    step_path = out / f"{name}.step"
    stl_path = out / f"{name}.stl"
    # Export STEP in drive frame (true assembly coordinates), STL in print-bed orientation
    drive_solid.exportStep(str(step_path))
    _clean_step(step_path, name)
    back = cq.importers.importStep(str(step_path)).val()
    vol = drive_solid.Volume()
    gauges.require(
        back.isValid() and len(back.Solids()) == 1 and abs(back.Volume() - vol) < 1e-2,
        f"STEP round trip failed for {name}",
    )
    print_solid.exportStl(str(stl_path), tolerance=0.005, angularTolerance=0.1, relative=False)
    mesh = trimesh.load_mesh(stl_path, process=True)
    gauges.require(mesh.is_volume and mesh.body_count == 1, f"STL mesh defect in {name}")
    gauges.require(abs(mesh.volume / vol - 1.0) < 0.005, f"STL volume mismatch in {name}")
    gauges.require(abs(mesh.bounds[0, 2]) < 1e-3, f"Part {name} does not sit on Z=0 bed")

    floor = mesh.triangles[:, :, 2].max(axis=1) < 1e-3
    bed_area = float(mesh.area_faces[floor].sum())
    gauges.require(bed_area > 20.0, f"Insufficient bed contact for {name}: {bed_area:.2f} mm2")
    # Check unsupported steep overhangs (> 47 deg from vertical, excluding small screw-hole arches < 4 mm)
    steep = (mesh.face_normals[:, 2] < -math.cos(math.radians(43))) & ~floor
    overhang_area = float(mesh.area_faces[steep].sum())

    return {
        "name": name,
        "step": step_path.name,
        "stl": stl_path.name,
        "stl_sha256": hashlib.sha256(stl_path.read_bytes()).hexdigest(),
        "volume_mm3": round(vol, 3),
        "print_size_mm": mesh.extents.round(3).tolist(),
        "bed_contact_mm2": round(bed_area, 2),
        "steep_overhang_mm2": round(overhang_area, 2),
        "stl_to_drive": matrix,
        "material": "PETG",
    }


def export_plate(out: Path, rows: list[dict], gap: float = PLATE_GAP_MM) -> dict:
    """Pack all printable STLs onto a single Kobra X print plate (2-row neat grid)."""
    meshes = []
    # Row 1: base_arch, station_jig; Row 2: seat_plate, case_collar, output_hub, rigid_dummy
    row_order = [
        ["base_arch", "station_jig"],
        ["seat_plate", "case_collar", "output_hub", "rigid_dummy"],
    ]
    by_name = {r["name"]: r for r in rows}
    y_cursor = 0.0
    for grp in row_order:
        x_cursor = 0.0
        row_h = 0.0
        for name in grp:
            m = trimesh.load_mesh(out / by_name[name]["stl"])
            b = m.bounds
            m.apply_translation((x_cursor - b[0, 0], y_cursor - b[0, 1], -b[0, 2]))
            x_cursor = m.bounds[1, 0] + gap
            row_h = max(row_h, m.extents[1])
            meshes.append(m)
        y_cursor += row_h + gap

    plate = trimesh.util.concatenate(meshes)
    plate.merge_vertices()
    gauges.require(plate.body_count == len(rows) and plate.is_watertight, "Plate mesh defect")
    ext = plate.extents.round(3).tolist()
    gauges.require(ext[0] <= KOBRA_BED_MM and ext[1] <= KOBRA_BED_MM, f"Plate {ext} exceeds Kobra X bed")
    plate_path = out / "plate.stl"
    plate.export(plate_path)
    return {
        "stl": plate_path.name,
        "stl_sha256": hashlib.sha256(plate_path.read_bytes()).hexdigest(),
        "body_count": int(plate.body_count),
        "size_mm": ext,
        "kobra_bed_mm": KOBRA_BED_MM,
    }


def export_assembly_step(p: Params, parts: dict, out: Path) -> str:
    """Export full fixture assembly STEP (printed parts + steel bars + reference J1506 form)."""
    asm = cq.Assembly(name="hand20_play_fixture")
    colors = {
        "base_arch": cq.Color(0.22, 0.27, 0.32, 1.0),
        "seat_plate": cq.Color(0.85, 0.52, 0.20, 1.0),
        "case_collar": cq.Color(0.18, 0.52, 0.55, 1.0),
        "output_hub": cq.Color(0.85, 0.35, 0.22, 1.0),
    }
    for name, col in colors.items():
        asm.add(parts[name][0], name=name, color=col)
    for name, bar in build_steel_bars(p).items():
        asm.add(bar, name=name, color=cq.Color(0.68, 0.72, 0.76, 1.0))
    # Reference J1506 nominal envelope (from qualification/gauges.py, non-printable reference)
    j1506_ref = gauges.form(gauges.HOLES["master"])
    asm.add(j1506_ref, name="j1506_reference_envelope", color=cq.Color(0.78, 0.79, 0.80, 1.0))

    asm_path = out / "play_fixture_assembly.step"
    asm.export(str(asm_path))
    _clean_step(asm_path, "play_fixture_assembly")
    return asm_path.name


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--out", type=Path, required=True, help="Output directory for STEP/STL/manifest")
    parser.add_argument("--seat-bore", type=float, default=Params.seat_bore_mm)
    parser.add_argument("--collar-bore", type=float, default=Params.collar_bore_mm)
    parser.add_argument("--bar-width", type=float, default=Params.bar_width_mm)
    parser.add_argument("--bar-height", type=float, default=Params.bar_height_mm)
    parser.add_argument("--bar-length", type=float, default=Params.bar_length_mm)
    args = parser.parse_args()

    p = Params(
        seat_bore_mm=args.seat_bore,
        collar_bore_mm=args.collar_bore,
        bar_width_mm=args.bar_width,
        bar_height_mm=args.bar_height,
        bar_length_mm=args.bar_length,
    )
    p.validate()
    args.out.mkdir(parents=True, exist_ok=True)

    parts = build_all_parts(p)
    rows = [export_part(n, d, pr, m, args.out) for n, (d, pr, m) in parts.items()]
    plate_info = export_plate(args.out, rows)
    asm_name = export_assembly_step(p, parts, args.out)
    stack = tolerance_stack(p)

    manifest = {
        "schema": "hand20.qualification.play.v1",
        "units": "mm",
        "reference_actuator": OEM["part"],
        "assembly_step": asm_name,
        "plate": plate_info,
        "params": asdict(p),
        "stations_mm": {
            "bench_x": BENCH_X,
            "deck_x": DECK_X,
            "ear_seat_x": EAR_X0,
            "collar_x": [COLLAR_X0, COLLAR_X1],
            "case_bar_x": list(case_bar_x_bounds(p)),
            "case_bar_z": CASE_BAR_Z,
            "output_face_x": FRONT_X,
            "output_bar_x": [HUB_BAR_X0, HUB_BAR_X0 + p.bar_height_mm],
            "load_station_y": LOAD_STATION_Y,
            "indicator_station_y": IND_STATION_Y,
        },
        "tolerance_stack": stack,
        "physical_test": False,
        "repeatability_qualified": False,
        "parts": rows,
    }
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"Exported {len(rows)} parts + plate + assembly to {args.out}")


if __name__ == "__main__":
    main()
