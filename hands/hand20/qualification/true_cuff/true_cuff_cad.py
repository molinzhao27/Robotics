"""Swappable two-piece split wrist at the real slim/palm.py::cuff_tongue() station.

COLD UNPOWERED STAND-IN ONLY — no motors, no wiring, no load/grip certification.

Replaces ONLY the passive mockup `wrist` (`Y in [-25.0, +3.2]`) with a two-piece
split wrist (`true_cuff_wrist_proximal` + `true_cuff_wrist_distal`) split right
at the mid-plane of the OEM bead groove (`Y = -2.60 mm`).

Why split at Y = -2.60 mm?
  1. A rigid closed-ring `cuff_tongue()` (inner bead 55.0 x 24.0 R7.0) cannot
     pass over the 60.0 x 29.0 wrist from -Y or the ~90 mm palm from +Y.
  2. Splitting at Y = -2.60 lets `proximal` enter from -Y (neck 56.1 x 25.1 <
     rim bore 57.2 x 26.2) and `distal` enter from +Y (neck 56.1 x 25.1 < rim
     bore 57.2 x 26.2), capturing even a zero-stretch rigid cuff at exact
     Y_offset = 0.00 mm while remaining removable via only the 2x existing
     M3x16 `wrist_screw_a/b` screws.
  3. Printing `proximal` standing on Y = -25.0 and `distal` upside-down on
     Y = +3.20 makes every outer groove step go inward (zero overhangs, zero
     supports) and opens the centering spigot pocket upward on `distal`.
  4. All 21 other already-sliced plates (`palm`, `stand`, 15 digit links,
     5 swept tips) and all 26 M3 fasteners / locknuts remain 100% unchanged.
"""
from __future__ import annotations

import hashlib
import json
import sys
from math import sqrt
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.gp import gp_Trsf
from OCP.OSD import OSD_Parallel, OSD_ThreadPool

OSD_Parallel.SetUseOcctThreads_s(True)
OSD_ThreadPool.DefaultPool_s().Init(1)

HERE = Path(__file__).resolve().parent
_CANDIDATE = HERE.parents[1]
if (_CANDIDATE / 'slim' / 'palm.py').exists() and str(_CANDIDATE) not in sys.path:
    sys.path.insert(0, str(_CANDIDATE))

from slim import palm as SP

HAND20 = Path(SP.__file__).resolve().parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'
if str(MOCKUP) not in sys.path:
    sys.path.insert(0, str(MOCKUP))

import cad as MC

FIT = json.loads((MOCKUP / 'fit.json').read_text())

# Shared wrist envelope and stations (palm world frame: +Y distal, +Z dorsal).
WRIST_W, WRIST_H, WRIST_R = SP.WRIST          # 60.0, 29.0, 9.5
WRIST_Y0, WRIST_Y1 = MC.WRIST_Y               # -25.0, +3.2
JOIN_X, JOIN_HEAD, JOIN_NUT = MC.JOIN_X, MC.JOIN_HEAD, MC.JOIN_NUT  # 14.0, -4.0, 7.6

# Real slim/palm.py::cuff_tongue() station (0.00 mm axial shift!).
CUFF_SHIFT_Y = 0.00
SHOULDER_Y = SP.SHOULDER_Y                    # -4.15 mm (axial stop below rim Y=-3.80)
SPLIT_Y = -2.60                               # Mid-plane of OEM bead Y in [-3.10, -2.10]

# Explicit FDM clearances (no 0.035 mm pinch gaps).
FDM_NECK_CLEAR_MM = 0.55                      # Radial clearance to rim bore (0.35 mm to screw pads)
FDM_BEAD_CLEAR_MM = 0.45                      # Radial clearance to bead inner opening (55 x 24 R7)
FDM_AXIAL_GROOVE_CLEAR_MM = 0.30              # Axial clearance per side of bead [-3.10, -2.10]
FDM_KEY_CLEAR_MM = 0.45                       # Per-side clearance around -X anti-rotation key

NECK_INSET = SP.CUFF_T + FDM_NECK_CLEAR_MM    # 1.40 + 0.55 = 1.95 -> 56.10 x 25.10 R7.55
BEAD_INSET = 2.50 + FDM_BEAD_CLEAR_MM         # 2.50 + 0.45 = 2.95 -> 54.10 x 23.10 R6.55
GROOVE_Y0 = -3.10 - FDM_AXIAL_GROOVE_CLEAR_MM # -3.40 mm
GROOVE_Y1 = -2.10 + FDM_AXIAL_GROOVE_CLEAR_MM # -1.80 mm

# Proximal <-> Distal radial centering spigot & socket (explicit FDM slip fit).
SPIGOT_W, SPIGOT_H, SPIGOT_R = 44.0, 15.0, 4.5
SPIGOT_LEN = 2.00                             # Protrudes from Y=-2.60 to Y=-0.60
SPIGOT_CHAMFER = 0.40
SPIGOT_RADIAL_CLEAR_MM = 0.20                 # Default FDM radial slip fit per side
SPIGOT_AXIAL_CLEAR_MM = 0.30                  # Pocket bottom clearance so Y=-2.60 is sole axial datum

# Coupon test offsets (mm per side) for explicit PETG printer calibration.
COUPON_OFFSETS_MM = (0.15, 0.20, 0.25)

# Print bed orientations (map part local bed-normal to -Z, flat on bed):
# Proximal prints standing on Y = -25.0 (+Y -> +Z bed).
PROXIMAL_DOWN = np.array([[1., 0., 0., 0.], [0., 0., -1., 0.], [0., 1., 0., 0.], [0., 0., 0., 1.]])
# Distal prints upside-down on Y = +3.20 (-Y -> +Z bed), so spigot pocket opens upward.
DISTAL_DOWN = np.array([[1., 0., 0., 0.], [0., 0., 1., 0.], [0., -1., 0., 0.], [0., 0., 0., 1.]])
IDENTITY = np.eye(4)


def _place(s: cq.Shape, T: np.ndarray) -> cq.Shape:
    t = gp_Trsf()
    t.SetValues(*np.asarray(T, float)[:3].ravel().tolist())
    return s.moved(cq.Location(t))


def _rrect_prism(y0: float, y1: float, w: float, h: float, r: float) -> cq.Shape:
    """Rounded XZ rectangle extruded along +Y from y0 to y1."""
    return (
        cq.Workplane('XZ', origin=(0.0, y0, 0.0))
        .rect(w, h)
        .extrude(-(y1 - y0))
        .edges('|Y')
        .fillet(r)
        .val()
    )


def _inset_prism(y0: float, y1: float, inset: float) -> cq.Shape:
    return _rrect_prism(y0, y1, WRIST_W - 2.0 * inset, WRIST_H - 2.0 * inset, WRIST_R - inset)


def _keyway_cut() -> cq.Shape:
    """-X anti-rotation keyway with explicit FDM_KEY_CLEAR_MM around cuff_tongue() key."""
    # OEM key: X in [-29.0, -27.2], Y in [-3.6, -0.2], Z in [-2.8, +2.8].
    x_in = -27.20 + FDM_KEY_CLEAR_MM          # -26.75
    x_out = -WRIST_W / 2.0 - 1.0              # -31.0
    z_half = 2.80 + FDM_KEY_CLEAR_MM          # 3.25
    y0 = SHOULDER_Y                           # -4.15
    y1 = -0.20 + FDM_KEY_CLEAR_MM             # +0.25
    return cq.Solid.makeBox(x_in - x_out, y1 - y0, 2.0 * z_half, cq.Vector(x_out, y0, -z_half))


def _one(s: cq.Shape, name: str) -> cq.Shape:
    solids = [x for x in s.clean().Solids()]
    if len(solids) != 1:
        raise ValueError(f'{name}: expected 1 solid, got {len(solids)}')
    return solids[0]


def build_wrist_proximal(
    *,
    neck_clear: float = FDM_NECK_CLEAR_MM,
    bead_clear: float = FDM_BEAD_CLEAR_MM,
    spigot_w: float = SPIGOT_W,
    spigot_h: float = SPIGOT_H,
) -> cq.Shape:
    """Lower half of swappable split wrist (Y in [-25.0, -2.60] + centering spigot to -0.60).

    Preserves the exact 4x (+-18, +-8) arm/stand bores, side-entry M3 locknut slots,
    and 2x (+-14, 0) wrist-to-palm counterbores/bridges of stock slim/mockup/cad.py::wrist().
    """
    neck_in = SP.CUFF_T + neck_clear
    bead_in = 2.50 + bead_clear

    # 1. Main wrist body (Y=-25.0..-4.15), lower neck (-4.15..-3.40), lower bead groove (-3.40..-2.60)
    base = _inset_prism(WRIST_Y0, SHOULDER_Y, 0.0)
    lower_neck = _inset_prism(SHOULDER_Y, GROOVE_Y0, neck_in)
    lower_bead = _inset_prism(GROOVE_Y0, SPLIT_Y, bead_in)

    # 2. Radial centering spigot protruding from Y = -2.60 to Y = -0.60 with top lead-in chamfer.
    spigot = _rrect_prism(SPLIT_Y, SPLIT_Y + SPIGOT_LEN, spigot_w, spigot_h, SPIGOT_R)
    top_edges = [e for e in spigot.Edges() if e.BoundingBox().ymin > SPLIT_Y + SPIGOT_LEN - 1e-4]
    spigot = spigot.chamfer(SPIGOT_CHAMFER, None, top_edges)

    s = base.fuse(lower_neck, lower_bead, spigot).clean()

    # 3. -X anti-rotation keyway (lower portion below SPLIT_Y)
    s = s.cut(_keyway_cut())

    # 4. Exact stock 2x wrist-to-palm screws at (+-14, 0) and 4x arm/stand screws at (+-18, +-8)
    Y_AXIS = cq.Vector(0, 1, 0)
    r_hole = FIT['hole'] / 2.0        # 1.70 mm
    r_cbore = FIT['head_bore'] / 2.0  # 3.10 mm
    a_nut = FIT['nut_af'] / 2.0       # 2.85 mm
    for sx in (-1.0, 1.0):
        # Through-bore + counterbore up to JOIN_HEAD = -4.0 + sacrificial bridge steps
        s = s.cut(cq.Solid.makeCylinder(r_hole, 30.0, cq.Vector(sx * JOIN_X, WRIST_Y0 - 1.0, 0.0), Y_AXIS))
        s = s.cut(cq.Solid.makeCylinder(r_cbore, JOIN_HEAD - WRIST_Y0 + 1.0,
                                        cq.Vector(sx * JOIN_X, WRIST_Y0 - 1.0, 0.0), Y_AXIS))
        d, D = FIT['hole'], FIT['head_bore']
        b1 = cq.Solid.makeBox(D, 0.20, d, cq.Vector(sx * JOIN_X - D / 2.0, JOIN_HEAD, -d / 2.0))
        b2 = cq.Solid.makeBox(d, 0.20, d, cq.Vector(sx * JOIN_X - d / 2.0, JOIN_HEAD + 0.20, -d / 2.0))
        s = s.cut(b1).cut(b2)
        # 4x arm/stand bores & side-entry M3 locknut slots (identical to stock wrist)
        for sz in (-1.0, 1.0):
            s = s.cut(cq.Solid.makeCylinder(r_hole, 15.0, cq.Vector(sx * 18.0, WRIST_Y0 - 1.0, sz * 8.0), Y_AXIS))
            z0, z1 = sorted((sz * (8.0 - 2.0 * a_nut / sqrt(3.0)), sz * 20.0))
            s = s.cut(cq.Solid.makeBox(2.0 * a_nut, 4.4, z1 - z0,
                                       cq.Vector(sx * 18.0 - a_nut, WRIST_Y0 + 4.4, z0)))

    # 5. Subtle 0.4 mm debossed stand-in ID on dorsal (+Z) flat below shoulder
    tag = cq.Workplane('XY').text('TC-P', 4.5, 0.8, combine=False).val()
    s = s.cut(_place(tag, np.array([[1., 0., 0., 0.], [0., 1., 0., -14.0], [0., 0., 1., WRIST_H / 2.0 - 0.4], [0., 0., 0., 1.]])))
    return _one(s, 'true_cuff_wrist_proximal')


def build_wrist_distal(
    *,
    neck_clear: float = FDM_NECK_CLEAR_MM,
    bead_clear: float = FDM_BEAD_CLEAR_MM,
    spigot_radial_clear: float = SPIGOT_RADIAL_CLEAR_MM,
    spigot_axial_clear: float = SPIGOT_AXIAL_CLEAR_MM,
) -> cq.Shape:
    """Upper half of swappable split wrist (Y in [-2.60, +3.20]).

    Captures the upper half of the OEM bead groove, provides the upper neck,
    mates flush against stock `palm` at Y = +3.20, and centers on `proximal`'s
    spigot with explicit FDM radial/axial clearance.
    """
    neck_in = SP.CUFF_T + neck_clear
    bead_in = 2.50 + bead_clear

    # 1. Upper bead groove (-2.60..-1.80) + upper neck (-1.80..+3.20)
    upper_bead = _inset_prism(SPLIT_Y, GROOVE_Y1, bead_in)
    upper_neck = _inset_prism(GROOVE_Y1, WRIST_Y1, neck_in)
    s = upper_bead.fuse(upper_neck).clean()

    # 2. Radial centering socket opening downward at Y = -2.60 (prints opening UPWARD!)
    pw = SPIGOT_W + 2.0 * spigot_radial_clear
    ph = SPIGOT_H + 2.0 * spigot_radial_clear
    pr = SPIGOT_R + spigot_radial_clear
    pdepth = SPIGOT_LEN + spigot_axial_clear
    pocket = _rrect_prism(SPLIT_Y - 0.5, SPLIT_Y + pdepth, pw, ph, pr)
    s = s.cut(pocket)

    # 3. -X anti-rotation keyway (upper portion above SPLIT_Y)
    s = s.cut(_keyway_cut())

    # 4. 2x M3 through-bores at (+-14, 0) for wrist_screw_a/b
    Y_AXIS = cq.Vector(0, 1, 0)
    r_hole = FIT['hole'] / 2.0
    for sx in (-1.0, 1.0):
        s = s.cut(cq.Solid.makeCylinder(r_hole, 10.0, cq.Vector(sx * JOIN_X, SPLIT_Y - 1.0, 0.0), Y_AXIS))

    return _one(s, 'true_cuff_wrist_distal')


def build_coupon_base() -> cq.Shape:
    """Explicit FDM clearance calibration coupon (base block with 3 spigot sockets + M3 bore).

    Prints flat on Z = 0. Three stepped test sockets along X at explicit radial
    clearances +0.15, +0.20 (CAD nominal), and +0.25 mm per side, plus a sample
    bead-groove/keyway wall and M3 through-bore + counterbore check.
    """
    # Base plate: 74 x 28 x 6.0 mm (Z in [0, 6.0])
    s = cq.Workplane('XY').box(74.0, 28.0, 6.0, centered=(True, True, False)).val()
    # Three 16 x 12 mm rounded sockets at X = -22, 0, +22 (depth 2.5 mm from top Z=6.0)
    for x, clr in zip((-22.0, 0.0, 22.0), COUPON_OFFSETS_MM):
        sock = (
            cq.Workplane('XY', origin=(x, -2.0, 3.5))
            .rect(14.0 + 2.0 * clr, 10.0 + 2.0 * clr)
            .extrude(3.0)
            .edges('|Z')
            .fillet(2.5 + clr)
            .val()
        )
        s = s.cut(sock)
        # Deboss label above each socket (15 / 20 / 25 for 0.15 / 0.20 / 0.25 mm)
        lbl = cq.Workplane('XY', origin=(x, 8.5, 5.5)).text(f'{int(round(clr * 100))}', 4.5, 0.8, combine=False).val()
        s = s.cut(lbl)
    # Sample M3 clearance bore (Ø3.4) + counterbore (Ø6.2) at (-32, 8) and (+32, 8)
    s = s.cut(cq.Solid.makeCylinder(FIT['hole'] / 2.0, 8.0, cq.Vector(-32.0, 8.5, -1.0)))
    s = s.cut(cq.Solid.makeCylinder(FIT['head_bore'] / 2.0, 3.0, cq.Vector(-32.0, 8.5, 3.5)))
    # Sample OEM bead groove channel on +Y edge at (+32, 8.5) (1.60 mm wide = 1.00 bead + 2x0.30 axial clear)
    s = s.cut(cq.Solid.makeBox(8.0, 1.60, 4.0, cq.Vector(28.0, 12.4, 2.5)))
    return _one(s, 'true_cuff_coupon_base')


def build_coupon_plug() -> cq.Shape:
    """Mating nominal spigot test plug (14.0 x 10.0 R2.5, 2.0 mm boss) for coupon calibration."""
    grip = (
        cq.Workplane('XY')
        .rect(20.0, 16.0)
        .extrude(4.0)
        .edges('|Z')
        .fillet(3.0)
        .val()
    )
    boss = (
        cq.Workplane('XY', origin=(0.0, 0.0, 4.0))
        .rect(14.0, 10.0)
        .extrude(2.0)
        .edges('|Z')
        .fillet(2.5)
        .val()
    )
    top_edges = [e for e in boss.Edges() if e.BoundingBox().zmin > 5.99]
    boss = boss.chamfer(0.4, None, top_edges)
    s = grip.fuse(boss).clean()
    # Center M3 clearance hole through plug
    s = s.cut(cq.Solid.makeCylinder(FIT['hole'] / 2.0, 8.0, cq.Vector(0.0, 0.0, -1.0)))
    return _one(s, 'true_cuff_coupon_plug')


def real_cuff_tongue() -> cq.Shape:
    """Real slim/palm.py::cuff_tongue() at its EXACT unshifted Y=0 station."""
    return SP.cuff_tongue()


def print_parts() -> dict[str, tuple[cq.Shape, np.ndarray, str]]:
    """Return {name: (shape_in_world_or_local, down_rotation, note)} for all PETG print parts."""
    return {
        'true_cuff_wrist_proximal': (
            build_wrist_proximal(),
            PROXIMAL_DOWN,
            'Swappable split wrist lower half (Y=-25..-2.6 + spigot); stands on Y=-25.0, support-free PETG',
        ),
        'true_cuff_wrist_distal': (
            build_wrist_distal(),
            DISTAL_DOWN,
            'Swappable split wrist upper half (Y=-2.6..+3.2); prints upside-down on Y=+3.20, support-free PETG',
        ),
        'true_cuff_coupon_base': (
            build_coupon_base(),
            IDENTITY,
            'Explicit FDM clearance coupon base (+0.15/+0.20/+0.25 mm radial sockets + M3 bore + bead slot)',
        ),
        'true_cuff_coupon_plug': (
            build_coupon_plug(),
            IDENTITY,
            'Explicit FDM clearance coupon mating spigot plug (14x10 R2.5 nominal boss)',
        ),
    }


def source_hash() -> str:
    h = hashlib.sha256((HERE / 'true_cuff_cad.py').read_bytes() + (MOCKUP / 'fit.json').read_bytes())
    h.update((HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes())
    return h.hexdigest()


if __name__ == '__main__':
    for name, (s, _, _) in print_parts().items():
        bb = s.BoundingBox()
        print(f'{name:28s} valid={s.isValid()} vol={s.Volume()/1000:.2f}cc '
              f'x=[{bb.xmin:.2f},{bb.xmax:.2f}] y=[{bb.ymin:.2f},{bb.ymax:.2f}] z=[{bb.zmin:.2f},{bb.zmax:.2f}]')
