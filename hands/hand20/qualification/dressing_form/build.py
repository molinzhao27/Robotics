"""Build the 1:1 printable Slim middle-finger cold knit dressing form for the current (option C) hand.

Unpowered, cold fitting aid for a SINGLE Slim middle-finger white knit /
stretch sleeve trial before any electronics purchase. Not a heat-press mandrel
(PETG HDT 69-78 C < Bemis 3415 120-130 C); cold donning & seam-marking only.

The outline comes from `sections.json`: the inner wall of the current Seam glove, filled out
where motors and wires need it. So a sleeve on this form has the shape it would have on the finger.

Coordinate conventions:
  - Middle-finger local frame (derived from slim.profile neutral):
      +X = ulnar / drive output, -X = radial / wire side
      +Y = distal along finger axis (0 = middle_mcp, 49.96 = PIP, 77.30 = DIP, 106.99 = outside of the glove tip)
      +Z = dorsal, -Z = palmar
  - Print-bed frame (upright, support-free, apex UP):
      x_bed = x_finger
      y_bed = z_finger   (+y_bed = dorsal)
      z_bed = y_finger + PLINTH_H   (Z_bed = 0 on flat plinth bottom, MCP at Z_bed = 12.0 mm)

Usage (from hands/hand20, single-threaded):
    python qualification/dressing_form/build.py --out <staging_dir>
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

import cadquery as cq  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire  # noqa: E402
from OCP.BRepCheck import BRepCheck_Analyzer  # noqa: E402
from OCP.BRepGProp import BRepGProp  # noqa: E402
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections  # noqa: E402
from OCP.GeomAPI import GeomAPI_Interpolate  # noqa: E402
from OCP.gp import gp_Pnt  # noqa: E402
from OCP.GProp import GProp_GProps  # noqa: E402
from OCP.TColgp import TColgp_HArray1OfPnt  # noqa: E402

from qualification.dressing_form import sections as S  # noqa: E402
from slim import profile as P  # noqa: E402
from slim.tipshape import FINGER_ALLOWANCE, FINGER_TIP_START  # noqa: E402

# Plinth & fabrication constants (mm)
PLINTH_H = 12.0          # Flat benchtop datum plinth height (MCP sits at Z_bed = 12.0 mm)
PLINTH_W = 44.0          # Caliper witness X-width of plinth
PLINTH_D = 38.0          # Caliper witness Y_bed (dorsal-palmar) depth of plinth
PLINTH_CHAMFER = 0.35    # Bottom elephant-foot chamfer at Z_bed = 0
GROOVE_DEPTH = 0.25      # Shallow tactile V-groove station marks on the back and palm faces (no snagging, no overhang)
GROOVE_HALF_W = 6.0      # They stay off the corners, where the motors are closest to the surface
GROOVE_HALF_H = 0.35     # Half-height of V-groove (45-deg self-supporting walls)

WIRE_NEG_X = -10.80                                              # limit for the wires behind the motors, solved wires reach -10.68
STATOR_NEG_X = -9.55                                             # rear of the motors themselves
HARD_POS_X = float(P.CONFIG["interface"]["head_limit_x"])        # +11.20 mm
HARD_HALF_Z = float(P.CONFIG["interface"]["seat_flat"])          # 8.90 mm

# Joint stations along middle-finger +Y axis (mm from middle_mcp origin)
_NEUTRAL = P.frames("neutral")
_T_MCP_INV = np.linalg.inv(_NEUTRAL["middle_mcp"])
Y_MCP = 0.0
Y_WEB = S.Y_WEB
Y_PIP = float((_T_MCP_INV @ _NEUTRAL["middle_pip"])[1, 3])       # 49.956 mm
Y_DIP = float((_T_MCP_INV @ _NEUTRAL["middle_dip"])[1, 3])       # 77.300 mm
Y_TIP_BASE = Y_DIP + float(FINGER_TIP_START)                     # 89.600 mm
L_DISTAL = float(P.CONFIG["digits"]["middle"]["lengths"][2])     # 29.687 mm
Y_HARD_APEX = Y_DIP + L_DISTAL - float(FINGER_ALLOWANCE)         # 104.987 mm
Y_GLOVE_APEX = Y_DIP + L_DISTAL                                  # 106.987 mm (outside of the glove tip)
Y_FORM_APEX = float(S.load()["sections"][-1][0])                 # 106.23 mm (inside of it, where the form ends)

# 4x4 transform mapping print-bed STL coordinates -> middle_mcp local coordinates
# x_finger = x_bed, y_finger = z_bed - PLINTH_H, z_finger = y_bed
STL_TO_MIDDLE = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, -PLINTH_H],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
]

SPEC: dict[str, Any] = {
    "kit_id": "hand20_slim_c_middle_dressing_form_221",
    "status": "unpowered_cold_fitting_aid_cad_only",
    "digit": "middle",
    "contract": P.CONFIG["schema"],
    "units": "mm",
    "printer": "Anycubic Kobra X",
    "nozzle_mm": 0.40,
    "material": "PETG (cold donning only; NEVER heat-press Bemis 3415 on PETG)",
    "supports": "none",
    "plinth_mm": {"width_x": PLINTH_W, "depth_z": PLINTH_D, "height": PLINTH_H, "bottom_chamfer": PLINTH_CHAMFER},
    "hard_wire_envelope_mm": {
        "x_neg_with_wire": WIRE_NEG_X,
        "x_pos_hard": HARD_POS_X,
        "z_half_hard": HARD_HALF_Z,
        "radial_clearance": S.ROOM,
    },
    "stations_y_mm": {
        "S0_MCP": round(Y_MCP, 3),
        "S1_WEB": round(Y_WEB, 3),
        "S2_PIP": round(Y_PIP, 3),
        "S3_DIP": round(Y_DIP, 3),
        "S4_TIP_BASE": round(Y_TIP_BASE, 3),
        "S5_HARD_APEX": round(Y_HARD_APEX, 3),
        "S6_FORM_APEX": round(Y_FORM_APEX, 3),
    },
    "outline": {k: S.load()[k] for k in ("schema", "glove_stl_sha256", "contacts_sha256")},
    "physical_test": False,
}


def volume(solid) -> float:
    """Volume with a stated accuracy. The quick default of `Volume()` is 4 % off on these long spline faces."""
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid.wrapped, g, 1e-5, False, False)
    return float(g.Mass())


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _bed(xz: np.ndarray, y_finger: float) -> np.ndarray:
    """Section points X, Z at one height, in print-bed coordinates."""
    return np.column_stack((xz, np.full(len(xz), y_finger + PLINTH_H)))


def _closed_wire(pts_xyz: np.ndarray):
    arr = TColgp_HArray1OfPnt(1, len(pts_xyz))
    for i, (x, y, z) in enumerate(pts_xyz, start=1):
        arr.SetValue(i, gp_Pnt(float(x), float(y), float(z)))
    interp = GeomAPI_Interpolate(arr, True, 1e-4)
    interp.Perform()
    edge = BRepBuilderAPI_MakeEdge(interp.Curve()).Edge()
    return BRepBuilderAPI_MakeWire(edge).Wire()


def section_pts(y_finger: float, *, include_wire: bool = True, grow: float = 0.0) -> np.ndarray:
    """Outline X, Z of the form at one height. Without the wire side it stops at the rear of the motors (negative control)."""
    q = S.outline(y_finger, grow)
    return q if include_wire else np.column_stack((np.maximum(q[:, 0], STATOR_NEG_X), q[:, 1]))


def section_profile(y_finger: float) -> tuple[float, float, float, float]:
    """Return (x_neg, x_pos, z_neg, z_pos) in middle-local mm at station y_finger."""
    q = section_pts(y_finger)
    return float(q[:, 0].min()), float(q[:, 0].max()), float(q[:, 1].min()), float(q[:, 1].max())


def _loft_sections(include_wire: bool = True) -> cq.Solid:
    """Build the main upright finger loft from Y=-3.5 (collar) to Y_FORM_APEX, straight from section to section."""
    builder = BRepOffsetAPI_ThruSections(True, True, 1e-4)
    for y, flare in [(-3.5, 3.5), *((row[0], 0.0) for row in S.load()["sections"])]:      # 45-deg flare into the plinth
        q = section_pts(max(0.0, y), include_wire=include_wire, grow=flare)
        builder.AddWire(_closed_wire(_bed(q, y)))
    builder.Build()
    if not builder.IsDone():
        raise RuntimeError("ThruSections loft failed for dressing form")
    return cq.Shape(builder.Shape()).Solids()[0]


def _build_plinth() -> cq.Solid:
    """Build freestanding 44 x 38 x 12 mm datum plinth with elephant-foot chamfer & axis notches."""
    # Chamfered oval/rounded-rect base at Z_bed = 0..PLINTH_H
    wp = (
        cq.Workplane("XY")
        .rect(PLINTH_W, PLINTH_D)
        .extrude(PLINTH_H)
        .edges("|Z")
        .fillet(8.0)
        .faces("<Z")
        .chamfer(PLINTH_CHAMFER)
        .faces(">Z")
        .chamfer(1.0)
    )
    plinth = wp.val()

    # Orientation witness notches on top rim of plinth (never touch the finger loft):
    #   +Y_bed (dorsal): 1 V-notch at x=0, y=+PLINTH_D/2
    #   -X_bed (wire-bulk side): 2 V-notches at x=-PLINTH_W/2, y=+/-4 mm
    #   +X_bed (output side): 1 V-notch at x=+PLINTH_W/2, y=0
    def v_notch(x: float, y: float, z0: float, z1: float, size: float = 1.6) -> cq.Solid:
        box = cq.Solid.makeBox(size, size, z1 - z0, (-size / 2, -size / 2, z0))
        return box.rotate((0, 0, 0), (0, 0, 1), 45.0).translate((x, y, 0.0))

    notches = [
        v_notch(0.0, PLINTH_D / 2, 2.0, PLINTH_H + 1.0),          # Dorsal (+Z_finger)
        v_notch(-PLINTH_W / 2, -4.0, 2.0, PLINTH_H + 1.0),        # Wire-bulk (-X_finger) double tick
        v_notch(-PLINTH_W / 2, +4.0, 2.0, PLINTH_H + 1.0),
        v_notch(+PLINTH_W / 2, 0.0, 2.0, PLINTH_H + 1.0),         # Output (+X_finger) single tick
    ]
    for n in notches:
        plinth = plinth.cut(n)
    return plinth.clean().Solids()[0]


def _station_groove_cutters() -> list[cq.Solid]:
    """V-grooves on the back and palm faces at the 5 hand-marked stations, with 45-deg self-supporting walls."""
    cutters: list[cq.Solid] = []
    for y_st in (Y_MCP, Y_WEB, Y_PIP, Y_DIP, Y_TIP_BASE):
        q = section_pts(y_st)
        mid = q[np.abs(q[:, 0]) <= GROOVE_HALF_W]
        for sign in (1.0, -1.0):
            face = sign * float((sign * mid[:, 1]).max())
            out, h = 2.0, GROOVE_HALF_H * (2.0 + GROOVE_DEPTH) / GROOVE_DEPTH      # the same wall angle carried on past the surface
            pts = [(face - sign * GROOVE_DEPTH, y_st + PLINTH_H), (face + sign * out, y_st + PLINTH_H + h), (face + sign * out, y_st + PLINTH_H - h)]
            cutters.append(cq.Workplane("YZ", origin=(-GROOVE_HALF_W, 0, 0)).polyline(pts).close().extrude(2 * GROOVE_HALF_W).val())
    return cutters


def build_form(*, include_wire: bool = True, with_grooves: bool = True) -> cq.Solid:
    """Build the complete single-piece upright Slim middle-finger dressing form."""
    loft = _loft_sections(include_wire=include_wire)
    # Overlap loft into plinth (Y=-3.5 -> Z_bed=8.5 < PLINTH_H=12.0) for a clean single-solid fuse
    solid = _build_plinth().fuse(loft).clean().Solids()[0]
    if with_grooves:
        solid = solid.cut(*_station_groove_cutters()).clean().Solids()[0]
    if not BRepCheck_Analyzer(solid.wrapped).IsValid():
        raise RuntimeError("Dressing form B-rep failed BRepCheck_Analyzer")
    return solid


def station_table() -> list[dict[str, Any]]:
    """Nominal caliper and girth checkpoints, with the size the middle trial sleeve is cut to there."""
    from qualification.knit.measure import STANDALONE_EASE_CIRC
    rows: list[dict[str, Any]] = []
    for label, y_st in (
        ("S0_MCP", Y_MCP),
        ("S1_WEB", Y_WEB),
        ("S2_PIP", Y_PIP),
        ("S3_DIP", Y_DIP),
        ("S4_TIP_BASE", Y_TIP_BASE),
        ("S5_HARD_APEX", Y_HARD_APEX),
    ):
        xn, xp, zn, zp = section_profile(y_st)
        girth = S.girth(y_st)
        rows.append({
            "station": label,
            "y_from_mcp_mm": round(y_st, 3),
            "z_bed_mm": round(y_st + PLINTH_H, 3),
            "width_x_mm": round(xp - xn, 3),
            "depth_z_mm": round(zp - zn, 3),
            "girth_mm": round(girth, 2),
            "implied_knit_cut_circ_mm": round(girth * STANDALONE_EASE_CIRC, 2),
        })
    return rows


def build_all(out_dir: Path) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    solid = build_form()

    step_path = out_dir / "dressing_form_middle.step"
    stl_path = out_dir / "dressing_form_middle.stl"
    cq.exporters.export(solid, str(step_path), exportType="STEP")
    cq.exporters.export(solid, str(stl_path), exportType="STL", tolerance=0.025, angularTolerance=0.08)

    mesh = trimesh.load_mesh(stl_path, force="mesh")
    if not mesh.is_watertight:
        raise RuntimeError("Exported dressing_form_middle.stl is not watertight")

    (x0, y0, z0), (x1, y1, z1) = mesh.bounds                 # a box round the CAD solid comes out .03 mm too large on spline faces
    manifest: dict[str, Any] = {
        "spec": SPEC,
        "stl_to_middle": STL_TO_MIDDLE,
        "caliper_checkpoints": {
            "plinth_width_x_mm": PLINTH_W,
            "plinth_depth_z_mm": PLINTH_D,
            "plinth_height_mm": PLINTH_H,
            "total_height_mm": round(float(z1 - z0), 3),
        },
        "stations": station_table(),
        "part": {
            "name": "dressing_form_middle",
            "step": step_path.name,
            "stl": stl_path.name,
            "step_sha256": sha256_file(step_path),
            "stl_sha256": sha256_file(stl_path),
            "volume_mm3": round(volume(solid), 3),
            "mesh_volume_mm3": round(float(mesh.volume), 3),
            "bbox_mm": {
                "x": [round(float(x0), 3), round(float(x1), 3)],
                "y": [round(float(y0), 3), round(float(y1), 3)],
                "z": [round(float(z0), 3), round(float(z1), 3)],
            },
            "size_mm": [
                round(float(x1 - x0), 3),
                round(float(y1 - y0), 3),
                round(float(z1 - z0), 3),
            ],
            "watertight": bool(mesh.is_watertight),
            "triangles": int(len(mesh.faces)),
            "bed_contact_z_min_mm": round(float(mesh.bounds[0, 2]), 4),
        },
    }
    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--out", type=Path, required=True, help="Output staging directory for STEP, STL, and manifest.json.")
    args = parser.parse_args(argv)
    m = build_all(args.out)
    p = m["part"]
    print(
        f"Built {p['name']}: size={p['size_mm']} mm, vol={p['volume_mm3']} mm3, "
        f"watertight={p['watertight']}, sha256={p['stl_sha256'][:12]} -> {args.out}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
