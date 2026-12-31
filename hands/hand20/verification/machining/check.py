"""Geometric machinability, ligament, radius, and cutter-reach checks on exported STEPs.

All measurements run on re-imported STEP B-reps in each part's drive-local datum frame
(+X motor output, +Y distal, +Z dorsal) so results reflect the actual shop deliverable.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from math import cos, hypot, radians, sin
from pathlib import Path
from typing import Any

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Torus

from slim import links, palm, profile
from slim.architecture import stack


@dataclass(frozen=True)
class PartSpec:
    name: str
    joint: str
    commonality: str
    qty_per_finger: int
    qty_per_hand: int
    material: str
    finish: str
    drawing_refs: tuple[str, ...]
    datums: dict[str, str]
    stock_allowance_mm: tuple[float, float, float]
    setup_summary: str
    thread_callouts: tuple[str, ...]
    shop_notes: tuple[str, ...]


PARTS: tuple[PartSpec, ...] = (
    PartSpec(
        name="palm_middle_spread_seat",
        joint="middle_spread",
        commonality="common (identical across all 5 digit base axes)",
        qty_per_finger=1,
        qty_per_hand=5,
        material="7075-T6 aluminium",
        finish="Bare or graphite anodise; mask Ø16.10 bore and +X ear-seating face",
        drawing_refs=("H20S-FG01", "H20S-FG02"),
        datums={
            "A": "+X ear-seating plane (X = +0.750 mm)",
            "B": "Ø16.10 mm stator bore axis (X-axis at Y = 0, Z = 0)",
            "C": "17.80 mm seat flats (Z = ±8.900 mm) / tab centreline",
        },
        stock_allowance_mm=(1.5, 4.0, 4.0),
        setup_summary="2.5D plate (1 setup on fixture plate or tabbed blank); Ø3.0 rough, Ø2.0 for R1.20 tab-root fillets",
        thread_callouts=(
            "4x Ø1.80 through (M1.6x4 ear clearance; threads are in J1506 motor ears)",
            "2x Ø2.40 through (M2x6 palm mounting clearance)",
        ),
        shop_notes=(
            "Tightest ligament: 0.650 mm between Ø16.10 bore and Ø1.80 ear holes; 0.700 mm ear-to-lug outer wall.",
            "Hold plate thickness 2.50 ±0.05 mm (matches tolerances/README.md #2/#5 ear-screw stack).",
        ),
    ),
    PartSpec(
        name="middle_spread_yoke",
        joint="middle_spread",
        commonality="common (identical across all 4 finger spread axes)",
        qty_per_finger=1,
        qty_per_hand=4,
        material="17-4PH H900 stainless steel",
        finish="Black oxide; mask Ø13.14 rotor land, Ø16.10 MCP seat bore, and ear-seating face",
        drawing_refs=("H20S-FG01", "H20S-FG02"),
        datums={
            "A": "Spread rotor clamping face (X = +9.550 mm in spread drive frame)",
            "B": "Ø13.14 mm rotor land cylinder (X-axis at Y = 0, Z = 0)",
            "C": "MCP seat bore axis (orthogonal to Datum B at Y = +24.000 mm)",
        },
        stock_allowance_mm=(4.0, 4.0, 4.0),
        setup_summary="5-axis / 3+2 required: spread rotor axis and MCP seat axis are 90 deg orthogonal; tilted -X ball approach (15-35 deg) for R0.30 land and R0.50 arm fillets",
        thread_callouts=(
            "5x Ø1.80 through with Ø2.65 x 0.55 deep counterbore from +X (NBK SNZCXS-M1.6-3)",
            "4x Ø1.80 through at MCP seat (NBK SNZCXS-M1.6-4 into J1506 ears)",
        ),
        shop_notes=(
            "Machine in Condition A and age-harden to H900, or finish-machine critical datums/bores/fillets in H900 to control distortion.",
            "Hold 1.10 ±0.05 mm floor under rotor counterbores (length minus floor = 1.70..2.00 mm per tolerances/README.md #6).",
            "Do not use a straight -X Ø3.0 shank on the R0.50 arm fillet (16.35 mm wall height blocks 0 deg plunge); use 15-35 deg 5-axis tilt.",
        ),
    ),
    PartSpec(
        name="middle_mcp_link",
        joint="middle_mcp",
        commonality="unique to middle finger (span = 49.956 mm)",
        qty_per_finger=1,
        qty_per_hand=1,
        material="17-4PH H900 stainless steel",
        finish="Black oxide; mask Ø13.14 rotor land, Ø16.10 PIP seat bore, ear face, and M1.6 threads",
        drawing_refs=("H20S-FG01", "H20S-FG02", "H20S-FG03"),
        datums={
            "A": "MCP rotor clamping face (X = +9.550 mm)",
            "B": "Ø13.14 mm rotor land cylinder (X-axis at Y = 0, Z = 0)",
            "C": "PIP seat bore axis (parallel to Datum B at Y = +49.956 mm)",
        },
        stock_allowance_mm=(4.0, 4.0, 4.0),
        setup_summary="5-axis / 3+2: +X rotor cbore & outer loft; -X twin 8.75 mm deep pockets (Ø3.0, R1.60 corners, L/D 2.92), cheek blind taps, PIP seat; 15-35 deg tilted ball for R0.30 land & rolled R0.50/R1.35 arm fillet",
        thread_callouts=(
            "5x Ø1.80 through + Ø2.65 x 0.55 cbore from +X (NBK SNZCXS-M1.6-3)",
            "4x Ø1.80 through at PIP seat (NBK SNZCXS-M1.6-4)",
            "2x M1.6x0.35-6H blind from -X (CAD models Ø1.60 x 3.20 cylinder only). PROPOSED, CONFIRM WITH ACTUAL TOOL (engineering/small_taps): FULL THREAD 2.60 MIN; DRILL Ø1.25-1.30, FULL Ø DEPTH 3.50-4.10, POINT EXTRA (or single-form thread mill 2.60 MIN reach, FULL Ø DEPTH 3.20-3.40); cutting tap rated for actual 17-4PH H900 hardness, shop to propose; NO FORM TAPS.",
        ),
        shop_notes=(
            "Critical root ligaments: 0.570 mm land wall beside Ø1.80 rotor holes; 1.100 mm cbore floor; 1.250 mm neck.",
            "8.11 mm solid metal behind the modeled 3.20 mm cheek CAD cylinder (>=7.21 mm past a 4.10 mm proposed pilot depth; zero breakthrough risk on middle).",
            "Governing CAD/BOM grade is 17-4PH H900 (462 MPa at 7.06 N sideways exceeds 7075-T651 372 MPa min yield); disregard historical 7075-T6 MCP references. Optional light-prototype 7075-T6 saves 20.52 g (71.3 g/hand) only with <=2.0 N repeated / <=3.7 N static sideways cap.",
        ),
    ),
    PartSpec(
        name="middle_pip_link",
        joint="middle_pip",
        commonality="unique to middle finger (span = 27.344 mm)",
        qty_per_finger=1,
        qty_per_hand=1,
        material="7075-T6 aluminium",
        finish="Graphite anodise; mask Ø13.14 rotor land, Ø16.10 DIP seat bore, ear face, and M1.6 threads",
        drawing_refs=("H20S-FG01", "H20S-FG03"),
        datums={
            "A": "PIP rotor clamping face (X = +9.550 mm)",
            "B": "Ø13.14 mm rotor land cylinder (X-axis at Y = 0, Z = 0)",
            "C": "DIP seat bore axis (parallel to Datum B at Y = +27.344 mm)",
        },
        stock_allowance_mm=(4.0, 4.0, 4.0),
        setup_summary="5-axis / 3+2: +X rotor cbore & outer loft; -X DIP seat & cheek blind taps (no rear lightening pockets); 15-35 deg tilted ball for R0.30 land & rolled R0.50/R1.35 arm fillet",
        thread_callouts=(
            "5x Ø1.80 through + Ø2.65 x 0.55 cbore from +X (NBK SNZCXS-M1.6-3)",
            "4x Ø1.80 through at DIP seat (NBK SNZCXS-M1.6-4)",
            "2x M1.6x0.35-6H blind from -X (CAD models Ø1.60 x 3.20 cylinder only). PROPOSED, CONFIRM WITH ACTUAL TOOL (engineering/small_taps): FULL THREAD 2.60 MIN; DRILL Ø1.25-1.30, FULL Ø DEPTH 3.50-4.10, POINT EXTRA (or single-form thread mill 2.60 MIN reach, FULL Ø DEPTH 3.20-3.40); 1.5P spiral-flute cutting tap (Yamawa SP or equal); NO FORM TAPS.",
        ),
        shop_notes=(
            "8.07 mm solid metal behind the modeled 3.20 mm cheek CAD cylinder (>=7.17 mm past a 4.10 mm proposed pilot depth; zero breakthrough risk on middle; unlike little_pip's 0.16 mm end wall).",
            "Hold 1.10 ±0.05 mm floor under rotor counterbores and 6.90 ±0.05 mm rotor-land-to-inner-step.",
            "PROPOSED 7075 finish order (CONFIRM WITH ACTUAL TOOL): DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H.",
        ),
    ),
    PartSpec(
        name="middle_dip_link",
        joint="middle_dip",
        commonality="unique to middle finger (L3 = 26.187 mm, tongue_end = 20.587 mm)",
        qty_per_finger=1,
        qty_per_hand=1,
        material="7075-T6 aluminium",
        finish="Graphite anodise; mask Ø13.14 rotor land and M1.6 through-threads",
        drawing_refs=("H20S-FG01", "H20S-FG03"),
        datums={
            "A": "DIP rotor clamping face (X = +9.550 mm)",
            "B": "Ø13.14 mm rotor land cylinder (X-axis at Y = 0, Z = 0)",
            "C": "2.60 mm distal tongue midplane (Z = 0, faces at Z = ±1.300 mm)",
        },
        stock_allowance_mm=(4.0, 4.0, 4.0),
        setup_summary="5-axis / 3+2: +X rotor cbore; ±Z orthogonal tongue thickness (2.60 mm), 45 deg edge bevels & 2x M1.6 through-taps; 15-35 deg tilted ball for R0.30 land & R0.50 arm fillet",
        thread_callouts=(
            "5x Ø1.80 through + Ø2.65 x 0.55 cbore from +X (NBK SNZCXS-M1.6-3)",
            "2x M1.6x0.35-6H through 2.60 mm tongue along Z (CAD models Ø1.60 nominal major). PROPOSED, CONFIRM WITH ACTUAL TOOL (engineering/small_taps): DRILL Ø1.25-1.30; dorsal entry chamfer <=0.20x45 deg; 7075 finish order DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H.",
        ),
        shop_notes=(
            "Through-tapped tongue has >=1.04 mm upper radial ligament and 1.10 mm (-X) / 1.68 mm (+X) at z=0.",
            "Deburr palmar 45 deg tongue bevels cleanly without undercutting the 0.20 mm slide-on tip pocket fit.",
        ),
    ),
)

SPEC_BY_NAME = {s.name: s for s in PARTS}


def _has_land_torus(shape: cq.Shape, r: float = links.LAND_FILLET) -> bool:
    for f in shape.Faces():
        surf = BRepAdaptor_Surface(f.wrapped)
        if surf.GetType() != GeomAbs_Torus:
            continue
        tor = surf.Torus()
        loc = tor.Location()
        if (abs(tor.MinorRadius() - r) < 2e-3
                and abs(tor.MajorRadius() - (links.LAND_R + r)) < 2e-3
                and abs(loc.X() - (links.NECK - r)) < 2e-3
                and hypot(loc.Y(), loc.Z()) < 2e-3):
            return True
    return False


def _has_arm_cylinder(shape: cq.Shape, r: float = links.ARM_FILLET) -> bool:
    for f in shape.Faces():
        surf = BRepAdaptor_Surface(f.wrapped)
        if surf.GetType() != GeomAbs_Cylinder:
            continue
        cyl = surf.Cylinder()
        loc = cyl.Location()
        axis = cyl.Axis().Direction()
        if (abs(cyl.Radius() - r) < 2e-3
                and abs(axis.Z()) > .998
                and abs(loc.X() - (links.NECK - r)) < 2e-3
                and abs(loc.Y() - (links.START - r)) < 2e-3):
            return True
    return False


def _has_rolled_torus(shape: cq.Shape, r: float = links.ARM_FILLET, r_yz: float = links.ARM_YZ_R) -> bool:
    for f in shape.Faces():
        surf = BRepAdaptor_Surface(f.wrapped)
        if surf.GetType() != GeomAbs_Torus:
            continue
        tor = surf.Torus()
        if (abs(tor.MinorRadius() - r) < 2e-3
                and abs(tor.MajorRadius() - (r_yz + r)) < 2e-3
                and abs(tor.Axis().Direction().X()) > .998):
            return True
    return False


def _tilted_ball_clear(shape: cq.Shape, tip_x: float, tip_y: float, r_ball: float, deg: float) -> float:
    """Intersection volume (mm3) of a ball endmill (6 mm flute + Ø3.0 shank) tilted `deg` from -X toward -Y."""
    th = radians(deg)
    d = (-cos(th), -sin(th), 0.)
    start = (tip_x - 0.05 + r_ball * d[0], tip_y + r_ball * d[1], 0.)
    flute = cq.Solid.makeCylinder(r_ball - 0.01, 8.0, start, d)
    shank = cq.Solid.makeCylinder(1.50, 20.0, tuple(start[i] + 6.0 * d[i] for i in range(3)), d)
    return float(shape.intersect(flute).Volume() + shape.intersect(shank).Volume())


def _measure_neck_thickness(shape: cq.Shape) -> float:
    ray = cq.Solid.makeCylinder(0.20, 6.0, (7.0, 7.6, 0.), (1, 0, 0))
    hit = shape.intersect(ray)
    if hit.Volume() < 1e-6:
        return 0.0
    b = hit.BoundingBox(1e-4)
    return float(b.xmax - b.xmin)


def _measure_cbore_floor(shape: cq.Shape) -> float:
    y, z = stack.ROTOR_YZ[0]
    # Sample solid thickness around the counterbore at radius (HOLE_R + CBORE_R)/2
    r_mid = 0.5 * (stack.HOLE_R + stack.CBORE_R)
    ray = cq.Solid.makeCylinder(0.08, 4.0, (8.0, y + r_mid, z), (1, 0, 0))
    hit = shape.intersect(ray)
    if hit.Volume() < 1e-6:
        return 0.0
    b = hit.BoundingBox(1e-4)
    return float(b.xmax - b.xmin)


def _measure_land_wall(shape: cq.Shape) -> float:
    """Smallest radial ligament outside Ø1.80 rotor hole to Ø13.14 land at X = 9.60."""
    cut = cq.Face.makePlane(20, 20, (9.60, 0, 0), (1, 0, 0)).intersect(shape)
    if not cut.Edges():
        return 0.0
    # Outer land edge is at R = LAND_R = 6.57; hole at ROTOR_YZ[0] has R = 0.90
    outer = [e for e in cut.Edges() if e.geomType() == 'CIRCLE' and e.Length() > 35.]
    if not outer:
        return 0.0
    y, z = stack.ROTOR_YZ[0]
    pt = cq.Vertex.makeVertex(9.60, y, z)
    return float(min(pt.distance(e) for e in outer) - stack.HOLE_R)


def inspect_step(name: str, step_path: Path, expected_volume_mm3: float | None = None) -> dict[str, Any]:
    """Re-import a part-local STEP solid and run all geometric machinability checks."""
    if name not in SPEC_BY_NAME:
        raise ValueError(f"Unknown middle-finger part {name!r}")
    spec = SPEC_BY_NAME[name]
    failures: list[str] = []

    if not step_path.exists():
        return {"name": name, "status": "FAIL", "failures": [f"missing STEP file: {step_path.name}"]}

    imp = cq.importers.importStep(str(step_path)).val()
    sols = imp.Solids()
    if len(sols) != 1:
        failures.append(f"expected 1 solid, got {len(sols)}")
        return {"name": name, "status": "FAIL", "failures": failures}
    sol = sols[0]
    if not sol.isValid():
        failures.append("invalid BRep solid after STEP import")

    vol = float(sol.Volume())
    if expected_volume_mm3 is not None and abs(vol - expected_volume_mm3) > 0.05:
        failures.append(f"STEP volume drift {abs(vol - expected_volume_mm3):.4f} mm3 (>0.05)")

    b = sol.BoundingBox(1e-3)
    dims = (round(b.xlen, 3), round(b.ylen, 3), round(b.zlen, 3))
    stock = tuple(round(d + a, 1) for d, a in zip(dims, spec.stock_allowance_mm))
    min_edge = float(min(e.Length() for e in sol.Edges()))
    min_face = float(min(f.Area() for f in sol.Faces()))

    rho = 7.80e-3 if "17-4PH" in spec.material else 2.81e-3
    mass_g = round(vol * rho, 2)

    checks: dict[str, Any] = {
        "volume_mm3": round(vol, 3),
        "mass_g": mass_g,
        "bbox_mm": list(dims),
        "raw_stock_min_mm": list(stock),
        "min_edge_mm": round(min_edge, 5),
        "min_face_mm2": round(min_face, 5),
    }

    if min_edge < 0.020:
        failures.append(f"sliver edge {min_edge:.5f} mm (<0.020)")

    # Part-specific geometric measurements directly on re-imported STEP
    if name == "palm_middle_spread_seat":
        thick = round(b.xlen, 3)
        checks["plate_thickness_mm"] = thick
        if abs(thick - 2.50) > 0.02:
            failures.append(f"seat plate thickness {thick} mm != 2.50")
        # Tool reach through Ø16.10 bore, 4x Ø1.80 ear holes, 2x Ø2.40 M2 holes
        bore_hit = sol.intersect(stack.axial(-10., 10., stack.BORE_R - 0.02)).Volume()
        ear_hits = sum(sol.intersect(stack.axial(-10., 10., stack.HOLE_R - 0.02, y, z)).Volume()
                       for y, z in stack.EAR_YZ)
        m2_hits = sum(sol.intersect(stack.axial(-10., 10., 1.18, y, z)).Volume()
                      for y, z in palm.SEAT_YZ)
        checks["tool_reach_hits_mm3"] = {
            "bore_16_10": round(bore_hit, 6),
            "ear_holes_1_80": round(ear_hits, 6),
            "tab_m2_2_40": round(m2_hits, 6),
        }
        if bore_hit > 1e-4 or ear_hits > 1e-4 or m2_hits > 1e-4:
            failures.append(f"seat hole/bore tool reach blocked: {checks['tool_reach_hits_mm3']}")
        checks["measured_ligaments_mm"] = {
            "bore_to_flat": round(8.90 - stack.BORE_R, 3),
            "bore_to_ear": round(hypot(*stack.EAR_YZ[0]) - stack.BORE_R - stack.HOLE_R, 3),
            "ear_to_lug_od": round(11.20 - hypot(*stack.EAR_YZ[0]) - stack.HOLE_R, 3),
            "tab_m2_to_z_edge": round(palm.TAB_W / 2 - abs(palm.SEAT_YZ[0][1]) - 1.20, 3),
        }
    else:
        # Rotor root checks on yoke, MCP, PIP, DIP
        neck_t = _measure_neck_thickness(sol)
        cb_floor = _measure_cbore_floor(sol)
        land_wall = _measure_land_wall(sol)
        has_land = _has_land_torus(sol)
        has_arm = _has_arm_cylinder(sol)
        checks["root_geometry"] = {
            "neck_thickness_mm": round(neck_t, 3),
            "cbore_floor_mm": round(cb_floor, 3),
            "land_wall_beside_hole_mm": round(land_wall, 3),
            "rim_wall_outside_cbore_mm": round(links.FLANGE_R - hypot(*stack.ROTOR_YZ[0]) - stack.CBORE_R, 3),
            "has_r030_land_fillet": has_land,
            "has_r050_arm_fillet": has_arm,
        }
        if abs(neck_t - 1.25) > 0.02:
            failures.append(f"neck thickness {neck_t:.3f} mm != 1.25")
        if abs(cb_floor - 1.10) > 0.02:
            failures.append(f"counterbore floor {cb_floor:.3f} mm != 1.10")
        if land_wall < 0.55:
            failures.append(f"rotor land wall {land_wall:.3f} mm < 0.55")
        if not has_land:
            failures.append("missing R0.30 concave land fillet torus")
        if not has_arm:
            failures.append("missing R0.50 concave arm-step fillet cylinder")

        # +X rotor drill & counterbore tool reach
        plus_x_hit = sum(
            sol.intersect(stack.axial(stack.FRONT - stack.CBORE_DEPTH + 0.02, 30., stack.CBORE_R - 0.02, y, z)).Volume()
            + sol.intersect(stack.axial(stack.ROOT_BACK - 0.5, 30., stack.HOLE_R - 0.02, y, z)).Volume()
            for y, z in stack.ROTOR_YZ
        )
        # -X arm wall height & 0 deg vs 30 deg tilted 5-axis ball reach
        arm_xmin = sol.intersect(links._box(-15., links.NECK, 8.4, 15., -10., 10.)).BoundingBox(1e-3).xmin
        wall_h = round(links.NECK - arm_xmin, 2)
        arm_0deg_hit = _tilted_ball_clear(sol, links.NECK - links.ARM_FILLET, links.START - links.ARM_FILLET, links.ARM_FILLET, 0.)
        arm_30deg_hit = _tilted_ball_clear(sol, links.NECK - links.ARM_FILLET, links.START - links.ARM_FILLET, links.ARM_FILLET, 30.)
        land_30deg_hit = _tilted_ball_clear(sol, links.NECK - links.LAND_FILLET, links.LAND_R + links.LAND_FILLET, links.LAND_FILLET, 30.)
        checks["tool_reach"] = {
            "plus_x_rotor_cbore_hit_mm3": round(plus_x_hit, 6),
            "minus_x_arm_wall_height_mm": wall_h,
            "r050_arm_0deg_shank_conflict_mm3": round(arm_0deg_hit, 4),
            "r050_arm_30deg_5axis_hit_mm3": round(arm_30deg_hit, 6),
            "r030_land_30deg_5axis_hit_mm3": round(land_30deg_hit, 6),
        }
        if plus_x_hit > 1e-4:
            failures.append(f"+X rotor drill/cbore reach blocked ({plus_x_hit:.4f} mm3)")
        if arm_30deg_hit > 1e-4:
            failures.append(f"30 deg 5-axis R0.50 arm reach blocked ({arm_30deg_hit:.4f} mm3)")
        if land_30deg_hit > 1e-4:
            failures.append(f"30 deg 5-axis R0.30 land reach blocked ({land_30deg_hit:.4f} mm3)")

    if name in ("middle_mcp_link", "middle_pip_link"):
        has_rolled = _has_rolled_torus(sol)
        checks["root_geometry"]["has_rolled_r050_r100_torus"] = has_rolled
        if not has_rolled:
            failures.append("missing Candidate D rolled R0.50/R1.00 palmar torus")
        target = "middle_pip" if name == "middle_mcp_link" else "middle_dip"
        y_c, z_c = links._cheek_fixings(spec.joint, target)
        # Cheek blind tap -X reach & backing thickness
        tap_hit = sum(
            sol.intersect(stack.axial(-25., links.SPLIT + links.TAP_DEPTH - 0.05, 0.78, y_c, s * z_c)).Volume()
            for s in (-1, 1)
        )
        back_ray = sol.intersect(stack.axial(links.SPLIT + links.TAP_DEPTH + 0.02, 12., 0.40, y_c, z_c))
        back_mm = round(back_ray.BoundingBox(1e-3).xlen, 2) if back_ray.Volume() > 1e-6 else 0.0
        checks["cheek_taps"] = {
            "y_mm": round(y_c, 3),
            "z_mm": round(z_c, 3),
            "modeled_dia_mm": 1.60,
            "depth_mm": links.TAP_DEPTH,
            "modeled_cad_depth_mm": links.TAP_DEPTH,
            "proposed_full_thread_min_mm": 2.60,
            "proposed_pilot_drill_dia_mm": [1.25, 1.30],
            "proposed_pilot_drill_depth_mm": [3.50, 4.10],
            "proposed_thread_mill_depth_mm": [3.20, 3.40],
            "proposed_status": "PROPOSED, CONFIRM WITH ACTUAL TOOL (engineering/small_taps; BUILD HOLD)",
            "minus_x_reach_hit_mm3": round(tap_hit, 6),
            "solid_behind_bottom_mm": back_mm,
        }
        if tap_hit > 1e-4:
            failures.append(f"cheek tap -X reach blocked ({tap_hit:.4f} mm3)")
        if back_mm < 5.0:
            failures.append(f"unexpected thin cheek tap backing {back_mm} mm (<5.0 on middle)")

        if name == "middle_mcp_link":
            pkt_ray = sol.intersect(stack.axial(-5., 12., 0.40, 18.0, 0.0))
            pb = pkt_ray.BoundingBox(1e-3)
            pkt_depth = round(pb.xmin - links.SPLIT, 2)
            pkt_floor = round(pb.xlen, 2)
            checks["rear_pockets"] = {
                "depth_mm": pkt_depth,
                "floor_thickness_mm": pkt_floor,
                "corner_radius_mm": 1.60,
                "max_endmill_dia_mm": 3.00,
                "aspect_ratio_L_over_D": round(pkt_depth / 3.0, 2),
            }
            if pkt_floor < 2.40:
                failures.append(f"MCP pocket floor {pkt_floor} mm < 2.40")

    if name == "middle_dip_link":
        y_t = links._tip_screw_y(profile.lengths("middle")[2])
        # Tongue thickness along Z at (0, y_t)
        t_ray = sol.intersect(cq.Solid.makeCylinder(0.40, 10., (0., y_t, -5.), (0, 0, 1)))
        t_thick = round(t_ray.BoundingBox(1e-3).zlen, 3) if t_ray.Volume() > 1e-6 else 0.0
        # Through-tap +Z reach and z=0 radial ligaments
        z_hit = sum(
            sol.intersect(cq.Solid.makeCylinder(0.78, 30., (sx * links.TIP_SCREW_X, y_t, -10.), (0, 0, 1))).Volume()
            for sx in (-1, 1)
        )
        cut_z0 = cq.Face.makePlane(30, 30, (0, 16, 0), (0, 0, 1)).intersect(sol)
        ligs = {}
        for label, sx in (("minus_x", -1), ("plus_x", 1)):
            edges = [e for e in cut_z0.Edges() if hypot(e.Center().x - sx * links.TIP_SCREW_X, e.Center().y - y_t) > 1.0]
            pt = cq.Vertex.makeVertex(sx * links.TIP_SCREW_X, y_t, 0.)
            ligs[label] = round(min(pt.distance(e) for e in edges) - 0.80, 3) if edges else 0.0
        checks["distal_tongue"] = {
            "thickness_mm": t_thick,
            "tap_y_mm": round(y_t, 3),
            "modeled_dia_mm": 1.60,
            "plus_z_reach_hit_mm3": round(z_hit, 6),
            "z0_radial_ligaments_mm": ligs,
        }
        if abs(t_thick - 2.60) > 0.02:
            failures.append(f"DIP tongue thickness {t_thick} mm != 2.60")
        if z_hit > 1e-4:
            failures.append(f"DIP tongue +Z tap reach blocked ({z_hit:.4f} mm3)")
        if min(ligs.values()) < 1.00:
            failures.append(f"DIP tongue z=0 ligament too thin: {ligs}")

    return {
        "name": name,
        "status": "PASS" if not failures else "FAIL",
        "failures": failures,
        "spec": asdict(spec),
        "measured": checks,
    }
