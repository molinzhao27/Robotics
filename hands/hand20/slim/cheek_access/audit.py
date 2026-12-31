"""Manufacturability audit & print-oriented STEP/STL exporter for HAND20 Slim finger cheeks.

Verifies all 8 printed PETG finger cheeks (16 M1.6x4 screw throats) against:
- Real Wiha 26704 / Wera 2067 TX 4 driver blade (Ø2.50 mm, r=1.25 mm)
- Measured Kobra X 0.4 mm PETG bead width (0.42 mm) & small-hole diametral shrink (0.20 mm)
- Actual NBK SNZCXS-M1.6-4 screw head (Ø2.40 x 0.50 mm) & 1.80 mm clamping floor
- BRep / manifold3d horizontal print-layer wall sections (0.41 / 0.50 / 0.84 mm)
- OCP exact B-rep validity + FCL collision/distance checks + STEP/STL round-trip
- verification/assembly driver-lane reserve (r >= 1.50 mm)

Run from hands/hand20 via one_thread.py:
  python -m slim.cheek_access.audit --export .work/cheeks29
"""
from __future__ import annotations

import argparse
import hashlib
import json
from math import hypot
from pathlib import Path
import subprocess

import cadquery as cq
import fcl
import manifold3d as m3
import numpy as np
import trimesh
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy
from OCP.BRepCheck import BRepCheck_Analyzer

from handcad.core import place
from slim import drives, fingers, links
from slim.architecture import stack
from slim.profile import FINGERS, Part, drive_frame, joints
from verification.assembly.model import Item, _tessellate, placed
from verification.assembly.plan import check_lane

BY = {j.name: j for j in joints()}
CHEEK_PAIRS = tuple((f"{d}_{s}", f"{d}_{t}") for d in FINGERS for s, t in (("mcp", "pip"), ("pip", "dip")))

# Measured hardware & FDM PETG process constants (Kobra X 0.4 mm nozzle)
DRIVER_DIAMETER_MM = 2.50       # Wiha 26704 / Wera 2067 TX 4 measured blade OD
DRIVER_RADIUS_MM = DRIVER_DIAMETER_MM / 2.0
ASSEMBLY_RESERVE_R_MM = 1.50    # verification/assembly plan.py reserve (tool_r + 0.25)
SCREW_HEAD_D_MM = 2.40          # NBK SNZCXS-M1.6-4 head OD
SCREW_HEAD_H_MM = 0.50          # NBK SNZCXS-M1.6-4 head height
SCREW_SHANK_D_MM = 1.60         # M1.6 major diameter
CLEARANCE_BORE_R_MM = 0.90      # Ø1.80 clearance hole through 1.80 mm floor
PETG_BEAD_MM = 0.42             # 0.4 mm nozzle outer wall extrusion width
PETG_HOLE_SHRINK_MM = 0.20      # conservative diametral shrinkage on small PETG bores


def build_variant_cheek(
    joint: str,
    target: str,
    *,
    throat_r: float,
    mode: str = "closed_outer_slot",
) -> cq.Shape:
    """Reference cheek builder for baseline (r=1.40) and negative-control variants."""
    span = float(BY[target].origin[1, 3])
    y, z = links._cheek_fixings(joint, target)
    body = links._bone(joint, target, 5.5).intersect(links._box(-13., links.SPLIT, 0, span, -12, 12))
    cuts = [
        stack.axial(-14., 0., links.GAP, span),
        links.own_keepout(),
        *[stack.axial(-14., 0., 1.60, span + v, w) for v, w in stack.EAR_YZ if v < 0],
    ]
    if span > 35.:
        x, half, lip, a, b = links.REAR, 3.15, .45, 22., span - 15.5
        cuts.append((cq.Workplane("XZ").polyline([
            (x - 1., lip - half), (x + .45, lip - half), (x + .45 + lip, -half),
            (x + 1.75, -half), (x + 1.75, half), (x + .45 + lip, half),
            (x + .45, half - lip), (x - 1., half - lip)]).close().extrude(-(b - a)).val()
            .translate((0, a, 0))))
        for u, v in ((a, a - 1.75), (b, b + 1.75)):
            cuts.append(cq.Workplane("XY", origin=(0, 0, -half)).polyline(
                [(x - .5, u), (x + 1.75, u), (x, v), (x - .5, v)]).close().extrude(2 * half).val())
    head = links.SPLIT - links.FLOOR
    holes = []
    for s in (-1, 1):
        holes.append(stack.axial(head - .1, links.SPLIT + .1, CLEARANCE_BORE_R_MM, y, s * z))
        if mode == "overcut_floor":
            holes.append(stack.axial(-13., head + 0.50, throat_r, y, s * z))
        else:
            holes.append(stack.axial(-13., head, throat_r, y, s * z))
            holes.append(links._box(-13., -7.50, y - throat_r, y + throat_r,
                                    min(s * z, s * 12.), max(s * z, s * 12.)))
    return links._solid(body.cut(*cuts, *holes))


def to_print_orientation(shape: cq.Shape) -> cq.Shape:
    """Rotate drive-local cheek so flat metal-facing bed (X=SPLIT) lies on Z=0, print-up=+Z."""
    # Local print-up is -X; +90 deg about +Y maps (-1, 0, 0) -> (0, 0, +1) and X=SPLIT -> Z=-SPLIT.
    rotated = shape.rotate((0, 0, 0), (0, 1, 0), 90)
    bb = rotated.BoundingBox(1e-4)
    return rotated.translate((0.0, 0.0, -bb.zmin))


def _clean_copy(shape: cq.Shape) -> cq.Shape:
    """Return a mesh-free B-rep copy so tessellation never mutates cached OCCT TShapes."""
    return cq.Shape.cast(BRepBuilderAPI_Copy(shape.wrapped, True, False).Shape())


def to_manifold(shape: cq.Shape) -> m3.Manifold:
    v, t = _clean_copy(shape).tessellate(0.02, 0.2)
    v = np.array([p.toTuple() for p in v])
    t = np.array(t)
    for grid in (1e-6, 1e-5, 1e-4, 1e-3):
        _, first, back = np.unique(
            np.round(v / grid).astype(np.int64), axis=0, return_index=True, return_inverse=True
        )
        w = back.ravel()[t]
        w = w[(w[:, 0] != w[:, 1]) & (w[:, 1] != w[:, 2]) & (w[:, 0] != w[:, 2])]
        try:
            solid = m3.Manifold(m3.Mesh64(v[first], w.astype(np.uint64)))
        except Exception:
            continue
        if abs(solid.volume() / shape.Volume() - 1.0) < 0.02:
            return solid
    raise ValueError("Shape did not yield a closed manifold mesh")


def slice_wall_slivers(shape: cq.Shape, thresholds=(0.41, 0.50, 0.84), step=0.20) -> dict[float, tuple[float, float]]:
    """Measure largest thin-wall sliver area (mm^2) and print height (mm) in print orientation."""
    solid = to_manifold(to_print_orientation(shape))
    lo, hi = solid.bounding_box()[2], solid.bounding_box()[5]
    out: dict[float, tuple[float, float]] = {}
    for thresh in thresholds:
        worst = (0.0, 0.0)
        half = thresh / 2.0
        for z in np.arange(lo + 0.10, hi, step):
            layer = solid.slice(float(z))
            wide = layer.offset(-half, m3.JoinType.Round).offset(half + 0.01, m3.JoinType.Round)
            for piece in (layer - wide).offset(-0.02, m3.JoinType.Miter).decompose():
                worst = max(worst, (round(float(piece.area()), 5), round(float(z - lo), 2)))
        out[thresh] = worst
    return out


def analytic_hole_walls(joint: str, target: str, throat_r: float, relieved_outer: bool, open_above_head: bool) -> list[dict]:
    """Compute exact minimum wall distances in both the 1.80 mm floor and the driver throat."""
    span = float(BY[target].origin[1, 3])
    y, z = links._cheek_fixings(joint, target)
    a, b = links._relief(joint), links._relief(target)
    end = span - 5.5
    rows = []
    for idx, s in ((1, -1), (2, 1)):
        zs = s * z
        d_own = hypot(y, zs) - links.OUTER
        d_bar = hypot(span - y, zs) - links.GAP
        d_ear = min(hypot(span + v - y, w - zs) - 1.60 for v, w in stack.EAR_YZ if v < 0)
        if s < 0:
            d_fac = min((b * (span - y) - z) / hypot(1.0, b), (a * y - z) / hypot(1.0, a))
            d_outer = min(links.BOTTOM - z, d_fac)
            outer_kind = "fac" if d_fac <= links.BOTTOM - z else "bottom"
        else:
            t_frac = max(0.0, min(1.0, (y - (links.START + 4.6)) / (end - (links.START + 4.6))))
            z_top = links.TOP - 0.8 * t_frac
            slope = -0.8 / (end - (links.START + 4.6))
            d_outer = (z_top - z) / hypot(1.0, slope)
            outer_kind = "top"
        d_trough = (z - 3.15) if span > 35.0 else 99.0

        # Floor wall (X in [head, SPLIT], hole r = 0.90)
        floor_bounds = {"own": d_own, "bar": d_bar, "ear": d_ear, outer_kind: d_outer}
        f_lim = min(floor_bounds, key=floor_bounds.get)
        floor_min_wall = floor_bounds[f_lim] - CLEARANCE_BORE_R_MM

        # Throat wall (X in [REAR, head])
        if open_above_head:
            # Central spine thickness at Z=0 is span - OUTER - GAP; no closed throat wall exists.
            throat_bounds = {"spine_waist": span - links.OUTER - links.GAP}
            t_lim = "spine_waist"
            throat_min_wall = throat_bounds[t_lim]
        else:
            throat_bounds = {"own": d_own, "bar": d_bar, "ear": d_ear}
            if span > 35.0:
                throat_bounds["trough"] = d_trough
            if not relieved_outer:
                throat_bounds[outer_kind] = d_outer
            t_lim = min(throat_bounds, key=throat_bounds.get)
            throat_min_wall = throat_bounds[t_lim] - throat_r

        rows.append({
            "screw": f"{joint}_cheek_screw_{idx}",
            "side": "palmar" if s < 0 else "dorsal",
            "floor_min_wall_mm": round(floor_min_wall, 3),
            "floor_limiter": f_lim,
            "throat_min_wall_mm": round(throat_min_wall, 3),
            "throat_limiter": t_lim,
            "effective_printed_d_mm": round(2.0 * throat_r - PETG_HOLE_SHRINK_MM, 3),
            "driver_radial_clear_printed_mm": round(throat_r - PETG_HOLE_SHRINK_MM / 2.0 - DRIVER_RADIUS_MM, 3),
        })
    return rows


def screw_seat_coverage(shape: cq.Shape, y: float, z: float) -> list[float]:
    """Fraction of the Ø2.40 screw head annulus (r=0.90..1.20) supported by solid PETG at X=head."""
    head = links.SPLIT - links.FLOOR
    out = []
    for s in (-1, 1):
        ring = stack.axial(head + 0.01, head + 0.06, SCREW_HEAD_D_MM / 2.0, y, s * z).cut(
            stack.axial(head, head + 0.07, CLEARANCE_BORE_R_MM, y, s * z)
        )
        out.append(round(shape.intersect(ring).Volume() / ring.Volume(), 5))
    return out


def bed_contact_area(shape: cq.Shape) -> float:
    """Flat bed contact area on X = SPLIT (Z = 0 in print orientation)."""
    return round(sum(
        f.Area() for f in shape.Faces()
        if f.geomType() == "PLANE"
        and f.normalAt().x > 0.999
        and abs(f.Center().x - links.SPLIT) < 1e-3
    ), 2)


def check_driver_lanes(joint: str, target: str, cheek_shape: cq.Shape) -> list[dict]:
    """Run verification/assembly check_lane for both cheek screws against the cheek solid."""
    frame = drive_frame(joint)
    y, z = links._cheek_fixings(joint, target)
    c_part = Part(f"{joint}_cheek", joint, place(cheek_shape, frame), "PETG", "print", "#23282B", "finger", {"joint": joint})
    c_item = Item(c_part, _tessellate([c_part])[0])
    screw_base = stack._screw(4.0, links.SPLIT - links.FLOOR, False)
    rows = []
    for idx, s in ((1, -1), (2, 1)):
        sp = Part(
            f"{joint}_cheek_screw_{idx}", joint,
            place(screw_base.translate((0, y, s * z)), frame),
            "SUSXM7", "buy", "#181B1D", "finger",
            {"joint": joint, "sku": "SNZCXS-M1.6-4"},
        )
        si = Item(sp, _tessellate([sp])[0])
        res = check_lane(si, np.eye(4), placed([c_item, si]))
        rows.append({
            "screw": sp.name,
            "status": res["status"],
            "free_radius_mm": res["free_radius"],
            "need_mm": res["need"],
        })
    return rows


def fcl_mesh_object(shape: cq.Shape) -> fcl.CollisionObject:
    v, t = _clean_copy(shape).tessellate(0.02, 0.2)
    verts = np.array([p.toTuple() for p in v], dtype=np.float64)
    tris = np.array(t, dtype=np.int32)
    bvh = fcl.BVHModel()
    bvh.beginModel(len(verts), len(tris))
    bvh.addSubModel(verts, tris)
    bvh.endModel()
    return fcl.CollisionObject(bvh, fcl.Transform())


def fcl_distance(a: cq.Shape, b: cq.Shape) -> float:
    req = fcl.DistanceRequest(enable_signed_distance=False)
    res = fcl.DistanceResult()
    return float(fcl.distance(fcl_mesh_object(a), fcl_mesh_object(b), req, res))


def check_fcl_and_ocp_neighbors() -> dict[str, dict]:
    """Verify all 8 cheeks against mating metal links, screws and adjacent drives via OCP + FCL."""
    finger_parts = {p.name: p for p in fingers.build()}
    drive_parts = {p.name: p for p in drives.build()}
    out = {}
    for joint, target in CHEEK_PAIRS:
        cheek = finger_parts[f"{joint}_cheek"].shape
        metal = finger_parts[f"{joint}_link"].shape
        s1 = finger_parts[f"{joint}_cheek_screw_1"].shape
        s2 = finger_parts[f"{joint}_cheek_screw_2"].shape
        own_stator = drive_parts[f"drive_{joint}_stator"].shape
        next_stator = drive_parts[f"drive_{target}_stator"].shape
        ears = [finger_parts[f"{target}_ear_screw_{i}"].shape for i in range(1, 5)]

        # Exact OCP common volumes (must be 0)
        vol_metal = cheek.intersect(metal).Volume()
        vol_screws = cheek.intersect(s1).Volume() + cheek.intersect(s2).Volume()
        vol_ears = sum(cheek.intersect(e).Volume() for e in ears)
        vol_drives = cheek.intersect(own_stator).Volume() + cheek.intersect(next_stator).Volume()

        # FCL clearances to adjacent drives & ear screws
        d_own_fcl = fcl_distance(cheek, own_stator)
        d_next_fcl = fcl_distance(cheek, next_stator)
        d_ears_fcl = min(fcl_distance(cheek, e) for e in ears)

        out[joint] = {
            "ocp_common_metal_mm3": round(vol_metal, 6),
            "ocp_common_screws_mm3": round(vol_screws, 6),
            "ocp_common_ears_mm3": round(vol_ears, 6),
            "ocp_common_drives_mm3": round(vol_drives, 6),
            "fcl_gap_own_stator_mm": round(d_own_fcl, 3),
            "fcl_gap_next_stator_mm": round(d_next_fcl, 3),
            "fcl_gap_ear_screws_mm": round(d_ears_fcl, 3),
        }
    return out


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def export_release(out_dir: Path) -> dict:
    """Export all 8 print-oriented cheeks (STEP + STL), verify round-trips, write MANIFEST & SHA256SUMS."""
    out_dir.mkdir(parents=True, exist_ok=True)
    step_dir = out_dir / "step"
    stl_dir = out_dir / "stl"
    step_dir.mkdir(exist_ok=True)
    stl_dir.mkdir(exist_ok=True)

    fcl_report = check_fcl_and_ocp_neighbors()
    git_sha = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()

    parts_manifest = []
    checksum_lines = []

    for joint, target in CHEEK_PAIRS:
        name = f"{joint}_cheek"
        span = float(BY[target].origin[1, 3])
        y, z = links._cheek_fixings(joint, target)

        baseline = build_variant_cheek(joint, target, throat_r=1.40)
        naive_30 = build_variant_cheek(joint, target, throat_r=1.50)
        revised = links._cheek(joint, target)

        assert BRepCheck_Analyzer(revised.wrapped).IsValid(), f"Invalid BRep: {name}"
        assert len(revised.Solids()) == 1, f"Multiple solids: {name}"
        added_vol = revised.cut(baseline).Volume()
        assert added_vol < 1e-6, f"Revised cheek added volume outside baseline: {name} ({added_vol})"

        print_shape = to_print_orientation(revised)
        pbb = print_shape.BoundingBox(1e-4)

        step_path = step_dir / f"{name}.step"
        stl_path = stl_dir / f"{name}.stl"
        cq.exporters.export(print_shape, str(step_path), exportType="STEP")
        cq.exporters.export(print_shape, str(stl_path), exportType="STL", tolerance=0.01, angularTolerance=0.1)

        # Round-trip STEP verification
        reimp = cq.importers.importStep(str(step_path)).val()
        assert BRepCheck_Analyzer(reimp.wrapped).IsValid(), f"Invalid reimported STEP: {name}"
        assert len(reimp.Solids()) == 1
        step_vol_err = abs(reimp.Volume() - print_shape.Volume())
        assert step_vol_err < 1e-3, f"STEP volume drift {step_vol_err} on {name}"

        # Watertight STL verification
        mesh = trimesh.load_mesh(str(stl_path))
        assert mesh.is_watertight, f"Non-watertight STL: {name}"
        stl_vol_err = abs(float(mesh.volume) - print_shape.Volume())

        step_hash = sha256_file(step_path)
        stl_hash = sha256_file(stl_path)
        checksum_lines.append(f"{step_hash}  step/{name}.step")
        checksum_lines.append(f"{stl_hash}  stl/{name}.stl")

        relieved_outer = span > 28.0
        open_above_head = span < 24.0
        if open_above_head:
            relief_kind = "open_above_head_spine"
        elif relieved_outer:
            relief_kind = "u_slot_to_head"
        else:
            relief_kind = "bore_3.04_outer_slot_7.50"

        parts_manifest.append({
            "part": name,
            "joint": joint,
            "target": target,
            "span_mm": round(span, 3),
            "relief_kind": relief_kind,
            "material": "PETG",
            "print_orientation": {
                "bed_face": "Flat metal-facing side (local X = SPLIT = -1.75 mm) on Z = 0",
                "print_up_local": [-1, 0, 0],
                "rotation_from_drive_local": "rotate +90 deg about +Y, translate +Z so zmin = 0",
                "bed_area_mm2": bed_contact_area(revised),
                "bbox_mm": {
                    "x": [round(pbb.xmin, 3), round(pbb.xmax, 3)],
                    "y": [round(pbb.ymin, 3), round(pbb.ymax, 3)],
                    "z": [round(pbb.zmin, 3), round(pbb.zmax, 3)],
                },
            },
            "volume_mm3": {
                "baseline": round(baseline.Volume(), 2),
                "revised": round(revised.Volume(), 2),
                "added_outside_baseline": round(added_vol, 6),
                "step_roundtrip_err": round(step_vol_err, 6),
                "stl_vol_err": round(stl_vol_err, 4),
            },
            "screw_seat_coverage": screw_seat_coverage(revised, y, z),
            "driver_lanes": {
                "baseline": check_driver_lanes(joint, target, baseline),
                "revised": check_driver_lanes(joint, target, revised),
            },
            "walls": {
                "baseline": analytic_hole_walls(joint, target, 1.40, False, False),
                "naive_30": analytic_hole_walls(joint, target, 1.50, False, False),
                "revised": analytic_hole_walls(joint, target, links.CHEEK_THROAT_R, relieved_outer, open_above_head),
            },
            "slice_slivers_mm2": {
                "baseline": {str(k): list(v) for k, v in slice_wall_slivers(baseline).items()},
                "naive_30": {str(k): list(v) for k, v in slice_wall_slivers(naive_30).items()},
                "revised": {str(k): list(v) for k, v in slice_wall_slivers(revised).items()},
            },
            "ocp_fcl_neighbors": fcl_report[joint],
            "files": {
                "step": {"path": f"step/{name}.step", "sha256": step_hash, "bytes": step_path.stat().st_size},
                "stl": {"path": f"stl/{name}.stl", "sha256": stl_hash, "bytes": stl_path.stat().st_size,
                        "watertight": True, "triangles": int(len(mesh.faces))},
            },
        })

    manifest = {
        "schema": "hand20.slim.cheek_access.release.v1",
        "git_head": git_sha,
        "throat_radius_mm": links.CHEEK_THROAT_R,
        "throat_diameter_mm": round(2.0 * links.CHEEK_THROAT_R, 3),
        "process_assumptions": {
            "printer": "Anycubic Kobra X (0.4 mm nozzle)",
            "material": "PETG",
            "bead_width_mm": PETG_BEAD_MM,
            "hole_diametral_shrink_mm": PETG_HOLE_SHRINK_MM,
            "driver": "Wiha 26704 / Wera 2067 TX 4 (Ø2.50 mm blade)",
            "screw": "NBK SNZCXS-M1.6-4 (head Ø2.40 x 0.50 mm, shank Ø1.60 mm)",
        },
        "parts": parts_manifest,
    }

    manifest_path = out_dir / "MANIFEST.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    manifest_hash = sha256_file(manifest_path)
    checksum_lines.append(f"{manifest_hash}  MANIFEST.json")
    (out_dir / "SHA256SUMS").write_text("\n".join(sorted(checksum_lines)) + "\n")
    return manifest


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", type=Path, required=True, help="Output release directory")
    args = parser.parse_args(argv)
    manifest = export_release(args.export)
    print(f"Exported {len(manifest['parts'])} print-oriented cheeks to {args.export}")
    for p in manifest["parts"]:
        lanes = [r["status"] for r in p["driver_lanes"]["revised"]]
        min_r = min(r["free_radius_mm"] for r in p["driver_lanes"]["revised"])
        s41 = p["slice_slivers_mm2"]["revised"]["0.41"]
        s50 = p["slice_slivers_mm2"]["revised"]["0.5"]
        print(
            f"  {p['part']:18s} {p['relief_kind']:24s} lanes={lanes} min_r={min_r:.3f} "
            f"seat={p['screw_seat_coverage']} bed={p['print_orientation']['bed_area_mm2']:5.1f} "
            f"@0.41={s41} @0.50={s50}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
