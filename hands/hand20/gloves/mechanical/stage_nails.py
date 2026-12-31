"""Stage oriented isolated Slim Plate nail STLs/STEPs + Kobra X test layout + tip44 wall audit.

Portable slicer handoff helper (neutral pose, zero external/home paths in outputs).
Run from hands/hand20:
  OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 \
    python gloves/mechanical/stage_nails.py --out <work>/nail52
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from math import cos, radians, sin
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

BED_MM = (250.0, 250.0)  # Anycubic Kobra X nominal bed


def _rot_x(deg: float) -> np.ndarray:
    a = radians(deg)
    c, s = cos(a), sin(a)
    T = np.eye(4)
    T[1, 1], T[1, 2] = c, -s
    T[2, 1], T[2, 2] = s, c
    return T


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _export_oriented(shape_local: cq.Shape, rot_deg_x: float, stl_path: Path, step_path: Path) -> dict:
    """Orient shape in drive-local frame by rot_deg_x, center XY at 0, seat Z_min = 0."""
    from handcad.core import place
    from handcad.export_mesh import write_stl

    R = _rot_x(rot_deg_x)
    rotated = place(shape_local, R)
    bb = rotated.BoundingBox(0.01)
    cx = 0.5 * (bb.xmin + bb.xmax)
    cy = 0.5 * (bb.ymin + bb.ymax)
    z0 = bb.zmin
    shift = np.eye(4)
    shift[:3, 3] = (-cx, -cy, -z0)
    T_bed_from_drive = shift @ R
    oriented = place(shape_local, T_bed_from_drive)

    vol = float(oriented.Volume(1e-6))
    stl_info = write_stl(stl_path, oriented, vol, True, np.eye(4))
    step_path.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(oriented, str(step_path), exportType="STEP")

    # Measure bed contact footprint (z <= 0.15 mm), overhang area (nz < -cos(45 deg)), and 3D thickness
    mesh = trimesh.load_mesh(stl_path)
    areas = mesh.area_faces
    normals = mesh.face_normals
    centers = mesh.triangles_center
    bed_mask = (centers[:, 2] <= 0.15) & (normals[:, 2] < -0.85)
    overhang_mask = (centers[:, 2] > 0.20) & (normals[:, 2] < -0.7071)

    # Inward-normal thickness stats
    step = max(1, len(mesh.faces) // 600)
    idx = np.arange(0, len(mesh.faces), step)
    origins = centers[idx] - 1e-3 * normals[idx]
    locs, ray_idx, _ = mesh.ray.intersects_location(origins, -normals[idx], multiple_hits=False)
    dists = np.linalg.norm(locs - origins[ray_idx], axis=1) if len(locs) else np.array([0.0])
    valid = dists[dists > 0.10]
    if not len(valid):
        valid = dists

    obb = oriented.BoundingBox(0.01)
    return {
        "stl": f"stl/{stl_path.name}",
        "step": f"step/{step_path.name}",
        "stl_sha256": stl_info["stl_sha256"],
        "step_sha256": _sha256(step_path),
        "triangles": stl_info["triangles"],
        "stl_volume_relative_error": round(stl_info["stl_volume_relative_error"], 6),
        "volume_mm3": round(vol, 3),
        "rot_x_deg": rot_deg_x,
        "bed_from_drive_4x4": [[round(float(v), 6) for v in row] for row in T_bed_from_drive],
        "size_mm": [round(obb.xlen, 3), round(obb.ylen, 3), round(obb.zlen, 3)],
        "bounds_mm": [[round(obb.xmin, 3), round(obb.ymin, 3), round(obb.zmin, 3)],
                      [round(obb.xmax, 3), round(obb.ymax, 3), round(obb.zmax, 3)]],
        "bed_contact_area_mm2": round(float(areas[bed_mask].sum()), 2),
        "overhang_gt45_area_mm2": round(float(areas[overhang_mask].sum()), 2),
        "thickness_3d_mm": {
            "p2": round(float(np.percentile(valid, 2)), 3),
            "p10": round(float(np.percentile(valid, 10)), 3),
            "median": round(float(np.median(valid)), 3),
            "max": round(float(np.max(valid)), 3),
        },
    }


def _reconcile_tip44_walls() -> dict:
    """Independent verification of total room (outer - tip44 hard) vs slip clearance vs net cup wall.

    Distinguishes:
      1. total_radial_room_mm = 3D distance from live tip44 hard core to approved Panel A outer skin
      2. slip_clearance_mm    = 0.150 mm (removable slip fit) vs 0.000 mm (cast-in-place control)
      3. net_cup_wall_mm      = total_radial_room_mm - slip_clearance_mm
    """
    from slim import profile
    from slim.mechanical_digits import _tip_loft
    from slim.tipshape import finger_tip_form

    results = {}
    for digit in profile.FINGERS:
        L3 = profile.lengths(digit)[2]
        outer_sh = _tip_loft(digit, L3, inset=0.0)
        hard_sh = finger_tip_form(L3, inset=0.0)

        ov, of = outer_sh.tessellate(0.04, 0.20)
        hv, hf = hard_sh.tessellate(0.04, 0.20)
        om = trimesh.Trimesh(np.array([v.toTuple() for v in ov]), np.array(of), process=True)
        hm = trimesh.Trimesh(np.array([v.toTuple() for v in hv]), np.array(hf), process=True)

        pts = hm.vertices[hm.vertices[:, 1] >= 12.40]
        _, dists, _ = trimesh.proximity.closest_point(om, pts)
        inside = om.contains(pts)
        room = np.where(inside, dists, -dists)

        i_min = int(np.argmin(room))
        worst_p = pts[i_min]
        min_room = float(room[i_min])
        net_slip_015 = min_room - 0.150

        bands = {}
        for y0, y1 in ((12.4, 15.0), (15.0, 18.0), (18.0, 20.5), (20.5, 22.5), (22.5, 24.5)):
            m = (pts[:, 1] >= y0) & (pts[:, 1] < y1)
            if not np.any(m):
                continue
            sub_r, sub_p = room[m], pts[m]
            j = int(np.argmin(sub_r))
            bands[f"Y_{y0:.1f}_{y1:.1f}"] = {
                "min_total_room_mm": round(float(sub_r[j]), 3),
                "net_wall_at_0p15_slip_mm": round(float(sub_r[j] - 0.150), 3),
                "worst_xyz_mm": [round(float(v), 2) for v in sub_p[j]],
            }

        results[digit] = {
            "L3_mm": round(L3, 3),
            "hard_end_mm": round(L3 - 2.0, 3),
            "vertices_checked": int(len(pts)),
            "total_room_lt_0mm_count": int(np.sum(room < 0.0)),
            "total_room_lt_0p60mm_count": int(np.sum(room < 0.60)),
            "total_room_lt_0p85mm_count": int(np.sum(room < 0.85)),
            "min_total_room_mm": round(min_room, 3),
            "p2_total_room_mm": round(float(np.percentile(room, 2)), 3),
            "p10_total_room_mm": round(float(np.percentile(room, 10)), 3),
            "slip_clearance_mm": 0.150,
            "min_net_wall_at_0p15_slip_mm": round(net_slip_015, 3),
            "min_net_wall_cast_in_place_0p00_mm": round(min_room, 3),
            "worst_xyz_mm": [round(float(v), 2) for v in worst_p],
            "fdm_tpu_0p85_feasible_at_0p15_slip": bool(net_slip_015 >= 0.85),
            "cast_elastomer_0p40_feasible_at_0p15_slip": bool(net_slip_015 >= 0.40),
            "bands": bands,
        }
    return results


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    out = args.out
    (out / "stl").mkdir(parents=True, exist_ok=True)
    (out / "step").mkdir(parents=True, exist_ok=True)

    sys.path.insert(0, str(Path.cwd()))
    from handcad.core import place
    from slim import mechanical, profile

    print("Building neutral exact Slim Plate parts over tip44...", flush=True)
    parts = {p.name: p for p in mechanical.build()}

    # All 5 isolated nails on-edge (cuticle down, support-free 3 mm brim) + middle dorsal_up/tilted45 controls
    specs = [
        ("index",  "plate_index_dip_nail",  "index_dip",  "on_edge_cuticle_down",  90.0, (80.0, 145.0),  "On-edge cuticle down: blunt >=0.75 mm C-wrap seat + flat cuticle land, 3 mm brim, support-free"),
        ("middle", "plate_middle_dip_nail", "middle_dip", "on_edge_cuticle_down",  90.0, (105.0, 145.0), "On-edge cuticle down: blunt >=0.75 mm C-wrap seat + flat cuticle land, 3 mm brim, support-free"),
        ("ring",   "plate_ring_dip_nail",   "ring_dip",   "on_edge_cuticle_down",  90.0, (130.0, 145.0), "On-edge cuticle down: blunt >=0.75 mm C-wrap seat + flat cuticle land, 3 mm brim, support-free"),
        ("little", "plate_little_dip_nail", "little_dip", "on_edge_cuticle_down",  90.0, (155.0, 145.0), "On-edge cuticle down: blunt >=0.75 mm C-wrap seat + flat cuticle land, 3 mm brim, support-free"),
        ("thumb",  "plate_thumb_ip_nail",   "thumb_ip",   "on_edge_cuticle_down",  90.0, (180.0, 145.0), "On-edge cuticle down: accepted 99.92% baseline, 3 mm brim, support-free"),
        ("middle", "plate_middle_dip_nail", "middle_dip", "dorsal_up",              0.0, (105.0, 110.0), "Control A: dorsal-up (concave underside tree support)"),
        ("middle", "plate_middle_dip_nail", "middle_dip", "tilted45_cuticle_down", 45.0, (135.0, 110.0), "Control B: cuticle-down 45 deg tilt, dorsal face support-free"),
    ]

    items = []
    for digit, pname, joint, orient, rot_x, bed_xy, note in specs:
        p = parts[pname]
        inv = np.linalg.inv(profile.drive_frame(joint))
        local_shape = place(p.shape, inv)
        tag = f"{pname}_{orient}"
        info = _export_oriented(local_shape, rot_x, out / "stl" / f"{tag}.stl", out / "step" / f"{tag}.step")
        info.update({
            "id": tag,
            "digit": digit,
            "source_part": pname,
            "joint_frame": joint,
            "orientation": orient,
            "kobra_x_bed_xy_mm": list(bed_xy),
            "note": note,
        })
        items.append(info)
        print(
            f"  {tag:44s} size={info['size_mm']} bed_area={info['bed_contact_area_mm2']:5.1f} "
            f"ovh45={info['overhang_gt45_area_mm2']:5.1f} t(p2/p10/med)={info['thickness_3d_mm']['p2']}/{info['thickness_3d_mm']['p10']}/{info['thickness_3d_mm']['median']}",
            flush=True,
        )

    print("\nRunning independent tip44 wall-room reconciliation (index/middle/ring/little)...", flush=True)
    reconcile = _reconcile_tip44_walls()
    for d, r in reconcile.items():
        print(
            f"  {d:7s} total_room_min={r['min_total_room_mm']:+.3f} (<0.60={r['total_room_lt_0p60mm_count']}) "
            f"net_at_0.15_slip={r['min_net_wall_at_0p15_slip_mm']:+.3f} at {r['worst_xyz_mm']} "
            f"fdm0.85={r['fdm_tpu_0p85_feasible_at_0p15_slip']} cast0.40={r['cast_elastomer_0p40_feasible_at_0p15_slip']}",
            flush=True,
        )

    manifest = {
        "schema": "hand20.slim.plate_nail_test_kit.v1",
        "pose": "neutral",
        "material": "PETG, satin warm white",
        "nozzle_mm": 0.40,
        "recommended_layer_height_mm": 0.12,
        "printer_target": "Anycubic Kobra X (250 x 250 mm bed)",
        "units": "mm",
        "items": items,
    }
    kobra_layout = {
        "printer": "Anycubic Kobra X",
        "bed_mm": list(BED_MM),
        "material": "PETG, satin warm white",
        "layer_height_mm": 0.12,
        "nozzle_mm": 0.40,
        "wall_generator": "Arachne (verify outer C-wrap perimeter retention)",
        "brim_mm": {"dorsal_up": 0.0, "on_edge_cuticle_down": 3.0, "tilted45_cuticle_down": 3.0},
        "support_policy": {
            "dorsal_up": "Tree support on concave underside only (touching buildplate, top Z distance 0.20 mm)",
            "on_edge_cuticle_down": "None (3 mm brim only; zero dorsal or inner surface scarring)",
            "tilted45_cuticle_down": "Minimal buildplate-only under proximal underside if slicer flags >50 deg; zero dorsal contact",
        },
        "placements": [
            {"id": it["id"], "stl": it["stl"], "bed_xy_mm": it["kobra_x_bed_xy_mm"], "size_mm": it["size_mm"], "orientation": it["orientation"]}
            for it in items
        ],
    }

    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (out / "kobra_x_layout.json").write_text(json.dumps(kobra_layout, indent=2) + "\n")
    (out / "tip44_wall_reconciliation.json").write_text(json.dumps(reconcile, indent=2) + "\n")
    print(f"\nStaged portable nail kit and tip44 audit to {out}", flush=True)


if __name__ == "__main__":
    main()
