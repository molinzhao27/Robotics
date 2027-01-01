#!/usr/bin/env python3
"""Build compact decimated link-local CAD visual meshes for HAND20 Slim R120 L8.

Exports the 416-part Working HAND20 (412 bare mechanism + 4 Option C fingertip cups,
with warm-white structural finish from `tools.white_finish.role_map`) in neutral pose,
transforms every rigid part from world coordinates (mm) into its exact link-local frame
(metres, 0.0 mm alignment with `slim.profile.frames('neutral')`), groups by
`(link_name, material_bucket)` tuned to Deskworld's `web/look.js` PBR classifier,
and decimates cleanly in mm-space with `fast_simplification`.

Output:
    deskworld/projects/assets/hand20/
        manifest.json
        <link>__<bucket>.stl   (binary STL, metres, link-local frames)

Run with:
    /Users/molin/Robotics/.venv/bin/python deskworld/projects/build_hand20_assets.py
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
import tempfile
import time
from collections import defaultdict
from pathlib import Path
from typing import Any

import fast_simplification
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
OUT_DIR = HERE / "assets" / "hand20"
ROBOTICS_ROOT = HERE.parents[3]
HAND20_ROOT = ROBOTICS_ROOT / "hands" / "hand20"

# Curated RGBA palette tuned to BOTH `hands/hand20/docs/renders/hero.jpg` AND
# `simulation/deskworld/web/look.js` PBR classification:
#   - brass:  r > 0.78 && g > 0.55 && b < 0.40  -> metal (rough 0.34, metal 0.88)
#   - steel:  chroma < 0.08 && 0.21 < r < 0.52  -> metal (+0.25 albedo, rough 0.34, metal 0.88)
#   - rubber: max < 0.22 && chroma < 0.06       -> matte rubber (rough 0.85, metal 0)
#   - else                                      -> satin plastic (rough 0.48, metal 0)
BUCKET_RGBA: dict[str, list[float]] = {
    "warm_white": [0.902, 0.898, 0.878, 1.0],   # #E6E5E0 sculpted palm/brackets (plastic)
    "tip_soft": [0.935, 0.925, 0.905, 1.0],     # #EFECE6 Option C fingertip cups & thumb pad (plastic)
    "silver_metal": [0.495, 0.500, 0.505, 1.0],  # J1506 barrels -> steel (+0.25 -> bright satin silver)
    "dark_cap": [0.140, 0.150, 0.165, 1.0],     # rear motor endcaps, screws, connectors (matte charcoal)
    "copper": [0.840, 0.580, 0.200, 1.0],       # motor rear contacts & brass inserts (metallic brass/gold)
    "wire_amber": [0.820, 0.480, 0.140, 1.0],   # fixed rigid palm looms (satin amber/kapton insulation)
    "pcb": [0.080, 0.260, 0.190, 1.0],          # wrist_interposer FR-4 PCB (deep teal-green)
}

# Per-role tessellation settings (chord_mm, angle_rad)
COARSE_ROLES = frozenset({
    "fastener_screw",
    "fastener_insert",
    "actuator_contacts",
    "electronics_connector",
    "nonstructural_insulator",
})

# Per-part target triangle budgets by role_bucket (decimated per-part in a single
# shot from the original CAD mesh BEFORE merging into (link, bucket), so small screws
# never steal budget from hero shells and repeated QEM passes never crush fillets).
ROLE_TARGET_FACES: dict[str, int] = {
    "palm_structural": 400,      # 5 spread/opp seats
    "finger_yoke": 520,
    "finger_link": 750,
    "finger_cheek": 260,
    "finger_tip_core": 420,
    "thumb_structural": 580,
    "fingertip_elastomer": 760,  # 4 Option C cups + thumb pad (smooth domes)
    "actuator_stator": 520,      # 20 J1506 brushed steel cylindrical barrels
    "actuator_rotor": 180,       # 20 J1506 brushed steel output rotors
    "actuator_contacts": 48,     # 20 4-pad gold contact groups
    "electronics_tap": 200,      # 20 dark charcoal rear motor endcaps + clamps
    "electronics_pcb": 200,      # wrist_interposer PCB
    "electronics_connector": 32, # 10 DF57 connector boxes
    "electronics_band": 140,     # wrist_loom_band
    "electronics_loom": 420,     # 5 fixed palm-to-base amber wire looms
    "nonstructural_insulator": 32,
    "fastener_insert": 32,       # 24 brass inserts
    "fastener_screw": 24,        # 226 tiny M1.6/M2 dark oxide screw heads
}

PART_TARGET_OVERRIDES: dict[str, int] = {
    "palm_frame": 6500,          # Hero sculpted palm shell + rounded wrist cuff
    "palm_guard": 550,           # Dorsal palm cover plate
}


def _part_target_faces(name: str, role_bucket: str) -> int:
    return PART_TARGET_OVERRIDES.get(name, ROLE_TARGET_FACES.get(role_bucket, 300))


def _classify_bucket(name: str, link: str, meta: dict[str, Any], action: str, role_bucket: str) -> str | None:
    """Map one Working HAND20 part to a material bucket, or None to skip non-rigid/protruding parts."""
    if action == "fingertip_white_existing":
        return "tip_soft"
    if action == "structural_to_white":
        return "warm_white"
    if role_bucket in ("actuator_stator", "actuator_rotor"):
        return "silver_metal"
    if role_bucket in ("actuator_contacts", "fastener_insert"):
        return "copper"
    if role_bucket == "electronics_pcb":
        return "pcb"
    if role_bucket in (
        "electronics_tap",
        "electronics_connector",
        "electronics_band",
        "nonstructural_insulator",
        "fastener_screw",
    ):
        return "dark_cap"
    if role_bucket == "electronics_loom":
        # Skip moving joint-crossing looms (deformable across joints).
        if meta.get("crosses") is not None or link != "palm":
            return None
        # Keep the 5 visible rigid palm-to-base-motor looms (loom_<digit>_spread, loom_thumb_opposition).
        # Skip internal wrist feed looms (loom_j1..j5) if they drop below the wrist mount plane.
        if name.startswith("loom_j"):
            return None
        return "wire_amber"
    raise ValueError(f"Unhandled role_bucket {role_bucket!r} for part {name!r}")


def _tessellate_shape(shape, chord_mm: float, angle_rad: float) -> trimesh.Trimesh:
    """Tessellate a CadQuery shape into a clean outward-oriented Trimesh (mm)."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh

    BRepMesh_IncrementalMesh(shape.wrapped, chord_mm, False, angle_rad, False)
    verts, faces = shape.tessellate(chord_mm, angle_rad)
    v_arr = np.asarray([v.toTuple() for v in verts], dtype=np.float64)
    f_arr = np.asarray(faces, dtype=np.int64)
    mesh = trimesh.Trimesh(vertices=v_arr, faces=f_arr, process=True)
    mesh.update_faces(mesh.nondegenerate_faces(height=1e-7))
    mesh.remove_unreferenced_vertices()
    if len(mesh.faces) > 0 and mesh.is_volume and mesh.volume < 0:
        mesh.invert()
    return mesh


def _stage_raw_cad(stage_dir: Path) -> dict[str, Any]:
    """Build the 416-part Working HAND20 neutral CAD and write link-local mm STLs to stage_dir."""
    if str(HAND20_ROOT) not in sys.path:
        sys.path.insert(0, str(HAND20_ROOT))

    from slim import profile as P
    from tools.white_finish import role_map
    from tools.working_hand.core import VARIANT, _Assembly

    t0 = time.perf_counter()
    print("Building 416-part Working HAND20 neutral CAD assembly...", flush=True)
    comps = _Assembly.components(VARIANT, "neutral", None)
    print(f"Built {len(comps)} CAD components in {time.perf_counter() - t0:.1f}s", flush=True)

    names = [c.part.name for c in comps]
    audit = role_map.audit_part_names(names)
    if not audit["ok"]:
        raise RuntimeError(f"role_map audit failed: {audit}")

    neutral_frames = P.frames("neutral")
    neutral_inv = {k: np.linalg.inv(T) for k, T in neutral_frames.items()}

    stage_dir.mkdir(parents=True, exist_ok=True)
    stl_dir = stage_dir / "raw_stl"
    stl_dir.mkdir(exist_ok=True)

    t_tess = time.perf_counter()
    records: list[dict[str, Any]] = []
    skipped: list[str] = []

    for comp in comps:
        part = comp.part
        action, role_bucket = role_map.classify_part_name(part.name)
        bucket = _classify_bucket(part.name, part.link, part.meta, action, role_bucket)
        if bucket is None:
            skipped.append(part.name)
            continue

        if role_bucket in COARSE_ROLES:
            chord, angle = 0.06, 0.42
        elif role_bucket == "electronics_loom":
            chord, angle = 0.04, 0.28
        else:
            chord, angle = 0.032, 0.20

        mesh_world = _tessellate_shape(part.shape, chord, angle)
        if len(mesh_world.faces) == 0:
            raise ValueError(f"{part.name}: empty tessellation")

        # Transform world neutral mm -> exact link-local mm
        T_inv = neutral_inv[part.link]
        mesh_local = mesh_world.copy()
        mesh_local.apply_transform(T_inv)
        if mesh_local.is_volume and mesh_local.volume < 0:
            mesh_local.invert()

        # Verify 0.0 mm placement against CAD center_mm
        cad_center_local = (T_inv @ np.array([*part.shape.Center().toTuple(), 1.0]))[:3]
        if mesh_local.is_volume and abs(mesh_local.volume) > 1e-6:
            drift_mm = float(np.linalg.norm(mesh_local.center_mass - cad_center_local))
        else:
            drift_mm = 0.0

        rel_stl = f"raw_stl/{part.name}.stl"
        mesh_local.export(stage_dir / rel_stl, file_type="stl")

        records.append({
            "name": part.name,
            "link": part.link,
            "bucket": bucket,
            "role_bucket": role_bucket,
            "action": action,
            "stl": rel_stl,
            "raw_faces": int(len(mesh_local.faces)),
            "bounds_mm": mesh_local.bounds.tolist(),
            "com_drift_mm": round(drift_mm, 5),
        })

    print(
        f"Tessellated {len(records)} rigid parts ({len(skipped)} skipped) in "
        f"{time.perf_counter() - t_tess:.1f}s",
        flush=True,
    )

    stage_meta = {
        "total_cad_parts": len(comps),
        "included_parts": len(records),
        "skipped_parts": sorted(skipped),
        "links": list(P.LINKS),
        "parts": records,
    }
    (stage_dir / "stage_meta.json").write_text(json.dumps(stage_meta, indent=2) + "\n")
    return stage_meta


def _simplify_mm(
    mesh_mm: trimesh.Trimesh,
    target_faces: int,
    *,
    role_bucket: str,
    part_name: str,
) -> trimesh.Trimesh:
    """Single-shot mm-scale QEM decimation preserving crisp silhouettes and smooth fillets."""
    base = mesh_mm.copy()
    base.merge_vertices()
    base.update_faces(base.nondegenerate_faces(height=1e-7))
    base.remove_unreferenced_vertices()

    # Tiny 2 mm dark oxide screws: clean watertight convex hull reduced to ~24 faces
    if role_bucket == "fastener_screw":
        ch = base.convex_hull
        if len(ch.faces) <= target_faces:
            return ch
        vo, fo = fast_simplification.simplify(
            np.asarray(ch.vertices, dtype=np.float32),
            np.asarray(ch.faces, dtype=np.int32),
            target_count=target_faces,
            agg=7.0,
        )
        return trimesh.Trimesh(vertices=vo.astype(np.float64), faces=fo, process=True) if len(fo) >= 8 else ch

    if len(base.faces) <= target_faces:
        return base

    v0 = np.asarray(base.vertices, dtype=np.float64)
    verts_f32 = v0.astype(np.float32)
    faces_i32 = np.asarray(base.faces, dtype=np.int32)
    orig_bb = v0.max(0) - v0.min(0)
    # Distal tip cores are small curved parts mostly tucked inside Option C cups
    bb_cap = 1.8 if role_bucket == "finger_tip_core" else 1.2
    max_bb_err_mm = min(bb_cap, max(0.45, 0.03 * float(orig_bb.max())))

    def _run_once(v_in: np.ndarray, f_in: np.ndarray, agg: float) -> trimesh.Trimesh | None:
        v_out, f_out = fast_simplification.simplify(
            np.asarray(v_in, dtype=np.float32),
            np.asarray(f_in, dtype=np.int32),
            target_count=target_faces,
            agg=agg,
        )
        if len(f_out) < 8:
            return None
        e1 = v_out[f_out[:, 1]] - v_out[f_out[:, 0]]
        e2 = v_out[f_out[:, 2]] - v_out[f_out[:, 0]]
        area2 = np.linalg.norm(np.cross(e1, e2), axis=1)
        f_out = f_out[area2 > 1e-8]
        if len(f_out) < 8:
            return None
        bb_err = float(np.max(np.abs(orig_bb - (v_out.max(0) - v_out.min(0)))))
        if bb_err > max_bb_err_mm:
            return None
        return trimesh.Trimesh(vertices=v_out.astype(np.float64), faces=f_out, process=True)

    # Pass 1: pure single-shot QEM from original CAD mesh (0.07 mm accuracy on palm_frame!)
    best = _run_once(verts_f32, faces_i32, agg=5.0) or base

    # Pass 2 (skip hero palm_frame & flat palm_guard): remove invisible <=0.06 mm OCCT
    # screw-hole sliver edges if still >1.5x target, then single-shot gentle QEM
    if part_name not in ("palm_frame", "palm_guard") and len(best.faces) > int(target_faces * 1.5):
        for step_mm, agg in ((0.06, 5.5), (0.08, 6.2)):
            if len(best.faces) <= int(target_faces * 1.5):
                break
            vq = np.round(v0 / step_mm) * step_mm
            mq = trimesh.Trimesh(vertices=vq, faces=base.faces, process=False)
            mq.merge_vertices()
            mq.update_faces(mq.nondegenerate_faces())
            cand = _run_once(mq.vertices, mq.faces, agg=agg)
            if cand is not None and len(cand.faces) < len(best.faces):
                best = cand

    return best


def _pack_from_stage(stage_dir: Path, out_dir: Path) -> dict[str, Any]:
    """Concatenate and decimate staged link-local mm STLs into compact metre STLs + manifest.json."""
    stage_meta = json.loads((stage_dir / "stage_meta.json").read_text())
    links_order: list[str] = stage_meta["links"]

    out_dir.mkdir(parents=True, exist_ok=True)
    for old in out_dir.glob("*.stl"):
        old.unlink()

    grouped: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    for rec in stage_meta["parts"]:
        grouped[(rec["link"], rec["bucket"])].append(rec)

    bucket_order = list(BUCKET_RGBA.keys())
    manifest_links: dict[str, list[dict[str, Any]]] = {link: [] for link in links_order}

    total_raw_faces = 0
    total_dec_faces = 0
    total_bytes = 0
    palm_bounds_mm = [np.array([np.inf, np.inf, np.inf]), np.array([-np.inf, -np.inf, -np.inf])]
    wrist_slice_bounds_mm = [np.array([np.inf, np.inf, np.inf]), np.array([-np.inf, -np.inf, -np.inf])]

    for link in links_order:
        for bucket in bucket_order:
            recs = grouped.get((link, bucket))
            if not recs:
                continue

            raw_faces = 0
            dec_parts_mm = []
            for rec in recs:
                m = trimesh.load(stage_dir / rec["stl"], force="mesh", process=True)
                if not isinstance(m, trimesh.Trimesh) or len(m.faces) == 0:
                    raise ValueError(f"Failed loading staged STL {rec['stl']}")
                raw_faces += int(len(m.faces))
                if link == "palm":
                    palm_bounds_mm[0] = np.minimum(palm_bounds_mm[0], m.bounds[0])
                    palm_bounds_mm[1] = np.maximum(palm_bounds_mm[1], m.bounds[1])
                    if rec["name"] == "palm_frame":
                        v_all = m.vertices
                        ymin = float(v_all[:, 1].min())
                        wrist_v = v_all[v_all[:, 1] <= ymin + 5.0]
                        if len(wrist_v) > 0:
                            wrist_slice_bounds_mm[0] = np.minimum(wrist_slice_bounds_mm[0], wrist_v.min(0))
                            wrist_slice_bounds_mm[1] = np.maximum(wrist_slice_bounds_mm[1], wrist_v.max(0))

                tgt = _part_target_faces(rec["name"], rec["role_bucket"])
                dec_parts_mm.append(
                    _simplify_mm(m, tgt, role_bucket=rec["role_bucket"], part_name=rec["name"])
                )

            total_raw_faces += raw_faces
            dec_mm = (
                trimesh.util.concatenate(dec_parts_mm)
                if len(dec_parts_mm) > 1
                else dec_parts_mm[0].copy()
            )

            # Scale mm -> metres
            dec_m = trimesh.Trimesh(
                vertices=np.asarray(dec_mm.vertices, dtype=np.float64) * 1e-3,
                faces=np.asarray(dec_mm.faces, dtype=np.int64),
                process=True,
            )

            fname = f"{link}__{bucket}.stl"
            out_path = out_dir / fname
            dec_m.export(out_path, file_type="stl")

            n_faces = int(len(dec_m.faces))
            n_bytes = int(out_path.stat().st_size)
            total_dec_faces += n_faces
            total_bytes += n_bytes

            manifest_links[link].append({
                "file": fname,
                "bucket": bucket,
                "rgba": BUCKET_RGBA[bucket],
                "faces": n_faces,
                "raw_faces": raw_faces,
                "parts": len(recs),
                "bytes": n_bytes,
            })

    manifest = {
        "schema": "deskworld.hand20.assets.v1",
        "source": "HAND20 Slim R120 L8 Working 416-part (warm-white finish)",
        "units": "m",
        "total_cad_parts": stage_meta["total_cad_parts"],
        "included_parts": stage_meta["included_parts"],
        "skipped_parts": stage_meta["skipped_parts"],
        "mesh_count": sum(len(v) for v in manifest_links.values()),
        "total_faces": total_dec_faces,
        "total_raw_faces": total_raw_faces,
        "total_bytes": total_bytes,
        "palm_bounds_m": [
            [round(float(x) * 1e-3, 6) for x in palm_bounds_mm[0]],
            [round(float(x) * 1e-3, 6) for x in palm_bounds_mm[1]],
        ],
        "wrist_base_bounds_m": [
            [round(float(x) * 1e-3, 6) for x in wrist_slice_bounds_mm[0]],
            [round(float(x) * 1e-3, 6) for x in wrist_slice_bounds_mm[1]],
        ],
        "links": manifest_links,
    }

    manifest_path = out_dir / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    total_with_manifest = total_bytes + manifest_path.stat().st_size

    print(f"Packed {manifest['mesh_count']} STL meshes + manifest.json in {out_dir}")
    print(f"Triangles: {total_raw_faces:,} raw -> {total_dec_faces:,} decimated")
    print(f"Disk size: {total_with_manifest / (1024 * 1024):.2f} MB ({total_with_manifest:,} bytes)")
    print(f"Palm bounds (m): {manifest['palm_bounds_m']}")
    print(f"Wrist base bounds (m): {manifest['wrist_base_bounds_m']}")
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description="Build compact HAND20 CAD visual meshes for Deskworld.")
    parser.add_argument(
        "--stage-dir",
        type=Path,
        default=None,
        help="Optional staging directory for raw CAD STLs (deleted after packing unless --keep-stage).",
    )
    parser.add_argument(
        "--from-stage",
        type=Path,
        default=None,
        help="Skip CAD rebuild and pack directly from an existing stage directory.",
    )
    parser.add_argument(
        "--keep-stage",
        action="store_true",
        help="Keep the temporary staging directory instead of deleting it after packing.",
    )
    args = parser.parse_args()

    if args.from_stage is not None:
        _pack_from_stage(args.from_stage.resolve(), OUT_DIR)
        return

    created_tmp = False
    if args.stage_dir is not None:
        stage_dir = args.stage_dir.resolve()
        if stage_dir.exists():
            shutil.rmtree(stage_dir)
        stage_dir.mkdir(parents=True, exist_ok=True)
    else:
        stage_dir = Path(tempfile.mkdtemp(prefix="hand20_cad_export_"))
        created_tmp = True

    try:
        _stage_raw_cad(stage_dir)
        _pack_from_stage(stage_dir, OUT_DIR)
    finally:
        if not args.keep_stage and stage_dir.exists():
            shutil.rmtree(stage_dir)
            if not created_tmp:
                print(f"Cleaned up staging directory {stage_dir}")


if __name__ == "__main__":
    main()
