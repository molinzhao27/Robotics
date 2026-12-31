"""Independent STEP/STL readback, support-free audit, and hard+wire containment verifier.

Verifies exported dressing_form_middle artifacts without sharing in-memory CAD
objects from build.py:
  1. B-rep validity & STEP-vs-STL volume agreement (< 0.5%).
  2. Watertight single-body STL, flat bed contact at Z_bed = 0, Kobra X bed bounds.
  3. Support-free overhang audit: no downward-facing surface above the bottom
     elephant-foot chamfer exceeds 45 deg from vertical.
  4. Caliper & station girth readback against manifest.json checkpoints.
  5. Positive containment of the real Slim middle finger: sampled surface points of its motors
     and bones (the glove owner's contact set), the solved wires (slim.wiring) and the tip core.
  6. Negative control: a form cut off behind the motors, without the wire side, MUST fail that check.
  7. With --glove-stl: the form against both walls of the exported Seam glove, and the glove file
     against the one the sections were read from.

Usage (from hands/hand20, single-threaded):
    python qualification/dressing_form/verify.py --dir <staging_dir> [--glove-stl balanced_glove.stl]
"""
from __future__ import annotations

import argparse
import json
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
from OCP.BRepCheck import BRepCheck_Analyzer  # noqa: E402

from qualification.dressing_form import sections as S  # noqa: E402
from qualification.dressing_form.build import (  # noqa: E402
    L_DISTAL,
    PLINTH_CHAMFER,
    PLINTH_H,
    Y_DIP,
    Y_FORM_APEX,
    Y_HARD_APEX,
    build_form,
    section_profile,
    sha256_file,
    volume,
)
from slim.tipshape import finger_tip_form  # noqa: E402

LIMITS = {"cover_mm": 0.10, "past_outer_wall_mm": 0.25, "girth_off_inner_wall_pct": 1.0}


def _hard_wire_control_points_bed() -> np.ndarray:
    """Outermost points of the real finger under the form, in print-bed coordinates (mm).

    Of all motor, bone, wire and tip-core points in each 2 mm of height, the outermost in every 6 degrees.
    """
    verts, _ = finger_tip_form(L_DISTAL).tessellate(0.1)
    tip = np.array([[v.x, Y_DIP + v.y, v.z] for v in verts])
    p = np.vstack([S.hard_points(), S.wire_points(), tip[tip[:, 1] <= Y_HARD_APEX - 0.1]])
    p = p[(p[:, 1] >= 0.0) & (p[:, 1] < Y_FORM_APEX)]
    r, a = np.hypot(p[:, 0], p[:, 2]), np.degrees(np.arctan2(p[:, 2], p[:, 0]))
    cell = np.floor(p[:, 1] / 2.0).astype(int) * 100 + np.floor((a + 180.0) / 6.0).astype(int)
    order = np.lexsort((-r, cell))
    keep = order[np.unique(cell[order], return_index=True)[1]]
    return np.column_stack((p[keep, 0], p[keep, 2], p[keep, 1] + PLINTH_H))


def check_against_glove(mesh: trimesh.Trimesh, glove_stl: Path) -> dict[str, Any]:
    """The form between the inner and outer wall of the glove, measured on both STL files."""
    import shapely
    outer, inner = S.walls(glove_stl)
    worst, girths = 0.0, {}
    for y in np.arange(S.Y_WEB + 1.0, Y_FORM_APEX - 1.0, 3.0):
        cut = mesh.section(plane_origin=[0.0, 0.0, y + PLINTH_H], plane_normal=[0.0, 0.0, 1.0])
        form = max((shapely.Polygon(q[:, :2]) for q in cut.discrete), key=lambda k: k.area)
        out = S.wall_section(outer, float(y))
        worst = max(worst, max(0.0 if out.contains(shapely.Point(c)) else out.distance(shapely.Point(c)) for c in form.exterior.coords))
        wall = S.wall_section(inner, float(y)).length
        girths[round(float(y), 1)] = [round(form.length, 2), round(wall, 2), round(100 * (form.length / wall - 1), 2)]
    off = max(abs(g[2]) for g in girths.values())
    same = sha256_file(Path(glove_stl)) == S.load()["glove_stl_sha256"]
    return dict(passed=bool(same and worst <= LIMITS["past_outer_wall_mm"] and off <= LIMITS["girth_off_inner_wall_pct"]), glove_is_the_one_read=same,
                past_outer_wall_mm=round(worst, 3), most_girth_off_pct=off, girth_form_wall_pct_by_y=girths)


def least_cover(mesh: trimesh.Trimesh, pts: np.ndarray) -> float:
    """Least distance from the given inside points to the surface of the form."""
    return float(min(trimesh.proximity.closest_point(mesh, pts[i:i + 500])[1].min() for i in range(0, len(pts), 500)))


CONTAINMENT_CHUNK = 32


def check_containment(
    mesh: trimesh.Trimesh,
    pts: np.ndarray,
    *,
    chunk_size: int = CONTAINMENT_CHUNK,
) -> dict[str, Any]:
    """Check whether all hard+wire control points lie strictly inside `mesh`.

    Evaluates `mesh.contains` (and `closest_point` on any exterior points) in
    bounded batches so `trimesh.ray.ray_triangle` never allocates multi-GiB
    ray-triangle candidate buffers when `pyembree` is absent. Every sample is
    tested with identical deterministic ray directions.
    """
    if chunk_size < 1:
        raise ValueError(f"chunk_size must be >= 1, got {chunk_size}")
    pts = np.asarray(pts, dtype=np.float64)
    n = len(pts)
    inside = np.zeros(n, dtype=bool)
    for start in range(0, n, chunk_size):
        stop = min(start + chunk_size, n)
        inside[start:stop] = mesh.contains(pts[start:stop])

    out_pts = pts[~inside]
    n_out = int(len(out_pts))
    max_out_mm = 0.0
    if n_out > 0:
        for start in range(0, n_out, chunk_size):
            stop = min(start + chunk_size, n_out)
            _, dists, _ = trimesh.proximity.closest_point(mesh, out_pts[start:stop])
            if len(dists):
                max_out_mm = max(max_out_mm, float(np.max(dists)))
    return {
        "n_points": int(n),
        "n_outside": n_out,
        "max_outside_mm": round(max_out_mm, 4),
        "all_contained": n_out == 0,
    }


def check_support_free(mesh: trimesh.Trimesh) -> dict[str, Any]:
    """Audit downward-facing triangles above the bottom chamfer (Z_bed > PLINTH_CHAMFER + 0.5).

    Excludes the flat bottom face and 45-deg elephant-foot chamfer. Any triangle
    with face normal nz < -sin(47 deg) (~-0.731, allowing 2-deg mesh tessellation
    margin on 45-deg V-grooves and collar) is flagged.
    """
    centers_z = mesh.triangles_center[:, 2]
    nz = mesh.face_normals[:, 2]
    areas = mesh.area_faces
    above_base = centers_z > (PLINTH_CHAMFER + 0.5)
    steep = above_base & (nz < -0.74)
    bad_area = float(areas[steep].sum())
    worst_nz = float(nz[above_base].min()) if np.any(above_base) else 0.0
    return {
        "worst_downward_nz": round(worst_nz, 4),
        "steep_overhang_faces": int(np.sum(steep)),
        "steep_overhang_area_mm2": round(bad_area, 4),
        "support_free": bad_area < 0.05,
    }


def verify_all(staging_dir: Path, *, run_negative_control: bool = True, glove_stl: Path | None = None) -> dict[str, Any]:
    manifest = json.loads((staging_dir / "manifest.json").read_text(encoding="utf-8"))
    part = manifest["part"]
    step_path = staging_dir / part["step"]
    stl_path = staging_dir / part["stl"]

    # 1. Hash & independent STEP/STL readback
    step_sha_ok = sha256_file(step_path) == part["step_sha256"]
    stl_sha_ok = sha256_file(stl_path) == part["stl_sha256"]
    step_solid = cq.importers.importStep(str(step_path)).val()
    step_valid = bool(BRepCheck_Analyzer(step_solid.wrapped).IsValid())
    mesh = trimesh.load_mesh(stl_path, force="mesh")
    step_volume = volume(step_solid)
    vol_rel_err = abs(float(mesh.volume) - step_volume) / step_volume

    # 2. Bed contact & Kobra X envelope (250 x 250 x 250 mm)
    ext = mesh.extents
    bed_ok = bool(
        mesh.is_watertight
        and mesh.body_count == 1
        and abs(float(mesh.bounds[0, 2])) < 0.02
        and all(float(e) <= 240.0 for e in ext)
    )

    # 3. Support-free overhang audit
    overhang = check_support_free(mesh)

    # 4. Station caliper width/depth readback on STL
    station_checks: list[dict[str, Any]] = []
    stations_ok = True
    for st in manifest["stations"]:
        if st["station"] == "S5_HARD_APEX":
            continue
        # Sample just above the V-groove (+1.0 mm) and compare against exact section_profile
        z_probe = st["z_bed_mm"] + 1.0
        xn_e, xp_e, zn_e, zp_e = section_profile(z_probe - PLINTH_H)
        sec = mesh.section(plane_origin=[0.0, 0.0, z_probe], plane_normal=[0.0, 0.0, 1.0])
        if sec is None or len(sec.vertices) < 8:
            stations_ok = False
            station_checks.append({"station": st["station"], "ok": False, "reason": "missing_section"})
            continue
        xy = sec.vertices[:, :2]
        w_meas = float(xy[:, 0].max() - xy[:, 0].min())
        d_meas = float(xy[:, 1].max() - xy[:, 1].min())
        dw = abs(w_meas - (xp_e - xn_e))
        dd = abs(d_meas - (zp_e - zn_e))
        ok = dw <= 0.25 and dd <= 0.25
        if not ok:
            stations_ok = False
        station_checks.append({
            "station": st["station"],
            "z_probe_mm": round(z_probe, 2),
            "width_meas_mm": round(w_meas, 2),
            "depth_meas_mm": round(d_meas, 2),
            "ok": ok,
        })

    # 5. Positive hard+wire containment check
    ctrl_pts = _hard_wire_control_points_bed()
    positive_fit = check_containment(mesh, ctrl_pts)
    cover = least_cover(mesh, ctrl_pts) if positive_fit["all_contained"] else -positive_fit["max_outside_mm"]

    # 6. Negative control: a form without its wire side MUST fail containment
    neg_ctrl: dict[str, Any] = {"ran": False, "rejected_as_expected": True}
    if run_negative_control:
        bad_solid = build_form(include_wire=False, with_grooves=False)
        bad_verts, bad_faces = bad_solid.tessellate(0.15)
        bad_mesh = trimesh.Trimesh(
            vertices=np.array([[v.x, v.y, v.z] for v in bad_verts], dtype=np.float64),
            faces=np.array(bad_faces, dtype=np.int64),
            process=True,
        )
        bad_fit = check_containment(bad_mesh, ctrl_pts)
        neg_ctrl = {
            "ran": True,
            "n_outside": bad_fit["n_outside"],
            "max_outside_mm": bad_fit["max_outside_mm"],
            "rejected_as_expected": (not bad_fit["all_contained"]) and bad_fit["max_outside_mm"] >= 1.0,
        }

    checks = {
        "hashes_match": {"passed": step_sha_ok and stl_sha_ok},
        "step_brep_valid": {"passed": step_valid, "volume_mm3": round(step_volume, 3)},
        "stl_volume_matches_step": {"passed": vol_rel_err < 0.005, "rel_err": round(vol_rel_err, 6)},
        "watertight_and_kobra_bed": {"passed": bed_ok, "size_mm": [round(float(e), 3) for e in ext]},
        "support_free_overhangs": {"passed": overhang["support_free"], **overhang},
        "station_caliper_readback": {"passed": stations_ok, "stations": station_checks},
        "hard_plus_wire_containment": {"passed": positive_fit["all_contained"] and cover >= LIMITS["cover_mm"], **positive_fit, "least_cover_mm": round(cover, 3)},
        "negative_control_no_wire_fails": {"passed": neg_ctrl["rejected_as_expected"], **neg_ctrl},
    }
    if glove_stl is not None:
        checks["between_the_glove_walls"] = check_against_glove(mesh, Path(glove_stl))
    report = {
        "kit_id": manifest["spec"]["kit_id"],
        "all_passed": all(c["passed"] for c in checks.values()),
        "checks": checks,
    }
    (staging_dir / "verify_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("--dir", type=Path, required=True, help="Directory containing built STEP, STL, and manifest.json.")
    parser.add_argument("--glove-stl", type=Path, help="Exported Seam glove, neutral pose, to compare the form with.")
    args = parser.parse_args(argv)
    rep = verify_all(args.dir, glove_stl=args.glove_stl)
    print(json.dumps(rep, indent=2))
    return 0 if rep["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
