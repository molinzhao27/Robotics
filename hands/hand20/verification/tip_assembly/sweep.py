"""Rigid-body insertion/removal path sweeps for Slim Plate nails, cups, and thumb hood.

All coordinates are in each digit's local drive frame (+Y distal, +Z dorsal, +X rotor).
Reports geometric bounds ONLY (overlap volume, rigid shortfall, minimum opening); makes
no unproved material, retention, or safety assumptions.
"""

from __future__ import annotations

import hashlib
import importlib.util
import math
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq
import manifold3d as mf
import numpy as np
import trimesh
from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy

from handcad.core import place
from slim import fingers, mechanical_digits, thumb
from slim.profile import DIGITS, drive_frame

OVERLAP_FLAG_MM3 = 0.02  # Same rigid-sweep flag threshold as verification/assembly


@dataclass(frozen=True)
class SolidMesh:
    name: str
    mesh: trimesh.Trimesh
    manifold: mf.Manifold


def to_solid_mesh(name: str, shape: cq.Shape, tol: float = 0.03) -> SolidMesh:
    """Tessellate an isolated B-rep copy into a watertight trimesh + manifold3d solid."""
    isolated = cq.Shape.cast(BRepBuilderAPI_Copy(shape.wrapped, True, False).Shape())
    verts, tris = isolated.tessellate(tol)
    v = np.array([[p.x, p.y, p.z] for p in verts], dtype=np.float64)
    f = np.array(tris, dtype=np.int64)
    tm = trimesh.Trimesh(vertices=v, faces=f, process=True)
    m = mf.Manifold(
        mf.Mesh(
            vert_properties=np.asarray(tm.vertices, dtype=np.float32),
            tri_verts=np.asarray(tm.faces, dtype=np.uint32),
        )
    )
    return SolidMesh(name=name, mesh=tm, manifold=m)


def _transform_manifold(m: mf.Manifold, mat4: np.ndarray) -> mf.Manifold:
    return m.transform(np.asarray(mat4[:3, :], dtype=np.float64))


def _translate_mat(vec: np.ndarray) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = vec
    return m


def _pitch_about_x(angle_deg: float, pivot: np.ndarray, lift_vec: np.ndarray) -> np.ndarray:
    """Rotate about local X at `pivot` by `angle_deg` (positive tilts distal tip +Z) and translate."""
    a = math.radians(angle_deg)
    c, s = math.cos(a), math.sin(a)
    R = np.eye(4)
    R[1, 1], R[1, 2] = c, -s
    R[2, 1], R[2, 2] = s, c
    T1, T2, Tl = np.eye(4), np.eye(4), np.eye(4)
    T1[:3, 3] = -pivot
    T2[:3, 3] = pivot
    Tl[:3, 3] = lift_vec
    return Tl @ T2 @ R @ T1


def _penetration_bounds(moving: trimesh.Trimesh, obstacle: trimesh.Trimesh, mat4: np.ndarray) -> dict:
    """Geometric bounding box of the overlap region and max penetration depth (mm)."""
    moved = moving.copy()
    moved.apply_transform(mat4)
    m_mov = mf.Manifold(mf.Mesh(np.asarray(moved.vertices, np.float32), np.asarray(moved.faces, np.uint32)))
    m_obs = mf.Manifold(mf.Mesh(np.asarray(obstacle.vertices, np.float32), np.asarray(obstacle.faces, np.uint32)))
    inter = m_mov ^ m_obs
    vol = float(inter.volume())
    if vol <= 1e-6:
        return {"overlap_mm3": 0.0, "span_xyz_mm": [0.0, 0.0, 0.0], "min_opening_mm": 0.0}
    im = inter.to_mesh()
    pts = np.asarray(im.vert_properties)[:, :3]
    span = (pts.max(0) - pts.min(0)).tolist()
    # Minimum dimension of the overlap volume gives a conservative lower bound on local
    # opening/flex required to clear the rigid interference at this station.
    return {
        "overlap_mm3": round(vol, 4),
        "span_xyz_mm": [round(float(x), 3) for x in span],
        "min_opening_mm": round(float(min(span)), 3),
    }


def sweep_linear(
    moving: SolidMesh,
    obstacles: list[SolidMesh],
    direction: tuple[float, float, float],
    max_dist: float,
    step: float = 0.25,
) -> dict:
    """Sweep `moving` from seated (s=0) out to `max_dist` along unit `direction`."""
    d = np.asarray(direction, dtype=np.float64)
    d = d / np.linalg.norm(d)
    stations = np.arange(0.0, max_dist + 1e-9, step)
    obs_union = obstacles[0].manifold
    for obs in obstacles[1:]:
        obs_union = obs_union + obs.manifold
    worst_vol = 0.0
    worst_s = 0.0
    blocked_s = []
    static_vol = 0.0

    for s in stations:
        mat = _translate_mat(d * s)
        mv = _transform_manifold(moving.manifold, mat)
        step_vol = float((mv ^ obs_union).volume())
        if s == 0.0:
            static_vol = step_vol
            continue
        if step_vol > OVERLAP_FLAG_MM3:
            blocked_s.append(round(float(s), 2))
        if step_vol > worst_vol:
            worst_vol, worst_s = step_vol, float(s)

    blocked = worst_vol > OVERLAP_FLAG_MM3
    worst_obs = None
    if blocked:
        mv_w = _transform_manifold(moving.manifold, _translate_mat(d * worst_s))
        worst_obs = max(obstacles, key=lambda o: float((mv_w ^ o.manifold).volume()))
    bound = (
        _penetration_bounds(moving.mesh, worst_obs.mesh, _translate_mat(d * worst_s))
        if blocked and worst_obs is not None
        else {"overlap_mm3": round(worst_vol, 4), "span_xyz_mm": [0.0, 0.0, 0.0], "min_opening_mm": 0.0}
    )
    return {
        "rigid_clear": not blocked,
        "static_overlap_mm3": round(static_vol, 4),
        "max_overlap_mm3": round(worst_vol, 4),
        "worst_s_mm": round(worst_s, 2),
        "worst_obstacle": worst_obs.name if worst_obs and blocked else None,
        "blocked_range_mm": [blocked_s[0], blocked_s[-1]] if blocked_s else None,
        "shortfall_span_xyz_mm": bound["span_xyz_mm"],
        "min_opening_bound_mm": bound["min_opening_mm"],
    }


def sweep_cuticle_tilt(
    nail: SolidMesh,
    cup: SolidMesh,
    max_angle_deg: float = 30.0,
    max_lift_mm: float = 10.0,
    steps: int = 30,
) -> dict:
    """Test doc path: pivot distal end up (+Z) around cuticle (Y_min) while lifting out."""
    pts = nail.mesh.vertices
    pivot = np.array([float(pts[:, 0].mean()), float(pts[:, 1].min()), float(pts[:, 2].max())])
    worst_vol = 0.0
    worst_t = 0.0
    blocked_t = []
    worst_mat = np.eye(4)
    for k in range(1, steps + 1):
        u = k / steps
        ang = max_angle_deg * u
        lift = np.array([0.0, 0.0, max_lift_mm * u])
        mat = _pitch_about_x(ang, pivot, lift)
        v = float((_transform_manifold(nail.manifold, mat) ^ cup.manifold).volume())
        if v > OVERLAP_FLAG_MM3:
            blocked_t.append(round(u, 3))
        if v > worst_vol:
            worst_vol, worst_t, worst_mat = v, u, mat
    blocked = worst_vol > OVERLAP_FLAG_MM3
    bound = (
        _penetration_bounds(nail.mesh, cup.mesh, worst_mat)
        if blocked
        else {"overlap_mm3": round(worst_vol, 4), "span_xyz_mm": [0.0, 0.0, 0.0], "min_opening_mm": 0.0}
    )
    return {
        "rigid_clear": not blocked,
        "max_overlap_mm3": round(worst_vol, 4),
        "worst_fraction": round(worst_t, 3),
        "blocked_fraction_range": [blocked_t[0], blocked_t[-1]] if blocked_t else None,
        "shortfall_span_xyz_mm": bound["span_xyz_mm"],
        "min_opening_bound_mm": bound["min_opening_mm"],
    }


def _load_candidate_module(candidate_path: Path):
    """Load an external mechanical_digits candidate read-only in a scratch module slot."""
    spec = importlib.util.spec_from_file_location("slim._scratch_candidate_digits", candidate_path)
    if spec is None or spec.loader is None:
        raise ValueError(f"cannot load candidate module from {candidate_path}")
    mod = importlib.util.module_from_spec(spec)
    mod.__package__ = "slim"
    spec.loader.exec_module(mod)
    return mod


def _local_parts_for_digit(digit: str, hw_all: list, candidate_mod=None) -> dict[str, SolidMesh]:
    """Build live distal hardware + Plate tip/nail parts in the digit's local drive frame."""
    joint = "thumb_ip" if digit == "thumb" else f"{digit}_dip"
    inv = np.linalg.inv(drive_frame(joint))

    hw_parts = [p for p in hw_all if p.link == joint]

    if digit == "thumb":
        tip_parts = mechanical_digits._thumb_ip_parts()
    else:
        src = candidate_mod if candidate_mod is not None else mechanical_digits
        tip_parts = src.tip_parts(joint)

    out: dict[str, SolidMesh] = {}
    for p in (*hw_parts, *tip_parts):
        local_shape = place(p.shape, inv)
        out[p.name] = to_solid_mesh(p.name, local_shape)
    return out


def assess_all(candidate_path: Path | None = None) -> dict:
    """Run all nail-to-cup/hood and preassembled-tip-to-core path sweeps across all 5 digits."""
    cand_mod = _load_candidate_module(candidate_path) if candidate_path else None
    cand_sha = hashlib.sha256(candidate_path.read_bytes()).hexdigest() if candidate_path else None
    finger_hw = fingers.build()
    thumb_hw = thumb.build()

    digits_report = {}
    for digit in DIGITS:
        parts = _local_parts_for_digit(digit, thumb_hw if digit == "thumb" else finger_hw, cand_mod)
        is_thumb = digit == "thumb"
        cup_id = "plate_thumb_ip_shell" if is_thumb else f"plate_{digit}_dip_cup"
        nail_id = "plate_thumb_ip_nail" if is_thumb else f"plate_{digit}_dip_nail"
        cup, nail = parts[cup_id], parts[nail_id]
        hw = [sm for name, sm in parts.items() if name not in (cup_id, nail_id)]

        # 1. Nail onto Cup / Thumb Hood
        nail_paths = {
            "dorsal_plus_Z": sweep_linear(nail, [cup], (0.0, 0.0, 1.0), 12.0),
            "dorsal_distal_20deg": sweep_linear(nail, [cup], (0.0, math.sin(math.radians(20)), math.cos(math.radians(20))), 12.0),
            "dorsal_proximal_20deg": sweep_linear(nail, [cup], (0.0, -math.sin(math.radians(20)), math.cos(math.radians(20))), 12.0),
            "cuticle_first_tilt_30deg": sweep_cuticle_tilt(nail, cup, max_angle_deg=30.0, max_lift_mm=10.0),
        }

        # 2. Cup/Hood alone onto bare distal hardware (core, link/blade, screws, pad)
        cup_paths = {
            "axial_plus_Y": sweep_linear(cup, hw, (0.0, 1.0, 0.0), 22.0),
            "dorsal_plus_Z": sweep_linear(cup, hw, (0.0, 0.0, 1.0), 18.0),
            "oblique_Y_Z_25deg": sweep_linear(cup, hw, (0.0, math.cos(math.radians(25)), math.sin(math.radians(25))), 22.0),
        }

        # 3. Nail alone along the same preassembled cup removal/insertion paths (checks if
        #    the rigid PETG nail itself ever collides with the hard core/pad during axial slip!)
        nail_vs_hw = {
            "axial_plus_Y": sweep_linear(nail, hw, (0.0, 1.0, 0.0), 22.0),
            "dorsal_plus_Z": sweep_linear(nail, hw, (0.0, 0.0, 1.0), 18.0),
            "oblique_Y_Z_25deg": sweep_linear(nail, hw, (0.0, math.cos(math.radians(25)), math.sin(math.radians(25))), 22.0),
        }

        digits_report[digit] = {
            "source": "wip_candidate_overlay" if (cand_mod and not is_thumb) else "integrated_repo",
            "cup_id": cup_id,
            "nail_id": nail_id,
            "hardware_ids": sorted(sm.name for sm in hw),
            "nail_onto_cup": nail_paths,
            "cup_onto_hardware": cup_paths,
            "nail_vs_hardware_preassembled": nail_vs_hw,
        }

    return {
        "schema": "hand20.tip_assembly.v1",
        "mode": "wip_candidate_4fingers_plus_integrated_thumb" if cand_mod else "integrated_production_source",
        "candidate_sha256": cand_sha,
        "overlap_flag_mm3": OVERLAP_FLAG_MM3,
        "note": (
            "Geometric rigid-body sweep bounds only. No material stretch, tape peel, "
            "retention force, or safety claims are made here."
        ),
        "digits": digits_report,
    }
