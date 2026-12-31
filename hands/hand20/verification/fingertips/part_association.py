"""Independent anatomical part-association and interpenetration verification for HAND20.

Dimensionally verifies digit-specific distal pads, nails, and shells directly from
finished exported STL/GLB geometry against physical pose frames (`world_from_body`)
and surrounding hard cores / metal hardware — never trusting part names or `link`
metadata as proof.

Detects:
  - Closed solids sitting on a neighboring finger (e.g., wrong boolean fragment)
  - Disconnected stray islands on a wrong finger
  - Dorsal / palmar side swaps (nail on palmar side, palmar pad on dorsal side)
  - Handedness / X-mirror swaps (right-hand digit ordering & thumb ulnar pad bias)
  - Ghost missing or duplicate/extra digit pads or nails
  - Pads/nails interpenetrating metal hardware, hard cores, or foreign anatomy
    while explicitly separating intentional shallow seat contact (`<= 0.12 mm`
    on own-digit hard core) from genuine collisions.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import fcl
import numpy as np
import trimesh

from slim import profile as slim_profile

DIGITS: tuple[str, ...] = ("index", "middle", "ring", "little", "thumb")
TERMINAL_JOINT: dict[str, str] = {
    "index": "index_dip",
    "middle": "middle_dip",
    "ring": "ring_dip",
    "little": "little_dip",
    "thumb": "thumb_ip",
}

# Thresholds (mm)
NAIL_PAD_MAX_ABS_X_MM = 4.5
THUMB_CORE_PAD_MAX_ABS_X_MM = 6.5
NAIL_MIN_CENTROID_Z_MM = 2.0
NAIL_MIN_Z_MM = 1.0
PALMAR_PAD_MAX_CENTROID_Z_MM = -2.0
PALMAR_PAD_MAX_Z_MM = 0.0
MIN_COMPONENT_VOLUME_MM3 = 0.5
MIN_SOLID_VOLUME_MM3 = 1.0

# Interpenetration thresholds (mm): explicitly separate intended shallow seat
# contact from genuine collisions.
METAL_MAX_PENETRATION_MM = 0.05
OWN_CORE_SEAT_CONTACT_MAX_MM = 0.12
FOREIGN_ANATOMY_MAX_PENETRATION_MM = 0.08

METAL_TOKENS = (
    "aluminium",
    "aluminum",
    "7075",
    "steel",
    "sus304",
    "susxm7",
    "1.4567",
    "titanium",
    "brass",
    "copper",
)
METAL_NAME_TOKENS = ("_link", "_blade", "_rotor", "_screw", "_pin", "_shaft", "_bearing", "_yoke")


@dataclass
class ContactRecord:
    other_part: str
    other_link: str
    other_material: str
    category: str  # "metal" | "own_hard_core" | "foreign_anatomy" | "same_digit_soft"
    classification: str  # "INTENDED_SEAT_CONTACT" | "COLLISION" | "SHALLOW_TOUCH"
    max_penetration_mm: float
    fcl_contacts: int


@dataclass
class PartAssociationResult:
    name: str
    role: str  # "nail" | "palmar_pad" | "thumb_core_pad" | "distal_shell"
    claimed_digit: str | None
    manifest_link: str
    stl_sha256_16: str
    status: str  # "PASS" | "WARN" | "FAIL"
    volume_mm3: float
    watertight: bool
    component_count: int
    measured_digit: str
    runner_up_digit: str
    axis_dist_claimed_mm: float | None
    axis_dist_measured_mm: float
    axis_dist_runner_up_mm: float
    local_centroid_mm: list[float]
    local_bbox_min_mm: list[float]
    local_bbox_max_mm: list[float]
    hardware_context_present: bool
    min_hardware_clearance_mm: float | None
    nearest_hardware_part: str | None
    intended_seat_contacts: list[dict[str, Any]] = field(default_factory=list)
    collisions: list[dict[str, Any]] = field(default_factory=list)
    shallow_touches: list[dict[str, Any]] = field(default_factory=list)
    failures: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


@dataclass
class ExportAssociationReport:
    schema: str
    label: str
    pose: str
    status: str  # "PASS" | "WARN" | "FAIL"
    hardware_context_present: bool
    parts_audited: int
    failed_parts: int
    handedness_ok: bool
    completeness_ok: bool
    global_failures: list[str] = field(default_factory=list)
    global_warnings: list[str] = field(default_factory=list)
    parts: list[dict[str, Any]] = field(default_factory=list)


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def _extract_digit(name: str) -> str | None:
    low = name.lower()
    for d in DIGITS:
        if re.search(rf"(^|_){d}($|_)", low):
            return d
    return None


def classify_distal_part(name: str, material: str = "") -> tuple[str | None, str | None]:
    """Return (role, claimed_digit) if `name` is a digit-specific distal pad/nail/shell."""
    low = name.lower()
    if "dots" in low:
        return None, None
    digit = _extract_digit(low)
    if digit is None:
        return None, None
    if low == "thumb_ip_pad":
        return "thumb_core_pad", "thumb"
    if "nail" in low:
        return "nail", digit
    if low.endswith("_pad") or "_pad_" in low:
        return "palmar_pad", digit
    if low.startswith("plate_") and (
        low.endswith("_dip_shell")
        or low.endswith("_ip_shell")
        or low.endswith("_dip_cup")
        or low.endswith("_ip_cup")
    ):
        return "distal_shell", digit
    return None, None


def _is_metal_part(name: str, material: str) -> bool:
    mat_l = (material or "").lower()
    if any(tok in mat_l for tok in METAL_TOKENS):
        return True
    name_l = name.lower()
    return any(tok in name_l for tok in METAL_NAME_TOKENS)


def _is_own_hard_core(other_name: str, claimed_digit: str | None) -> bool:
    if not claimed_digit:
        return False
    return other_name.lower() == f"{TERMINAL_JOINT[claimed_digit]}_tip"


def _point_to_segment_dist(pt: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom <= 1e-12:
        return float(np.linalg.norm(pt - a))
    t = float(np.clip(np.dot(pt - a, ab) / denom, 0.0, 1.0))
    proj = a + t * ab
    return float(np.linalg.norm(pt - proj))


def _distal_lengths() -> dict[str, float]:
    return {d: float(slim_profile.lengths(d)[2]) for d in DIGITS}


def _make_fcl_object(mesh: trimesh.Trimesh) -> fcl.CollisionObject:
    bvh = fcl.BVHModel()
    bvh.beginModel(len(mesh.vertices), len(mesh.faces))
    bvh.addSubModel(
        np.asarray(mesh.vertices, dtype=np.float64),
        np.asarray(mesh.faces, dtype=np.int64),
    )
    bvh.endModel()
    return fcl.CollisionObject(bvh, fcl.Transform())


def _pair_contact_or_distance(
    mesh_a: trimesh.Trimesh,
    obj_a: fcl.CollisionObject,
    mesh_b: trimesh.Trimesh,
    obj_b: fcl.CollisionObject,
    aabb_pad_mm: float = 2.0,
) -> tuple[bool, float, int]:
    """Return (collides, depth_or_clearance_mm, fcl_contact_count).

    When collides is True: second value is positive max penetration depth (mm).
    When collides is False: second value is positive clearance distance (mm), or
    +inf if AABBs are separated by more than `aabb_pad_mm`.
    """
    if np.any(mesh_a.bounds[1] < mesh_b.bounds[0] - aabb_pad_mm) or np.any(
        mesh_b.bounds[1] < mesh_a.bounds[0] - aabb_pad_mm
    ):
        return False, float("inf"), 0

    creq = fcl.CollisionRequest(num_max_contacts=64, enable_contact=True)
    cres = fcl.CollisionResult()
    fcl.collide(obj_a, obj_b, creq, cres)
    if cres.is_collision:
        lo = np.maximum(mesh_a.bounds[0], mesh_b.bounds[0]) - 0.5
        hi = np.minimum(mesh_a.bounds[1], mesh_b.bounds[1]) + 0.5
        va = mesh_a.vertices[np.all((mesh_a.vertices >= lo) & (mesh_a.vertices <= hi), axis=1)]
        vb = mesh_b.vertices[np.all((mesh_b.vertices >= lo) & (mesh_b.vertices <= hi), axis=1)]
        sd_max = 0.0
        if len(va) > 0:
            step = max(1, len(va) // 1500)
            sd_a = trimesh.proximity.signed_distance(mesh_b, va[::step])
            sd_max = max(sd_max, float(np.max(sd_a)))
        if len(vb) > 0:
            step = max(1, len(vb) // 1500)
            sd_b = trimesh.proximity.signed_distance(mesh_a, vb[::step])
            sd_max = max(sd_max, float(np.max(sd_b)))
        # Fallback if vertices lie outside but edges cross deeply: use FCL depth
        if sd_max <= 0.0 and cres.contacts:
            fcl_max = max(abs(float(c.penetration_depth)) for c in cres.contacts)
            sd_max = max(sd_max, fcl_max)
        return True, max(0.0, sd_max), len(cres.contacts)

    dreq = fcl.DistanceRequest(enable_nearest_points=False)
    dres = fcl.DistanceResult()
    dist = float(fcl.distance(obj_a, obj_b, dreq, dres))
    return False, max(0.0, dist), 0


def _check_right_hand_ordering(
    wfb: dict[str, np.ndarray],
    digit_world_centroids: dict[str, np.ndarray],
) -> tuple[bool, list[str]]:
    """Verify anatomical right-hand lateral ordering of the four fingers + thumb.

    Uses the palm-frame X axis (`world_from_body['palm']` or `middle_dip` X axis).
    In HAND20 right-hand coordinates, `index -> middle -> ring -> little` progresses
    monotonically in the ulnar direction (decreasing X in palm frame, where +X is
    radial/thumb side). Also checks that every distal joint frame is right-handed
    (`det(R) > +0.99`).
    """
    failures: list[str] = []
    for d, j in TERMINAL_JOINT.items():
        if j not in wfb:
            failures.append(f"missing_terminal_frame:{j}")
            continue
        det = float(np.linalg.det(wfb[j][:3, :3]))
        if det < 0.99:
            failures.append(f"mirrored_or_non_orthonormal_frame:{j}:det={det:.4f}")

    palm_T = wfb.get("palm")
    if palm_T is None:
        return len(failures) == 0, failures

    T_pw = np.linalg.inv(palm_T)
    finger_xs: dict[str, float] = {}
    for d in ("index", "middle", "ring", "little"):
        if d in digit_world_centroids:
            p_palm = T_pw[:3, :3] @ digit_world_centroids[d] + T_pw[:3, 3]
            finger_xs[d] = float(p_palm[0])

    # In HAND20 right-hand palm coordinates: -X is radial (thumb/index), +X is ulnar (little).
    # Therefore index_x < middle_x < ring_x < little_x monotonically.
    if all(TERMINAL_JOINT[d] in wfb for d in ("index", "little")):
        p_idx = T_pw[:3, :3] @ wfb["index_dip"][:3, 3] + T_pw[:3, 3]
        p_lit = T_pw[:3, :3] @ wfb["little_dip"][:3, 3] + T_pw[:3, 3]
        if p_idx[0] >= p_lit[0]:
            failures.append(
                f"handedness_frame_flip:index_x={p_idx[0]:.2f}>=little_x={p_lit[0]:.2f}"
            )
        seq = [d for d in ("index", "middle", "ring", "little") if d in finger_xs]
        for a, b in zip(seq, seq[1:]):
            if finger_xs[a] >= finger_xs[b]:
                failures.append(
                    f"lateral_order_swap:{a}_x={finger_xs[a]:.2f}>={b}_x={finger_xs[b]:.2f}"
                )
    return len(failures) == 0, failures


def audit_part_mesh(
    *,
    name: str,
    role: str,
    claimed_digit: str | None,
    manifest_link: str,
    mesh_world: trimesh.Trimesh,
    stl_sha256_16: str,
    wfb: dict[str, np.ndarray],
    lengths: dict[str, float],
    env_meshes: dict[str, tuple[trimesh.Trimesh, fcl.CollisionObject, dict[str, Any]]],
    hardware_context_present: bool,
) -> PartAssociationResult:
    """Audit a single digit-specific distal pad, nail, or shell in world coordinates."""
    failures: list[str] = []
    warnings: list[str] = []

    vol = float(mesh_world.volume)
    wt = bool(mesh_world.is_watertight)
    if abs(vol) < MIN_SOLID_VOLUME_MM3:
        failures.append(f"degenerate_or_tiny_solid:vol={vol:.3f}mm3")
    if wt and vol < 0.0:
        failures.append(f"inverted_winding_negative_volume:vol={vol:.3f}mm3")

    # Split into connected components to catch stray fragments on neighboring fingers
    raw_comps = mesh_world.split(only_watertight=False)
    sig_comps = [c for c in raw_comps if abs(float(c.volume)) >= MIN_COMPONENT_VOLUME_MM3]
    if not sig_comps:
        sig_comps = [mesh_world]

    def rank_digits(verts_world: np.ndarray) -> list[tuple[float, str, np.ndarray, np.ndarray, np.ndarray]]:
        ranked = []
        for d in DIGITS:
            T_lw = np.linalg.inv(wfb[TERMINAL_JOINT[d]])
            v_loc = (T_lw[:3, :3] @ verts_world.T).T + T_lw[:3, 3]
            c_loc = v_loc.mean(axis=0)
            dist = _point_to_segment_dist(
                c_loc, np.array([0.0, 0.0, 0.0]), np.array([0.0, lengths[d], 0.0])
            )
            ranked.append((dist, d, c_loc, v_loc.min(axis=0), v_loc.max(axis=0)))
        ranked.sort(key=lambda item: item[0])
        return ranked

    ranked_all = rank_digits(np.asarray(mesh_world.vertices, dtype=float))
    dist_meas, measured_digit, _, _, _ = ranked_all[0]
    dist_next, runner_up_digit, _, _, _ = ranked_all[1]

    by_digit = {d: (dist, c, bmin, bmax) for dist, d, c, bmin, bmax in ranked_all}
    ref_digit = claimed_digit if claimed_digit in by_digit else measured_digit
    dist_claimed, c_loc, bmin, bmax = by_digit[ref_digit]

    # Gate 1: Correct digit association (whole solid + every significant island)
    if claimed_digit is None:
        failures.append("unmatched_digit_name")
    elif measured_digit != claimed_digit:
        failures.append(
            f"wrong_digit_association:claimed={claimed_digit}(axis_d={dist_claimed:.2f}mm)_"
            f"measured={measured_digit}(axis_d={dist_meas:.2f}mm)"
        )

    for idx, comp in enumerate(sig_comps):
        cr = rank_digits(np.asarray(comp.vertices, dtype=float))
        comp_d = cr[0][1]
        if claimed_digit is not None and comp_d != claimed_digit:
            failures.append(
                f"stray_component_on_wrong_digit:comp#{idx}(vol={comp.volume:.2f}mm3)_"
                f"on={comp_d}_claimed={claimed_digit}"
            )

    # Gate 1b: Lateral centering in claimed digit frame
    if role in ("nail", "palmar_pad"):
        if abs(float(c_loc[0])) > NAIL_PAD_MAX_ABS_X_MM:
            failures.append(
                f"off_axis_lateral_shift:centroid_x={c_loc[0]:+.2f}mm(limit=±{NAIL_PAD_MAX_ABS_X_MM:.1f}mm)"
            )
        if bmin[0] > 2.0 or bmax[0] < -2.0:
            failures.append(
                f"does_not_straddle_digit_axis:x=[{bmin[0]:+.2f},{bmax[0]:+.2f}]mm"
            )
    elif role == "thumb_core_pad":
        if abs(float(c_loc[0])) > THUMB_CORE_PAD_MAX_ABS_X_MM:
            failures.append(
                f"off_axis_thumb_pad:centroid_x={c_loc[0]:+.2f}mm(limit=±{THUMB_CORE_PAD_MAX_ABS_X_MM:.1f}mm)"
            )
        # Right-hand thumb_ip_pad has intentional ulnar (+X) pinch-side bias
        if float(c_loc[0]) < 0.5:
            failures.append(
                f"handedness_thumb_pad_bias_flipped:centroid_x={c_loc[0]:+.2f}mm(expected>=+0.5mm)"
            )

    # Gate 2: Distal axial placement (Y along terminal phalanx)
    L3 = lengths[ref_digit]
    if float(c_loc[1]) < 0.0 or float(c_loc[1]) > L3 + 2.0:
        failures.append(
            f"out_of_distal_axial_bounds:centroid_y={c_loc[1]:+.2f}mm(expected=[0.0,{L3 + 2.0:.1f}])"
        )
    if float(bmax[1]) < 5.0:
        failures.append(f"proximal_shift_y_max={bmax[1]:+.2f}mm(<5.0mm)")

    # Gate 3: Dorsal vs palmar side
    if role == "nail":
        if float(c_loc[2]) < NAIL_MIN_CENTROID_Z_MM or float(bmin[2]) < NAIL_MIN_Z_MM:
            failures.append(
                f"nail_not_dorsal:centroid_z={c_loc[2]:+.2f}mm,z_min={bmin[2]:+.2f}mm"
            )
    elif role == "palmar_pad":
        if float(c_loc[2]) > PALMAR_PAD_MAX_CENTROID_Z_MM or float(bmax[2]) > PALMAR_PAD_MAX_Z_MM:
            failures.append(
                f"palmar_pad_not_palmar:centroid_z={c_loc[2]:+.2f}mm,z_max={bmax[2]:+.2f}mm"
            )
    elif role == "thumb_core_pad":
        if float(bmin[2]) > -3.0 or float(c_loc[2]) > 2.0:
            failures.append(
                f"thumb_core_pad_side_error:centroid_z={c_loc[2]:+.2f}mm,z_min={bmin[2]:+.2f}mm"
            )

    # Gate 4: Interpenetration vs hard cores, metal, and surrounding anatomy
    intended_seat_contacts: list[dict[str, Any]] = []
    collisions: list[dict[str, Any]] = []
    shallow_touches: list[dict[str, Any]] = []
    min_clear_mm: float | None = None
    nearest_part: str | None = None

    if env_meshes:
        obj_self = _make_fcl_object(mesh_world)
        for other_name, (m_other, obj_other, ometa) in env_meshes.items():
            if other_name == name:
                continue
            collides, val, n_contacts = _pair_contact_or_distance(
                mesh_world, obj_self, m_other, obj_other
            )
            if not collides:
                if np.isfinite(val) and (min_clear_mm is None or val < min_clear_mm):
                    min_clear_mm = val
                    nearest_part = other_name
                continue

            other_link = str(ometa.get("link", ""))
            other_mat = str(ometa.get("material", ""))
            is_metal = _is_metal_part(other_name, other_mat)
            is_own_core = _is_own_hard_core(other_name, claimed_digit)

            if is_metal:
                cat = "metal"
                if val > METAL_MAX_PENETRATION_MM:
                    cls = "COLLISION"
                    failures.append(
                        f"metal_interpenetration:{other_name}(depth={val:.4f}mm>{METAL_MAX_PENETRATION_MM:.2f}mm)"
                    )
                    collisions.append(
                        asdict(
                            ContactRecord(
                                other_name, other_link, other_mat, cat, cls, round(val, 4), n_contacts
                            )
                        )
                    )
                else:
                    cls = "SHALLOW_TOUCH"
                    warnings.append(f"shallow_metal_touch:{other_name}(depth={val:.4f}mm)")
                    shallow_touches.append(
                        asdict(
                            ContactRecord(
                                other_name, other_link, other_mat, cat, cls, round(val, 4), n_contacts
                            )
                        )
                    )
            elif is_own_core:
                cat = "own_hard_core"
                if val <= OWN_CORE_SEAT_CONTACT_MAX_MM:
                    cls = "INTENDED_SEAT_CONTACT"
                    intended_seat_contacts.append(
                        asdict(
                            ContactRecord(
                                other_name, other_link, other_mat, cat, cls, round(val, 4), n_contacts
                            )
                        )
                    )
                else:
                    cls = "COLLISION"
                    failures.append(
                        f"hard_core_interpenetration:{other_name}(depth={val:.4f}mm>{OWN_CORE_SEAT_CONTACT_MAX_MM:.2f}mm)"
                    )
                    collisions.append(
                        asdict(
                            ContactRecord(
                                other_name, other_link, other_mat, cat, cls, round(val, 4), n_contacts
                            )
                        )
                    )
            else:
                # Another digit's core, pad, nail, or proximal structure
                other_role, other_digit = classify_distal_part(other_name, other_mat)
                if other_role is not None and other_digit == claimed_digit:
                    cat = "same_digit_soft"
                    if val <= OWN_CORE_SEAT_CONTACT_MAX_MM:
                        cls = "INTENDED_SEAT_CONTACT"
                        intended_seat_contacts.append(
                            asdict(
                                ContactRecord(
                                    other_name, other_link, other_mat, cat, cls, round(val, 4), n_contacts
                                )
                            )
                        )
                    else:
                        cls = "COLLISION"
                        failures.append(
                            f"same_digit_soft_overlap:{other_name}(depth={val:.4f}mm)"
                        )
                        collisions.append(
                            asdict(
                                ContactRecord(
                                    other_name, other_link, other_mat, cat, cls, round(val, 4), n_contacts
                                )
                            )
                        )
                else:
                    cat = "foreign_anatomy"
                    if val > FOREIGN_ANATOMY_MAX_PENETRATION_MM:
                        cls = "COLLISION"
                        failures.append(
                            f"foreign_anatomy_collision:{other_name}(depth={val:.4f}mm>{FOREIGN_ANATOMY_MAX_PENETRATION_MM:.2f}mm)"
                        )
                        collisions.append(
                            asdict(
                                ContactRecord(
                                    other_name, other_link, other_mat, cat, cls, round(val, 4), n_contacts
                                )
                            )
                        )
                    else:
                        cls = "SHALLOW_TOUCH"
                        warnings.append(f"shallow_foreign_touch:{other_name}(depth={val:.4f}mm)")
                        shallow_touches.append(
                            asdict(
                                ContactRecord(
                                    other_name, other_link, other_mat, cat, cls, round(val, 4), n_contacts
                                )
                            )
                        )

    status = "FAIL" if failures else ("WARN" if warnings else "PASS")
    return PartAssociationResult(
        name=name,
        role=role,
        claimed_digit=claimed_digit,
        manifest_link=manifest_link,
        stl_sha256_16=stl_sha256_16,
        status=status,
        volume_mm3=round(vol, 3),
        watertight=wt,
        component_count=len(sig_comps),
        measured_digit=measured_digit,
        runner_up_digit=runner_up_digit,
        axis_dist_claimed_mm=round(dist_claimed, 3) if claimed_digit else None,
        axis_dist_measured_mm=round(dist_meas, 3),
        axis_dist_runner_up_mm=round(dist_next, 3),
        local_centroid_mm=[round(float(x), 3) for x in c_loc],
        local_bbox_min_mm=[round(float(x), 3) for x in bmin],
        local_bbox_max_mm=[round(float(x), 3) for x in bmax],
        hardware_context_present=hardware_context_present,
        min_hardware_clearance_mm=round(min_clear_mm, 4) if min_clear_mm is not None else None,
        nearest_hardware_part=nearest_part,
        intended_seat_contacts=intended_seat_contacts,
        collisions=collisions,
        shallow_touches=shallow_touches,
        failures=failures,
        warnings=warnings,
    )


def audit_export_directory(
    export_dir: Path,
    *,
    label: str | None = None,
    stl_overrides: dict[str, Path] | None = None,
    ignore_parts: set[str] | None = None,
) -> ExportAssociationReport:
    """Audit all digit-specific distal pads/nails/shells in a finished export directory.

    `stl_overrides`: optional `{part_name: Path}` mapping to test a replacement STL
    in-memory without modifying any frozen export folder on disk.
    """
    manifest = json.loads((export_dir / "manifest.json").read_text())
    pose = str(manifest.get("pose", "unknown"))
    wfb = {k: np.asarray(v, dtype=float) for k, v in manifest["world_from_body"].items()}
    lengths = _distal_lengths()
    overrides = stl_overrides or {}
    ignored = ignore_parts or set()

    parts_list = manifest.get("parts", [])
    target_entries: list[tuple[str, str, str | None, dict[str, Any]]] = []
    env_entries: list[dict[str, Any]] = []

    for p in parts_list:
        pname = str(p.get("name", ""))
        if not pname or pname in ignored:
            continue
        stl_rel = p.get("stl") or p.get("file")
        if not stl_rel and pname not in overrides:
            continue
        role, digit = classify_distal_part(pname, str(p.get("material", "")))
        if role is not None:
            target_entries.append((pname, role, digit, p))
        else:
            # Surrounding solid anatomy: hard cores, metal links/rotors/screws, proximal joints
            low = pname.lower()
            link = str(p.get("link", ""))
            if (
                "dots" not in low
                and "glove" not in low
                and "cuff" not in low
                and any(tok in link for tok in ("_dip", "_ip", "_pip", "_mcp"))
            ):
                env_entries.append(p)

    hardware_context_present = len(env_entries) > 0

    def load_world(pmeta: dict[str, Any], override_path: Path | None = None) -> tuple[trimesh.Trimesh, str]:
        path = override_path if override_path is not None else (export_dir / str(pmeta.get("stl") or pmeta.get("file")))
        m = trimesh.load_mesh(str(path), force="mesh")
        T = np.asarray(pmeta["world_from_stl"], dtype=float)
        m.apply_transform(T)
        return m, _sha256_file(path)[:16]

    # Load environment hardware/anatomy meshes once
    env_meshes: dict[str, tuple[trimesh.Trimesh, fcl.CollisionObject, dict[str, Any]]] = {}
    for ep in env_entries:
        epath = export_dir / str(ep.get("stl") or ep.get("file"))
        if not epath.exists():
            continue
        em, _ = load_world(ep)
        env_meshes[ep["name"]] = (em, _make_fcl_object(em), ep)

    # Load all target parts (and include them in collision context so pad-vs-pad / nail-vs-pad are also checked)
    loaded_targets: list[tuple[str, str, str | None, dict[str, Any], trimesh.Trimesh, str]] = []
    for pname, role, digit, pmeta in sorted(target_entries, key=lambda x: x[0]):
        m_world, sha16 = load_world(pmeta, overrides.get(pname))
        loaded_targets.append((pname, role, digit, pmeta, m_world, sha16))
        env_meshes[pname] = (m_world, _make_fcl_object(m_world), pmeta)

    global_failures: list[str] = []
    global_warnings: list[str] = []

    # Completeness check: ghost missing or duplicate/extra digit nails or palmar pads
    for role_group in ("nail", "palmar_pad"):
        seen: dict[str, list[str]] = {d: [] for d in DIGITS}
        extras: list[str] = []
        group_items = [t for t in loaded_targets if t[1] == role_group]
        if group_items:
            for pname, _, digit, _, _, _ in group_items:
                if digit in seen:
                    seen[digit].append(pname)
                else:
                    extras.append(pname)
            for d, names in seen.items():
                if len(names) == 0:
                    global_failures.append(f"ghost_missing_{role_group}:{d}")
                elif len(names) > 1:
                    global_failures.append(f"duplicate_extra_{role_group}:{d}:{names}")
            if extras:
                global_failures.append(f"unmatched_extra_{role_group}:{extras}")
    completeness_ok = len(global_failures) == 0

    # Handedness check using nail world centroids (fallback to palmar pads)
    nail_centroids: dict[str, np.ndarray] = {}
    pad_centroids: dict[str, np.ndarray] = {}
    for _, role, digit, _, m_world, _ in loaded_targets:
        if digit in DIGITS:
            if role == "nail":
                nail_centroids[digit] = np.asarray(m_world.centroid, dtype=float)
            elif role == "palmar_pad":
                pad_centroids[digit] = np.asarray(m_world.centroid, dtype=float)
    handedness_ok, hand_fails = _check_right_hand_ordering(
        wfb, nail_centroids if len(nail_centroids) >= 4 else pad_centroids
    )
    global_failures.extend(hand_fails)

    part_results: list[dict[str, Any]] = []
    failed_parts = 0
    warned_parts = 0
    for pname, role, digit, pmeta, m_world, sha16 in loaded_targets:
        res = audit_part_mesh(
            name=pname,
            role=role,
            claimed_digit=digit,
            manifest_link=str(pmeta.get("link", "")),
            mesh_world=m_world,
            stl_sha256_16=sha16,
            wfb=wfb,
            lengths=lengths,
            env_meshes=env_meshes,
            hardware_context_present=hardware_context_present,
        )
        if res.status == "FAIL":
            failed_parts += 1
        elif res.status == "WARN":
            warned_parts += 1
        part_results.append(asdict(res))

    if not hardware_context_present:
        global_warnings.append(
            "cover_only_export:no_hard_cores_or_metal_parts_in_manifest_interpenetration_checked_among_cover_parts_only"
        )

    overall = (
        "FAIL"
        if (failed_parts > 0 or len(global_failures) > 0)
        else ("WARN" if (warned_parts > 0 or len(global_warnings) > 0) else "PASS")
    )

    return ExportAssociationReport(
        schema="hand20.part_association.v1",
        label=label or export_dir.name,
        pose=pose,
        status=overall,
        hardware_context_present=hardware_context_present,
        parts_audited=len(part_results),
        failed_parts=failed_parts,
        handedness_ok=handedness_ok,
        completeness_ok=completeness_ok,
        global_failures=global_failures,
        global_warnings=global_warnings,
        parts=part_results,
    )


def format_report_markdown(reports: list[ExportAssociationReport]) -> str:
    lines = [
        "# HAND20 Independent Anatomical Part-Association Audit (`part_association`)",
        "",
        "## Summary",
        "",
        "| Export | Pose | Status | Hardware Context | Parts | Failed | Handedness | Completeness | Key Findings |",
        "|---|---|---|:---:|---:|---:|:---:|:---:|---|",
    ]
    for r in reports:
        findings = []
        if r.global_failures:
            findings.extend(r.global_failures)
        for p in r.parts:
            if p["failures"]:
                findings.append(f"`{p['name']}`: {'; '.join(p['failures'])}")
            for sc in p["intended_seat_contacts"]:
                findings.append(
                    f"`{p['name']}` seat contact `{sc['other_part']}` ({sc['max_penetration_mm']:.4f} mm)"
                )
        summary_note = "; ".join(findings) if findings else "All parts verified on own digit/side with zero collisions"
        lines.append(
            f"| `{r.label}` | `{r.pose}` | **{r.status}** | {'full' if r.hardware_context_present else 'cover-only'} | "
            f"{r.parts_audited} | {r.failed_parts} | {'ok' if r.handedness_ok else 'FAIL'} | "
            f"{'ok' if r.completeness_ok else 'FAIL'} | {summary_note} |"
        )

    for r in reports:
        lines.extend([
            "",
            f"## Detail: `{r.label}` (`pose={r.pose}`, `status={r.status}`)",
            "",
            "| Part | Role | Claimed → Measured | Status | Vol (mm³) | Local Centroid (X,Y,Z mm) | Min Clear (mm) | Seat Contact / Collisions |",
            "|---|---|---|---|---:|---|---:|---|",
        ])
        for p in r.parts:
            c = p["local_centroid_mm"]
            mc = (
                f"{p['min_hardware_clearance_mm']:.3f} ({p['nearest_hardware_part']})"
                if p["min_hardware_clearance_mm"] is not None
                else "n/a"
            )
            notes = []
            for sc in p["intended_seat_contacts"]:
                notes.append(f"SEAT `{sc['other_part']}` {sc['max_penetration_mm']:.4f}mm")
            for col in p["collisions"]:
                notes.append(f"COLLIDE `{col['other_part']}` {col['max_penetration_mm']:.4f}mm")
            for fmsg in p["failures"]:
                if not fmsg.startswith(("metal_interpenetration", "hard_core_interpenetration", "foreign_anatomy_collision")):
                    notes.append(fmsg)
            lines.append(
                f"| `{p['name']}` | `{p['role']}` | `{p['claimed_digit']}` → `{p['measured_digit']}` | **{p['status']}** | "
                f"{p['volume_mm3']:.2f} | ({c[0]:+.2f}, {c[1]:+.2f}, {c[2]:+.2f}) | {mc} | "
                f"{'; '.join(notes) if notes else 'clean'} |"
            )
    return "\n".join(lines) + "\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Independent anatomical part-association audit for HAND20 finished exports."
    )
    parser.add_argument("export_dir", type=Path, help="Export directory containing manifest.json and STL files")
    parser.add_argument("--label", type=str, default=None, help="Portable label for report output")
    parser.add_argument(
        "--override-stl",
        action="append",
        default=[],
        help="Optional in-memory STL override as part_name=/path/to/file.stl (does not modify export_dir)",
    )
    parser.add_argument("--out-json", type=Path, default=None, help="Optional JSON output path")
    parser.add_argument("--out-md", type=Path, default=None, help="Optional Markdown output path")
    args = parser.parse_args(argv)

    overrides: dict[str, Path] = {}
    for item in args.override_stl:
        if "=" not in item:
            parser.error(f"--override-stl must be part_name=path, got {item!r}")
        k, v = item.split("=", 1)
        overrides[k] = Path(v)

    report = audit_export_directory(args.export_dir, label=args.label, stl_overrides=overrides)
    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(asdict(report), indent=2) + "\n")
    if args.out_md is not None:
        args.out_md.parent.mkdir(parents=True, exist_ok=True)
        args.out_md.write_text(format_report_markdown([report]))

    print(format_report_markdown([report]))
    return 0 if report.status != "FAIL" else 1


if __name__ == "__main__":
    raise SystemExit(main())
