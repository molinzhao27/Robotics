"""Fail-closed Option-C parametric mold envelope & void-wall audit.

Derives mold block dimensions, registration cones, M3 clamp holes, pour gate, apex riser,
dorsal bleeder, and void-to-void PETG wall clearances directly from live Option-C cup & core
geometry (right R120 L8, LONG_L3 28.110/29.687/27.607/25.455).

Fails closed on pre-C lengths or mismatched profile/skeleton digests.
Unpowered cold bench trial tooling only; no hardware, curing, or manufacturing claims.
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

OPTION_C_PROFILE_SHA256 = "065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5"
OPTION_C_SKELETON_SHA256 = "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e"

OPTION_C_L3_MM: dict[str, float] = {
    "index": 28.110,
    "middle": 29.687,
    "ring": 27.607,
    "little": 25.455,
}
PRE_C_METAL_L3_MM: dict[str, float] = {
    "index": 24.610,
    "middle": 26.187,
    "ring": 23.857,
    "little": 21.455,
}


@dataclass(frozen=True)
class BBox3D:
    xmin: float
    xmax: float
    ymin: float
    ymax: float
    zmin: float
    zmax: float


@dataclass(frozen=True)
class OptionCEnvelope:
    digit: str
    mold_half_x_mm: float
    mold_y_range_mm: tuple[float, float]
    mold_z_range_mm: tuple[float, float]
    cone_positions_yz_mm: tuple[tuple[float, float], ...]
    clamp_positions_yz_mm: tuple[tuple[float, float], ...]
    mandrel_base_y_mm: float
    mandrel_ramp_y_range_mm: tuple[float, float]
    pour_channel_z_mm: float
    pour_gate_y_mm: float
    apex_vent_y_start_mm: float
    apex_vent_z_mm: float
    dorsal_vent_y_start_mm: float
    dorsal_vent_z_mm: float
    worst_void_wall_mm: float
    worst_void_pair: str
    wall_audit_passed: bool


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def current_profile_and_skeleton_hashes(hand20_root: Path) -> tuple[str, str]:
    """Return (profile.json sha256, canonical slim.profile.CONFIG sha256)."""
    import slim.profile as slim_profile

    if Path(slim_profile.__file__).resolve() != (hand20_root / "slim/profile.py").resolve():
        raise ValueError("slim.profile imported from a different source tree")
    prof_sha = sha256_file(hand20_root / "slim" / "architecture" / "profile.json")
    skel_sha = hashlib.sha256(
        json.dumps(slim_profile.CONFIG, sort_keys=True).encode("utf-8")
    ).hexdigest()
    return prof_sha, skel_sha


def check_identity(profile_sha256: str, skeleton_sha256: str) -> None:
    if profile_sha256 != OPTION_C_PROFILE_SHA256:
        raise ValueError(
            f"profile.json SHA-256 {profile_sha256[:12]} != R120 L8 {OPTION_C_PROFILE_SHA256[:12]}"
        )
    if skeleton_sha256 != OPTION_C_SKELETON_SHA256:
        raise ValueError(
            f"Canonical skeleton SHA-256 {skeleton_sha256[:12]} != R120 L8 {OPTION_C_SKELETON_SHA256[:12]}"
        )


def validate_option_c_inputs(
    digit: str,
    length_mm: float,
    cup_bbox: BBox3D,
    core_bbox: BBox3D,
    profile_sha256: str,
    skeleton_sha256: str,
) -> None:
    """Fail closed on stale pre-C lengths or mismatched profile/skeleton digests."""
    if digit not in OPTION_C_L3_MM:
        raise ValueError(f"Unsupported finger digit {digit!r}; Option C 4-finger set excludes thumb")
    check_identity(profile_sha256, skeleton_sha256)
    if not math.isfinite(length_mm):
        raise ValueError(f"{digit}: non-finite length")
    for box in (cup_bbox, core_bbox):
        for lo, hi in ((box.xmin, box.xmax), (box.ymin, box.ymax), (box.zmin, box.zmax)):
            if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
                raise ValueError(f"{digit}: invalid cup or core bounds")

    expected_l3 = OPTION_C_L3_MM[digit]
    pre_c_l3 = PRE_C_METAL_L3_MM[digit]
    if abs(length_mm - pre_c_l3) < 0.60 or abs(cup_bbox.ymax - pre_c_l3) < 0.60:
        raise ValueError(
            f"{digit}: length={length_mm:.3f} / cup.ymax={cup_bbox.ymax:.3f} matches stale pre-C "
            f"L3={pre_c_l3:.3f} (expected Option C {expected_l3:.3f} mm)"
        )
    if abs(length_mm - expected_l3) > 0.05:
        raise ValueError(
            f"{digit}: live length={length_mm:.3f} != Option C {expected_l3:.3f} mm"
        )
    if abs(cup_bbox.ymax - expected_l3) > 0.35:
        raise ValueError(
            f"{digit}: cup_bbox.ymax={cup_bbox.ymax:.3f} deviates from Option C L3={expected_l3:.3f} mm (>0.35 mm)"
        )
    expected_core_end = expected_l3 - 2.0
    if abs(core_bbox.ymax - expected_core_end) > 0.45:
        raise ValueError(
            f"{digit}: core_bbox.ymax={core_bbox.ymax:.3f} deviates from Option C core end {expected_core_end:.3f} mm"
        )
    if cup_bbox.ymin < 6.4:
        raise ValueError(
            f"{digit}: cup skirt ymin={cup_bbox.ymin:.2f} intrudes below y=6.4 mm; "
            "must extend mandrel base/shank proximally before molding"
        )


def derive_envelope_from_geometry(
    digit: str,
    cup_bbox: BBox3D,
    apex_z_mm: float,
    common_block_y1_mm: float = 38.0,
    min_wall_limit_mm: float = 1.25,
) -> OptionCEnvelope:
    """Derive mold block, registration, clamps & vents from live Option-C geometry + audit walls."""
    y1_needed = math.ceil((cup_bbox.ymax + 8.0) * 2.0) / 2.0
    y1 = max(common_block_y1_mm, y1_needed)
    hx = max(16.0, float(math.ceil(max(abs(cup_bbox.xmin), abs(cup_bbox.xmax)) + 6.0)))
    z0, z1 = -21.5, 18.5

    y_cone_prox, y_cone_dist = 8.5, y1 - 9.5
    y_clamp_prox, y_clamp_dist = 3.0, y1 - 3.5
    cones = (
        (y_cone_prox, 14.0),
        (y_cone_prox, -17.5),
        (y_cone_dist, 14.0),
        (y_cone_dist, -17.5),
    )
    clamps = (
        (y_clamp_prox, 14.5),
        (y_clamp_prox, -17.5),
        (y_clamp_dist, 14.5),
        (y_clamp_dist, -17.5),
    )

    cone_r = 2.55  # socket mouth radius (r_b=2.0 + 0.20 + 0.35 chamfer)
    clamp_r = 1.70
    dv_z = 9.5
    dv_r = 0.65
    pour_z = -12.2
    pour_r = 1.50
    base_half_z = 8.60  # mandrel base 8.50 + 0.10 radial socket clearance

    checks: list[tuple[str, float]] = []
    for i, (cy, cz) in enumerate(cones):
        checks.append((f"cone[{i}]_vs_y_max", (y1 - cy) - cone_r))
        z_lim = z1 if cz > 0 else abs(z0)
        checks.append((f"cone[{i}]_vs_z_ext", (z_lim - abs(cz)) - cone_r))
        for j, (my, mz) in enumerate(clamps):
            d = math.hypot(cy - my, cz - mz) - (cone_r + clamp_r)
            checks.append((f"cone[{i}]_vs_clamp[{j}]", d))
        if cz > 0:
            checks.append((f"cone[{i}]_vs_dorsal_vent", (cz - dv_z) - (cone_r + dv_r)))
            checks.append((f"cone[{i}]_vs_cup_zmax", (cz - cup_bbox.zmax) - cone_r))
        else:
            checks.append((f"cone[{i}]_vs_pour_vert", (pour_z - cz) - (cone_r + pour_r)))
            checks.append((f"cone[{i}]_vs_cup_zmin", (cup_bbox.zmin - cz) - cone_r))
        if cy > 20.0:
            z_near = cup_bbox.zmax if cz > 0 else cup_bbox.zmin
            checks.append((
                f"cone[{i}]_vs_cup_nose",
                math.hypot(max(0.0, cy - cup_bbox.ymax), max(0.0, abs(cz) - abs(z_near))) - cone_r,
            ))

    for j, (my, mz) in enumerate(clamps):
        z_lim = z1 if mz > 0 else abs(z0)
        checks.append((f"clamp[{j}]_vs_y_min", my - clamp_r))
        checks.append((f"clamp[{j}]_vs_y_max", (y1 - my) - clamp_r))
        checks.append((f"clamp[{j}]_vs_z_ext", (z_lim - abs(mz)) - clamp_r))
        if my < 6.0:
            checks.append((f"clamp[{j}]_vs_mandrel_base", abs(mz) - clamp_r - base_half_z))

    # Pour runner vs palmar cup belly (prevents sub-nozzle knife-edge wall between runner & cavity)
    checks.append(("pour_vert_vs_cup_zmin", cup_bbox.zmin - (pour_z + pour_r)))
    # Pour funnel cone (y1-4.0..y1+0.5, r=1.50..4.00) vs distal palmar clamp (y1-3.5, -17.5)
    r_cup_at_clamp = 1.50 + 0.5 * (4.00 - 1.50) / 4.5
    checks.append(("pour_cup_vs_clamp[3]", (abs(-17.5) - abs(pour_z)) - (r_cup_at_clamp + clamp_r)))
    checks.append(("cup_ymax_vs_y_max", y1 - cup_bbox.ymax))

    worst_pair, worst_wall = min(checks, key=lambda kv: kv[1])
    y_ramp1 = round(min(7.10, cup_bbox.ymin - 0.35), 2)

    return OptionCEnvelope(
        digit=digit,
        mold_half_x_mm=hx,
        mold_y_range_mm=(0.0, y1),
        mold_z_range_mm=(z0, z1),
        cone_positions_yz_mm=cones,
        clamp_positions_yz_mm=clamps,
        mandrel_base_y_mm=2.2,
        mandrel_ramp_y_range_mm=(3.4, y_ramp1),
        pour_channel_z_mm=pour_z,
        pour_gate_y_mm=12.8,
        apex_vent_y_start_mm=round(cup_bbox.ymax - 0.4, 3),
        apex_vent_z_mm=round(apex_z_mm, 3),
        dorsal_vent_y_start_mm=round(cup_bbox.ymin + 0.45, 3),
        dorsal_vent_z_mm=dv_z,
        worst_void_wall_mm=round(worst_wall, 3),
        worst_void_pair=worst_pair,
        wall_audit_passed=worst_wall >= min_wall_limit_mm,
    )
