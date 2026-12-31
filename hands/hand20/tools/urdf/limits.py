"""Companion coupled-limit validator for HAND20 Slim URDF.

Plain URDF <limit lower="..." upper="..."/> can only represent independent
per-joint box bounds. HAND20 Slim has coupled mechanical clearances that depend
on multiple joints simultaneously:
  1. Per-digit PIP derating as a function of `<digit>_mcp` (authoritative `finger_limits.pip_derate`).
  2. Neighbouring finger strip separation (spread + bend coupling).
  3. Finger self-curl clearance against its own spread drive (all 4 fingers).
  4. All-pairs (190) drive module bounding-box clearances.
  5. With the Plate cover on, a larger self-curl clearance (`motion_guard.PLATE_CURL_GAP`).
     `PoseCheck.ok` is the bare hand. `PoseCheck.plate_ok` also needs this rule.

This module wraps slim.profile.motion_warnings / feasible_pose for radian or
degree commands and exports coupled_limits.json alongside the URDF.
"""

from __future__ import annotations

import hashlib
import json
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from math import degrees, radians
from typing import Any

from slim import profile as P
from slim.architecture import motion_guard as _guard

COUPLED_LIMITS_SCHEMA = "hand20.slim.urdf.coupled_limits.v1"
BROAD_SCREEN_DISCLAIMER = (
    "BROAD SCREEN ONLY — NOT a clearance proof, swept-path check, or arbitrary move approval. "
    "slim.profile.motion_warnings and feasible_pose miss thumb links, palm, covers, deformable "
    "wires, and the swept path between poses. Use validate_staged_move() / slim.architecture.motion_guard "
    "against the exact pinned inventory for fail-closed move verification."
)


@dataclass(frozen=True)
class PoseCheck:
    """Result of evaluating a 20-axis manual pose against Slim's broad coupled screen."""

    ok: bool
    warnings: tuple[str, ...]
    angles_deg: dict[str, float]
    angles_rad: dict[str, float]
    finger_gaps_mm: dict[str, float]
    curl_gaps_mm: dict[str, float]
    min_drive_gap_mm: float
    pip_caps_deg: dict[str, float]
    little_pip_cap_deg: float
    plate_ok: bool = False
    plate_warnings: tuple[str, ...] = ()
    broad_screen_only: bool = True
    disclaimer: str = BROAD_SCREEN_DISCLAIMER

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["warnings"] = list(self.warnings)
        return d


@dataclass(frozen=True)
class MoveCheck:
    """Result of companion motion_guard path validation against exact pinned inventory."""

    accepted: bool
    verdict: str
    cause: str
    reasons: tuple[str, ...]
    route_id: str | None = None
    start: str | None = None
    end: str | None = None
    waypoints_count: int = 0
    skeleton_sha256: str | None = None
    inventory_sha256: str | None = None
    evidence_note: str = (
        "Pinned allowlist / motion_guard nominal geometry check only; never a motor approval."
    )

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["reasons"] = list(self.reasons)
        return d


def _to_deg_map(q: str | Mapping[str, float], *, units: str = "rad") -> dict[str, float]:
    if isinstance(q, str):
        return P.pose(q)
    if units not in ("rad", "deg"):
        raise ValueError(f"units must be 'rad' or 'deg', got {units!r}")
    if units == "deg":
        return P.pose(q)
    unknown = set(q).difference(P.JOINTS)
    if unknown:
        raise KeyError(f"Unknown joints {sorted(unknown)}")
    return P.pose({k: degrees(float(v)) for k, v in q.items()})


def pip_caps_deg(q_deg: Mapping[str, float]) -> dict[str, float]:
    """Compute active PIP upper cap (deg) for every finger from authoritative profile pip_derate."""
    pip_max = float(P.CONFIG["finger_limits"]["pip"][1])
    derate_map = P.CONFIG["finger_limits"].get("pip_derate") or {}
    caps: dict[str, float] = {}
    for digit in P.FINGERS:
        start, slope = derate_map.get(digit, (0.0, 0.0))
        cap = pip_max - float(slope) * max(0.0, float(q_deg[f"{digit}_mcp"]) - float(start))
        caps[digit] = round(cap, 6)
    return caps


def validate_pose(
    q: str | Mapping[str, float],
    *,
    units: str = "rad",
    margin_mm: float = 0.4,
) -> PoseCheck:
    """Validate a pose against independent URDF limits and all Slim coupled rules."""
    q_deg = _to_deg_map(q, units=units)
    warnings = P.motion_warnings(q_deg, margin_mm=margin_mm)
    plate = _guard.plate_warnings(q_deg)
    fg = {f"{a}_{b}": round(gap, 6) for (a, b), gap in P.finger_gaps(q_deg).items()}
    cg = {f: round(gap, 6) for f, gap in P.curl_gaps(q_deg).items()}
    dg = P.drive_gaps(q_deg)
    min_dg = round(min(dg.values()), 6)
    caps = pip_caps_deg(q_deg)
    return PoseCheck(
        ok=len(warnings) == 0,
        warnings=warnings,
        angles_deg={k: round(v, 8) for k, v in q_deg.items()},
        angles_rad={k: round(radians(v), 10) for k, v in q_deg.items()},
        finger_gaps_mm=fg,
        curl_gaps_mm=cg,
        min_drive_gap_mm=min_dg,
        pip_caps_deg=caps,
        little_pip_cap_deg=caps["little"],
        plate_ok=not warnings and not plate,
        plate_warnings=plate,
    )


def repair_pose(
    q: str | Mapping[str, float],
    *,
    units: str = "rad",
    plate: bool = False,
) -> dict[str, float]:
    """Repair a finger command using slim.profile.feasible_pose. Never plans a path.

    `plate=True` also opens the fingers to the self-curl clearance of the Plate cover.
    """
    q_deg = _to_deg_map(q, units=units)
    repaired_deg = _guard.plate_pose(q_deg) if plate else P.feasible_pose(q_deg)
    if units == "deg":
        return repaired_deg
    return {k: radians(v) for k, v in repaired_deg.items()}


def example_cases() -> dict[str, dict[str, Any]]:
    """Concrete passing and failing pose examples demonstrating coupled limits."""
    mcp_hi = float(P.CONFIG["finger_limits"]["mcp"][1])
    pip_hi = float(P.CONFIG["finger_limits"]["pip"][1])
    dip_hi = float(P.CONFIG["finger_limits"]["dip"][1])
    derate_map = P.CONFIG["finger_limits"].get("pip_derate") or {}

    cases: dict[str, tuple[str, dict[str, float] | str]] = {
        "pass_neutral": ("Named neutral pose (all zeros)", "neutral"),
        "pass_hero": ("Named hero pose", "hero"),
        "pass_pinch_index": ("Named pinch_index pose", "pinch_index"),
        "pass_pinch_little": ("Named pinch_little pose", "pinch_little"),
    }
    for digit in P.FINGERS:
        if digit in derate_map:
            start, slope = derate_map[digit]
            if float(slope) > 0.0 and mcp_hi > float(start):
                cap = pip_hi - float(slope) * (mcp_hi - float(start))
                cases[f"fail_{digit}_pip_derate"] = (
                    f"Within independent URDF box limits, but {digit}_pip={pip_hi:g} exceeds "
                    f"{cap:g} deg derated cap at {digit}_mcp={mcp_hi:g}",
                    {f"{digit}_mcp": mcp_hi, f"{digit}_pip": pip_hi, f"{digit}_dip": 0.0},
                )
    little_cap_at_hi = pip_caps_deg(P.pose({"little_mcp": mcp_hi}))["little"]
    cases.update({
        "fail_neighbor_spread": (
            "Within independent URDF box limits, but index_spread=+2 and middle_spread=-7 converge below 0.5 mm gap",
            {"index_spread": 2.0, "middle_spread": -7.0},
        ),
        "fail_self_curl": (
            f"Within independent URDF box limits and PIP derate cap (little_pip={little_cap_at_hi - 0.5:g} <= {little_cap_at_hi:g}), "
            f"but little finger curled to ({mcp_hi:g}, {little_cap_at_hi - 0.5:g}, {dip_hi:g}) hits its own spread drive (< curl_gap)",
            {"little_mcp": mcp_hi, "little_pip": little_cap_at_hi - 0.5, "little_dip": dip_hi},
        ),
        "fail_box_limit": (
            f"Violates independent URDF joint box limit (index_mcp={mcp_hi + 10.0:g} > {mcp_hi:g} deg)",
            {"index_mcp": mcp_hi + 10.0},
        ),
    })
    out: dict[str, dict[str, Any]] = {}
    for name, (desc, cmd) in cases.items():
        check = validate_pose(cmd, units="deg")
        entry: dict[str, Any] = {
            "description": desc,
            "ok": check.ok,
            "warnings": list(check.warnings),
            "command_deg": cmd if isinstance(cmd, dict) else {"named_pose": cmd},
            "finger_gaps_mm": check.finger_gaps_mm,
            "curl_gaps_mm": check.curl_gaps_mm,
            "pip_caps_deg": check.pip_caps_deg,
            "little_pip_cap_deg": check.little_pip_cap_deg,
        }
        if not check.ok:
            try:
                repaired = repair_pose(cmd, units="deg")
                repaired_check = validate_pose(repaired, units="deg")
                entry["repaired_ok"] = repaired_check.ok
                entry["repaired_nonzero_deg"] = {
                    k: round(v, 4) for k, v in repaired.items() if abs(v) > 1e-6
                }
            except ValueError as exc:
                entry["repaired_ok"] = False
                entry["repair_error"] = str(exc)
        out[name] = entry
    return out


def validate_staged_move(start: str, end: str, *, fan: str = "slim") -> MoveCheck:
    """Fail-closed lookup of a staged move against slim.architecture.motion_guard pinned inventory.

    Returns accepted=True ONLY if the exact waypoints between start and end are on the
    committed allowlist with verdict=='clear' and matching skeleton + inventory hashes.
    Never falls back to straight-line interpolation.
    """
    from slim.architecture import motion_guard as mg

    try:
        al = mg.allowlist()
    except Exception as exc:
        return MoveCheck(
            accepted=False,
            verdict="blocked_inventory_error",
            cause=type(exc).__name__,
            reasons=(str(exc),),
            start=start,
            end=end,
        )
    try:
        row = mg.staged_move(start, end, fan=fan)
        g = row["guard"]
        return MoveCheck(
            accepted=True,
            verdict=str(g["verdict"]),
            cause=str(g.get("cause", "clear")),
            reasons=tuple(g.get("reasons") or ()),
            route_id=str(row["id"]),
            start=start,
            end=end,
            waypoints_count=len(row["waypoints"]),
            skeleton_sha256=al.get("skeleton_sha256"),
            inventory_sha256=al.get("inventory_sha256"),
        )
    except Exception as exc:
        return MoveCheck(
            accepted=False,
            verdict="blocked",
            cause=type(exc).__name__,
            reasons=(str(exc),),
            start=start,
            end=end,
            skeleton_sha256=al.get("skeleton_sha256"),
            inventory_sha256=al.get("inventory_sha256"),
        )


def validate_arbitrary_move(
    waypoints: list[str | Mapping[str, float]],
    *,
    export_dir: str | Path | None = None,
    units: str = "rad",
) -> MoveCheck:
    """Fail-closed check for an arbitrary joint-space move.

    Without an audited Plate export_dir + python-fcl Guard, arbitrary moves are
    ALWAYS blocked (accepted=False) even if all endpoints pass the broad pose screen.
    """
    from pathlib import Path as _Path

    if len(waypoints) < 2:
        return MoveCheck(
            accepted=False,
            verdict="blocked_invalid",
            cause="ValueError",
            reasons=("at least two waypoints are required for a move",),
            waypoints_count=len(waypoints),
        )

    # Advisory broad screen on endpoints/waypoints (never sufficient to accept!)
    wp_deg = [_to_deg_map(w, units=units) for w in waypoints]
    screen_flags = []
    for idx, qd in enumerate(wp_deg):
        w = P.motion_warnings(qd) + _guard.plate_warnings(qd)
        if w:
            screen_flags.append(f"waypoint[{idx}]: {'; '.join(w)}")

    if export_dir is None:
        reasons = (
            "unverified arbitrary move blocked fail-closed: not on pinned allowlist and no "
            "audited motion_guard export_dir provided (broad pose screen alone NEVER approves a move)",
            *screen_flags,
        )
        return MoveCheck(
            accepted=False,
            verdict="blocked_unverified",
            cause="unverified_arbitrary_move",
            reasons=reasons,
            waypoints_count=len(waypoints),
        )

    from slim.architecture import motion_guard as mg

    try:
        guard = mg.Guard(_Path(export_dir))
        report = guard.check(wp_deg)
        return MoveCheck(
            accepted=bool(report.accepted),
            verdict=str(report.verdict),
            cause=str(report.cause),
            reasons=tuple(report.reasons),
            waypoints_count=len(waypoints),
            skeleton_sha256=mg.profile_sha(),
        )
    except Exception as exc:
        return MoveCheck(
            accepted=False,
            verdict="blocked_guard_unavailable",
            cause=type(exc).__name__,
            reasons=(str(exc), *screen_flags),
            waypoints_count=len(waypoints),
        )


def validate_coupled_limits_spec(spec: Mapping[str, Any]) -> dict[str, Any]:
    """Fail-closed check that a coupled_limits.json payload matches the authoritative slim.profile.

    Rejects stale skeleton hashes, mismatched pip_derate / spread_plan / joint_limits rules,
    or a motion_guard_pinned block whose skeleton_sha256 disagrees with the active profile.
    """
    if spec.get("schema") != COUPLED_LIMITS_SCHEMA:
        raise ValueError(f"Unexpected coupled_limits schema: {spec.get('schema')!r}")
    live_skel = hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    if spec.get("skeleton_sha256") != live_skel:
        raise ValueError(
            f"coupled_limits skeleton_sha256 {str(spec.get('skeleton_sha256', ''))[:16]} "
            f"disagrees with authoritative profile {live_skel[:16]}"
        )
    rules = spec.get("coupled_rules") or {}
    if rules.get("pip_derate") != P.CONFIG["finger_limits"]["pip_derate"]:
        raise ValueError("coupled_limits pip_derate disagrees with authoritative slim.profile")
    if rules.get("spread_plan") != P.CONFIG["spread_plan"]:
        raise ValueError("coupled_limits spread_plan disagrees with authoritative slim.profile")
    if rules.get("plate_curl_gap_mm") != _guard.PLATE_CURL_GAP:
        raise ValueError("coupled_limits plate_curl_gap_mm disagrees with slim.architecture.motion_guard")
    live_limits = {j.name: list(j.limits) for j in P.joints()}
    if spec.get("joint_limits_deg") != live_limits:
        raise ValueError("coupled_limits joint_limits_deg disagrees with authoritative slim.profile")
    mg_pin = spec.get("motion_guard_pinned") or {}
    if mg_pin.get("available") and mg_pin.get("skeleton_sha256") != live_skel:
        raise ValueError(
            f"motion_guard_pinned skeleton_sha256 {str(mg_pin.get('skeleton_sha256', ''))[:16]} "
            f"disagrees with authoritative profile {live_skel[:16]}"
        )
    return {"verified": True, "skeleton_sha256": live_skel, "motion_guard_available": bool(mg_pin.get("available"))}


def build_coupled_limits_spec() -> dict[str, Any]:
    """Generate the companion coupled_limits.json payload shipped with the URDF."""
    skel_sha = hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    named_poses_deg = {}
    named_poses_rad = {}
    named_pose_checks = {}
    # Include all 12 profile.POSES plus statics extra poses (reach, hook) = full 14-pose set
    from slim.loads import statics as _statics

    all_poses = {**P.POSES, "reach": _statics.POSES["reach"], "hook": _statics.POSES["hook"]}
    for name, q_deg in all_poses.items():
        chk = validate_pose(q_deg, units="deg")
        named_poses_deg[name] = {k: round(q_deg[k], 8) for k in P.JOINTS}
        named_poses_rad[name] = {k: round(radians(q_deg[k]), 10) for k in P.JOINTS}
        named_pose_checks[name] = {"ok": chk.ok, "plate_ok": chk.plate_ok, "warnings": list(chk.warnings)}

    # Optional pinned motion_guard inventory status & move-blocking examples
    mg_status: dict[str, Any] = {"available": False}
    try:
        from slim.architecture import motion_guard as mg

        al = mg.allowlist()
        mg_status = {
            "available": True,
            "allowlist_schema": al["schema"],
            "skeleton_sha256": al["skeleton_sha256"],
            "inventory_sha256": al["inventory_sha256"],
            "total_audited_routes": len(al["moves"]),
            "clear_routes": sum(1 for v in al["moves"].values() if v["verdict"] == "clear"),
            "refused_routes": sum(1 for v in al["moves"].values() if v["verdict"] != "clear"),
            "examples": {
                "clear_staged_move": validate_staged_move("open", "contact_index").to_dict(),
                "refused_staged_move": validate_staged_move("rest", "fist").to_dict(),
                "blocked_unverified_arbitrary_move": validate_arbitrary_move(
                    ["neutral", "fist"], units="deg"
                ).to_dict(),
            },
        }
    except Exception as exc:
        mg_status = {"available": False, "error": str(exc)}

    return {
        "schema": COUPLED_LIMITS_SCHEMA,
        "profile_schema": P.CONFIG["schema"],
        "skeleton_sha256": skel_sha,
        "broad_screen_only": True,
        "broad_screen_disclaimer": BROAD_SCREEN_DISCLAIMER,
        "note": (
            "Plain URDF only encodes independent per-joint box limits. "
            "tools.urdf.limits.validate_pose (wrapping slim.profile.motion_warnings) is a "
            "BROAD SCREEN ONLY — it misses thumb links, palm, covers, deformable wires, and "
            "swept paths, and NEVER constitutes clearance proof or arbitrary move approval. "
            "For path verification against the exact pinned inventory, use validate_staged_move "
            "or slim.architecture.motion_guard."
        ),
        "motion_guard_pinned": mg_status,
        "joint_order": list(P.JOINTS),
        "joint_limits_deg": {j.name: list(j.limits) for j in P.joints()},
        "joint_limits_rad": {
            j.name: [round(radians(j.limits[0]), 10), round(radians(j.limits[1]), 10)]
            for j in P.joints()
        },
        "coupled_rules": {
            "pip_derate": P.CONFIG["finger_limits"]["pip_derate"],
            "spread_plan": P.CONFIG["spread_plan"],
            "plate_curl_gap_mm": _guard.PLATE_CURL_GAP,
            "drive_box_margin_mm": 0.4,
        },
        "named_poses_deg": named_poses_deg,
        "named_poses_rad": named_poses_rad,
        "named_pose_checks": named_pose_checks,
        "examples": example_cases(),
    }
