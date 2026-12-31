"""Explicit part-name role map for HAND20 Option C 416-part bare mechanism warm-white finish.

Pure Python (no Blender dependency). Every single one of the 416 parts is classified
by explicit part name — NEVER by blind material-name matching.
"""
from __future__ import annotations

import re
from collections import Counter

FINGERS = ("index", "middle", "ring", "little")

# Exact warm-white fingertip parts already warm white in the 416 working hand (5 parts)
EXISTING_FINGERTIP_WHITE: frozenset[str] = frozenset({
    "plate_index_dip_cup",
    "plate_middle_dip_cup",
    "plate_ring_dip_cup",
    "plate_little_dip_cup",
    "thumb_ip_pad",
})

# Exact structural parts converted to the exact same warm white as the fingertips (40 parts):
# - All finger yokes, links, cheeks, and distal tip cores (28)
# - All thumb yokes (incl. thumb carrier), blade, and distal tip core (5)
# - All palm structural pieces (frame incl. broad webs/dark spine, palm_guard, 5 spread/opp seats) (7)
STRUCTURAL_WARM_WHITE: frozenset[str] = frozenset(
    {
        *(f"{f}_{suffix}" for f in FINGERS for suffix in (
            "spread_yoke",
            "mcp_link",
            "pip_link",
            "dip_link",
            "mcp_cheek",
            "pip_cheek",
            "dip_tip",
        )),
        "thumb_opposition_yoke",
        "thumb_cmc_yoke",
        "thumb_mcp_yoke",
        "thumb_ip_blade",
        "thumb_ip_tip",
        "palm_frame",
        "palm_guard",
        "palm_index_spread_seat",
        "palm_middle_spread_seat",
        "palm_ring_spread_seat",
        "palm_little_spread_seat",
        "palm_thumb_opposition_seat",
    }
)

ALL_WARM_WHITE: frozenset[str] = EXISTING_FINGERTIP_WHITE | STRUCTURAL_WARM_WHITE

# Explicit part-name rules for parts that KEEP their original hardware/electronics/non-structural finish (371 parts)
KEEP_ORIGINAL_RULES: tuple[tuple[re.Pattern[str], str], ...] = (
    (re.compile(r"^drive_[a-z_]+_stator$"), "actuator_stator"),
    (re.compile(r"^drive_[a-z_]+_rotor$"), "actuator_rotor"),
    (re.compile(r"^drive_[a-z_]+_contacts$"), "actuator_contacts"),
    (re.compile(r"^[a-z0-9_]+_screw(?:_\d+)?$"), "fastener_screw"),
    (re.compile(r"^palm_[a-z0-9_]+_insert$"), "fastener_insert"),
    (re.compile(r"^wrist_interposer$"), "electronics_pcb"),
    (re.compile(r"^interposer_j\d+$"), "electronics_connector"),
    (re.compile(r"^tap_[a-z_]+$"), "electronics_tap"),
    (re.compile(r"^loom_[a-z0-9_]+$"), "electronics_loom"),
    (re.compile(r"^wrist_loom_band$"), "electronics_band"),
    (re.compile(r"^palm_board_insulator_\d+$"), "nonstructural_insulator"),
)


def classify_part_name(name: str) -> tuple[str, str]:
    """Return (action, role_bucket) for an exact CAD part name.

    action is one of:
      - "fingertip_white_existing"  (5 parts)
      - "structural_to_white"       (40 parts)
      - "keep_original"             (371 parts)
    Raises ValueError on any unowned/unknown part name (fail-closed).
    """
    if name in EXISTING_FINGERTIP_WHITE:
        return "fingertip_white_existing", "fingertip_elastomer"
    if name in STRUCTURAL_WARM_WHITE:
        if name.startswith("palm_"):
            bucket = "palm_structural"
        elif name.startswith("thumb_"):
            bucket = "thumb_structural"
        elif name.endswith("_cheek"):
            bucket = "finger_cheek"
        elif name.endswith("_yoke"):
            bucket = "finger_yoke"
        elif name.endswith("_link"):
            bucket = "finger_link"
        elif name.endswith("_tip"):
            bucket = "finger_tip_core"
        else:
            bucket = "structural_other"
        return "structural_to_white", bucket
    for pat, bucket in KEEP_ORIGINAL_RULES:
        if pat.match(name):
            return "keep_original", bucket
    raise ValueError(f"Unowned part name (no explicit role rule): {name!r}")


def audit_part_names(part_names: list[str]) -> dict:
    """Audit a list of part names for exact 416-part coverage and zero missing owners."""
    seen = set(part_names)
    missing_expected_white = sorted(ALL_WARM_WHITE - seen)
    actions = Counter()
    buckets = Counter()
    unowned = []
    mapping = {}
    for n in sorted(part_names):
        try:
            action, bucket = classify_part_name(n)
        except ValueError:
            unowned.append(n)
            continue
        actions[action] += 1
        buckets[bucket] += 1
        mapping[n] = {"action": action, "bucket": bucket}
    return {
        "total_parts": len(part_names),
        "unique_parts": len(seen),
        "expected_total_parts": 416,
        "action_counts": dict(sorted(actions.items())),
        "bucket_counts": dict(sorted(buckets.items())),
        "warm_white_total": actions["fingertip_white_existing"] + actions["structural_to_white"],
        "kept_original_total": actions["keep_original"],
        "missing_expected_white": missing_expected_white,
        "unowned_parts": unowned,
        "ok": (
            len(part_names) == 416
            and len(seen) == 416
            and not missing_expected_white
            and not unowned
            and actions["fingertip_white_existing"] == 5
            and actions["structural_to_white"] == 40
            and actions["keep_original"] == 371
        ),
        "warm_white_parts": sorted(n for n, v in mapping.items() if v["action"] != "keep_original"),
        "role_map": mapping,
    }
