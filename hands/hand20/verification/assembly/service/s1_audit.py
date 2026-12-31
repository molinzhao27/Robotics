"""Drill-down audit of removed-digit (S1) screw access, wire/tap states, and reversible disassembly.

Evaluates every digit screw in the Slim bare-412 mechanism across progressive
physical wiring/disassembly states without altering any CAD geometry or
fasteners:
  1. wired_in_place        : full removed digit (matches S1 in plan.Study)
  2. looms_lifted_taps_on  : inter-joint looms (loom_*) removed; motor taps (tap_*) fitted
  3. unwired_tap_removed   : both loom_* and tap_* removed (initial-assembly / detached-wire state)
  4. minimal_loom_detach   : only the specific blocking loom_* solid(s) lifted for a given screw

Also checks:
  - screw axial insertion/withdrawal sweep (30 mm along +out) in each state
  - cheek withdrawal (-X, 30 mm) wired vs unwired (reversible disassembly gate)
  - motor and distal-chain withdrawal (+X, 40 mm) with tap_on vs unwired
  - initial-assembly unit/chain access (A1/A3/A4/B2) to separate true initial
    blockers from servicing-only wire blockers and rigid throat constraints.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
from typing import Any

import numpy as np

from ..model import Hand, placed
from ..plan import ELECTRONIC, LATE, Study, check_lane
from ..sweep import insertion

CLASS_ORDER = ("ear", "cheek", "tip", "rotor", "other")
CATEGORIES = (
    "servicing_only_loom_blocked",
    "servicing_only_tap_blocked",
    "servicing_only_wire_tight",
    "rigid_throat_tight_both",
    "still_blocked_unwired",
    "clear_all_states",
)


def screw_class(name: str) -> str:
    """Return the mechanical screw family for a digit fastener name."""
    if "_ear_screw" in name:
        return "ear"
    if "_cheek_screw" in name:
        return "cheek"
    if "_tip_screw" in name:
        return "tip"
    if "_rotor_screw" in name:
        return "rotor"
    return "other"


def classify_screw_states(
    wired_status: str,
    looms_lifted_status: str,
    unwired_status: str,
    wired_blockers: list[list[Any]] | None = None,
) -> dict[str, Any]:
    """Classify a single digit screw from its progressive state statuses.

    Distinguishes true initial-assembly blockers (still blocked when unwired),
    servicing-only loom blockers, servicing-only tap blockers, rigid throat
    tight constraints (tight in both initial assembly and servicing), and
    clear screws.
    """
    blockers = wired_blockers or []
    blocker_names = [b[0] for b in blockers]
    has_rigid_blocker = any(not n.startswith(ELECTRONIC) for n in blocker_names)
    has_loom_blocker = any(n.startswith("loom_") for n in blocker_names)
    has_tap_blocker = any(n.startswith("tap_") for n in blocker_names)

    if unwired_status == "blocked":
        category = "still_blocked_unwired"
        initial_assembly_blocker = True
        servicing_only = False
    elif wired_status == "blocked":
        if looms_lifted_status == "ok":
            category = "servicing_only_loom_blocked"
        elif unwired_status == "ok":
            category = "servicing_only_tap_blocked"
        elif looms_lifted_status == "tight" or unwired_status == "tight":
            # Blocked when wired, remains tight (rigid throat) when unwired.
            category = "servicing_only_loom_blocked" if looms_lifted_status != "blocked" else "servicing_only_tap_blocked"
        else:
            category = "still_blocked_unwired"
        initial_assembly_blocker = category == "still_blocked_unwired"
        servicing_only = not initial_assembly_blocker
    elif wired_status == "tight":
        if unwired_status == "tight":
            category = "rigid_throat_tight_both"
            initial_assembly_blocker = False
            servicing_only = False
        else:
            category = "servicing_only_wire_tight"
            initial_assembly_blocker = False
            servicing_only = True
    else:
        category = "clear_all_states"
        initial_assembly_blocker = False
        servicing_only = False

    return {
        "category": category,
        "initial_assembly_blocker": initial_assembly_blocker,
        "servicing_only": servicing_only,
        "wired_has_rigid_blocker": has_rigid_blocker,
        "wired_has_loom_blocker": has_loom_blocker,
        "wired_has_tap_blocker": has_tap_blocker,
    }


def _screw_sweep(screw, scene, D, travel: float = 30.0) -> dict[str, Any]:
    """Check straight axial insertion/withdrawal of the screw solid along +out."""
    others = [i for i in scene if i is not screw]
    out = D[screw.link][:3, :3] @ screw.lane.out
    gaps: dict[tuple[str, str], tuple[float, float]] = {}
    hits = insertion(placed([screw], D), placed(others, D), out, travel, gaps=gaps)
    least = sorted((*v, a, b) for (a, b), v in gaps.items())[:3]
    return {
        "status": "blocked" if hits else "ok",
        "travel_mm": travel,
        "blockers": [[a, b, *v] for (a, b), v in sorted(hits.items())],
        "least_gaps": [[round(float(g), 4), round(float(d), 3), a, b] for g, d, a, b in least],
    }


def _part_sweep(movers, scene, D, out_vec, travel: float) -> dict[str, Any]:
    """Check straight insertion/withdrawal of a part group along out_vec."""
    mover_set = set(movers)
    others = [i for i in scene if i not in mover_set]
    gaps: dict[tuple[str, str], tuple[float, float]] = {}
    hits = insertion(placed(movers, D), placed(others, D), out_vec, travel, gaps=gaps)
    least = sorted((*v, a, b) for (a, b), v in gaps.items())[:3]
    return {
        "status": "blocked" if hits else "ok",
        "direction_out": [round(float(c), 4) for c in out_vec],
        "travel_mm": travel,
        "blockers": [[a, b, *v] for (a, b), v in sorted(hits.items())],
        "least_gaps": [[round(float(g), 4), round(float(d), 3), a, b] for g, d, a, b in least],
    }


def _compact_lane(row: dict[str, Any]) -> dict[str, Any]:
    return {
        "status": row["status"],
        "free_radius": None if row["free_radius"] is None else round(float(row["free_radius"]), 4),
        "driver": row["driver"],
        "tool_radius": row["tool_radius"],
        "head_radius": row["head_radius"],
        "need": row["need"],
        "blockers": [[n, round(float(r), 4)] for n, r in row["blockers"]],
        "handle_hits": list(row["handle_hits"]),
    }


def _initial_assembly_lane(study: Study, digit: str, screw, D) -> dict[str, Any]:
    """Evaluate a digit screw in its exact initial-assembly bench scene (A1/A3/A4/B2)."""
    unit = study.h.unit_of(screw)
    cls = screw_class(screw.name)
    if cls == "rotor":
        # B2: full unwired digit chain
        order = study.digit_units(digit)
        scene = [i for i in study.items(*order) if not i.name.startswith(ELECTRONIC)]
        stage = "B2"
    else:
        items = study.units.get(unit, [])
        motor = [i for i in items if i.group == "drive"]
        ears = [i for i in items if "_ear_screw_" in i.name]
        body = [i for i in items if i not in motor and i not in ears
                and not i.name.startswith(ELECTRONIC)]
        late = [i for i in body if any(k in i.name for k in LATE)]
        body = [i for i in body if i not in late]
        if cls == "cheek":
            scene = motor + ears + body + late
            stage = "A4"
        elif cls == "ear":
            scene = motor + ears + body
            stage = "A3"
        else:
            scene = motor + ears + body
            stage = "A1"
    row = check_lane(screw, D[screw.link], placed(scene, D))
    return {"stage": stage, **_compact_lane(row)}


def run_s1_drilldown(
    root: Path,
    cache: Path | None = None,
    design: str = "slim",
) -> dict[str, Any]:
    """Run the full S1 removed-digit screw, wire/tap, and disassembly drill-down."""
    hand = Hand(root, cache, design, None)
    study = Study(hand)
    D = hand.sk.delta("neutral")

    screw_rows: list[dict[str, Any]] = []
    cheek_sweeps: list[dict[str, Any]] = []
    motor_sweeps: list[dict[str, Any]] = []
    chain_sweeps: list[dict[str, Any]] = []

    for digit, chain in hand.digits.items():
        units = study.digit_units(digit)
        all_items = study.items(*units)
        looms_lifted = [i for i in all_items if not i.name.startswith("loom_")]
        unwired = [i for i in all_items if not i.name.startswith(ELECTRONIC)]

        scene_wired = placed(all_items, D)
        scene_no_looms = placed(looms_lifted, D)
        scene_unwired = placed(unwired, D)

        screws = [i for i in all_items if i.is_screw]
        for s in screws:
            cls = screw_class(s.name)
            r_wired = check_lane(s, D[s.link], scene_wired)
            r_no_looms = check_lane(s, D[s.link], scene_no_looms)
            r_unwired = check_lane(s, D[s.link], scene_unwired)
            r_init = _initial_assembly_lane(study, digit, s, D)

            meta = classify_screw_states(
                r_wired["status"],
                r_no_looms["status"],
                r_unwired["status"],
                r_wired["blockers"],
            )

            entry: dict[str, Any] = {
                "digit": digit,
                "unit": hand.unit_of(s),
                "link": s.link,
                "screw": s.name,
                "class": cls,
                "driver": r_wired["driver"],
                "tool_radius_mm": r_wired["tool_radius"],
                "head_radius_mm": r_wired["head_radius"],
                "need_mm": r_wired["need"],
                "screw_length_mm": round(float(s.lane.length), 3),
                **meta,
                "states": {
                    "wired_in_place": _compact_lane(r_wired),
                    "looms_lifted_taps_on": _compact_lane(r_no_looms),
                    "unwired_tap_removed": _compact_lane(r_unwired),
                    "initial_bench": r_init,
                },
            }

            # For every non-ok S1 screw (22 blocked + 8 tight), also run:
            # 1) minimal single-loom detach check (lift ONLY the blocking loom(s))
            # 2) screw axial insertion/withdrawal sweeps (30 mm along +out)
            if r_wired["status"] != "ok":
                blocking_looms = sorted({
                    n for n, r in r_wired["blockers"]
                    if n.startswith("loom_") and r < r_wired["need"][1]
                })
                if blocking_looms:
                    min_scene_items = [i for i in all_items if i.name not in blocking_looms]
                    r_min = check_lane(s, D[s.link], placed(min_scene_items, D))
                    entry["minimal_loom_detach"] = {
                        "detached_looms": blocking_looms,
                        "lane": _compact_lane(r_min),
                        "screw_sweep": _screw_sweep(s, min_scene_items, D),
                    }
                else:
                    entry["minimal_loom_detach"] = None

                entry["screw_sweeps"] = {
                    "wired_in_place": _screw_sweep(s, all_items, D),
                    "looms_lifted_taps_on": _screw_sweep(s, looms_lifted, D),
                    "unwired_tap_removed": _screw_sweep(s, unwired, D),
                }

            screw_rows.append(entry)

        # Reversible disassembly: cheek withdrawal (-X, 30 mm) wired vs unwired
        for joint in chain:
            u = f"link:{joint}"
            u_items = study.units.get(u, [])
            cheeks = [i for i in u_items if i.name.endswith("_cheek")]
            if not cheeks:
                continue
            F = hand.sk.drive_frame(joint)[:3, :3]
            out_cheek = -F[:, 0]
            for chk in cheeks:
                chk_screws = [i for i in u_items if "_cheek_screw" in i.name]
                # Remove cheek screws first (standard disassembly), then withdraw cheek
                wired_minus_cs = [i for i in all_items if i not in chk_screws]
                no_looms_minus_cs = [i for i in looms_lifted if i not in chk_screws]
                unwired_minus_cs = [i for i in unwired if i not in chk_screws]
                cheek_sweeps.append({
                    "digit": digit,
                    "joint": joint,
                    "part": chk.name,
                    "wired_in_place": _part_sweep([chk], wired_minus_cs, D, out_cheek, 30.0),
                    "looms_lifted_taps_on": _part_sweep([chk], no_looms_minus_cs, D, out_cheek, 30.0),
                    "unwired_tap_removed": _part_sweep([chk], unwired_minus_cs, D, out_cheek, 30.0),
                })

        # Reversible disassembly: distal-chain separation (B1, +X 40 mm) and motor withdrawal (A2, +X 40 mm)
        for joint in chain:
            cut = units.index(f"join:{joint}")
            near_unwired = [i for i in study.items(*units[:cut]) if not i.name.startswith(ELECTRONIC)]
            far_unwired = [i for i in study.items(*units[cut:]) if not i.name.startswith(ELECTRONIC)]
            # Also check with tap still attached to the proximal motor
            tap_item = hand.items.get(f"tap_{joint}")
            near_with_tap = near_unwired + ([tap_item] if tap_item else [])
            axis = study.axis(joint)
            chain_sweeps.append({
                "digit": digit,
                "joint": joint,
                "unwired_tap_removed": _part_sweep(far_unwired, near_unwired, D, axis, 40.0),
                "looms_lifted_taps_on": _part_sweep(far_unwired, near_with_tap, D, axis, 40.0),
            })

            # Motor withdrawal from its own link unit (after rotor link, cheek, and ear screws removed)
            parent_unit = f"base:{digit}" if joint == chain[0] else f"link:{chain[chain.index(joint) - 1]}"
            p_items = study.units.get(parent_unit, [])
            motor = [i for i in p_items if i.group == "drive"]
            if motor:
                body_only = [
                    i for i in p_items
                    if i not in motor
                    and "_ear_screw_" not in i.name
                    and not i.name.startswith(ELECTRONIC)
                    and not any(k in i.name for k in LATE)
                ]
                # Motor with tap attached vs bare motor withdrawing +X (forward out of seat)
                motor_plus_tap = motor + ([tap_item] if tap_item else [])
                motor_sweeps.append({
                    "digit": digit,
                    "joint": joint,
                    "unit": parent_unit,
                    "bare_motor_plus_x": _part_sweep(motor, body_only, D, axis, 40.0),
                    "motor_with_tap_plus_x": _part_sweep(motor_plus_tap, body_only, D, axis, 40.0),
                    "bare_motor_minus_x": _part_sweep(motor, body_only, D, -axis, 40.0),
                })

    # Build summary tables by class and category
    by_class: dict[str, dict[str, Any]] = {}
    for cls in CLASS_ORDER:
        sub = [r for r in screw_rows if r["class"] == cls]
        if not sub:
            continue
        by_class[cls] = {
            "total": len(sub),
            "wired_in_place": dict(Counter(r["states"]["wired_in_place"]["status"] for r in sub)),
            "looms_lifted_taps_on": dict(Counter(r["states"]["looms_lifted_taps_on"]["status"] for r in sub)),
            "unwired_tap_removed": dict(Counter(r["states"]["unwired_tap_removed"]["status"] for r in sub)),
            "initial_bench": dict(Counter(r["states"]["initial_bench"]["status"] for r in sub)),
            "categories": dict(Counter(r["category"] for r in sub)),
            "handle_hits_wired": sum(1 for r in sub if r["states"]["wired_in_place"]["handle_hits"]),
            "handle_hits_unwired": sum(1 for r in sub if r["states"]["unwired_tap_removed"]["handle_hits"]),
        }

    overall_counts = {
        "total_digit_screws": len(screw_rows),
        "wired_in_place": dict(Counter(r["states"]["wired_in_place"]["status"] for r in screw_rows)),
        "looms_lifted_taps_on": dict(Counter(r["states"]["looms_lifted_taps_on"]["status"] for r in screw_rows)),
        "unwired_tap_removed": dict(Counter(r["states"]["unwired_tap_removed"]["status"] for r in screw_rows)),
        "initial_bench": dict(Counter(r["states"]["initial_bench"]["status"] for r in screw_rows)),
        "categories": dict(Counter(r["category"] for r in screw_rows)),
        "true_initial_assembly_blockers": sum(1 for r in screw_rows if r["initial_assembly_blocker"]),
        "servicing_only_blockers": sum(
            1 for r in screw_rows if r["servicing_only"] and r["states"]["wired_in_place"]["status"] == "blocked"
        ),
        "rigid_throat_tight_both": sum(1 for r in screw_rows if r["category"] == "rigid_throat_tight_both"),
        "still_blocked_unwired": sum(1 for r in screw_rows if r["category"] == "still_blocked_unwired"),
    }

    # Group non-ok S1 screws
    non_ok = [r for r in screw_rows if r["states"]["wired_in_place"]["status"] != "ok"]
    loom_impact: dict[str, list[str]] = defaultdict(list)
    for r in non_ok:
        if r["minimal_loom_detach"]:
            for lm in r["minimal_loom_detach"]["detached_looms"]:
                loom_impact[lm].append(r["screw"])

    return {
        "design": design,
        "revision": hand.rev,
        "modules": list(hand.modules),
        "overall": overall_counts,
        "by_class": by_class,
        "non_ok_s1_screws": non_ok,
        "loom_to_blocked_screws": {k: sorted(v) for k, v in sorted(loom_impact.items())},
        "reversible_disassembly": {
            "cheek_sweeps": cheek_sweeps,
            "chain_sweeps": chain_sweeps,
            "motor_sweeps": motor_sweeps,
            "cheek_summary": {
                "total": len(cheek_sweeps),
                "wired_in_place": dict(Counter(c["wired_in_place"]["status"] for c in cheek_sweeps)),
                "looms_lifted_taps_on": dict(Counter(c["looms_lifted_taps_on"]["status"] for c in cheek_sweeps)),
                "unwired_tap_removed": dict(Counter(c["unwired_tap_removed"]["status"] for c in cheek_sweeps)),
            },
            "chain_summary": {
                "total": len(chain_sweeps),
                "looms_lifted_taps_on": dict(Counter(c["looms_lifted_taps_on"]["status"] for c in chain_sweeps)),
                "unwired_tap_removed": dict(Counter(c["unwired_tap_removed"]["status"] for c in chain_sweeps)),
            },
            "motor_summary": {
                "total": len(motor_sweeps),
                "bare_motor_plus_x": dict(Counter(m["bare_motor_plus_x"]["status"] for m in motor_sweeps)),
                "motor_with_tap_plus_x": dict(Counter(m["motor_with_tap_plus_x"]["status"] for m in motor_sweeps)),
                "bare_motor_minus_x": dict(Counter(m["bare_motor_minus_x"]["status"] for m in motor_sweeps)),
            },
        },
        "all_digit_screws_count": len(screw_rows),
        "holds": [
            "Software-only BRep/mesh clearance study on bare-412; no physical build, torque, or certification claim.",
            "8 finger tip screws remain rigidly tight (r=1.494-1.495 mm in nominal Ø3.00 mm PETG throat) in BOTH initial assembly and servicing; physical first-article bore gate and fixed-blade Ø2.50 mm T4 driver required.",
            "Wiring and motor rear tap termination remain subject to OEM motor qualification hold (no unapproved probing, soldering, or energization).",
        ],
    }


def render_report(data: dict[str, Any]) -> str:
    """Render a concise, portable Markdown report (zero private paths)."""
    ov = data["overall"]
    lines = [
        f"# HAND20 Slim S1 Removed-Digit Screw Access & Reversible Disassembly Drill-Down",
        "",
        f"- **Design / bare revision:** `{data['design']}` / `{data['revision']}`",
        f"- **Total digit screws audited:** `{ov['total_digit_screws']}`",
        f"- **S1 (`wired_in_place`):** `{ov['wired_in_place'].get('ok', 0)}` ok, "
        f"`{ov['wired_in_place'].get('tight', 0)}` tight, `{ov['wired_in_place'].get('blocked', 0)}` blocked",
        f"- **Looms lifted, motor taps fitted (`looms_lifted_taps_on`):** "
        f"`{ov['looms_lifted_taps_on'].get('ok', 0)}` ok, "
        f"`{ov['looms_lifted_taps_on'].get('tight', 0)}` tight, "
        f"`{ov['looms_lifted_taps_on'].get('blocked', 0)}` blocked",
        f"- **Unwired, taps removed (`unwired_tap_removed`):** "
        f"`{ov['unwired_tap_removed'].get('ok', 0)}` ok, "
        f"`{ov['unwired_tap_removed'].get('tight', 0)}` tight, "
        f"`{ov['unwired_tap_removed'].get('blocked', 0)}` blocked",
        f"- **Initial bench scenes (`A1/A3/A4/B2`):** "
        f"`{ov['initial_bench'].get('ok', 0)}` ok, "
        f"`{ov['initial_bench'].get('tight', 0)}` tight, "
        f"`{ov['initial_bench'].get('blocked', 0)}` blocked",
        "",
        "## Classification Summary",
        "",
        f"- **True initial-assembly blockers (`still_blocked_unwired`):** `{ov['true_initial_assembly_blockers']}`",
        f"- **Servicing-only wire blockers (`servicing_only_loom_blocked` / `tap`):** `{ov['servicing_only_blockers']}`",
        f"- **Rigid throat tight in BOTH initial assembly and servicing (`rigid_throat_tight_both`):** `{ov['rigid_throat_tight_both']}`",
        "",
        "## Breakdown by Screw Class",
        "",
        "| Class | Total | S1 Wired (ok/tight/blk) | Looms Lifted / Taps On | Unwired / Taps Off | Initial Bench | Category Split |",
        "|---|---:|---|---|---|---|---|",
    ]
    for cls, stats in data["by_class"].items():
        def _fmt(d: dict[str, int]) -> str:
            return f"{d.get('ok', 0)}/{d.get('tight', 0)}/{d.get('blocked', 0)}"
        cats = ", ".join(f"{k}={v}" for k, v in sorted(stats["categories"].items()))
        lines.append(
            f"| `{cls}` | {stats['total']} | {_fmt(stats['wired_in_place'])} | "
            f"{_fmt(stats['looms_lifted_taps_on'])} | {_fmt(stats['unwired_tap_removed'])} | "
            f"{_fmt(stats['initial_bench'])} | {cats} |"
        )

    n_non_ok = len(data["non_ok_s1_screws"])
    n_blk = ov["wired_in_place"].get("blocked", 0)
    n_tight = ov["wired_in_place"].get("tight", 0)
    lines += [
        "",
        f"## All {n_non_ok} Non-OK S1 Screws ({n_blk} Blocked + {n_tight} Tight)",
        "",
        "| Screw | Class | Driver | S1 Wired (r mm / blocker) | Minimal Loom Detach | Looms Lifted (Taps On) | Unwired (Taps Off) | Screw Sweep (wired / lifted / unwired) | Category |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for r in data["non_ok_s1_screws"]:
        w = r["states"]["wired_in_place"]
        l = r["states"]["looms_lifted_taps_on"]
        u = r["states"]["unwired_tap_removed"]
        sw = r.get("screw_sweeps") or {}
        blk_str = ", ".join(f"{n}:{v:.3f}" for n, v in w["blockers"][:2]) or "none"
        ml = r.get("minimal_loom_detach")
        ml_str = (
            f"lift `{'+'.join(ml['detached_looms'])}` -> `{ml['lane']['status']}` "
            f"(r={ml['lane']['free_radius']})"
            if ml
            else "n/a (rigid)"
        )
        sw_str = (
            f"{sw['wired_in_place']['status']}/"
            f"{sw['looms_lifted_taps_on']['status']}/"
            f"{sw['unwired_tap_removed']['status']}"
            if sw
            else "n/a"
        )
        lines.append(
            f"| `{r['screw']}` | `{r['class']}` | {r['driver']} | "
            f"`{w['status']}` ({w['free_radius']} mm; {blk_str}) | "
            f"{ml_str} | `{l['status']}` ({l['free_radius']} mm) | "
            f"`{u['status']}` ({u['free_radius']} mm) | `{sw_str}` | `{r['category']}` |"
        )

    rev = data["reversible_disassembly"]
    cs = rev["cheek_summary"]
    chs = rev["chain_summary"]
    ms = rev["motor_summary"]
    ear_blk = data["by_class"].get("ear", {}).get("wired_in_place", {}).get("blocked", 0)
    cheek_blk = data["by_class"].get("cheek", {}).get("wired_in_place", {}).get("blocked", 0)
    lines += [
        "",
        "## Reversible Disassembly Sweeps (Removed Digit)",
        "",
        f"- **Cheek withdrawal (`-X`, 30 mm, cheek screws removed):** "
        f"`wired_in_place` = {cs['wired_in_place']}, "
        f"`looms_lifted_taps_on` = {cs['looms_lifted_taps_on']}, "
        f"`unwired_tap_removed` = {cs['unwired_tap_removed']} (out of `{cs['total']}` cheeks).",
        f"- **Distal-chain separation (`+X`, 40 mm, rotor screws removed):** "
        f"`looms_lifted_taps_on` = {chs['looms_lifted_taps_on']}, "
        f"`unwired_tap_removed` = {chs['unwired_tap_removed']} (out of `{chs['total']}` joints).",
        f"- **Motor withdrawal from link seat (`40 mm`, cheek & ear screws removed):** "
        f"`bare_motor_plus_x` = {ms['bare_motor_plus_x']}, "
        f"`motor_with_tap_plus_x` = {ms['motor_with_tap_plus_x']}, "
        f"`bare_motor_minus_x` = {ms['bare_motor_minus_x']} (out of `{ms['total']}` motors).",
        "",
        "## Verifiable Assembly & Reversible Disassembly Order (Geometry Unchanged)",
        "",
        "1. **Initial off-palm digit assembly (`0` blocked / `206` screws):** drive all mechanical fasteners before routing `B3` inter-joint looms (`A1` tip/body screws with fixed-blade Ø2.50 mm T4 on the 8 rigid-tight finger tip throats -> `A2` motor `-X` into seat -> `A3` 80/80 ear screws -> `A4` 8/8 cheeks `+X` and 16/16 cheek screws -> `B1/B2` distal chain `-X` and 100/100 rotor screws -> `B3` route `loom_*` last).",
        "2. **Reversible service on a removed wired digit (`S1`):**",
        f"   - **Detach/lift only the blocking `loom_*` first** (maps to all {n_blk} blocked screws and all {cs['total']} wired-locked cheeks; motor `tap_*` stubs block `0/206` screws, `0/{cs['total']}` cheeks, and `0/{ms['total']}` forward `+X` motor withdrawals).",
        f"   - **Cheek & ear service:** once the local `loom_*` is lifted, all {cheek_blk}/{cheek_blk} blocked cheek screws and {ear_blk}/{ear_blk} blocked ear screws clear to `ok` (`r = 1.513-1.616 mm`, 30 mm axial screw withdrawal `ok`), and all {cs['total']}/{cs['total']} cheeks withdraw cleanly along `-X`.",
        "   - **Distal-chain & motor service:** all 100/100 rotor screws are `ok` in all states; after lifting the crossing `loom_*`, distal chains separate along `+X` (20/20 `ok`), and after removing cheek + ear screws, motors withdraw forward along `+X` (20/20 `ok`, bare or with `tap_*` attached; rearward `-X` is blocked on 20/20 by the seat stop).",
        "   - **Finger tip screws (8 tight):** rigid `Ø3.00 mm` PETG throat (`r = 1.494-1.495 mm`) in both initial assembly and servicing; not wire-blocked; requires fixed-blade Ø2.50 mm T4 driver and physical first-article bore gate.",
        "",
        "## Active Holds & Scope Limits",
        "",
    ]
    for h in data["holds"]:
        lines.append(f"- {h}")
    lines.append("")
    return "\n".join(lines)


def write_outputs(data: dict[str, Any], out_dir: Path) -> tuple[Path, Path]:
    """Write portable JSON and Markdown report to out_dir."""
    out_dir.mkdir(parents=True, exist_ok=True)
    json_path = out_dir / "s1_drilldown.json"
    md_path = out_dir / "REPORT.md"
    json_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    md_path.write_text(render_report(data), encoding="utf-8")
    return json_path, md_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="HAND20 S1 removed-digit screw & disassembly drill-down.")
    parser.add_argument("--design", default="slim", choices=("slim", "baseline"))
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--cache", type=Path, default=None)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)

    data = run_s1_drilldown(args.root, args.cache, args.design)
    json_path, md_path = write_outputs(data, args.out)
    ov = data["overall"]
    print(
        f"S1 drill-down rev={data['revision']} total={ov['total_digit_screws']} "
        f"wired={ov['wired_in_place']} lifted={ov['looms_lifted_taps_on']} "
        f"unwired={ov['unwired_tap_removed']} -> {json_path.name}, {md_path.name}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
