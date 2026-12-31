"""Tests for isolated S1 removed-digit screw access and reversible disassembly drill-down."""
from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from verification.assembly.service.s1_audit import (
    classify_screw_states,
    render_report,
    run_s1_drilldown,
    screw_class,
    write_outputs,
)


def test_screw_class_mapping():
    assert screw_class("index_spread_ear_screw_1") == "ear"
    assert screw_class("little_pip_cheek_screw_2") == "cheek"
    assert screw_class("ring_dip_tip_screw_1") == "tip"
    assert screw_class("thumb_cmc_rotor_screw_3") == "rotor"
    assert screw_class("palm_guard_screw_1") == "other"


def test_classify_screw_states_all_categories():
    # Servicing-only loom blocker: clears once loom_* is lifted (tap_* still on)
    c_loom = classify_screw_states("blocked", "ok", "ok", [["loom_index_mcp", 0.0]])
    assert c_loom["category"] == "servicing_only_loom_blocked"
    assert c_loom["servicing_only"] is True
    assert c_loom["initial_assembly_blocker"] is False
    assert c_loom["wired_has_loom_blocker"] is True
    assert c_loom["wired_has_rigid_blocker"] is False

    # Servicing-only tap blocker: still blocked when looms lifted, clears when tap removed
    c_tap = classify_screw_states("blocked", "blocked", "ok", [["tap_index_mcp", 0.4]])
    assert c_tap["category"] == "servicing_only_tap_blocked"
    assert c_tap["servicing_only"] is True
    assert c_tap["initial_assembly_blocker"] is False
    assert c_tap["wired_has_tap_blocker"] is True

    # Rigid throat tight in both initial assembly and servicing
    c_tight = classify_screw_states("tight", "tight", "tight", [["index_dip_tip", 1.494]])
    assert c_tight["category"] == "rigid_throat_tight_both"
    assert c_tight["servicing_only"] is False
    assert c_tight["initial_assembly_blocker"] is False
    assert c_tight["wired_has_rigid_blocker"] is True

    # True initial-assembly blocker (still blocked when completely unwired)
    c_init = classify_screw_states("blocked", "blocked", "blocked", [["index_mcp_link", 0.9]])
    assert c_init["category"] == "still_blocked_unwired"
    assert c_init["initial_assembly_blocker"] is True
    assert c_init["servicing_only"] is False

    # Clear across all states
    c_ok = classify_screw_states("ok", "ok", "ok", [])
    assert c_ok["category"] == "clear_all_states"
    assert c_ok["initial_assembly_blocker"] is False
    assert c_ok["servicing_only"] is False


def test_render_and_write_outputs_portable(tmp_path: Path):
    sample = {
        "design": "slim",
        "revision": "deadbeef00",
        "modules": ["frame", "fingers", "thumb", "wiring"],
        "overall": {
            "total_digit_screws": 2,
            "wired_in_place": {"blocked": 1, "tight": 1},
            "looms_lifted_taps_on": {"ok": 1, "tight": 1},
            "unwired_tap_removed": {"ok": 1, "tight": 1},
            "initial_bench": {"ok": 1, "tight": 1},
            "categories": {"servicing_only_loom_blocked": 1, "rigid_throat_tight_both": 1},
            "true_initial_assembly_blockers": 0,
            "servicing_only_blockers": 1,
            "rigid_throat_tight_both": 1,
            "still_blocked_unwired": 0,
        },
        "by_class": {
            "ear": {
                "total": 1,
                "wired_in_place": {"blocked": 1},
                "looms_lifted_taps_on": {"ok": 1},
                "unwired_tap_removed": {"ok": 1},
                "initial_bench": {"ok": 1},
                "categories": {"servicing_only_loom_blocked": 1},
                "handle_hits_wired": 0,
                "handle_hits_unwired": 0,
            },
            "tip": {
                "total": 1,
                "wired_in_place": {"tight": 1},
                "looms_lifted_taps_on": {"tight": 1},
                "unwired_tap_removed": {"tight": 1},
                "initial_bench": {"tight": 1},
                "categories": {"rigid_throat_tight_both": 1},
                "handle_hits_wired": 0,
                "handle_hits_unwired": 0,
            },
        },
        "non_ok_s1_screws": [
            {
                "screw": "index_spread_ear_screw_1",
                "class": "ear",
                "driver": "T4 Ø2.5 (Wiha/Wera)",
                "category": "servicing_only_loom_blocked",
                "states": {
                    "wired_in_place": {"status": "blocked", "free_radius": 0.0, "blockers": [["loom_index_mcp", 0.0]]},
                    "looms_lifted_taps_on": {"status": "ok", "free_radius": 1.616, "blockers": []},
                    "unwired_tap_removed": {"status": "ok", "free_radius": 1.616, "blockers": []},
                },
                "minimal_loom_detach": {
                    "detached_looms": ["loom_index_mcp"],
                    "lane": {"status": "ok", "free_radius": 1.616},
                },
                "screw_sweeps": {
                    "wired_in_place": {"status": "blocked"},
                    "looms_lifted_taps_on": {"status": "ok"},
                    "unwired_tap_removed": {"status": "ok"},
                },
            }
        ],
        "reversible_disassembly": {
            "cheek_summary": {"total": 8, "wired_in_place": {"blocked": 8}, "looms_lifted_taps_on": {"ok": 8}, "unwired_tap_removed": {"ok": 8}},
            "chain_summary": {"total": 20, "looms_lifted_taps_on": {"ok": 20}, "unwired_tap_removed": {"ok": 20}},
            "motor_summary": {"total": 20, "bare_motor_plus_x": {"ok": 20}, "motor_with_tap_plus_x": {"ok": 20}, "bare_motor_minus_x": {"blocked": 20}},
        },
        "holds": ["Software-only check; no certification claim."],
    }
    json_path, md_path = write_outputs(sample, tmp_path)
    md_text = md_path.read_text(encoding="utf-8")
    json_text = json_path.read_text(encoding="utf-8")
    assert json.loads(json_text)["overall"]["true_initial_assembly_blockers"] == 0
    assert "servicing_only_loom_blocked" in md_text
    assert "/Users/" not in md_text and "/.cache/" not in md_text
    assert "/Users/" not in json_text and "/.cache/" not in json_text


def _find_cached_slim_dir() -> Path | None:
    env = os.environ.get("HAND20_S1_CACHE")
    if env:
        p = Path(env)
        if p.is_dir():
            return p
    return None


@pytest.mark.skipif(_find_cached_slim_dir() is None, reason="Set HAND20_S1_CACHE to a cached Slim solids dir to run real BRep test")
def test_real_slim_s1_drilldown():
    root = Path(__file__).resolve().parents[3]
    cache_dir = _find_cached_slim_dir()
    data = run_s1_drilldown(root, cache=cache_dir, design="slim")
    ov = data["overall"]
    assert ov["total_digit_screws"] == 206
    assert ov["wired_in_place"] == {"ok": 176, "tight": 8, "blocked": 22}
    assert ov["looms_lifted_taps_on"] == {"ok": 198, "tight": 8}
    assert ov["unwired_tap_removed"] == {"ok": 198, "tight": 8}
    assert ov["initial_bench"] == {"ok": 198, "tight": 8}
    assert ov["true_initial_assembly_blockers"] == 0
    assert ov["servicing_only_blockers"] == 22
    assert ov["rigid_throat_tight_both"] == 8
    assert ov["still_blocked_unwired"] == 0

    by_cls = data["by_class"]
    assert by_cls["ear"]["wired_in_place"] == {"ok": 66, "blocked": 14}
    assert by_cls["cheek"]["wired_in_place"] == {"ok": 8, "blocked": 8}
    assert by_cls["tip"]["wired_in_place"] == {"ok": 2, "tight": 8}
    assert by_cls["rotor"]["wired_in_place"] == {"ok": 100}

    rev = data["reversible_disassembly"]
    assert rev["cheek_summary"]["wired_in_place"] == {"blocked": 8}
    assert rev["cheek_summary"]["looms_lifted_taps_on"] == {"ok": 8}
    assert rev["chain_summary"]["looms_lifted_taps_on"] == {"ok": 20}
    assert rev["motor_summary"]["bare_motor_plus_x"] == {"ok": 20}
    assert rev["motor_summary"]["motor_with_tap_plus_x"] == {"ok": 20}
    assert rev["motor_summary"]["bare_motor_minus_x"] == {"blocked": 20}
