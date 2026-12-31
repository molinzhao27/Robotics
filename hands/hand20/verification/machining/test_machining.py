"""Verification and negative-control tests for middle-finger machining & RFQ pack."""
from __future__ import annotations

import json
from pathlib import Path

import cadquery as cq
import pytest

from slim import links
from slim.architecture import stack
from verification.machining import PARTS, build_rfq, inspect_step


@pytest.fixture(scope="module")
def rfq_pack(tmp_path_factory):
    out = tmp_path_factory.mktemp("middle_rfq")
    manifest = build_rfq(out)
    return out, manifest


def test_rfq_pack_builds_and_passes_all_five_parts(rfq_pack):
    out, manifest = rfq_pack
    assert manifest["status"] == "PASS"
    assert manifest["build_hold"] is True
    assert manifest["drawing_revision"] == "P5"
    assert "Rev P5" in manifest["drawing_set"]
    assert manifest["source_digests"]["profile_matches_released_drawings"] is True
    assert len(manifest["source_digests"]["canonical_skeleton_sha256"]) == 64
    assert len(manifest["included_drawings"]) == 3
    for d in manifest["included_drawings"]:
        assert (out / d["file"]).exists() and (out / d["file"]).stat().st_size > 10000
    assert (out / "PROCESS_SHEET.md").exists()
    bins = manifest["critical_screw_sub_bins"]
    assert bins["S2e_ear"]["accept_mm"] == "3.80-4.05"
    assert bins["S4t_fingertip"]["accept_mm"] == "3.80-4.05"
    assert bins["S3c_cheek"]["accept_mm"] == "3.80-4.10"
    assert len(manifest["parts"]) == 5
    names = [r["name"] for r in manifest["parts"]]
    assert names == [p.name for p in PARTS]
    for row in manifest["parts"]:
        assert row["status"] == "PASS", (row["name"], row["failures"])
        step_file = out / row["step_file"]
        assert step_file.exists() and step_file.stat().st_size > 1000
    assert (out / "inspection.json").exists()
    assert (out / "manifest.json").exists()
    assert (out / "RFQ_README.md").exists()
    assert (out / "SHA256SUMS").exists()
    assert manifest["missing_tool_consumable_spec"]
    assert "not full 29-part" in manifest["scope"]
    # Verify every entry in SHA256SUMS matches actual file hash
    import hashlib
    lines = [ln for ln in (out / "SHA256SUMS").read_text().splitlines() if ln.strip()]
    assert len(lines) == 12  # 5 STEPs + 3 PDFs + 4 docs/json
    for ln in lines:
        digest, rel = ln.split("  ", 1)
        assert hashlib.sha256((out / rel).read_bytes()).hexdigest() == digest, rel


def test_rfq_pack_is_portable_no_private_or_revision_paths(rfq_pack):
    out, _ = rfq_pack
    for fname in ("manifest.json", "inspection.json", "RFQ_README.md", "PROCESS_SHEET.md", "SHA256SUMS"):
        text = (out / fname).read_text()
        for forbidden in ("/Users/", "/tmp/", ".cache/", "worktrees", "runout33", "runout36", "machining53", "machining56", "machining58", "machining98", "poses35", "poses62", "drawings95", "final-core93"):
            assert forbidden not in text, (fname, forbidden)


def test_measured_constraints_match_real_breps(rfq_pack):
    _, manifest = rfq_pack
    by_name = {r["name"]: r for r in manifest["parts"]}
    # Confirm 0 deg -X shank conflict is detected and 30 deg 5-axis clears on all 4 links/yoke
    for name in ("middle_spread_yoke", "middle_mcp_link", "middle_pip_link", "middle_dip_link"):
        reach = by_name[name]["measured"]["tool_reach"]
        assert reach["r050_arm_0deg_shank_conflict_mm3"] > 0.1, name
        assert reach["r050_arm_30deg_5axis_hit_mm3"] < 1e-4, name
        assert reach["r030_land_30deg_5axis_hit_mm3"] < 1e-4, name
    # Confirm MCP pocket and cheek tap measurements
    mcp = by_name["middle_mcp_link"]["measured"]
    assert mcp["rear_pockets"]["depth_mm"] == pytest.approx(8.75, abs=0.05)
    assert mcp["rear_pockets"]["floor_thickness_mm"] == pytest.approx(2.60, abs=0.05)
    assert mcp["cheek_taps"]["solid_behind_bottom_mm"] > 8.0


def test_negative_control_rejects_missing_fillets(tmp_path):
    """Unfilleted stack.root() + box must fail missing R0.30 land and R0.50 arm fillet checks."""
    bad = stack.root(10., 13.).fuse(cq.Solid.makeBox(8., 15., 13., (2.65, 8.5, -6.5))).clean()
    p = tmp_path / "bad_dip.step"
    cq.exporters.export(bad, str(p))
    res = inspect_step("middle_dip_link", p)
    assert res["status"] == "FAIL"
    joined = " | ".join(res["failures"])
    assert "R0.30" in joined and "R0.50" in joined


def test_negative_control_rejects_blocked_rotor_tool_reach(rfq_pack, tmp_path):
    """Plugging a rotor counterbore lane must be caught by the +X tool reach check."""
    out, _ = rfq_pack
    good = cq.importers.importStep(str(out / "step/middle_mcp_link.step")).val().Solids()[0]
    y, z = stack.ROTOR_YZ[0]
    plug = stack.axial(stack.FRONT - 0.6, stack.FRONT + 1.0, 1.2, y, z)
    blocked = good.fuse(plug).clean()
    p = tmp_path / "blocked_mcp.step"
    cq.exporters.export(blocked, str(p))
    res = inspect_step("middle_mcp_link", p)
    assert res["status"] == "FAIL"
    assert any("+X rotor drill/cbore reach blocked" in f for f in res["failures"])


def test_negative_control_rejects_multi_solid_and_missing_step(tmp_path):
    """Incomplete/missing STEP and disconnected two-solid STEP must both be rejected."""
    miss = inspect_step("palm_middle_spread_seat", tmp_path / "does_not_exist.step")
    assert miss["status"] == "FAIL"
    two = cq.Compound.makeCompound([
        cq.Solid.makeBox(2., 2., 2., (0, 0, 0)),
        cq.Solid.makeBox(2., 2., 2., (10, 0, 0)),
    ])
    p = tmp_path / "two_solids.step"
    cq.exporters.export(two, str(p))
    res = inspect_step("palm_middle_spread_seat", p)
    assert res["status"] == "FAIL"
    assert any("expected 1 solid" in f for f in res["failures"])


def test_negative_control_rejects_wrong_seat_thickness(tmp_path):
    """An undersize seat plate (1.5 mm instead of 2.5 mm) must fail inspection."""
    thin = cq.Solid.makeBox(1.5, 28.0, 17.8, (-1.0, -19.0, -8.9))
    p = tmp_path / "thin_seat.step"
    cq.exporters.export(thin, str(p))
    res = inspect_step("palm_middle_spread_seat", p)
    assert res["status"] == "FAIL"
    assert any("seat plate thickness" in f for f in res["failures"])


def test_negative_control_rejects_mismatched_drawing_revisions(tmp_path):
    """_released_drawings must fail if released FG sheets disagree on REV P#."""
    from verification.machining.rfq import _released_drawings
    slim_dir = tmp_path / "drawings" / "sheets" / "slim"
    slim_dir.mkdir(parents=True)
    for sheet, rev in (("H20S-FG01", "P4"), ("H20S-FG02", "P3"), ("H20S-FG03", "P4")):
        (slim_dir / f"{sheet}.json").write_text(json.dumps({
            "profile": "slim", "status": "SLIM, BUILD HOLD", "missing_modules": [],
            "layout_faults": [], "source_sha256": "abc", "source_files": {},
        }))
        (slim_dir / f"{sheet}.svg").write_text(f"<svg><text>REV {rev} / 1 OF 8</text></svg>")
        (slim_dir / f"{sheet}.pdf").write_bytes(b"%PDF-1.4\n")
    with pytest.raises(RuntimeError, match="Mismatched Slim drawing revisions"):
        _released_drawings(tmp_path)


def test_blind_tap_callouts_aligned_with_small_taps(rfq_pack):
    """Guard against ambiguous '6H blind x 3.20 deep' or stale 'OSG OTT' in machining docs/specs."""
    out, manifest = rfq_pack
    assert "PROPOSED, CONFIRM WITH ACTUAL TOOL" in manifest["small_taps_callout_status"]
    assert manifest["build_hold"] is True

    by_name = {r["name"]: r for r in manifest["parts"]}
    for name in ("middle_mcp_link", "middle_pip_link"):
        taps = by_name[name]["measured"]["cheek_taps"]
        assert taps["modeled_cad_depth_mm"] == pytest.approx(3.20, abs=1e-6)
        assert taps["proposed_full_thread_min_mm"] == pytest.approx(2.60, abs=1e-6)
        assert taps["proposed_pilot_drill_depth_mm"] == [3.50, 4.10]
        assert taps["proposed_thread_mill_depth_mm"] == [3.20, 3.40]
        joined = " ".join(by_name[name]["spec"]["thread_callouts"])
        assert "6H blind x 3.20 deep" not in joined
        assert "OSG OTT" not in joined
        assert "FULL THREAD 2.60 MIN" in joined
        assert "3.50-4.10" in joined
        assert "3.20-3.40" in joined
        assert "NO FORM TAPS" in joined
        assert "PROPOSED, CONFIRM WITH ACTUAL TOOL" in joined

    mcp_joined = " ".join(by_name["middle_mcp_link"]["spec"]["thread_callouts"])
    pip_joined = " ".join(by_name["middle_pip_link"]["spec"]["thread_callouts"])
    assert "17-4PH H900" in mcp_joined and "shop to propose" in mcp_joined
    assert "Yamawa SP or equal" in pip_joined

    for fname in ("RFQ_README.md", "PROCESS_SHEET.md", "manifest.json", "inspection.json"):
        txt = (out / fname).read_text()
        assert "6H blind x 3.20 deep" not in txt, fname
        assert "OSG OTT" not in txt, fname
        assert "3.50" in txt and "4.10" in txt, fname
        assert "PROPOSED, CONFIRM WITH ACTUAL TOOL" in txt, fname
