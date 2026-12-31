"""R120 L8 regression and tamper controls. No mold build, slicer or signing involved."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

import pytest

from qualification.production_tip import envelope as env
from qualification.production_tip import lineage as live

# Attributed archive identities. Neither digest is an accepted input.
OLD_PROFILE = "ece28c7a6544778cd8ac1f73fe6442ad8ed321ced54e6c809fa430fd55c2b26b"
OLD_SKELETON = "f9616ce1e251fa4a9aa0031e20a7f38ea7aada0e6f0078b140545b7b53d2eaab"


@pytest.mark.parametrize("old_profile,old_skeleton", [(True, True), (True, False), (False, True)])
def test_archived_and_mixed_identities_fail(old_profile, old_skeleton):
    with pytest.raises(ValueError, match="SHA-256"):
        env.validate_option_c_inputs(
            "middle", 29.687, env.BBox3D(-9, 9, 7.5, 29.687, -9, 8),
            env.BBox3D(-7, 7, 12.3, 27.687, -6, 5),
            OLD_PROFILE if old_profile else env.OPTION_C_PROFILE_SHA256,
            OLD_SKELETON if old_skeleton else env.OPTION_C_SKELETON_SHA256,
        )


def test_geometry_cannot_bypass_gate_with_nan():
    with pytest.raises(ValueError, match="bounds"):
        env.validate_option_c_inputs(
            "middle", 29.687, env.BBox3D(-9, 9, 7.5, float("nan"), -9, 8),
            env.BBox3D(-7, 7, 12.3, 27.687, -6, 5),
            env.OPTION_C_PROFILE_SHA256, env.OPTION_C_SKELETON_SHA256,
        )


def test_live_sources_and_substitution(monkeypatch):
    from slim.architecture import motion_sources
    identity = live.source_identity()
    from slim.wiring import simulate

    assert identity["wire_stamp"] == "0ba8aacb2a20a409"
    table = motion_sources.table()
    table["slim/mechanical_digits.py"] = "0" * 64
    with monkeypatch.context() as patch:
        patch.setattr(motion_sources, "table", lambda root: table)
        with pytest.raises(ValueError, match="Plate sources"):
            live.source_identity()
    monkeypatch.setattr(simulate, "stamp", lambda: "0" * 16)
    with pytest.raises(ValueError, match="wiring stamp"):
        live.source_identity()


@pytest.mark.parametrize("name", list(live.EXTRA_INPUTS))
def test_method_rejects_changed_file(monkeypatch, name):
    monkeypatch.setitem(live.EXTRA_INPUTS, name, "0" * 64)
    with pytest.raises(ValueError, match=Path(name).name):
        live.source_identity()


def test_file_tamper_and_redirect(tmp_path):
    file = tmp_path / "cup.stl"
    file.write_bytes(b"original")
    digest = env.sha256_file(file)
    live._check_file(tmp_path, file.name, digest)
    file.write_bytes(b"modified")
    with pytest.raises(ValueError, match="cup.stl"):
        live._check_file(tmp_path, file.name, digest)
    copy = tmp_path / "copy.stl"
    copy.write_bytes(b"original")
    file.unlink()
    file.symlink_to(copy)
    with pytest.raises(ValueError, match="cup.stl"):
        live._check_file(tmp_path, file.name, digest)


def test_little_transfer_guard_and_stale_tooling(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parent))
    import run_collection
    import build

    with pytest.raises(ValueError, match="little"):
        run_collection.package_transfer(tmp_path, ("index", "little"))
    assert not (tmp_path / "transfer").exists()
    run_collection._validate_digits(("little",), transfer=False)
    names = build.part_names_for_digit("index")
    path = tmp_path / "build_summary.json"
    path.write_text(json.dumps({"digit": "index", "profile_sha256": OLD_PROFILE}))
    with pytest.raises(ValueError, match="stale"):
        build.checked_build(tmp_path, "index", names)
    data = {
        "digit": "index", "source": live.source_identity(), "part_names": names,
        "spec": build.SPEC, "profile_sha256": env.OPTION_C_PROFILE_SHA256,
        "skeleton_sha256": env.OPTION_C_SKELETON_SHA256,
        "envelope": {"wall_audit_passed": True}, "parts": {},
    }
    for name in names.values():
        row = data["parts"][name] = {"name": name, "brep_valid": True}
        for ext in ("step", "stl"):
            file = tmp_path / f"{name}.{ext}"
            file.write_bytes(name.encode())
            row[ext] = {"file": file.name, "bytes": len(name), "sha256": env.sha256_file(file)}
    path.write_text(json.dumps(data))
    assert build.checked_build(tmp_path, "index", names) == data
    (tmp_path / f"{names['mold_neg']}.stl").write_bytes(b"x")
    with pytest.raises(ValueError, match="mold_neg.stl"):
        build.checked_build(tmp_path, "index", names)


@pytest.mark.parametrize("fault", ["failed", "missing", "stale", "false_success", "wrong_digit"])
def test_false_success_never_overrides_checks(tmp_path, fault):
    from qualification.production_tip import build

    summary = {"digit": "ring", "source": live.source_identity()}
    raw = json.dumps(summary).encode()
    (tmp_path / "build_summary.json").write_bytes(raw)
    report = {**summary, "all_passed": True, "checks": {"wall": {"passed": True}},
              "build_summary_sha256": hashlib.sha256(raw).hexdigest()}
    path = tmp_path / "verification_report.json"
    path.write_text(json.dumps(report))
    assert build.checked_report(tmp_path, summary, {"wall"}) == report
    if fault == "failed":
        report["checks"]["wall"]["passed"] = False
    elif fault == "missing":
        report["checks"] = {}
    elif fault == "stale":
        report["build_summary_sha256"] = "0" * 64
    elif fault == "false_success":
        report["all_passed"] = "yes"
    else:
        report["digit"] = "middle"
    path.write_text(json.dumps(report))
    with pytest.raises(ValueError, match="verification"):
        build.checked_report(tmp_path, summary, {"wall"})


@pytest.mark.skipif("WORKING_NEUTRAL" not in os.environ, reason="set WORKING_NEUTRAL to the 416 export")
def test_real_working_unrelieved_little_and_wrong_parents(tmp_path):
    root = Path(os.environ["WORKING_NEUTRAL"])
    row = live.checked_working_cup(root / "manifest.json")
    assert row["stl_sha256"] == "234e1982eea35817e188a0b033b3bb4f9421020a5181f6134e1131afa488d8b0"
    with pytest.raises(ValueError, match="manifest.json"):
        live.checked_export(root, "plate")
    raw = (root / "manifest.json").read_bytes()
    manifest = json.loads(raw)
    manifest["skeleton_sha256"] = OLD_SKELETON
    (tmp_path / "manifest.json").write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="manifest.json"):
        live.checked_working_cup(tmp_path / "manifest.json")
    (tmp_path / "manifest.json").write_bytes(raw)
    witness = json.loads((root / "working_hand.json").read_bytes())
    witness["parents"]["plate_manifest_sha256"] = live.EXPORTS["bare"]["manifest.json"]
    (tmp_path / "working_hand.json").write_text(json.dumps(witness))
    with pytest.raises(ValueError, match="working_hand.json"):
        live.checked_working_cup(tmp_path / "manifest.json")
