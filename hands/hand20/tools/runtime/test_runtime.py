"""Tests for HAND20 optional runtime manifests, bootstrap planner, and doctor."""
from __future__ import annotations

import json
from pathlib import Path
import re

import pytest

from tools.runtime import ALL_TRACKS, bootstrap, doctor

RUNTIME_DIR = Path(__file__).resolve().parent
ABS_USER_PATH_RE = re.compile(r"/(Users|home)/[A-Za-z0-9_.-]+")


def test_track_manifests_exist_and_are_portable():
    for name, rel in bootstrap.TRACK_FILES.items():
        path = bootstrap.TRACKS_DIR / rel
        assert path.is_file(), f"Missing manifest for {name}: {path}"
        text = path.read_text(encoding="utf-8")
        assert not ABS_USER_PATH_RE.search(text), f"Absolute user path found in {path}"


def test_committed_runtime_files_have_no_absolute_user_paths():
    for path in RUNTIME_DIR.rglob("*"):
        if not path.is_file() or "__pycache__" in path.parts or path.suffix == ".pyc":
            continue
        text = path.read_text(encoding="utf-8")
        assert not ABS_USER_PATH_RE.search(text), f"Absolute user path found in {path}"


def test_bootstrap_build_commands_venv_and_overlay(tmp_path: Path):
    venv_cmds = bootstrap.build_commands(
        tracks=["mujoco", "fcl", "test"],
        venv=tmp_path / "sim-venv",
        base_python="python3.12",
        use_uv=False,
    )
    assert len(venv_cmds) == 2
    assert venv_cmds[0][:3] == ["python3.12", "-m", "venv"]
    assert "--only-binary" in venv_cmds[1]

    overlay_cmds = bootstrap.build_commands(
        tracks=["fcl"],
        overlay=tmp_path / "fcl-overlay",
        base_python="python3.12",
        use_uv=False,
        no_deps=True,
    )
    assert len(overlay_cmds) == 1
    assert "--target" in overlay_cmds[0]
    assert "--no-deps" in overlay_cmds[0]


def test_doctor_json_and_fcl_positive_negative_smoke(capsys):
    rc = doctor.run_doctor(["--tracks", "test,fcl,mujoco,gmsh", "--json"])
    assert rc == 0
    payload = json.loads(capsys.readouterr().out)
    assert set(payload["tracks"]) == {"test", "fcl", "mujoco", "gmsh"}
    fcl_row = payload["tracks"]["fcl"]
    if fcl_row["status"] == "ok":
        assert fcl_row["smoke"]["positive_hit"] is True
        assert fcl_row["smoke"]["positive_contacts"] > 0
        assert fcl_row["smoke"]["negative_hit"] is False
        assert fcl_row["smoke"]["negative_contacts"] == 0
    else:
        assert fcl_row["status"] == "missing"
    gmsh_row = payload["tracks"]["gmsh"]
    if gmsh_row["status"] == "ok":
        assert gmsh_row["smoke"]["mesh_nodes"] > 0
    else:
        assert gmsh_row["status"] == "missing"


def test_doctor_rejects_unknown_track():
    with pytest.raises(ValueError, match="Unknown track"):
        doctor.check_tracks(("not_a_real_track",))


def test_all_tracks_documented():
    readme = (RUNTIME_DIR / "README.md").read_text(encoding="utf-8")
    for track in ALL_TRACKS:
        assert f"`{track}`" in readme


def test_cad_manifests_declare_scikit_image_and_networkx():
    hand20_req = (RUNTIME_DIR.parents[1] / "requirements.txt").read_text(encoding="utf-8")
    cad_track = (bootstrap.TRACKS_DIR / "cad.txt").read_text(encoding="utf-8")
    for manifest in (hand20_req, cad_track):
        assert "scikit-image==0.26.0" in manifest
        assert "networkx==3.7" in manifest
