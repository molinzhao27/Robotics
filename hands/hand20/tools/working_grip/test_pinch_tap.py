"""Focused offline unit tests for `tools.working_grip.pinch_tap` (no full 416 export required)."""
from __future__ import annotations

from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

from slim.simulation import inertia, rig as rigs
from tools.working_grip import pinch_tap
from tools.working_grip.manifest import Working416ManifestError


def _box_verts(center_mm: tuple[float, float, float], half_mm: float = 2.0) -> np.ndarray:
    cx, cy, cz = center_mm
    return np.array(
        [
            [cx + sx * half_mm, cy + sy * half_mm, cz + sz * half_mm]
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
            for sz in (-1.0, 1.0)
        ],
        dtype=float,
    )


def test_disclaimer_and_constants():
    d = pinch_tap.DISCLAIMER
    assert d["analysis_only_simulation"] is True
    assert d["research_only"] is True
    assert d["eligible_or_publishable"] is False
    assert d["no_certification"] is True
    assert d["no_motion_authorization"] is True
    assert d["no_hardware_controls"] is True
    assert pinch_tap.PINCH_POSES == ("pinch_index", "pinch_middle", "pinch_ring", "pinch_little")
    assert pinch_tap.TORQUE_CAP_NM == pytest.approx(0.21, abs=1e-6)
    assert pinch_tap.OVER_TRAVEL_MM == pytest.approx(1.50, abs=1e-6)


def test_min_jerk_and_phases():
    assert pinch_tap._min_jerk(-0.5) == 0.0
    assert pinch_tap._min_jerk(0.0) == 0.0
    assert pinch_tap._min_jerk(0.5) == pytest.approx(0.5, abs=1e-9)
    assert pinch_tap._min_jerk(1.0) == 1.0
    assert pinch_tap._min_jerk(1.5) == 1.0
    assert pinch_tap._phase_at(0.0) == "pre_settle"
    assert pinch_tap._phase_at(0.5) == "close"
    assert pinch_tap._phase_at(1.0) == "hold"
    assert pinch_tap._phase_at(1.7) == "release"
    assert pinch_tap._phase_at(2.1) == "post_release"


def test_self_contact_xml_mask_and_unpowered_zero_torque():
    rig = rigs.load("slim")
    inert = inertia.resolve(rig, None)
    pieces = [
        ("plate_index_dip_cup", "index_dip", True, _box_verts((0.0, 5.0, 0.0), 2.0)),
        ("index_pip_link", "index_pip", False, _box_verts((0.0, 5.0, 0.0), 2.0)),
        ("thumb_ip_pad", "thumb_ip", True, _box_verts((0.0, 5.0, 0.0), 2.0)),
    ]

    xml_nom, gmap = pinch_tap._build_full_cad_self_contact_xml(rig, inert, pieces, dt_s=0.001, unpowered=False)
    assert set(gmap.values()) == {"plate_index_dip_cup", "index_pip_link", "thumb_ip_pad"}
    root = ET.fromstring(xml_nom)
    geoms = {g.get("name"): g for g in root.findall(".//worldbody//geom")}
    assert len(geoms) == 3

    g_cup = geoms["cad_0_plate_index_dip_cup"]
    g_pip = geoms["cad_1_index_pip_link"]
    g_tpad = geoms["cad_2_thumb_ip_pad"]
    # Adjacent hinge-sharing pair (index_dip <-> index_pip) excluded; non-adjacent (index_dip <-> thumb_ip) active
    assert (int(g_cup.get("contype")) & int(g_pip.get("conaffinity"))) == 0
    assert (int(g_cup.get("contype")) & int(g_tpad.get("conaffinity"))) != 0
    assert (int(g_tpad.get("contype")) & int(g_cup.get("conaffinity"))) != 0

    # Unpowered model must actually produce 0.0 N*m actuator torque in MuJoCo
    xml_limp, _ = pinch_tap._build_full_cad_self_contact_xml(rig, inert, pieces, dt_s=0.001, unpowered=True)
    m_limp = mj.MjModel.from_xml_string(xml_limp)
    d_limp = mj.MjData(m_limp)
    d_limp.qpos[:] = rig.angles("pinch_index")
    d_limp.ctrl[:] = d_limp.qpos[:] + 0.1
    mj.mj_step(m_limp, d_limp)
    assert float(np.max(np.abs(d_limp.actuator_force))) == 0.0


def test_fcl_audit_rejects_incomplete_part_counts():
    rig = rigs.load("slim")
    with pytest.raises(ValueError, match="Expected 361 solid BVHs"):
        pinch_tap._audit_all_solids_and_refs_fcl(
            rig, {}, {}, dict(rig.sk.neutral_q if hasattr(rig.sk, "neutral_q") else {}), frozenset({"a", "b"})
        )


def test_cli_parser_and_manifest_gate(tmp_path: Path):
    ap = pinch_tap.build_arg_parser()
    ns = ap.parse_args(
        [
            "--manifest",
            str(tmp_path / "manifest.json"),
            "--expected-manifest-sha256",
            "0" * 64,
            "--out-json",
            str(tmp_path / "out.json"),
            "--trajectories-dir",
            str(tmp_path / "traj"),
        ]
    )
    assert ns.trajectory_fps == pinch_tap.DEFAULT_TRAJECTORY_FPS
    assert ns.trajectories_dir == tmp_path / "traj"

    with pytest.raises(Working416ManifestError):
        pinch_tap.run_pinch_tap_audit(
            tmp_path / "missing_manifest.json",
            expected_manifest_sha256="0" * 64,
        )
