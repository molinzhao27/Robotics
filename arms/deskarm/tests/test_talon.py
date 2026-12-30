"""Offline checks on the talon hand as released, independent of the shell's profile."""

import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import trimesh

SOURCE = Path(__file__).resolve().parents[1]
ROOT = SOURCE / "talon"
PROFILE = {**os.environ, "DESKARM_VARIANT": "talon"}


def run(*args):
    return subprocess.run(
        [sys.executable, *args],
        cwd=SOURCE,
        env=PROFILE,
        capture_output=True,
        check=True,
        text=True,
        timeout=45,
    ).stdout


def test_angle_round_trip():
    run(
        "-c",
        """
import numpy as np
from deskarm.geometry import gap, opening_angle, POKE, TIP, GAP_MIN, GAP_MAX
from deskarm.pivot import swing
g=np.linspace(GAP_MIN,GAP_MAX,2001)
q=opening_angle(g)
assert np.all(np.diff(q)>0)
np.testing.assert_allclose(gap(q),g,atol=1e-9)
assert POKE==(169,-15,0) and TIP==166
assert abs(opening_angle(24))<1e-9
x,y,_,_=swing(np.degrees(q[-1])) @ (166,15,0,1)
assert 5.93 < TIP-x < 5.94
""",
    )


def test_sleeve_geometry():
    """Measure the export at the seated contact points, and the separate print blank."""
    pieces = json.loads((ROOT / "sim/parts.json").read_text())
    tips = [p for p in pieces if p["name"] == "38_round_tip_TPU"]
    assert {p["body"] for p in tips} == {"hand", "hook"} and len(tips) == 2
    assert not any(p["name"] in {"grip_liner", "tap_bumper"} for p in pieces)
    blank = trimesh.load_mesh(ROOT / "print/stl/38_round_tip_TPU.stl")
    assert blank.is_volume and blank.body_count == 1
    np.testing.assert_allclose(blank.extents, [12, 13.8955, 11.51646], atol=0.01)
    assert abs(blank.bounds[0, 2]) < 1e-4
    for p in tips:
        m = trimesh.load_mesh(ROOT / p["file"]).apply_transform(p["pose"])
        assert m.is_volume and m.body_count == 1
        assert 9 < blank.volume - m.volume < 10
        sign = 1 if p["body"] == "hook" else -1
        np.testing.assert_allclose(
            [m.bounds[1, 0], min(sign * m.vertices[:, 1]), m.extents[2]], [169, 12, 12], atol=0.005
        )
        pts = m.vertices[:, :2] * [1, sign] - [166, 15]
        arc = pts[(pts[:, 0] > 0) & (pts[:, 1] < 0)]
        assert len(arc) > 12
        # The two different edge blends meet the vertical cylindrical nose.
        outside = arc[np.linalg.norm(arc, axis=1) > 2.99]
        assert len(outside) > 10
        np.testing.assert_allclose(np.linalg.norm(outside, axis=1), 3, atol=0.011)


def test_support_proofs():
    import hashlib

    reports = json.loads((ROOT / "sim/supports.json").read_text())
    assert set(reports) == {"00_tip_fit", "04_black_claw", "upgrade/04_claw_only"}
    for name, row in reports.items():
        assert (
            hashlib.sha256((ROOT / f"print/Kobra-X/{name}.3mf").read_bytes()).hexdigest()
            == row["sha256"]
        )
        expected = {"00g_tip_fit"} if name == "00_tip_fit" else {"36_cradle", "37_hook"}
        assert set(row["snaps"]) == expected
        for snap in row["snaps"].values():
            assert abs(snap["nominal_air_gap_mm"] - 0.2) < 0.01


def test_fixtures():
    report = json.loads((ROOT / "sim/checks.json").read_text())
    assert len(report["transfers"]) == 90 and all(
        r["success"] and r["desk_gap_mm"] > 0 and r["max_rigid_overlap_mm3"] <= 0.02
        for r in report["transfers"]
    )
    assert report["clearance"]["assembly_poses"] == 364
    fold = report["clearance"]["elbow"]
    assert fold["range_deg"] == [-150, -12] and fold["min_gap_mm"] > 0.60
    assert fold["samples"] >= 380
    for side in "LR":
        for part in ("09_socket", f"06_upper_{side}"):
            assert fold["pairs"][f"upper/{part} vs fore/07_forearm_{side}"]["gap_mm"] >= 1.20
    close = [r for r in report["transfers"] if r["radius_mm"] < 185]
    assert all(
        r["arm_mesh_samples"] > 0 and not r["lost_pad_ticks"] and not r["saturated_ticks"]
        for r in close
    )
    assert {(r["radius_mm"], r["lean_deg"], r["bearing_deg"], r["outward"]) for r in close} == {
        (radius, lean, bearing, outward)
        for lean, radii in ((-26, (80, 100, 130, 160)), (0, (155, 160)))
        for radius in radii
        for bearing in (-70, 0, 70)
        for outward in (True, False)
    }
    assert report["keypad"]["keys"] == 35 and report["keypad"]["min_rigid_gap_mm"] > 1
    bodies = []
    for fixture in ("deskarm", "keypad"):
        body = ET.parse(ROOT / f"sim/{fixture}.xml").find('worldbody/body[@name="base"]')
        bodies.append(ET.tostring(body))
        for name in ("left_pad", "right_pad"):
            geom = body.find(f'.//geom[@name="{name}"]')
            assert geom.get("type") == "mesh" and geom.get("mesh") == name.replace(
                "_pad", "_sleeve"
            )
        assert body.find('.//geom[@name="soft_tip"]') is None
    assert bodies[0] == bodies[1]
    motion = json.loads(
        run(
            "-m", "deskarm.reach", "--radius", "500", "--lean", "20", "--bearing", "70", "--outward"
        )
    )
    assert motion["success"] and not motion["lost_pad_ticks"]


def test_print_settings():
    projects = list((ROOT / "print/Kobra-X").rglob("*.3mf"))
    assert len(projects) == 14
    for p in projects:
        with ZipFile(p) as z:
            assert not z.testzip()
            assert not any(v.endswith(".gcode") for v in z.namelist())
            cfg = json.loads(z.read("Metadata/project_settings.config"))
            assert cfg["printer_settings_id"] == "Anycubic Kobra X 0.4 nozzle"
            mode = "TPU" if "tpu" in p.stem else "PETG" if "petg" in p.stem else "PLA"
            assert cfg["filament_type"] == [mode]
            if mode == "TPU":
                assert "TPU 95A" in cfg["filament_settings_id"][0]
            if p.stem in ("00_tip_fit", "04_black_claw", "04_claw_only"):
                assert [
                    cfg[k]
                    for k in ("enable_support", "support_on_build_plate_only", "support_style")
                ] == ["1", "1", "snug"]
            else:
                assert cfg["enable_support"] == "0"


def test_kobra_objects_match_stls():
    from cad.project_check import check_projects

    check_projects(ROOT)
