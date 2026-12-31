"""Reproducible CAD, support-free, caliper, and hard+wire containment tests for dressing_form."""
from __future__ import annotations

import hashlib
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

import numpy as np
import shapely
import trimesh

from qualification.dressing_form import sections  # noqa: E402
from qualification.dressing_form.build import SPEC, Y_GLOVE_APEX, build_all  # noqa: E402
from qualification.dressing_form.verify import check_containment, verify_all  # noqa: E402

ABS_USER_PATH_RE = re.compile(r"/(Users|home)/[A-Za-z0-9_.-]+")


def test_spec_invariants_and_portability() -> None:
    assert SPEC["kit_id"] == "hand20_slim_c_middle_dressing_form_221"
    assert SPEC["digit"] == "middle"
    assert SPEC["nozzle_mm"] == 0.40
    assert SPEC["supports"] == "none"
    assert SPEC["hard_wire_envelope_mm"]["x_neg_with_wire"] <= -10.80
    assert SPEC["hard_wire_envelope_mm"]["radial_clearance"] >= 0.15
    for path in HERE.glob("*"):
        if path.is_file() and path.suffix in (".py", ".md", ".json"):
            assert not ABS_USER_PATH_RE.search(path.read_text(encoding="utf-8")), f"Absolute user path in {path}"


def test_sections_match_the_current_hand() -> None:
    """The stored outline must belong to the contact points of today's hand and cover its motors, bones and wires."""
    d = sections.load()
    assert d["contacts_sha256"] == hashlib.sha256(sections.CONTACTS.read_bytes()).hexdigest(), "run sections.py again"
    ys = [r[0] for r in d["sections"]]
    assert ys == sorted(set(ys)) and ys[0] == 0.0
    assert 0.5 <= Y_GLOVE_APEX - ys[-1] <= 1.0      # one wall below the glove tip
    p = np.vstack([sections.hard_points(), sections.wire_points()])
    p = p[(p[:, 1] >= 0.0) & (p[:, 1] <= ys[-1])]
    assert len(p) > 1000
    for y in np.arange(1.0, ys[-1], 4.0):
        near = p[np.abs(p[:, 1] - y) < 0.25][:, [0, 2]]
        if len(near):
            ring = shapely.Polygon(sections.outline(y))
            assert shapely.contains_xy(ring, near).all(), f"hard part or wire outside the outline at Y {y}"


def test_chunked_containment_matches_unchunked() -> None:
    """Chunked containment must match unchunked exactly on a real watertight mesh."""
    mesh = trimesh.creation.icosphere(subdivisions=2, radius=10.0)
    rng = np.random.default_rng(2026)
    pts = rng.uniform(-13.0, 13.0, size=(240, 3))
    ref = check_containment(mesh, pts, chunk_size=len(pts))
    assert ref["n_points"] == 240
    assert 0 < ref["n_outside"] < 240
    for cs in (17, 64, 128):
        got = check_containment(mesh, pts, chunk_size=cs)
        assert got == ref, f"chunk_size={cs} diverged: {got} != {ref}"


def test_build_and_independent_verify(tmp_path: Path) -> None:
    manifest = build_all(tmp_path)
    part = manifest["part"]
    assert part["watertight"] is True
    assert (tmp_path / part["step"]).is_file()
    assert (tmp_path / part["stl"]).is_file()
    assert (tmp_path / "manifest.json").is_file()

    report = verify_all(tmp_path, run_negative_control=True)
    failed = {k: v for k, v in report["checks"].items() if not v["passed"]}
    assert report["all_passed"], f"Verification failed: {failed}"
    assert report["checks"]["hard_plus_wire_containment"]["n_outside"] == 0
    assert report["checks"]["negative_control_no_wire_fails"]["rejected_as_expected"] is True
    assert report["checks"]["negative_control_no_wire_fails"]["max_outside_mm"] >= 1.0
