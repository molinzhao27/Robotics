"""Run from hands/hand20: python -m pytest -q verification/interface

J1506_STEP=/path/to/vendor.step adds a comparison with a locally held vendor file.
Tests against handcad run only where that package is present.
"""

import csv
import json
import os
import subprocess
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest
import trimesh
from OCP.gp import gp_Trsf

ROOT = Path(__file__).resolve().parents[2]
KIT = ROOT / "qualification"
sys.path[:0] = [str(KIT), str(ROOT)]

import centring  # noqa: E402
import gauges  # noqa: E402
import oem  # noqa: E402

from verification.interface import measure  # noqa: E402

DATA = json.loads((KIT / "gauges/manifest.json").read_text())
ROWS = {r["name"]: r for r in DATA["parts"]}


def run(script, *args):
    return subprocess.run(
        [sys.executable, str(KIT / script), *map(str, args)], capture_output=True, text=True, timeout=120
    )


def loaded(name):
    return measure.place(KIT / "gauges" / ROWS[name]["stl"], ROWS[name]["stl_to_drive"])


def drive_step(name):
    """STEP in the drive frame, using only the recorded rigid transform."""
    m = np.array(ROWS[name]["stl_to_drive"])
    assert np.isclose(np.linalg.det(m[:3, :3]), 1), "mirrored part"
    shape = cq.importers.importStep(str(KIT / "gauges" / ROWS[name]["step"])).val()
    assert shape.isValid() and len(shape.Solids()) == 1
    return rigid(shape, m[:3])


def rigid(shape, rows):
    # Not transformGeometry, which rebuilds analytic faces as splines.
    t = gp_Trsf()
    t.SetValues(*(float(v) for row in rows for v in row))
    return shape.moved(cq.Location(t))


def tessellate(shape):
    points, faces = shape.tessellate(0.005, 0.1)
    return trimesh.Trimesh([p.toTuple() for p in points], faces, process=True)


def rod(x0, x1, d, y=0.0, z=0.0):
    return cq.Solid.makeCylinder(d / 2, x1 - x0, (x0, y, z), (1, 0, 0))


def volume(a, b):
    return a.intersect(b).Volume()


OUT = measure.stations(10.2, measure.DRAWING["output_from_plus_z_deg"])
EARS = measure.stations(19.2, measure.DRAWING["ear_from_plus_z_deg"])


# Gauges match the drawing


def test_second_transcription_agrees():
    f, d = oem.OEM["features"], measure.DRAWING
    for name, key in [("barrel_diameter", "barrel"), ("ear_pcd", "ear_circle"), ("output_pcd", "output_circle"),
                      ("length", "overall"), ("projection", "projection"), ("output_diameter", "output_face"),
                      ("output_thread_depth", "max_thread_depth")]:
        assert f[name]["nominal"] == d[key], name
    assert np.isclose(f["ear_near"]["nominal"], d["shoulder_to_ear"] + d["projection"])
    assert np.isclose(f["ear_far"]["nominal"] - f["ear_near"]["nominal"], d["ear_thickness"])


def test_g1_master():
    assert measure.form_errors(loaded("g1_master"), 1.25, 1.60) == []


def test_g1_print_halves_assemble():
    front, rear = loaded("g1_front"), loaded("g1_rear")
    whole = trimesh.boolean.union([front, rear], engine="manifold")
    errors = measure.form_errors(whole, 1.40, 1.80)
    assert errors == []
    a, b = drive_step("g1_front"), drive_step("g1_rear")
    assert volume(a, b) < 1e-4 and a.distance(b) < 1e-4
    c = drive_step("g1_reserve")
    assert np.isclose(c.BoundingBox().xmax, -9.55) and np.isclose(c.BoundingBox().xmin, -12.7)


@pytest.mark.parametrize("name", ROWS)
def test_step_and_stl_agree(name):
    row = ROWS[name]
    a, b = drive_step(name), loaded(name)
    assert np.isclose(a.Volume(), b.volume, rtol=0.003)
    q = a.BoundingBox()
    assert np.allclose([[q.xmin, q.ymin, q.zmin], [q.xmax, q.ymax, q.zmax]], b.bounds, atol=0.02)
    path = KIT / "gauges" / row["step"]
    header = path.read_text()[:600]
    assert "/Users" not in header and "/home" not in header
    if row["printable"]:
        # One 0.42 line must survive in each critical wall.
        assert row["process"] == "print" and row["material"] == "PETG"


def test_one_line_left_outside_printed_ear_holes():
    cut = measure.section(loaded("g1_front"), 1.5)
    for y, z in EARS:
        u = np.array([y, z]) / np.hypot(y, z)
        ray = measure.LineString([u * (9.6 + 0.70), u * 11])
        assert cut.intersection(ray).length > 0.42


# Wrong gauges fail


MUTANTS = {
    "barrel 15": {"barrel": 15.0},
    "ears 2 mm rearward": {"ear_shift": -2.0},
    "ear circle 18.6": {"ear_pcd": 18.6},
    "ears clocked 5 deg": {"ear_angles": [50, 140, 230, 320]},
    "square ears": {"ear_square": True},
    "output mirrored": {"output_angles": [330, 210, 150, 90, 30]},
    "sixth output hole": {"output_angles": [30, 90, 150, 210, 270, 330]},
    "output circle 10.0": {"output_pcd": 10.0},
    "holes 2.6 deep": {"depth": 2.6},
    "no projection": {"projection": False},
}


@pytest.mark.parametrize("change", MUTANTS.values(), ids=MUTANTS)
def test_wrong_form_is_rejected(change):
    shape = gauges.form(gauges.HOLES["master"], gauges.FORM | change)
    assert measure.form_errors(tessellate(shape), 1.25, 1.60)


def test_original_square_dummy_is_not_an_oem_gauge():
    path = KIT / "exports"
    # Its bed Z is drive X. Front rests on the ear face, rear is 10.3 long.
    up = np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
    front, rear = up.copy(), up.copy()
    front[0, 3], rear[0, 3] = 0.75, 0.75 - 10.3
    whole = trimesh.boolean.union(
        [measure.place(path / "02_front.stl", front), measure.place(path / "03_rear.stl", rear)], engine="manifold"
    )
    errors = " ".join(measure.form_errors(whole, 1.25, 1.60))
    for text in ("outline differs", "ears at", "no hole at", "output face"):
        assert text in errors


# Profile and log


def write_profile(tmp_path, **change):
    data = json.loads((KIT / "profile.json").read_text()) | change
    path = tmp_path / "p.json"
    path.write_text(json.dumps(data))
    return path


@pytest.mark.parametrize(
    "change, feature",
    [
        ({"diameter_mm": 15, "stator_witness_pcd_mm": None}, "barrel_diameter"),
        ({"ear_band_from_output_mm": [5.3, 6.8]}, "ear_near"),
        ({"ear_band_from_output_mm": [7.3, 9.3]}, "ear_far"),
        ({"stator_witness_pcd_mm": 19.6}, "ear_pcd"),
        ({"ear_box_mm": [17, 16]}, "ear_span"),
        ({"length_mm": 17.7}, "length"),
    ],
)
def test_wrong_profile_stops_before_export(tmp_path, change, feature):
    out = tmp_path / "kit"
    result = run("build.py", "--profile", write_profile(tmp_path, **change), "--out", out)
    assert result.returncode == 2 and feature in result.stderr and not out.exists()


def test_audited_wrong_module_needs_a_reason(tmp_path):
    """The audit case, Ø15 with ears 2 mm off, once reported a verified kit."""
    path = write_profile(tmp_path, diameter_mm=15, ear_band_from_output_mm=[5.3, 6.8])
    assert run("build.py", "--profile", path, "--out", tmp_path / "a").returncode == 2
    result = run("build.py", "--profile", path, "--out", tmp_path / "b", "--non-oem", "other motor")
    assert result.returncode == 0 and "NOT J1506" in result.stdout and "verified in" not in result.stdout
    saved = json.loads((tmp_path / "b/compatibility.json").read_text())
    assert saved["profile_vs_drawing"] == "mismatch" and saved["non_oem_reason"] == "other motor"
    assert "NOT J1506" in run("checks.py", tmp_path / "b").stdout


def test_original_exports_stay_valid():
    result = run("checks.py", KIT / "exports")
    assert result.returncode == 0 and "Self-consistency only" in result.stdout, result.stderr
    assert "hardware fit unverified" in result.stdout


def fill(tmp_path, readings, bound="0.002", *, sample_ids=None):
    with open(KIT / "measurements.csv", newline="") as f:
        rows = list(csv.DictReader(f))
    for r in rows:
        if r["part_or_interface"] == "sample" and r["quantity"] in readings:
            r["sample_id"] = (sample_ids or {}).get(r["quantity"], "A")
            r["reading_1"], r["absolute_bound"] = str(readings[r["quantity"]]), bound
    path = tmp_path / "log.csv"
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, rows[0])
        writer.writeheader()
        writer.writerows(rows)
    return path


GOOD = {f["log"]: f["nominal"] for f in oem.OEM["features"].values()} | {
    "front section": 4.965, "shoulder to rear seam": 14.8,
    "barrel OD": 15.995, "output face OD": 13.3975, "output projection": 0.09, "output thread depth": 2.0}


def test_measurement_log(tmp_path):
    assert run("oem.py", "--log", KIT / "measurements.csv").returncode == 2  # blank is never a pass
    for depth in ("", 2.0, 2.4):
        result = run("oem.py", "--log", fill(tmp_path, GOOD | {"output thread depth": depth}))
        assert result.returncode == 2 and "Other listed dimensions pass" in result.stdout
        assert "Q9 HOLD" in result.stdout
    for bound in ("", "0.05"):
        result = run("oem.py", "--log", fill(tmp_path, GOOD, bound))
        assert result.returncode == 2 and "INCOMPLETE" in result.stdout
    for wrong in ({"barrel OD": 15.0}, {"near ear station": 5.3},
                  {"front section": 5.01}, {"shoulder to rear seam": 15.0}):
        assert run("oem.py", "--log", fill(tmp_path, GOOD | wrong)).returncode == 1


@pytest.mark.parametrize("sample_id", ["B", "  "])
def test_measurement_log_requires_one_identified_sample(tmp_path, sample_id):
    path = fill(tmp_path, GOOD, sample_ids={"front section": sample_id, "shoulder to rear seam": sample_id})
    result = run("oem.py", "--log", path)
    assert result.returncode == 2 and "sample_id" in result.stderr
    assert not result.stdout


# Tool access and centring


@pytest.mark.parametrize("name, bores", [("g2_master", gauges.CUP), ("g2_trial", gauges.TRIAL)])
def test_g2(name, bores):
    assert measure.cup_errors(loaded(name), bores["barrel_bore"], bores["land_bore"], bores["slot"]) == []
    cup, form = drive_step(name), drive_step("g1_master")
    ring = rod(9.55, 11.05, 13.2)
    arm = rod(11.05, 12.65, 13.2).fuse(cq.Solid.makeBox(1.6, 25, 11, (11.05, 0, -5.5)))
    for x in (0, 1, 3, 6, 10, 15):
        for part in (form, ring, arm):
            assert volume(cup.translate((x, 0, 0)), part) < 1e-5, x
    # Pushed home it must stop on the fixed rim, before any turning surface.
    assert volume(cup.translate((-0.02, 0, 0)), form) > 0.1
    assert cup.distance(rod(9.45, 9.55, 13.4)) > 0.3
    # Ø3 straight driver path, 40 long from the arm face, at all five screws.
    for y, z in OUT:
        assert volume(cup, rod(12.55, 52.65, 3.0, y, z)) < 1e-6


def test_wrong_cup_is_rejected():
    shape = gauges.cup(gauges.CUP | {"land_bore": 13.6})
    assert measure.cup_errors(tessellate(shape), 16.05, 13.25, 11.6)


def test_g1_probe_access():
    form = drive_step("g1_front")
    for y, z in OUT:  # M1.6 major envelope to the depth stop, then metal
        assert volume(form, rod(7.36, 9.6, 1.6, y, z)) < 1e-6
        assert volume(form, rod(7.2, 7.34, 1.6, y, z)) > 0.2
    for y, z in EARS:  # Ø1.2 pin right through, from the rear
        assert volume(form, rod(0.7, 2.3, 1.2, y, z)) < 1e-6
    assert volume(form, rod(7.36, 9.6, 1.6, 0, 5.1)) > 4  # blank station stays solid


def test_centring_claims():
    p95, worst = centring.simulate()
    assert 0.30 < p95 < 0.33 and 0.38 < worst < 0.43
    good = centring.cup_worst(16.06, 15.99, 13.26, 13.17, 0.015)
    raw = centring.cup_worst(16.20, 15.99, 13.40, 13.18, 0.015)
    assert good <= centring.GAIN < raw
    assert centring.simulate(rotor=good)[0] < p95  # helps one side only
    assert centring.simulate(good, 0.05)[0] < 0.15
    assert run("centring.py", "--cup", "16.2", "--land", "13.4").returncode == 1


# Optional evidence held outside this directory


@pytest.mark.skipif("J1506_STEP" not in os.environ, reason="no local vendor STEP")
def test_against_vendor_step():
    to_drive = [[0, 0, -1, 8.95], [-1, 0, 0, 0], [0, 1, 0, 0]]
    v = [rigid(s, to_drive) for s in cq.importers.importStep(os.environ["J1506_STEP"]).solids().vals()]
    form = drive_step("g1_master")
    band = rod(0.75, 2.25, 24).cut(rod(0.7, 2.3, 16.001))
    mine, theirs = form.intersect(band), v[1].intersect(band)
    assert mine.cut(theirs).Volume() + theirs.cut(mine).Volume() < 0.02
    for y, z in OUT:
        assert volume(v[3], rod(7.2, 9.6, 1.58, y, z)) < 1e-6  # holes pass right through the flange
    # Coincident cylinders upset OCCT cuts, so compare meshes, barrel allowance 0.002.
    hull = [tessellate(s) for s in (rod(-9.55, 9.45, 16.004), v[1], rod(9.45, 9.56, 13.404))]
    outside = trimesh.boolean.difference([tessellate(form), *hull], engine="manifold")
    assert abs(outside.volume) < 0.05
    cup = drive_step("g2_master")
    assert all(volume(cup, s) < 1e-6 for s in v)


@pytest.mark.skipif(not (ROOT / "handcad/mounts.py").exists(), reason="handcad not in this checkout")
def test_against_hand_cad():
    from handcad import mounts, transmission

    form, cup = drive_step("g1_master"), drive_step("g2_master")
    seat, ring, arm = mounts.seat(), transmission.adapter(), mounts.arm(18.25, 10.0)
    for part in (seat, ring, arm):
        assert volume(form, part) < 1e-5
        assert all(volume(cup.translate((x, 0, 0)), part) < 1e-5 for x in (0, 2, 5, 10, 15))
    for theirs, mine in ((mounts.EAR_YZ, EARS), (transmission.HOLES, OUT)):
        gaps = np.linalg.norm(np.array(theirs)[:, None] - mine, axis=2)
        assert len(theirs) == len(mine) and gaps.min(axis=1).max() < 1e-4
    for y, z in EARS:  # rear Ø3 path to each seat screw
        assert volume(form.fuse(seat), rod(-42, -1.75, 3.0, y, z)) < 1e-6
    for y, z in OUT:
        assert volume(cup.fuse(arm), rod(12.65, 52.65, 3.0, y, z)) < 1e-6
