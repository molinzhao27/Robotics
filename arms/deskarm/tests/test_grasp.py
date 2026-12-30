"""Free-cube transfers and the published Talon payload grid."""

import hashlib
import json
from itertools import product

import mujoco as mj
import numpy as np
import pytest

from deskarm.geometry import ROOT
from deskarm.payload import BEARING, FRICTION, LOADS, RADII, report
from deskarm.plant import Plant
from deskarm.reach import exercise
from deskarm.settings import CAP, XML


@pytest.fixture(scope="module")
def plant():
    return Plant(audit=True)


@pytest.mark.parametrize(
    "radius,bearing,lean,mass,friction,outward",
    [(400, -60, 0, 25, 0.65, False), (500, 60, 20, 7, 1.15, True)],
)
def test_free_transfer(plant, radius, bearing, lean, mass, friction, outward):
    assert plant.m.joint("block_joint").type[0] == mj.mjtJoint.mjJNT_FREE
    assert plant.m.neq == 0
    result = exercise(plant, radius, bearing, lean, mass=mass, outward=outward, friction=friction)
    assert result["success"] and result["held"], result
    assert not result["incidents"] and not result["saturated_ticks"]
    assert result["lost_pad_ticks"] == 0 and result["min_carry_mm"] > 50
    assert result["min_margin_deg"] > 0
    assert np.all(plant.peak < CAP)
    assert plant.m.body("block").mass[0] == pytest.approx(mass / 1000)
    for pad in ("left_pad", "right_pad"):
        assert plant.m.geom(pad).friction[0] == pytest.approx(friction)
    angle = np.radians(bearing)
    goal = [radius * np.cos(angle), radius * np.sin(angle)] if outward else [300, 0]
    np.testing.assert_allclose(plant.block[:2], goal, atol=3)
    assert plant.block[2] == pytest.approx(12, abs=1)
    assert plant.width > 30 and not plant.contacts()


def test_overload_loses_contact(plant):
    result = exercise(plant, 500, BEARING, 20, mass=200, friction=0.65)
    assert not result["success"] and not result["held"], result
    assert result["lost_pad_ticks"] > 0
    assert result["saturated_ticks"]["shoulder"] > 0
    assert np.all(plant.peak <= CAP + 1e-6)


@pytest.mark.parametrize("invalid", [0, -1, np.nan, np.inf])
def test_invalid_payload(plant, invalid):
    with pytest.raises(ValueError):
        exercise(plant, mass=invalid)
    with pytest.raises(ValueError):
        exercise(plant, friction=invalid)


def test_payload_grid_matches_model():
    data = json.loads((ROOT / "sim/payload.json").read_text())
    assert data["xml_sha256"] == hashlib.sha256(XML.read_bytes()).hexdigest()
    np.testing.assert_allclose(data["torque_limits_nm"], CAP)
    trials = data["trials"]
    expected = set(product(RADII, FRICTION, LOADS, (False, True)))
    assert len(trials) == len(expected)
    assert all(row["bearing_deg"] == BEARING for row in trials)
    assert {
        ((r["radius_mm"], r["lean_deg"]), r["pad_friction"], r["object_g"], r["outward"])
        for r in trials
    } == expected
    assert report(trials) == data["summary"]


def test_payload_requires_both_directions_at_each_mass():
    # Force a single failed return trip between two successful loads.
    trials = []
    for (r, lean), mu, g, outward in product(RADII, FRICTION, LOADS, (False, True)):
        trials.append(
            dict(
                radius_mm=r,
                lean_deg=lean,
                pad_friction=mu,
                object_g=g,
                outward=outward,
                success=(r, mu, g, outward) != (400, 0.65, 10, False),
            )
        )
    for row in report(trials):
        failed = [10] if (row["radius_mm"], row["pad_friction"]) == (400, 0.65) else []
        assert row["one_or_more_failed_g"] == failed
        assert row["both_passed_g"] == [g for g in LOADS if g not in failed]
