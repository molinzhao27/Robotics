"""Full-rate R120 protocol and release motion, with no external fixtures."""
from dataclasses import replace

import numpy as np
import pytest

from slim.simulation import grasp, inertia, rig as rigs
from slim.simulation.search.ball_oblique.search import simulate_oblique_ball
from .r120 import _coverage, run
from .seeds import load_r120_spec


def test_r120_complete_proxy_screen_and_real_controls():
    result = run(rigs.load())
    assert result["publishable"] is False and result["provisional"] is True
    assert result["wire_clearance_evaluated"] is False
    assert result["simulation_screen_passed"], result["gates"]
    rows = result["cases"]
    assert set(rows) == {"nominal", "held_open", "unpowered", "release", "slick_mu0.08",
                         "half_step", "release_half_step", "release_parked"}
    for name, row in rows.items():
        assert row["steps"] == (9100 if name.endswith("half_step") else 4550)
        assert row["dt_s"] == (0.0005 if name.endswith("half_step") else 0.001)
        assert row["sim_retained"] is (name in ("nominal", "half_step"))
        # Rounded proxies cannot certify contact with a real elastomer cup.
        assert row["clean_whole_pickup_full_soft"] is False
        if name != "unpowered":
            assert row["max_actual_thumb_cmc_deg"] <= 60
    assert rows["unpowered"]["peak_torque_Nm"] == 0
    assert rows["unpowered"]["max_actual_thumb_cmc_deg"] > 60
    assert rows["unpowered"]["fixture_hits"] > 0
    for name in ("release", "release_half_step"):
        release = rows[name]["release"]
        assert release["post_open_wrist_travel_mm"] == pytest.approx(45, abs=.05)
        assert release["post_open_peak_N"] == 0
        assert release["lift_before_opening_mm"] >= 50
        assert sum(release["end_support_by_part_N"].values()) == pytest.approx(.032 * 9.81, abs=.001)
        assert release["first_post_open_contact_s"] is None
        assert rows[name]["end_lift_mm"] < 15
    # The yoke jam is a CAD-only negative. The proxy must report its actual result.
    assert result["gates"]["parked_release_ok"] is True


def test_incomplete_or_stale_working_export_is_refused():
    rig = rigs.load()
    with pytest.raises(ValueError, match="both manifest"):
        run(rig, data={})
    with pytest.raises(ValueError, match="matching"):
        run(rig, data={"variant": "working", "pose": "neutral", "skeleton_sha256": "0" * 64}, pieces=[])


def test_unexpected_reference_collision_is_rejected_even_if_all_solids_are_present():
    # The count of reference rows alone cannot prove their meshes were excluded.
    solids = [dict(name=f"body_{i}", process="print", group="finger") for i in range(361)]
    refs = ["tap_thumb_cmc", "tap_thumb_mcp", "loom_thumb_mcp"] + [f"wire_{i}" for i in range(52)]
    data = dict(parts=solids + [dict(name=n, process="reference", group="electronics",
                                     stl_sha256="0" * 64) for n in refs])
    pieces = [(p["name"], "body", False, ()) for p in solids]
    assert _coverage(data, pieces)["reference_collision_meshes"] == []
    with pytest.raises(ValueError, match="reference collision"):
        _coverage(data, [*pieces, ("tap_thumb_mcp", "thumb_cmc", False, ())])
    with pytest.raises(ValueError, match="361 working solids"):
        _coverage(data, pieces[:-1])


def test_withdrawal_changes_only_the_post_open_wrist_target():
    rig = rigs.load()
    spec = load_r120_spec(rig)
    inert = inertia.resolve(rig)
    kw = dict(cad=None, solids=None, release=True)
    parked, withdrawn = {}, {}
    for enabled, stream in ((False, parked), (True, withdrawn)):
        simulate_oblique_ball(rig, inert, None, spec, kinematics_out=stream,
                              withdraw_after_release=enabled, **kw)
    pre = parked["t"] <= grasp.RELEASE_END
    np.testing.assert_array_equal(parked["targets"], withdrawn["targets"])
    for key in ("stage_xyz", "q", "center", "wrist"):
        np.testing.assert_array_equal(parked[key][pre], withdrawn[key][pre])
    delta = withdrawn["stage_xyz"] - parked["stage_xyz"]
    np.testing.assert_allclose(delta[-1], [grasp.APPROACH, 0, 0], atol=1e-14)
    assert np.all(np.diff(delta[:, 0]) >= 0)
    with pytest.raises(ValueError, match="requires a release"):
        simulate_oblique_ball(rig, inert, None, spec, cad=None, solids=None, withdraw_after_release=True)
    stale = replace(spec, trial=replace(spec.trial, geometry_id="stale"))
    with pytest.raises(ValueError, match="another geometry"):
        simulate_oblique_ball(rig, inert, None, stale, cad=None, solids=None)
