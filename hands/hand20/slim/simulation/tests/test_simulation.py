"""Run from the HAND20 root: python -m pytest -q slim/simulation/tests

Fast by design. Only the pickup tests integrate a full trial, on proxies.
"""
from dataclasses import replace
from hashlib import sha256
import json

import mujoco as mj
import numpy as np
import pytest
import trimesh

from simulation.model import xml
from slim.simulation import grasp, inertia, model, plan, replay, rig as rigs, score, verify

NAMES = ("slim", "baseline")


@pytest.fixture(scope="module")
def hands():
    out = {}
    for name in NAMES:
        rig = rigs.load(name)
        inertials = inertia.resolve(rig)
        out[name] = rig, inertials, mj.MjModel.from_xml_string(xml(model.hand(rig, inertials)))
    return out


@pytest.fixture(scope="module")
def slim(hands):
    rig, inertials, _ = hands["slim"]
    return rig, inertials, {t.name: t for t in grasp.load(rig)}


@pytest.fixture(scope="module")
def slim_presets(hands):
    rig, inertials, _ = hands["slim"]
    return rig, inertials, {t.name: t for t in grasp.load_presets(rig)}


@pytest.mark.parametrize("name", NAMES)
def test_tree_drives_and_fk(hands, name):
    rig, _, m = hands[name]
    verify.controls(rig, m)
    d, rng = mj.MjData(m), np.random.default_rng(4)
    for q in [rig.angles(p) for p in rig.sk.POSES] + [rng.uniform(*m.jnt_range.T) for _ in range(40)]:
        assert max(verify.kinematics(rig, m, d, q)) < 1e-6


def test_rigs_differ_and_never_mix(hands, slim):
    a, b = (hands[n][0] for n in NAMES)
    assert a.sk.JOINTS == b.sk.JOINTS and a.geometry_id() != b.geometry_id()
    # The Slim model must fail against baseline frames, or the FK test proves nothing.
    m = hands["slim"][2]
    assert max(verify.kinematics(b, m, mj.MjData(m), np.zeros(20))) > 1
    with pytest.raises(ValueError, match="another geometry"):
        grasp.simulate(b, hands["baseline"][1], next(iter(slim[2].values())))


def test_archived_grasps_fail_closed_on_r120(hands):
    rig = hands["slim"][0]
    for fname in ("grasps_pre_c.json", "grasps_pads.json", "grasps_bare_retuned.json",
                  "grasps_plate.json", "grasps_pre_r120.json", "grasps_option_c.json"):
        path = rigs.HERE / fname
        assert path.is_file(), f"Missing archived dataset {fname}"
        # Verify every archived row. A mismatch on the first one alone could
        # otherwise hide a later row incorrectly relabelled for this hand.
        if fname == "grasps_pre_r120.json":
            assert sha256(path.read_bytes()).hexdigest() == (
                "bcc7d9ccbfeed9a2b972b6ec6923e1e0f2c96a78b5eff1322f18a82420cf9543"
            )
        rows = json.loads(path.read_text())["trials"]["slim"]
        assert rows
        expected_id = ("3e7b1111a0535f3cf3ea1d770d86519e9b2accd2e0aff1cbe5befc954b696e9e"
                       if fname in ("grasps_pre_r120.json", "grasps_option_c.json")
                       else "317bffc4d07710d720f77f6e46e536e359cfd0bef1cf82840a48412fc79f0c79")
        for row in rows:
            assert row["geometry_id"] == expected_id
            with pytest.raises(ValueError, match="tuned for another geometry"):
                grasp.check(rig, grasp.Trial(**row))
            # Preserve the 26-sample command audit without constructing a
            # fictitious historical hand by patching the active geometry.
            a, b = np.ravel(row["pre"]), np.ravel(row["grip"])
            for f in np.linspace(0, 1, 26):
                q = a + f * (b - a)
                rig.pose(rig.named(q))
                assert not rig.warnings(q), (fname, row["name"], f)
        with pytest.raises(ValueError, match="tuned for another geometry"):
            grasp.load(rig, path)


def test_baseline_inertia_matches_baseline_package(hands):
    from simulation import mass
    mine, theirs = hands["baseline"][1]["links"], mass.resolve()["links"]
    for link, row in theirs.items():
        for key, value in row.items():
            np.testing.assert_allclose(mine[link][key], value, atol=1e-12)


@pytest.mark.parametrize("name", NAMES)
def test_only_pivot_pairs_ignore_each_other(hands, name):
    rig, _, m = hands[name]
    blind = set()
    for i in range(m.ngeom):
        for k in range(i):
            a, b = m.geom_bodyid[i], m.geom_bodyid[k]
            if a != b and not (m.geom_contype[i] & m.geom_conaffinity[k] or m.geom_contype[k] & m.geom_conaffinity[i]):
                blind.add(frozenset((m.geom(i).name, m.geom(k).name)))
    assert blind == {frozenset((j.name + "_housing", j.name + "_pad")) for j in rig.joints}
    assert m.nexclude == 0 and m.opt.disableflags & mj.mjtDisableBit.mjDSBL_FILTERPARENT


def test_scene_has_no_hidden_help(slim):
    rig, inertials, trials = slim
    for trial in trials.values():
        m = grasp.compiled(rig, inertials, trial)
        assert m.neq == m.ntendon == m.nmocap == m.npair == m.nexclude == 0
        assert m.nu == 22 and m.njnt == 23 and not m.geom_margin.any() and not m.geom_gap.any()
        obj = m.geom("object").id
        assert m.jnt_type[m.body("object").jntadr[0]] == mj.mjtJoint.mjJNT_FREE
        np.testing.assert_allclose(m.geom_friction[obj], [rigs.CONTACT["sliding_friction"], 0, 0])
        for name in ("table", "stand")[:1 + bool(trial.stand_mm)]:
            assert m.body_weldid[m.geom_bodyid[m.geom(name).id]] == 0      # Supports cannot move.
        links = [i for i in range(m.ngeom) if m.geom_bodyid[i] and i != obj]
        assert all(m.geom_friction[i, 0] == rigs.CONTACT["sliding_friction"] for i in links)


def test_commands_obey_the_profile(slim):
    rig, _, trials = slim
    assert set(trials) == {"cylinder", "lateral", "sphere", "sphere_side"}
    # All four active commands and their interpolants must obey the live R120 profile.
    for trial in trials.values():
        a, b = np.ravel(trial.pre), np.ravel(trial.grip)
        for f in np.linspace(0, 1, 26):
            assert not rig.warnings(a + f * (b - a)), ("grasps.json", trial.name, f)


def test_r120_preset_keeps_exact_ballstop_commands(slim, slim_presets):
    from slim.simulation.search.ball_cmc60.seeds import load_r120_spec
    rig, _, trials = slim
    spec = load_r120_spec(rig)
    assert trials["sphere"] == slim_presets[2]["sphere"] == spec.trial
    assert (spec.tilt_x_deg, spec.early_power, spec.th_lead) == (18.0, 1.0, -0.18)
    assert grasp.dump(spec.trial)["grip"][4][1] == spec.trial.grip[4][1]


def test_planner_starts_preserve_object_and_geometry(slim):
    rig, _, trials = slim
    assert trials.keys() == plan.PLANS.keys()
    for name, tr in trials.items():
        assert plan.checked_start(rig, name, tr) == tr
    with pytest.raises(ValueError, match="another geometry"):
        plan.checked_start(rig, "sphere", replace(trials["sphere"], geometry_id="stale"))
    with pytest.raises(ValueError, match="different name"):
        plan.checked_start(rig, "sphere", trials["sphere_side"])
    with pytest.raises(ValueError, match="different size_mm"):
        plan.checked_start(rig, "sphere", replace(trials["sphere"], size_mm=(18,)))


def test_side_grasp_is_reproducible_from_r120_statics(slim):
    rig, inertials, trials = slim
    name = "sphere_side"
    tr, stats = plan.solve(rig, inertials, plan.blank(rig, name), plan.PLANS[name])
    assert np.isfinite(stats["contact_cost"])
    np.testing.assert_allclose(tr.grip, trials[name].grip, atol=.005)
    np.testing.assert_allclose(tr.pre, trials[name].pre, atol=.005)
    np.testing.assert_allclose(tr.center_mm, trials[name].center_mm, atol=.005)


@pytest.mark.parametrize("name", ("cylinder", "lateral", "sphere"))
def test_pickup_holds_and_controls_do_not(slim, name):
    rig, inertials, trials = slim
    rows = {}
    for case, obj, opts in score.cases(trials[name], full=False):
        if case in ("baseline", *score.CONTROLS, "release", "half_step", "slick"):
            rows[case] = score.score(rig, obj, case, grasp.simulate(rig, inertials, obj, **opts))
    assert rows["baseline"]["retained"], rows["baseline"]["failed"]
    assert rows["baseline"]["initial_self_overlap_mm"] == 0.0
    assert rows["half_step"]["retained"], rows["half_step"]["failed"]
    if name == "sphere":
        assert not rows["slick"]["retained"] and rows["slick"]["end_lift_mm"] < 15
    for case in score.CONTROLS:
        assert not rows[case]["retained"] and rows[case]["end_lift_mm"] < 5 < rows[case]["wrist_lift_mm"]
    assert rows["unpowered"]["peak_torque_Nm"] == 0
    assert not rows["release"]["retained"] and rows["release"]["end_normal_N"] < 0.02 and rows["release"]["end_lift_mm"] < 15


def test_sphere_side_adverse_rotation_not_counted_as_pass(slim):
    """The actual R120 two-finger solve spins and drops. Never count it as a pass."""
    rig, inertials, trials = slim
    rows = {}
    for case, obj, opts in score.cases(trials["sphere_side"], full=False):
        if case in ("baseline", *score.CONTROLS, "release"):
            rows[case] = score.score(rig, obj, case, grasp.simulate(rig, inertials, obj, **opts))
    assert rows["baseline"]["retained"] is False
    assert "rotation" in rows["baseline"]["failed"]
    assert rows["baseline"]["max_rotation_deg"] > 90.0
    assert "lifted" in rows["baseline"]["failed"]
    for case in score.CONTROLS:
        assert not rows[case]["retained"] and rows[case]["end_lift_mm"] < 5 < rows[case]["wrist_lift_mm"]
    assert rows["unpowered"]["peak_torque_Nm"] == 0
    assert not rows["release"]["retained"] and rows["release"]["end_normal_N"] < 0.02 and rows["release"]["end_lift_mm"] < 15


def test_contact_hygiene_flags_screws_fixtures_and_braces():
    from slim.simulation import audit
    clean = audit.contact_hygiene(
        {"parts": {"plate_index_dip_cup": {"share": 0.5}, "thumb_ip_pad": {"share": 0.5}}},
        {"brushed": {}, "touches": [(2.6, "cad_0_plate_index_dip_cup", "index_dip", 2.0, [0, 0, 0], [0, 0, -1], 0.1)]},
    )
    assert not clean["screw_head_contact"] and not clean["fixture_contact"]
    assert not clean["nail_contact"] and not clean["backing_or_hardware_contact"]
    assert clean["pad_or_link_share"] == pytest.approx(1.0)
    assert clean["normal_orientation_share"]["sole"] == pytest.approx(1.0)

    dirty = audit.contact_hygiene(
        {
            "parts": {
                "index_mcp_screw_1": {"share": 0.1},
                "plate_index_dip_nail": {"share": 0.15},
                "plate_index_mcp_back": {"share": 0.15},
                "drive_index_dip_stator": {"share": 0.1},
                "plate_index_mcp_clamp": {"share": 0.1},
                "plate_index_dip_cup": {"share": 0.4},
            }
        },
        {
            "brushed": {"cad_1_plate_index_dip_cup": 1.1},
            "touches": [
                (2.6, "cad_1", "index_dip", 1.0, [0, 0, 0], [1, 0, 0], 0.1),
                (2.6, "cad_2", "index_dip", 1.0, [0, 0, 0], [0, 0, 1], 0.1),
            ],
        },
    )
    assert dirty["screw_head_contact"] and dirty["fixture_contact"]
    assert dirty["nail_contact"] and dirty["backing_or_hardware_contact"] and dirty["flank_or_shell_contact"]
    assert dirty["pad_or_link_share"] == pytest.approx(0.4)
    assert dirty["normal_orientation_share"]["flank"] == pytest.approx(0.5)
    assert dirty["normal_orientation_share"]["dorsal"] == pytest.approx(0.5)


def test_strict_electronics_posed_world_allowed_while_cover_refused(export):
    rig, path = export(lambda d: d["parts"][-1].update(pose_mode="posed_world"))
    data = inertia.read_manifest(rig, path)
    assert not data["provisional"]
    rig2, path2 = export(lambda d: d["parts"][2].update(pose_mode="posed_world"))
    with pytest.raises(ValueError, match="deformed"):
        inertia.read_manifest(rig2, path2)


def test_shake_returns_to_plain_gravity():
    t = np.arange(4550) * .001
    a = grasp._shake(t, 2.)
    assert abs(a).max() == pytest.approx(2., abs=1e-3) and not a[:, 2].any()
    assert not a[t < grasp.HOLD].any() and not a[-500:].any()


def test_slices_cover_a_bent_part_without_bridging_it():
    ell = trimesh.boolean.union([trimesh.creation.box((4, 40, 4)), trimesh.creation.box(
        (20, 4, 4), trimesh.transformations.translation_matrix((12, 18, 0)))], engine="manifold")
    hulls = [trimesh.convex.convex_hull(p) for p in replay.slabs(ell)]
    assert all(any(h.contains([p])[0] for h in hulls) for p in ((0, -18, 0), (0, 1, 0), (20, 18, 0)))
    corner = [(12, 0, 0)]
    assert ell.convex_hull.contains(corner)[0] and not any(h.contains(corner)[0] for h in hulls)


@pytest.fixture
def export(tmp_path):
    """Smallest file set that satisfies the shared export schema on Slim frames."""
    from hashlib import sha256
    rig = rigs.load("slim")
    neutral, parts = rig.sk.frames(), []
    box = trimesh.creation.box((10, 10, 10))
    blob = box.export(file_type="stl")
    (tmp_path / "part.stl").write_bytes(blob)

    def add(name, link, group, process, material="PETG", **meta):
        parts.append(dict(name=name, link=link, body=link, group=group, process=process, material=material, meta=meta,
                          pose_mode="rigid", volume_mm3=1000., stl="part.stl", stl_sha256=sha256(blob).hexdigest(),
                          body_from_stl=np.eye(4).tolist(), world_from_stl=neutral[link].tolist()))

    for j in rig.joints:
        for role, grams in (("stator", 23.6), ("rotor", 2.4)):
            add(f"drive_{j.name}_{role}", j.child if role == "rotor" else j.parent, "drive",
                "buy" if role == "stator" else "reference", joint=j.name, role=role, mass_g=grams)
        add(j.name + "_link", j.child, "thumb" if j.digit == "thumb" else "finger", "machine", "17-4PH H900")
    add("palm_part", "palm", "palm", "print")
    add("board", "palm", "electronics", "buy", mass_g=9.)
    data = dict(schema=inertia.SCHEMA, profile="slim", units="mm", pose="neutral", variant="mechanism", diagnostic=False,
                errors=[], world_from_body={k: t.tolist() for k, t in neutral.items()},
                joint_limits_degrees={j.name: list(j.limits) for j in rig.joints}, parts=parts)

    def save(edit=lambda d: None):
        copy = json.loads(json.dumps(data))
        edit(copy)
        path = tmp_path / "manifest.json"
        path.write_text(json.dumps(copy))
        return rig, path
    return save


def test_manifest_mass(export):
    rig, path = export()
    info = inertia.resolve(rig, inertia.read_manifest(rig, path))["info"]
    assert info["total_g"] == pytest.approx(20 * 26 + 20 * 7.8 + 1.23 + 9, abs=1e-6)
    assert not info["provisional"] and not info["bounds_only"]


@pytest.mark.parametrize("edit, words", [
    (lambda d: d.pop("profile"), "baseline export"),
    (lambda d: d.update(standin=True), "Incomplete"),
    (lambda d: d.update(diagnostic=True), "Incomplete"),
    (lambda d: d.update(parts=[p for p in d["parts"] if p["group"] != "electronics"]), "Incomplete"),
    (lambda d: d["world_from_body"]["index_mcp"][0].__setitem__(3, -40.5), "frames disagree"),
    (lambda d: d["joint_limits_degrees"].update(index_spread=[-18, 18]), "limits disagree"),
    (lambda d: d["parts"][3].update(stl_sha256="0"), "checksum"),
    (lambda d: d["parts"][3].update(pose_mode="posed_world"), "deformed"),
])
def test_manifest_refusals(export, edit, words):
    rig, path = export(edit)
    with pytest.raises(ValueError, match=words):
        inertia.read_manifest(rig, path)


def test_unknown_bare_material_is_refused(export):
    rig, path = export(lambda d: d["parts"][-2].update(material="mystery"))
    with pytest.raises(ValueError, match="no density"):
        inertia.resolve(rig, inertia.read_manifest(rig, path))


def test_a_a_52081_lacing_tape_density_upper_bound_and_strict_waxed_rejection(export):
    mat = "waxed lacing tape (A-A-52081-C-3 Size 3, unconfirmed)"
    assert inertia.density({"material": mat, "process": "buy"}) == (1.38, False)

    # Misleading or unspec'd "waxed" labels must remain unknown and be strictly refused.
    for bad in ("waxed mystery cord", "waxed lacing tape", "unconfirmed waxed band"):
        _, unknown = inertia.density({"material": bad, "process": "buy"})
        assert unknown is True
        rig_bad, path_bad = export(lambda d, m=bad: d["parts"][-2].update(material=m, process="buy"))
        with pytest.raises(ValueError, match="no density"):
            inertia.resolve(rig_bad, inertia.read_manifest(rig_bad, path_bad))

    # End-to-end palm wrist_loom_band resolution on neutral manifest (posed_world, non-deformable palm electronics).
    vol_mm3 = 53.86916883614651
    rig0, path0 = export()
    base = inertia.resolve(rig0, inertia.read_manifest(rig0, path0))

    def add_band(d):
        ref = dict(d["parts"][-1])
        ref.update(
            name="wrist_loom_band",
            link="palm",
            body="palm",
            group="electronics",
            process="buy",
            material=mat,
            meta={},
            pose_mode="posed_world",
            volume_mm3=vol_mm3,
        )
        d["parts"].append(ref)

    rig1, path1 = export(add_band)
    res = inertia.resolve(rig1, inertia.read_manifest(rig1, path1))
    expected_band_g = vol_mm3 * 1e-3 * 1.38
    assert res["info"]["density_guessed_from_process"] == []
    assert res["info"]["density_g_cm3"][f"buy/{mat}"] == 1.38
    assert res["info"]["total_g"] - base["info"]["total_g"] == pytest.approx(expected_band_g, abs=1e-4)
    assert (res["links"]["palm"]["mass"] - base["links"]["palm"]["mass"]) * 1000.0 == pytest.approx(expected_band_g, abs=1e-6)


def test_missing_motor_is_refused(export):
    rig, path = export(lambda d: d["parts"].remove(next(p for p in d["parts"] if p["name"] == "drive_ring_pip_stator")))
    with pytest.raises(ValueError, match="Drive counts"):
        inertia.resolve(rig, inertia.read_manifest(rig, path))


def test_cad_contacts_reach_the_object_only(export):
    rig, path = export()
    data = inertia.read_manifest(rig, path)
    trial = replace(grasp.load(rig)[0])
    m = grasp.compiled(rig, inertia.resolve(rig, data), trial, cad=replay.contacts(rig, replay.pieces(data)))
    obj, hits = m.geom("object").id, lambda a, b: bool(
        m.geom_contype[a] & m.geom_conaffinity[b] or m.geom_contype[b] & m.geom_conaffinity[a])
    cad = [i for i in range(m.ngeom) if m.geom(i).name.startswith("cad_")]
    proxy = [i for i in range(m.ngeom) if m.geom(i).name.endswith(("_pad", "_housing"))]
    assert len(cad) == len(replay.solid_parts(data)) and all(hits(i, obj) for i in cad)
    assert not any(hits(i, obj) for i in proxy) and not hits(cad[0], cad[-1])
    # Mesh recentring inside MuJoCo must not move the part.
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    link = [i for i in cad if m.geom(i).name.endswith("palm_part")][0]
    np.testing.assert_allclose(d.geom_xpos[link], d.body("palm").xpos, atol=1e-9)


def test_measured_pose_a_hair_past_a_stop_is_screened(slim):
    rig = slim[0]
    q = np.deg2rad(np.ravel(slim[2]["lateral"].grip))[None].copy()
    q[0, rig.sk.JOINTS.index("little_dip")] = -1e-10
    assert verify.drive_screen(rig, q)
