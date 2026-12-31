"""Contract tests. Set REPLAY_MANIFEST and REPLAY_FILES (colon separated) to run them on recorded trials.

    python -m pytest slim/simulation/replay_viewer -q
"""
from copy import deepcopy
import json
import os
from pathlib import Path

import numpy as np
import pytest

from slim.simulation import rig as rigs
from slim.simulation.replay_viewer import adopt as K, build as B, contract as C, glb as G, trace as T

FILES = [Path(p) for p in os.environ.get("REPLAY_FILES", "").split(":") if p]
real = pytest.mark.skipif(not (FILES and os.environ.get("REPLAY_MANIFEST")), reason="set REPLAY_MANIFEST and REPLAY_FILES")
PINS = json.loads((C.HERE / "pins.json").read_text())


@pytest.fixture(scope="module")
def hand():
    return C.Hand(rigs.load("slim"), os.environ["REPLAY_MANIFEST"])


def loaded(schemas):
    return [p for p in FILES if json.loads(p.read_text())["schema"] in schemas]


@pytest.fixture(scope="module")
def doc():
    path = next(iter(loaded([C.SCHEMA])), None)
    if not path:
        pytest.skip("no v0.2 run in REPLAY_FILES")
    return json.loads(path.read_text())


def run(path):
    sha = C.digest(path)
    side, effort, _ = K.companions(path, sha)
    return json.loads(path.read_text()), sha, side, effort


def header(**kw):
    sources = {k: C.digest(C.SIM / f) for k, f in C.SOURCES.items() if (C.SIM / f).is_file()}
    sources.setdefault("whole_pickup_py", "0" * 64)
    return dict(publishable=True, trial=dict(case="nominal"),
                provenance=dict(provisional=False, sha256=dict(sources, manifest_json="a" * 64, grasps_json="b" * 64)), **kw)


def pinned(d, sha="f" * 64):
    return dict(PINS, final=[dict(replay=sha, **{k: d["provenance"]["sha256"][k] for k in C.PIN_KEYS})])


def test_no_trial_is_final_yet():
    assert PINS["final"] == []


def test_publishable_flag_alone_is_never_enough(monkeypatch):
    monkeypatch.setattr(C, "source_drift", lambda d: [])
    d, sha = header(), "f" * 64
    assert C.status(d, sha, PINS) == (False, ["its hash is not on the list of final trials"])
    assert C.status(d, sha, pinned(d)) == (True, [])
    assert not C.status(d, "e" * 64, pinned(d))[0]


def test_a_pinned_trial_can_still_be_refused(monkeypatch):
    monkeypatch.setattr(C, "source_drift", lambda d: [])
    for spoil in (lambda d: d.update(publishable=False), lambda d: d["trial"].update(case="master58_smoke_x"),
                  lambda d: d["provenance"].update(provisional=True),
                  lambda d: d["provenance"]["sha256"].update(manifest_json=next(iter(PINS["never_final"])))):
        d = header()
        spoil(d)
        assert not C.status(d, "f" * 64, pinned(d))[0]
    d = header()
    pins = pinned(d)
    d["provenance"]["sha256"]["grasps_json"] = "c" * 64
    assert "inputs differ" in C.status(d, "f" * 64, pins)[1][0]


def test_changed_simulation_code_blocks_final():
    d = header()
    d["provenance"]["sha256"]["grasp_py"] = "0" * 64
    assert "grasp_py" in C.source_drift(d) and not C.status(d, "f" * 64, pinned(d))[0]


def test_object_distance():
    assert C.object_distance(dict(shape="sphere", size_mm=[20]), np.array([0, 0, 21.])) == pytest.approx(1)
    box = dict(shape="box", size_mm=[5, 12, 45])
    assert C.object_distance(box, np.array([6., 0, 0])) == pytest.approx(1) and C.object_distance(box, np.array([4., 0, 0])) == pytest.approx(-1)
    assert C.object_distance(dict(shape="cylinder", size_mm=[10, 30]), np.array([0, 8., 33.])) == pytest.approx(3)


def test_names_are_plain_and_wrong_parts_never_read_as_pads():
    assert B.plain("plate_index_dip_cup") == "Index fingertip pad"
    assert B.plain("plate_thumb_ip_shell") == "Thumb hood"
    assert B.plain("drive_index_dip_stator") == "Index end joint motor"
    assert B.plain("plate_ring_dip_nail") == "Ring nail"
    for role, words in B.ROLES.items():
        assert ("meant to grip" in words) == (role in C.GRIP)


def test_drawn_pieces_stay_inside_the_real_ones():
    a = np.linspace(0, 2 * np.pi, 200, endpoint=False)
    can = np.concatenate([np.c_[9 * np.cos(a), 9 * np.sin(a), np.full(200, z)] for z in (-6., 6.)])
    light = B.outline(can)
    assert len(light) < 230 and np.linalg.norm(light[..., :2], axis=-1).max() <= 9 + 1e-9
    assert np.ptp(light[..., 2]) == pytest.approx(12) and np.ptp(light[..., 0]) > 17.6


@real
@pytest.mark.parametrize("path", FILES, ids=lambda p: p.name.split(".")[0])
def test_recorded_trial_agrees_with_the_hand(hand, path):
    d = B.read(path, C.digest(path), hand)
    placed, errors = C.check(d, hand)
    if d.get("adopted_from"):
        deep = max(c["max_depth_mm"] for f in d["frames"] for c in f["contacts"])   # A contact point sits midway into the overlap.
        assert (errors["link_mm"] < .01 if d.get("exact") else errors["link_mm"] is None and errors["solver_balance"] < .001) and errors["hand_surface_mm"] < .6 * deep + .05
    else:
        assert errors["link_mm"] < .01 and errors["balance"] < .02
    slide = C.sliding(d, placed)
    assert len(slide) == len(d["frames"]) and all(set(s) == {c["part"] for c in f["contacts"]} for s, f in zip(slide, d["frames"]))
    said = B.verdict(d)
    assert said["clean"] == d["verdict"]["whole_pickup"]["whole_pickup_class"].startswith("clean_")
    assert len(said["reasons"]) >= len(d["verdict"]["whole_pickup"]["no_go_reasons"])


def spoil_link(d): d["frames"][90]["contacts"][0]["pos_local_mm"][0] += .1
def spoil_force(d): d["frames"][90]["contacts"][0]["normal_N"] += .5
def spoil_role(d): d["frames"][90]["contacts"][0]["bucket"] = "soft_elastomer_pad" if d["frames"][90]["contacts"][0]["bucket"] != "soft_elastomer_pad" else "nail"
def spoil_joint(d): d["frames"][90]["q_deg"][1] += .2
def spoil_order(d): d["frames"].pop(50)
def spoil_lift(d): d["frames"][-1]["lift_mm"] += 5
def spoil_geometry(d): d["provenance"]["geometry_id"] = "0" * 64
def spoil_export(d): d["provenance"]["manifest_sha256"] = "0" * 64
def spoil_friction(d): d["provenance"]["sha256"]["assumptions_json"] = "0" * 64
def spoil_claim(d): d["controller_or_hardware_claim"] = True
def spoil_schema(d): d["schema"] = "hand20.slim.trial_replay.v0.1"


def spoil_verdict(d):
    w = d["verdict"]["whole_pickup"]
    clean = w["whole_pickup_class"].startswith("clean_")
    w["whole_pickup_class"] = "rejected_early_snag" if clean else "clean_whole_pickup_full_soft"


@real
@pytest.mark.parametrize("spoil", [v for k, v in sorted(globals().items()) if k.startswith("spoil_")], ids=lambda f: f.__name__)
def test_tampered_trials_are_refused(hand, doc, spoil):
    d = deepcopy(doc)
    spoil(d)
    with pytest.raises(C.Refused):
        C.check(d, hand)


@real
def test_smoke_data_needs_preview_and_is_labelled(tmp_path):
    rows = [(f"Trial {i}", p) for i, p in enumerate(FILES[:4])]
    with pytest.raises(C.Refused, match="not a final trial"):
        B.build(os.environ["REPLAY_MANIFEST"], rows, tmp_path / "a.html")
    assert not (tmp_path / "a.html").exists()
    r = B.build(os.environ["REPLAY_MANIFEST"], rows, tmp_path / "b.html", preview=True)
    text = (tmp_path / "b.html").read_text()
    assert r["final"] is False and '"final":false' in text and '"final":true' not in text and r["bytes"] < 8e6 and "Not a result" in text
    assert "/Users/" not in text and "http://127" not in text


def test_push_points_into_the_object():
    box, ball = dict(shape="box", size_mm=[5, 12, 45]), dict(shape="sphere", size_mm=[20])
    n, gap = K.push(box, np.array([4.95, 1., 13.]))
    assert n.tolist() == [-1, 0, 0] and gap == pytest.approx(-.05)
    assert K.push(box, np.array([0., -12.1, 13.]))[0].tolist() == [0, 1, 0]
    n, gap = K.push(ball, np.array([0., 0., 19.9]))
    assert n.tolist() == [0, 0, -1] and gap == pytest.approx(-.1)


def test_effort_strip_keeps_every_peak():
    top = np.random.default_rng(1).random(4550)
    strip = B.effort_strip(top)
    assert len(strip) == 455 and max(strip) == pytest.approx(top.max(), abs=1e-4) and B.effort_strip(None) is None


SEARCH = loaded(K.SCHEMAS)
searched = pytest.mark.skipif(not (SEARCH and os.environ.get("REPLAY_MANIFEST")), reason="no search runs in REPLAY_FILES")
each = pytest.mark.parametrize("path", SEARCH, ids=lambda p: p.name.split(".")[0])


@searched
@each
def test_search_run_keeps_every_recorded_number(hand, path):
    doc, sha, side, effort = run(path)
    d = K.adopt(deepcopy(doc), sha, side, hand, effort)
    score = doc["verdict"]["score"]
    assert d["verdict"]["whole_pickup"] == doc["verdict"]["whole_pickup"] and d["verdict"]["historical_lift_only"]["score"] == score
    for new, old in zip(d["frames"], doc["frames"], strict=True):
        assert all(new[k] == v for k, v in old.items() if k != "contacts") and (new["peak_torque_Nm"] is None) == (effort is None)
        assert all(a[k] == v for a, b in zip(new["contacts"], old["contacts"], strict=True) for k, v in b.items())
    assert d["frames"][-1]["lift_mm"] == pytest.approx(score["end_lift_mm"], abs=2e-3)
    assert max(f["slip_mm"] for f in d["frames"]) == pytest.approx(score["max_slip_mm"], abs=2e-2)
    if effort:
        assert max(d["effort"]) == pytest.approx(score["peak_torque_Nm"], abs=2e-5)
    assert not C.status(d, sha, dict(PINS, final=[dict(replay=sha, manifest_json=hand.sha)]))[0]


def regrip(d, s):
    (d.get("trial") or d["spec"]["trial"])["grip"][0][1] = 1.


def rename_export(d, s):
    for box in (s, s.get("manifest_info", {})):
        for k in ("plate_manifest_sha256", "manifest_sha256", "plate_manifest_sha256_16"):
            if k in box:
                box[k] = "0" * len(box[k])


SPLIT = dict(
    other_export=rename_export, other_grasp=regrip,
    other_geometry=lambda d, s: s.update(geometry_id="0" * 64),
    claims_final=lambda d, s: d.update(publishable=True),
    hidden_touch=lambda d, s: d["verdict"]["whole_pickup"]["full_sequence_contacts"]["hand_self_contacts"].append({}),
    turned_wrist=lambda d, s: d["frames"][0].update(palm_quat_wxyz=[1., 0., 0., 0.]),
    turned_later=lambda d, s: d["frames"][70].update(palm_quat_wxyz=[1., 0., 0., 0.]),
    moved_contact=lambda d, s: d["frames"][90]["contacts"][0]["pos_world_mm"].__setitem__(0, 29.),
    wrong_joint=lambda d, s: d["frames"][90]["q_deg"].__setitem__(1, 40.),
    wrong_part=lambda d, s: d["frames"][90]["contacts"][0].update(part="plate_thumb_ip_shell"),
    not_on_support=lambda d, s: d["frames"][0].update(object_pos_mm=[0., 0., 12.]),
)


@searched
@each
@pytest.mark.parametrize("spoil", SPLIT.values(), ids=SPLIT)
def test_search_run_must_match_its_summary_and_hand(hand, path, spoil):
    d, sha, s, effort = run(path)
    spoil(d, s)
    with pytest.raises(C.Refused):
        C.check(K.adopt(d, sha, s, hand, effort), hand)


@searched
@each
def test_search_run_refuses_another_file_or_effort(hand, path):
    d, sha, side, effort = run(path)
    with pytest.raises(C.Refused):
        K.adopt(d, "0" * 64, side, hand, effort)
    if not effort:
        return
    late, other = deepcopy(effort), deepcopy(effort)
    if "series" in effort:
        late["series"]["t_s"].pop()
        other["provenance"]["replay_sha256"] = "0" * 64
    else:
        late["thumb_cmc_actual_deg"] = late["thumb_cmc_actual_deg"][300:] + late["thumb_cmc_actual_deg"][:300]
        other["case"] = "another"
    for bad in (late, other):
        with pytest.raises(C.Refused):
            K.adopt(d, sha, side, hand, bad)


@real
def test_a_file_cannot_call_itself_converted_or_lose_its_summary(hand, tmp_path):
    for k, path in enumerate(FILES):
        d = json.loads(path.read_text())
        p = tmp_path / f"{k}.replay.json"
        p.write_text(json.dumps(dict(d, adopted_from="x") if d["schema"] == C.SCHEMA else d))
        with pytest.raises(C.Refused):
            B.read(p, C.digest(p), hand)


GLB = os.environ.get("REPLAY_MANIFEST") and Path(os.environ["REPLAY_MANIFEST"]).with_name("assembly.glb")


@pytest.mark.skipif(not (GLB and GLB.is_file()), reason="the export has no assembly.glb")
def test_shapes_from_the_assembly_file_must_match_the_manifest(tmp_path):
    source = GLB.parent
    (tmp_path / "assembly.glb").symlink_to(GLB)
    doc = json.loads((source / "manifest.json").read_text())
    sums = (source / "SHA256SUMS").read_text()

    def attempt(change):
        d = deepcopy(doc)
        change(d["parts"][0])
        (tmp_path / "manifest.json").write_text(json.dumps(d))
        (tmp_path / "SHA256SUMS").write_text(sums.replace(C.digest(source / "manifest.json"), C.digest(tmp_path / "manifest.json")))
        with pytest.raises(C.Refused):
            G.unpack(tmp_path / "manifest.json", tmp_path / "parts")

    attempt(lambda p: p.update(triangles=p["triangles"] + 1))
    attempt(lambda p: p.update(volume_mm3=p["volume_mm3"] * 1.01))
    attempt(lambda p: p["bounds_mm"][0].__setitem__(0, p["bounds_mm"][0][0] - .01))
    attempt(lambda p: p.update(name="renamed"))
    attempt(lambda p: p.update(stl="../outside.stl"))
    (tmp_path / "manifest.json").write_text(json.dumps(doc, indent=3))
    (tmp_path / "SHA256SUMS").write_text(sums)
    with pytest.raises(C.Refused):
        G.unpack(tmp_path / "manifest.json", tmp_path / "parts")


def test_a_working_hand_needs_its_proof(tmp_path):
    (tmp_path / "manifest.json").write_text(json.dumps(dict(variant="working", parts=[])))
    with pytest.raises(ValueError):
        C.Hand(rigs.load("slim"), tmp_path / "manifest.json")


def test_the_block_row_never_hides_a_hand_contact():
    seen = dict(buckets={}, hand_fixture_contacts=[], hand_self_contacts=[{}])
    score = dict(dict.fromkeys(("end_lift_mm", "max_slip_mm", "max_rotation_deg", "peak_torque_Nm", "end_normal_N"), 0.), retained=True)
    whole = dict(full_sequence_contacts=seen, clean_whole_pickup_full_soft=True, no_go_reasons=[], prelift_kinematics=dict(prelift_max_rotation_deg=0., prelift_max_displacement_mm=0.))
    row = T.block_row(score, whole)
    assert row["self_hits"] == 1 and row["fixture_hits"] == 0 and row["safety_contact_failure"] is True
    del seen["hand_self_contacts"]
    with pytest.raises(KeyError):
        T.block_row(score, whole)


def test_only_a_real_drop_is_shown_as_one():
    row = lambda kept, high: dict(sim_retained=kept, mere_lift_40mm=high)
    rows = dict(tilted=row("False", "True"), fell=row("False", "False"))
    assert T.dropped(rows, ["tilted", "fell"]) == "fell" and T.dropped(rows, ["tilted"]) is None


def test_a_repeat_must_give_the_tool_s_own_numbers():
    T.same(dict(a=1.5, b=True), dict(a="1.5", b="True", more="x"), "x")
    for row in (dict(a="1.50001", b="True"), dict(b="True")):
        with pytest.raises(C.Refused, match="not that run"):
            T.same(dict(a=1.5, b=True), row, "x")


def test_the_tool_s_stricter_limits_reach_the_verdict():
    whole, score = dict(whole_pickup_class=C.CLEAN[0], clean_whole_pickup_full_soft=True, no_go_reasons=[]), dict(retained=True, end_lift_mm=57.)
    row = dict(sim_retained=True, end_lift_mm=57., clean_whole_pickup_full_soft=True, clean_working_416=True, within_60deg_cmc=True, curl_rule_2_2mm_ok=True,
               max_cmd_thumb_cmc_deg=58., max_actual_thumb_cmc_deg=61., cmd_min_curl_gap_mm=3., actual_min_curl_gap_mm=2., safety_contact_failure=False,
               motion_min_loom_mm=1., motion_min_loom_part="tap", wire_table_min_mm=9., wire_table_min_part="tap", wire_stand_min_mm="", wire_stand_min_part="")
    assert K.gate(row, whole, score) is whole
    for change in (dict(within_60deg_cmc=False), dict(curl_rule_2_2mm_ok=False), dict(safety_contact_failure=True), dict(motion_min_loom_mm=0.), dict(wire_table_min_mm=0.), dict(wire_stand_min_mm=-.1)):
        with pytest.raises(C.Refused, match="does not follow"):
            K.gate(dict(row, **change), whole, score)
        out = K.gate(dict(row, clean_working_416=False, **change), whole, score)
        assert out["whole_pickup_class"] not in C.CLEAN and len(out["no_go_reasons"]) == 1


traced = [p for p in loaded(K.SCHEMAS) if (p.parent / "trace_summary.json").is_file()]


@pytest.mark.skipif(not traced, reason="no trace of tools.working_grip in REPLAY_FILES")
@pytest.mark.parametrize("path", traced, ids=lambda p: p.name.split(".")[0])
def test_a_trace_is_exact_and_never_final(path, hand):
    doc, sha, side, effort = run(path)
    got = K.adopt(doc, sha, side, hand, effort)
    _, errors = C.check(got, hand)
    assert errors["link_mm"] < .01 and errors["balance"] < .02 and not C.status(got, sha, pinned(header(), sha))[0]
    assert got["verdict"]["whole_pickup"]["no_go_reasons"] or K.entry(side, sha)["row"]["clean_working_416"]
    for spoil in (lambda s: s.update(controller_or_hardware_claim=True), lambda s: s["source_sha256"].update(audit_py="0" * 64),
                  lambda s: K.entry(s, sha)["row"].update(end_lift_mm=1.), lambda s: K.entry(s, sha).update(offset_mm=[9., 0., 0.])):
        bad = deepcopy(side)
        spoil(bad)
        with pytest.raises(C.Refused):
            K.adopt(doc, sha, bad, hand, effort)
