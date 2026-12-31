"""Tests of records.py on the real recordings. Set REPLAY_MANIFEST and REPLAY_EVIDENCE, the folder that evidence.json describes.

    REPLAY_MANIFEST=<working/manifest.json> REPLAY_EVIDENCE=<folder> python -m pytest slim/simulation/replay_viewer/test_records.py -q
"""
from copy import deepcopy
import json
import os
from pathlib import Path

import pytest

from slim.simulation import rig as rigs
from slim.simulation.replay_viewer import build as B, contract as C, records as R

ROOT = os.environ.get("REPLAY_EVIDENCE")
real = pytest.mark.skipif(not (ROOT and os.environ.get("REPLAY_MANIFEST")), reason="set REPLAY_MANIFEST and REPLAY_EVIDENCE")
RUNS = [k for k in R.NAMED if k.endswith(".replay.json") and not k.startswith(R.TWINS)]
BALL, DROP = "oblique236/ball232_h32_22_o6_recovered.replay.json", "oblique236/ball232_h32_30_o6_drop.replay.json"
SIDE = "snapshots/side-wires233/out/m4_worst_fixture_h24_o0_0.replay.json"
every = pytest.mark.parametrize("name", RUNS, ids=lambda n: Path(n).name.split(".")[0])


@pytest.fixture(scope="module")
def hand():
    return C.Hand(rigs.load("slim"), os.environ["REPLAY_MANIFEST"])


@pytest.fixture(scope="module")
def ev():
    return R.Evidence(ROOT)


class Changed:
    """The same evidence with one parsed file altered, as if its hash had been signed off by mistake."""

    def __init__(self, ev, name, change):
        self.ev, self.name, self.change = ev, name, change

    def _give(self, name, x):
        if name == self.name:
            x = deepcopy(x)
            self.change(x)
        return x

    def json(self, name):
        return self._give(name, self.ev.json(name))

    def rows(self, name, who=None):
        return self._give(name, self.ev.rows(name, who))


def opened(name):
    return json.loads((Path(ROOT) / name).read_text())


def test_evidence_names_are_portable():
    assert len(R.NAMED) == 23 and all(len(v) == 64 and not k.startswith(("/", "~", "..")) for k, v in R.NAMED.items())


@real
@every
def test_a_recording_is_shown_with_its_own_numbers(hand, ev, name):
    raw, d = opened(name), B.read(Path(ROOT) / name, R.NAMED[name], hand, ev)
    _, errors = C.check(d, hand)
    assert errors["hand_surface_mm"] < .3 and errors["object_surface_mm"] < .3
    assert d["verdict"]["historical_lift_only"]["score"] == raw["verdict"]["score"]
    assert B.verdict(d)["clean"] == (name != DROP) and not C.status(d, R.NAMED[name], dict(final=[], never_final={}))[0]
    for new, old in zip(d["frames"], raw["frames"], strict=True):
        assert all(new[k] == v for k, v in old.items() if k != "contacts")
        for a, b in zip(new["contacts"], old["contacts"], strict=True):
            assert all(a[k] == v for k, v in b.items())
            assert (a["friction_world_N"] is None) == ("friction_world_N" not in b) and (a["max_depth_mm"] is None) == ("max_depth_mm" not in b)
    assert (d["frames"][0]["support_N"] is None) == ("support_N" not in raw["frames"][0]) and d["simulation_config"]["mu"] == .25


@real
def test_the_counts(ev):
    t = R.tables(ev)
    assert t[R.NEWER]["rows"] == [["Fresh set, ±2.2 mm each way", "30 of 32", "28 of 32"], ["Older set, ±2.2 mm each way", "32 of 32", "30 of 32"], ["Within ±1.2 mm each way", "24 of 24", "not run"]]
    assert t[R.SIDEBALL]["rows"] == [["Fresh set, ±2.2 mm each way", "20 of 32", "30 of 32"], ["Within ±1.2 mm each way", "24 of 24", "24 of 24"]]
    assert "In 3 of this grip's 12 failures the hand hit the stand" in t[R.SIDEBALL]["note"]
    d = dict(t[R.FIRST])
    assert d["rows"][0][1:] == ["28 of 32", "30 of 32"] and d["short"]["count"] == "28 of 32"


@real
@pytest.mark.parametrize("name,change", [
    (R.FRESH, lambda r: r["h32_30_o6"].update(clean_working_416="True")), (R.FRESH, lambda r: r["h32_00_o0"].update(up="2.3")),
    (R.FRESH_FIRST, lambda r: r.pop("h32_05_o5")), (R.SIDE_SAME, lambda r: r["h24_o0_+++_0"].update(end_lift_mm="57.9")),
    (R.SIDE_FAR, lambda r: r["h32_00_o0"].update(effective_mu="0.35")), (R.SIDE_FAR, lambda r: r["h32_00_o0"].update(along="0.1"))])
def test_tables_that_disagree_are_refused(ev, name, change):
    with pytest.raises(C.Refused):
        R.tables(Changed(ev, name, change))


SPOIL = {
    "ball_other_lift": (BALL, lambda d: d["verdict"]["score"].update(end_lift_mm=56.)),
    "ball_other_case": (BALL, lambda d: d["verdict"]["score"].update(case="h32_28_o4")),
    "ball_other_offset": (BALL, lambda d: d["oblique_ball_handoff"]["fixture"]["offset_mm"].update(up=0.)),
    "ball_other_hand": (BALL, lambda d: d["oblique_ball_handoff"]["provenance"].update(working_manifest_sha256="0" * 64)),
    "ball_other_wires": (BALL, lambda d: d["oblique_ball_handoff"]["provenance"].update(wire_stamp="0" * 16)),
    "ball_other_grasp": (BALL, lambda d: d["trial"]["grip"][0].__setitem__(1, 1.)),
    "ball_claims_hardware": (BALL, lambda d: d["oblique_ball_handoff"]["disclaimer"].update(no_bench_or_hardware_claim=False)),
    "ball_moved_contact": (BALL, lambda d: d["frames"][90]["contacts"][0]["pos_world_mm"].__setitem__(0, 29.)),
    "ball_wrong_part": (BALL, lambda d: d["frames"][90]["contacts"][0].update(part="drive_thumb_ip_stator")),
    "ball_wrong_joint": (BALL, lambda d: d["frames"][90]["q_deg"].__setitem__(1, 40.)),
    "drop_called_clean": (DROP, lambda d: d["verdict"]["whole_pickup"].update(whole_pickup_class=C.CLEAN[0], no_go_reasons=[])),
    "drop_reasons_removed": (DROP, lambda d: d["verdict"]["whole_pickup"].update(no_go_reasons=[])),
    "side_other_start": (SIDE, lambda d: d["trial"]["center_mm"].__setitem__(0, -21.)),
    "side_other_hand": (SIDE, lambda d: d["provenance"].update(working_manifest_sha256="0" * 64)),
    "side_other_torque": (SIDE, lambda d: d["verdict"]["score"].update(peak_torque_Nm=.12)),
    "side_hidden_stand_hit": (SIDE, lambda d: d["frames"][50].update(hand_fixture_contacts=[{}])),
    "side_push_turned": (SIDE, lambda d: d["frames"][90]["contacts"][0].update(normal_world=[0., 0., 1.])),
    "side_push_too_strong": (SIDE, lambda d: d["frames"][90]["contacts"][0].update(normal_N=5.)),
    "side_push_gone": (SIDE, lambda d: [c.update(normal_N=.01) for c in d["frames"][90]["contacts"]]),
    "side_contact_moved": (SIDE, lambda d: d["frames"][90]["contacts"][0]["pos_local_mm"].__setitem__(0, 9.)),
    "side_lift_changed": (SIDE, lambda d: d["frames"][-1]["object_pos_mm"].__setitem__(2, 150.)),
}


@real
@pytest.mark.parametrize("name,spoil", SPOIL.values(), ids=SPOIL)
def test_a_changed_recording_is_refused(hand, ev, name, spoil):
    d = opened(name)
    spoil(d)
    with pytest.raises(C.Refused):
        C.check(R.read(d, R.NAMED[name], hand, ev), hand)


@real
def test_no_evidence_no_name_or_another_file_is_refused(hand, ev, tmp_path):
    for name in (BALL, SIDE):
        d = opened(name)
        for sha, beside in ((R.NAMED[name], None), ("0" * 64, ev), (R.NAMED[DROP], ev), (R.NAMED[SIDE if name == BALL else BALL], ev)):
            with pytest.raises(C.Refused):
                R.read(deepcopy(d), sha, hand, beside)
        p = tmp_path / "x.replay.json"
        p.write_text(json.dumps(dict(d, missing=["friction"])))
        with pytest.raises(C.Refused, match="already converted"):
            B.read(p, R.NAMED[name], hand, ev)
    (tmp_path / "oblique236").mkdir()
    (tmp_path / R.OBLIQUE).write_text("{}")
    with pytest.raises(C.Refused, match="not the file named"):
        R.Evidence(tmp_path).json(R.OBLIQUE)


@real
def test_the_wire_check_must_be_of_the_same_motion(hand, ev):
    d = opened(BALL)
    assert R.read(deepcopy(d), R.NAMED[BALL], hand, ev)["wire_check"]["object"] == pytest.approx(6.3111)
    kept = R.TWINS + "oblique_h32_22_o6.replay.json"
    for change in (lambda x: x["frames"][70]["q_deg"].__setitem__(3, 0.), lambda x: x["frames"][138]["object_pos_mm"].__setitem__(2, 0.), lambda x: x["frames"].pop(), lambda x: x.update(tilt_x_deg=0.)):
        with pytest.raises(C.Refused, match="the wire check used another"):
            R.read(deepcopy(d), R.NAMED[BALL], hand, Changed(ev, kept, change))


@real
def test_wire_reports_only_match_their_own_run(hand, ev):
    report = dict(ev.json(R.WIRED))
    r = report["runs"]["nominal"]
    report["runs"] = dict(a=dict(r, replay_sha256="a" * 64))
    assert R.wires(report, "a" * 64, hand)["object"] == pytest.approx(10.2491) and R.wires(report, "b" * 64, hand) is None
    for bad in (dict(report, manifest_sha256="0" * 64), dict(report, runs=dict(a=dict(r, replay_sha256="a" * 64, between_frames=dict(r["between_frames"], clear=100))))):
        with pytest.raises(C.Refused):
            R.wires(bad, "a" * 64, hand)
