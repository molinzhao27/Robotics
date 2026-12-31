"""R120 L8 release checks. Set HAND20_WORKING_EXPORT for the read-only neutral STL tree."""
from __future__ import annotations

import copy
import hashlib
import json
import os
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import working
from working import audit as R

P, G = R.P, R.G
EXPORT = os.environ.get("HAND20_WORKING_EXPORT")
REAL = pytest.mark.skipif(not EXPORT, reason="requires the pinned, complete 416-part neutral export")


def test_single_registered_mount_and_visual_endpoint():
    q = R.endpoints()
    assert len(q) == 13 and len(P.POSES) == 12 and list(q)[0] == "round_ok"
    assert P.CONFIG["digits"]["thumb"]["roll"] == -120
    assert P.CONFIG["digits"]["thumb"]["seat_cant_deg"] == 8
    assert q["pinch_index"] == q["pinch"] != q["round_ok"]
    assert q["round_ok"] == R.receipt(HERE/"round_ok_overlay.json", R.VISUAL)["joint_degrees"]
    for pose in q.values():
        assert len(pose) == 20 and all(np.isfinite(list(pose.values())))
        assert not P.motion_warnings(pose) and not G.plate_warnings(pose)


@pytest.mark.parametrize(("field","value"), (("roll",-119.99), ("seat_cant_deg",7.99)))
def test_other_mount_is_refused(monkeypatch, field, value):
    monkeypatch.setitem(P.CONFIG["digits"]["thumb"], field, value)
    with pytest.raises(R.Refusal):
        R.endpoints()


def test_round_ok_cannot_replace_index_pinch(monkeypatch):
    q = R.endpoints()
    monkeypatch.setitem(P.POSES, "pinch_index", q["round_ok"])
    with pytest.raises(R.Refusal):
        R.endpoints()


@pytest.mark.parametrize("edit", ("foreign", "omit", "nonfinite", "bool", "limit"))
def test_bad_angles_stay_unavailable(edit):
    q = P.pose("open")
    if edit == "foreign":
        q["unlisted_joint"] = q.pop("thumb_ip")
    if edit == "omit":
        q.pop("thumb_cmc")
    if edit == "nonfinite":
        q["index_pip"] = float("nan")
    if edit == "bool":
        q["index_pip"] = True
    if edit == "limit":
        q["index_pip"] = 900.
    with pytest.raises(ValueError):
        R.valid_q(q)


def test_unrounded_knots_and_fixed_thumb_approach():
    table = R.native_table()
    assert len(table["paths"]) == 44
    near = 0
    for row in table["paths"]:
        w = row["waypoints"]
        q = [dict(zip(P.JOINTS, k["q_deg"], strict=True)) for k in w]
        packed = R.waypoints([k["name"] for k in w], q, [k["s"] for k in w])
        assert [k["q"] for k in packed] == [k["q_deg"] for k in w]
        assert [k["s"] for k in packed] == [k["s"] for k in w]
        for tip, approach in ((0,1), (-1,-2)):
            if w[tip]["name"].startswith("contact_"):
                assert w[approach]["name"].removesuffix("+fan").endswith("_near")
                assert w[tip]["q_deg"][16:] == w[approach]["q_deg"][16:]
                near += 1
    assert near == 40


@pytest.mark.parametrize("kind", ("pose", "bank", "contacts", "knots", "rules"))
def test_changed_inputs_rejected(tmp_path, kind):
    path, sha = {
        "pose": (HERE/"round_ok_overlay.json", R.VISUAL),
        "bank": (R.shapes.SHAPES, R.WIRES["slim/wiring/shapes.npz"]),
        "contacts": (R.ROOT/"slim/reach/results/contacts.json", R.REGISTERED["slim/reach/results/contacts.json"]),
        "knots": (R.ROOT/"slim/reach/results/waypoints.json", R.TABLE),
        "rules": (Path(G.__file__), R.GUARD),
    }[kind]
    raw = R.file_bytes(path, sha)
    if kind in {"pose","knots"}:
        obj = json.loads(raw)
        if kind == "pose":
            obj["joint_degrees"]["thumb_ip"] += 1e-10
        else:
            obj["paths"][0]["waypoints"][0]["q_deg"][0] += 1e-10
        edited = json.dumps(obj).encode()
    else:
        edited = raw[:-1] + bytes([raw[-1] ^ 1])
    bad = tmp_path/path.name
    bad.write_bytes(edited)
    with pytest.raises(R.Refusal):
        R.file_bytes(bad, sha)


@pytest.mark.parametrize("bad", [b'{"a":1,"a":2}', b'{"a":1e5000}', b'{"a":NaN}'])
def test_malformed_receipt_rejected(tmp_path, bad):
    p = tmp_path/"invalid.json"
    p.write_bytes(bad)
    with pytest.raises(R.Refusal):
        R.receipt(p, hashlib.sha256(bad).hexdigest())


def test_shared_page_and_clearance_reader_unchanged():
    page = working.page({"skeleton":{}}, {})
    shared = working.V.page({}, {})
    assert "416" not in shared.split("<script>")[-1] and "working" not in working.V.COVERS
    assert "g1-midpoint-v1" in page and "g1-midpoint-v1" not in shared
    assert working.STUDY in page and working.STUDY not in shared
    assert "plateOn = () => true" in page and "plateOn = () => true" not in shared
    assert "const expectedPayloads = null" not in page and "connect-src 'none'" in page
    assert hashlib.sha256((HERE/"src/rules.js").read_bytes()).hexdigest() == (
        "8584b02e8d563ff606d6ea576551067f4bbb394a83b9b6975ed2c4c0fb450666")
    with pytest.raises(working.Rejected):
        working.swapped(page)


def test_no_inherited_pose_or_motion_claim():
    native = working.V.motion_data(P, R.ROOT)
    assert native["summary"]["staged_pass"] is None
    assert all("guard" not in p for p in native["paths"])
    assert "round_ok" not in P.POSES
    notes = working.notes(dict(paths=[]), dict(manifest="0"*64, wires=R.STAMP))
    assert notes["start_poses"] == ["round_ok", "open", "neutral"]
    assert {"wire","path","tips","round","bearing","heat","sample","curl"} <= {r["id"] for r in notes["risks"]}
    assert "Cable fit" in notes["disclaimer"] and "No powered certification" in notes["disclaimer"]
    assert not any(w in json.dumps(notes) for w in ("Plate", "Seam", "Pearl"))
    assert set(notes["poses"]) == set(R.endpoints())


def test_warm_white_has_exactly_forty_structures_and_five_contacts():
    from tools.white_finish import role_map
    assert working.V._white_structure_names() == role_map.STRUCTURAL_WARM_WHITE
    assert len(role_map.STRUCTURAL_WARM_WHITE) == 40 and len(role_map.EXISTING_FINGERTIP_WHITE) == 5
    assert len(role_map.ALL_WARM_WHITE) == 45
    html = working.page({"skeleton":{}}, {})
    assert "WHITE_STRUCTURE_COLOR = '#E6E5E0'" in html and "finish: 'white'" in html


@pytest.mark.parametrize("variant", ["mechanism", "mechanical", "working", None])
def test_partial_foreign_or_unregistered_exports_never_emit_html(tmp_path, variant):
    (tmp_path/"manifest.json").write_text(json.dumps(dict(variant=variant,parts=[])))
    page = tmp_path/"refuse.html"
    with pytest.raises(working.Rejected):
        working.build(tmp_path, page)
    assert not page.exists()


@pytest.fixture(scope="module")
def active():
    return R.load_scene(Path(EXPORT))


@REAL
def test_verified_paths_and_reverse_attachments(active):
    from tools.working_hand import motion_reader as W
    q, motion, source = R.approved(active)
    listed = W.allowlist()
    got = {p["guard"]["native_id"] for p in motion["paths"] if "native_id" in p["guard"]}
    assert got == {k for k,v in listed["moves"].items() if v["verdict"]=="clear"}
    assert set(q) == set(R.endpoints()) and len(active["parts"]) == 416
    assert len(got) == 44 and len(motion["paths"]) == 56 and motion["summary"]["direct_fail"] == 10
    assert {p["start"] for p in motion["paths"] if p["end"] == "round_ok"} == set(R.DISPLAY_STARTS)
    assert not any(k["name"] == "near_ok" for p in motion["paths"] for k in p["waypoints"])
    assert all(source[n] is False for n in ("motor_approval", "load_qualified", "physical_release", "strict_pad_qualified"))
    assert {p["id"] for p in motion["paths"] if "native_id" not in p["guard"]} == R.DISPLAY_IDS
    program = R.receipt(R.CHECKS/"program256.json", R.PROGRAM)
    for path in motion["paths"]:
        w, g = path["waypoints"], path["guard"]
        recorded = program["routes"][path["id"]]
        assert [v["s"] for v in w] == recorded["progress"]
        assert [v["q"] for v in w] == [[a[j] for j in P.JOINTS] for a in recorded["waypoints_deg"]]
        assert g["legs"] == [e["evidence"] for e in recorded["legs"]]
        assert g["program_sha256"] == R.PROGRAM
        assert g["scene_sha256"] == source["scene"] and g["method_sha256"] == source["method"]
        assert g["exact_sha256"] == G._sha(w) and g["parts"] == 416
        if "native_id" in g:
            a,b = [n.removesuffix("+fan") for n in g["native_id"].split(">")]
            reverse = W.staged_move(b,a,fan=path["fan"])
            assert reverse["reversed"] and [k["q_deg"] for k in reverse["waypoints"]] == [k["q"] for k in reversed(w)]
        if path["end"] == "round_ok":
            assert [k["name"] for k in w] == [path["start"], "ready_ok", "round_ok"]
            assert w[1]["q"][16:] == w[2]["q"][16:] and w[1]["q"][:16] == [.9*v for v in w[2]["q"][:16]]
            assert g["receipt_sha256"] == R.DISPLAY and len(w)==3 and 0 < w[1]["s"] < 1
            assert w[-1]["q"] == [q["round_ok"][name] for name in P.JOINTS]
            assert g["pad_permission"] == [None, "index"]


@REAL
@pytest.mark.parametrize("part", ["tap_thumb_cmc", "tap_thumb_mcp", "loom_thumb_mcp", "thumb_ip_pad",
                                  "plate_index_dip_cup", "palm_guard_4_screw"])
def test_guard_rejects_foreign_parts(active, part):
    altered = copy.deepcopy(active)
    row = next(p for p in altered["parts"] if p["name"]==part)
    row["stl_sha256"] = "0"*64
    with pytest.raises(R.Refusal):
        R.identity(altered, R.release())


@REAL
@pytest.mark.parametrize("change", ("flip", "clearance", "hinge", "pin", "visual", "display", "stale", "method"))
def test_guard_rejects_incomplete_evidence(active, change, tmp_path, monkeypatch):
    from tools.working_hand import motion_reader as W
    pins = R.release()
    source = R.identity(active, pins)
    if change in {"visual", "pin", "display"}:
        key = {"visual":"viewer_routes", "pin":"viewer_hinges", "display":"display"}[change]
        pins[key] = "0"*64
        with pytest.raises(R.Refusal):
            R.program_paths(R.endpoints(), source, pins, [])
    elif change == "stale":
        file = tmp_path/"allowlist.json"
        file.write_bytes(W.ALLOWLIST.read_bytes()+b"\n")
        monkeypatch.setattr(W,"ALLOWLIST",file)
        with pytest.raises(R.Refusal):
            R.identity(active, pins)
    elif change == "method":
        monkeypatch.setitem(G.NEED, "rigid", .41)
        with pytest.raises(R.Refusal):
            R.identity(active, pins)
    else:
        listed = W.allowlist()
        if change == "hinge":
            listed["hinges"]["thumb_cmc"]["state"] = "blocked"
            with pytest.raises(R.Refusal):
                R.valid_hinges(listed, source)
        else:
            entry = next(v for v in listed["moves"].values() if v["verdict"]=="clear")
            if change == "flip":
                entry["waypoints_sha256"] = "0"*64
            else:
                entry["smallest_sampled_gap"]["rigid"]["gap_mm"] = .3
            with pytest.raises(R.Refusal):
                R.native_paths(R.native_table(), listed, source)

@pytest.fixture(scope="module")
def neutral_geometry():
    return R.read_export(Path(EXPORT), R.PRODUCTION)


@REAL
def test_real_parent_hash_and_independent_pair_schedule(neutral_geometry):
    R.pinned_inventory(Path(EXPORT), neutral_geometry)
    rows = neutral_geometry["parts"]
    assert len(rows) == 416 and sum(p["solids"] for p in rows) == 631
    scene = [[p["name"], p["link"], p["stl_sha256"], np.round(p["world_from_stl"],9).tolist()]
             for p in rows]+[R.WIRES["slim/wiring/shapes.npz"]]
    assert G._sha([R.SKELETON,scene]) == R.SCENE
    schedule = R.pair_index(rows)
    assert schedule["counts"] == dict(parts=416,bodies=112,looms=25,flexible=15,multi=5010,hinges=20,
                                      hinge_pairs=820,factory_exemptions=50)
    assert schedule["terminal_exemptions"] == {"tap_thumb_cmc":["loom_thumb_cmc","loom_thumb_mcp"],
                                               "tap_thumb_mcp":["loom_thumb_ip","loom_thumb_mcp"]}
    assert len(schedule["pair_sets"]["single"]) == 20


@REAL
@pytest.mark.parametrize("part", ["tap_thumb_cmc", "tap_thumb_mcp"])
def test_no_extra_terminal_exclusions(neutral_geometry, part):
    edited = copy.deepcopy(neutral_geometry["parts"])
    tap = next(p for p in edited if p["name"]==part)
    tap["meta"]["role"] = "unregistered"
    with pytest.raises(R.Refusal):
        R.pair_index(edited)


@REAL
@pytest.mark.parametrize("item", ["manifest","parent_receipt"])
def test_unregistered_parent_sha_is_refused(item):
    with pytest.raises(R.Refusal):
        R.read_export(Path(EXPORT), R.PRODUCTION | {item:"0"*64})


@REAL
def test_real_binary_read_requires_verified_bytes(neutral_geometry, tmp_path):
    p = next(p for p in neutral_geometry["parts"] if p["name"]=="tap_thumb_mcp")
    changed = tmp_path/p["file"].name
    raw = p["file"].read_bytes()
    changed.write_bytes(raw[:-1]+bytes([raw[-1]^1]))
    with pytest.raises(R.Refusal):
        working.exact.read_rigid(dict(p,file=changed))


@REAL
def test_distinct_production_taps_are_not_coalesced(neutral_geometry):
    lib = working.exact.Library()
    for name in ("tap_thumb_cmc","tap_thumb_mcp"):
        p = next(p for p in neutral_geometry["parts"] if p["name"]==name)
        soup = working.exact.read_rigid(p)
        original = np.asarray(p["body_from_stl"])
        index, matrix = lib.add(soup,original)
        assert lib.add(soup.copy(),original)[0] == index and np.array_equal(matrix,original)
        alternate = soup.copy()
        alternate[0,0,0] += .0001
        assert lib.add(alternate,original)[0] != index
    assert len(lib.soups)==4


def test_registered_tip_surfaces_are_distinct_from_visual_endpoint():
    q=R.endpoints()
    assert list(q)[0] == "round_ok"
    assert q["round_ok"] != q["pinch_index"]
    assert R.PADS["thumb_ip_pad"] == R.THUMB_PARTS["thumb_ip_pad"]
    assert len(R.PADS)==5 and len(R.WIRES)==3
    assert set(R.PRODUCTION)=={"manifest","parent_receipt"}

@REAL
def test_rejects_unverified_display_and_fold_segments():
    from tools.working_hand import motion_reader as W
    program = R.receipt(R.CHECKS/"program256.json", R.PROGRAM)
    native = R.native_paths(R.native_table(), W.allowlist(),
                            dict(method=R.METHOD, scene=R.SCENE, wires=R.STAMP, allowlist_sha256=R.NATIVE))
    manifests = R.receipt(R.CHECKS/"release.json", R.PROGRAM_RELEASE)
    evidence = R._signed_edges(program, manifests, {})
    for key,field,value in (
            ("open>round_ok","nodes",["open","near_ok","round_ok"]),
            ("neutral>fist","nodes",["neutral","fist"]),
            ("open>round_ok","legs",program["routes"]["neutral>round_ok"]["legs"]),
            ("neutral>fist","progress",[0.,1.]),
            ("open>pinch_index","progress",[0.,.3,.8,1.])):
        changed = copy.deepcopy(program)
        changed["routes"][key][field] = value
        with pytest.raises(R.Refusal):
            R._attach(changed, evidence, native)
    for negative in ("near_ok>round_ok", "neutral>fist", "open>fist"):
        assert negative not in evidence


@REAL
@pytest.mark.parametrize("change", ("timing", "permission", "changed_thumb", "contact", "wire", "foreign_guard"))
def test_rejects_unverified_round_ok_evidence(change):
    program = R.receipt(R.CHECKS/"program256.json", R.PROGRAM)
    manifest = R.receipt(R.CHECKS/"release.json", R.PROGRAM_RELEASE)
    display = R.receipt(R.CHECKS/"active.display.json", R.DISPLAY)
    row = display["checks"]["ready_ok>round_ok"]
    if change == "timing":
        row["signed"]["-1"]["q"][1][0] += .01
    elif change == "permission":
        row["pad"] = None
    elif change == "changed_thumb":
        row["q0"]["thumb_ip"] += .01
    elif change == "contact":
        row["synchronized"]["legs"][0]["tight"]["pads"]["gap_mm"] = 0.
    elif change == "wire":
        row["signed"]["1"]["mixed_wire_pairs"] -= 1
    else:
        display["method"] = "0"*64
    with pytest.raises(R.Refusal):
        R._signed_edges(program,manifest,{"display":display})
