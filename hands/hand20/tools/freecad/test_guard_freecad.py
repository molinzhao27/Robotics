"""Targeted fail-closed motion_guard authority tests for tools/freecad/hand20_freecad.py.

Decoupled from static Plate part counts (e.g. 446) and static named refusals so
tests stay valid across pre-repin stale waypoints, repinned 44/44 clear lists,
and forthcoming Plate part-count changes.
"""
from __future__ import annotations

import copy
import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import hand20_freecad as HF


def _hand20_root() -> Path:
    candidate = HERE.parents[1]
    if (candidate / "slim" / "architecture" / "motion_allowlist.json").exists():
        return candidate
    from slim.architecture import motion_guard as MG

    return Path(MG.__file__).resolve().parents[2]


@pytest.fixture
def install(monkeypatch, tmp_path):
    """Makes motion_guard read a made-up audit of this checkout. Its verdicts are NOT results.

    Fills in, in place, every hash that binds the two documents to this checkout.
    """
    guard, why = HF.load_motion_guard()
    assert guard, why
    from slim import reach
    from slim.architecture import motion_sources

    table = reach.load_table(verify_endpoints=False)
    monkeypatch.setattr(guard, "INVENTORY", tmp_path / "pin.json")
    monkeypatch.setattr(guard, "ALLOWLIST", tmp_path / "allow.json")
    monkeypatch.setattr(reach.paths, "load_table", lambda *a, **k: table)

    def put(al, inv, **sources):
        inv.update(skeleton_sha256=guard.profile_sha(), sources_sha256=motion_sources.table() | sources)
        al.update(skeleton_sha256=guard.profile_sha(), inventory_sha256=guard._sha(inv),
                  method_sha256=guard._method_sha(al["scene_sha256"], inv))
        guard.INVENTORY.write_text(json.dumps(inv))
        guard.ALLOWLIST.write_text(json.dumps(al))
        return guard

    return put


def _load_fixtures():
    root = _hand20_root()
    arch = root / "slim" / "architecture"
    wpt = json.loads((root / "slim" / "reach" / "results" / "waypoints.json").read_text())
    al = json.loads((arch / "motion_allowlist.json").read_text())
    inv = json.loads((arch / "motion_inventory.json").read_text())
    return root, wpt, al, inv


def _manifest_from_inventory(inv: dict) -> tuple[dict, list[dict]]:
    rows = [
        {
            "name": name,
            "link": vals[0],
            "group": vals[1],
            "pose_mode": vals[2],
            "meta": {"role": vals[3]} if vals[3] is not None else {},
            "stl_sha256": vals[4],
        }
        for name, vals in inv["parts"].items()
    ]
    base = {"skeleton_sha256": inv["skeleton_sha256"], "parts": rows}
    return base, rows


def _synthesize_repinned_all_clear(wpt: dict, al: dict, inv: dict, extra_parts: int = 0):
    """Build a synthetic 100%-clear repinned allowlist+inventory with arbitrary part count."""
    new_inv = copy.deepcopy(inv)
    for i in range(extra_parts):
        new_inv["parts"][f"plate_synthetic_part_{i}"] = [
            "palm", "mechanical", "rigid", None, f"{i:064x}"
        ]
    new_al = copy.deepcopy(al)
    new_al["parts"] = len(new_inv["parts"])
    new_al["inventory_sha256"] = HF._canonical_sha256(new_inv)
    for row in wpt["paths"]:
        rid = row["id"]
        wsha = HF._waypoint_sha256(row)
        new_al["moves"][rid] = {
            "verdict": "clear",
            "cause": None,
            "reasons": [],
            "waypoints_sha256": wsha,
            "meets": [None, None],
            "samples": 120,
            "smallest_sampled_gap": {
                "rigid": {"gap_mm": 0.85, "pair": ["synthetic_a", "synthetic_b"], "t": 0.5, "leg": 1}
            },
        }
    return new_al, new_inv


def test_live_snapshot_fails_closed_on_stale_waypoints_and_matches_current_pins():
    """Works both pre-repin (stale revised fist paths) and post-repin (all matched)."""
    _, wpt, al, inv = _load_fixtures()
    base, rows = _manifest_from_inventory(inv)
    meta, evaluated = HF.evaluate_staged_paths(base, rows, wpt, allowlist_cfg=al, inventory_cfg=inv)
    guard, why = HF.load_motion_guard()
    assert guard, why
    try:
        guard.allowlist()
    except guard.SceneError as exc:  # no audit for this CAD yet: the old one shows nothing, neither clear nor blocked
        assert meta["authority_status"] == "STALE_OR_UNCHECKED" and str(exc) in meta["authority_detail"]
        assert {r["status"] for r in evaluated} == {"STALE_OR_UNCHECKED"} and len(evaluated) == len(wpt["paths"])
        assert not any(r["rigid_gap_mm"] for r in evaluated)
        return
    assert meta["authority_status"] == "EXACT_INVENTORY_MATCH"
    assert len(evaluated) == len(wpt["paths"])

    by_id = {r["id"]: r for r in evaluated}
    exp_clear = exp_blocked = exp_stale = 0
    for row in wpt["paths"]:
        rid = row["id"]
        al_row = al["moves"].get(rid)
        wsha = HF._waypoint_sha256(row)
        got = by_id[rid]
        if al_row is None or al_row.get("waypoints_sha256") != wsha:
            exp_stale += 1
            assert got["status"] == "STALE_OR_UNCHECKED"
            assert "waypoints_sha256 mismatch" in got["detail"] or "not present" in got["detail"]
        elif al_row.get("verdict") == "clear":
            exp_clear += 1
            assert got["status"] == "SAMPLE_CHECKED_CLEAR"
        else:
            exp_blocked += 1
            assert got["status"].startswith("BLOCKED_")
            assert got["status"] != "SAMPLE_CHECKED_CLEAR"
    assert meta["counts"]["clear"] == exp_clear
    assert meta["counts"]["blocked_below_target"] + meta["counts"]["blocked_other"] == exp_blocked
    assert meta["counts"]["stale_or_unchecked"] == exp_stale


def test_synthetic_44_of_44_all_clear_with_changed_plate_part_count(install):
    """Forthcoming Opus Plate quantity change (+7 parts) and 44/44 repin passes cleanly."""
    _, wpt, al, inv = _load_fixtures()
    al44, inv_new = _synthesize_repinned_all_clear(wpt, al, inv, extra_parts=7)
    install(al44, inv_new)
    base, rows = _manifest_from_inventory(inv_new)
    meta, evaluated = HF.evaluate_staged_paths(base, rows, wpt, allowlist_cfg=al44, inventory_cfg=inv_new)
    assert meta["authority_status"] == "EXACT_INVENTORY_MATCH"
    assert meta["counts"] == {
        "clear": len(wpt["paths"]),
        "blocked_below_target": 0,
        "blocked_other": 0,
        "stale_or_unchecked": 0,
    }
    assert all(r["status"] == "SAMPLE_CHECKED_CLEAR" for r in evaluated)


def test_synthetic_42_of_44_with_two_below_target_refusals(install):
    _, wpt, al, inv = _load_fixtures()
    al42, inv42 = _synthesize_repinned_all_clear(wpt, al, inv)
    target_ids = [wpt["paths"][0]["id"], wpt["paths"][-1]["id"]]
    for tid in target_ids:
        al42["moves"][tid]["verdict"] = "blocked"
        al42["moves"][tid]["cause"] = "below_target"
        al42["moves"][tid]["reasons"] = ["synthetic leg: rigid gap 0.3400 mm < 0.40 mm target"]
        al42["moves"][tid]["smallest_sampled_gap"]["rigid"]["gap_mm"] = 0.34
    install(al42, inv42)
    base, rows = _manifest_from_inventory(inv42)
    meta, evaluated = HF.evaluate_staged_paths(base, rows, wpt, allowlist_cfg=al42, inventory_cfg=inv42)
    assert meta["counts"]["clear"] == len(wpt["paths"]) - 2
    assert meta["counts"]["blocked_below_target"] == 2
    assert meta["counts"]["stale_or_unchecked"] == 0
    by_id = {r["id"]: r for r in evaluated}
    for tid in target_ids:
        assert by_id[tid]["status"] == "BLOCKED_BELOW_0.40MM_TARGET"


def test_synthetic_single_refusal_never_plays_when_everything_else_is_clear(install):
    """Explicit negative control: a single blocked route is refused even when all 43 others are clear."""
    _, wpt, al, inv = _load_fixtures()
    for cause, want_prefix in (("below_target", "BLOCKED_BELOW_"), ("contact", "BLOCKED_CONTACT")):
        al_one, inv_one = _synthesize_repinned_all_clear(wpt, al, inv)
        victim = wpt["paths"][5]["id"]
        al_one["moves"][victim]["verdict"] = "blocked"
        al_one["moves"][victim]["cause"] = cause
        al_one["moves"][victim]["reasons"] = [f"synthetic refusal ({cause})"]
        install(al_one, inv_one)
        base, rows = _manifest_from_inventory(inv_one)
        meta, evaluated = HF.evaluate_staged_paths(base, rows, wpt, allowlist_cfg=al_one, inventory_cfg=inv_one)
        by_id = {r["id"]: r for r in evaluated}
        assert by_id[victim]["status"].startswith(want_prefix)
        assert by_id[victim]["status"] != "SAMPLE_CHECKED_CLEAR"
        assert meta["counts"]["clear"] == len(wpt["paths"]) - 1
        assert sum(r["status"] == "SAMPLE_CHECKED_CLEAR" for r in evaluated) == len(wpt["paths"]) - 1


def test_bare_mechanism_export_fails_closed_without_inhibiting_controls(install):
    """Genuine bare mechanism (no cover group parts) must never display SAMPLE_CHECKED_CLEAR."""
    _, wpt, al, inv = _load_fixtures()
    al44, inv44 = _synthesize_repinned_all_clear(wpt, al, inv)
    # Add one synthetic refusal to prove blocked routes still surface on bare exports
    victim = wpt["paths"][0]["id"]
    al44["moves"][victim]["verdict"] = "blocked"
    al44["moves"][victim]["cause"] = "below_target"
    al44["moves"][victim]["reasons"] = ["synthetic bare check below target"]
    install(al44, inv44)

    base, rows = _manifest_from_inventory(inv44)
    bare_rows = [r for r in rows if r["group"] != "mechanical"]
    assert 0 < len(bare_rows) < len(rows)
    meta, evaluated = HF.evaluate_staged_paths(base, bare_rows, wpt, allowlist_cfg=al44, inventory_cfg=inv44)
    assert meta["authority_status"] == "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
    assert meta["counts"]["clear"] == 0
    assert meta["counts"]["blocked_below_target"] == 1
    assert meta["counts"]["stale_or_unchecked"] == len(wpt["paths"]) - 1
    by_id = {r["id"]: r for r in evaluated}
    assert "BLOCKED_BELOW_" in by_id[victim]["status"]
    assert by_id[wpt["paths"][1]["id"]]["status"] == "STALE_OR_UNCHECKED"


def test_missing_expired_or_tampered_authority_fails_closed(install):
    _, wpt, al, inv = _load_fixtures()
    al44, inv44 = _synthesize_repinned_all_clear(wpt, al, inv)
    install(al44, inv44)
    base, rows = _manifest_from_inventory(inv44)
    n = len(wpt["paths"])

    # 1) Missing allowlist/inventory
    m0, _ = HF.evaluate_staged_paths(base, rows, wpt)
    assert m0["counts"]["stale_or_unchecked"] == n and m0["counts"]["clear"] == 0

    # 2) Stale skeleton_sha256
    m1, _ = HF.evaluate_staged_paths({**base, "skeleton_sha256": "0" * 64}, rows, wpt, allowlist_cfg=al44, inventory_cfg=inv44)
    assert m1["counts"]["stale_or_unchecked"] == n and m1["counts"]["clear"] == 0

    # 3) Tampered inventory STL hash
    bad_inv = copy.deepcopy(inv44)
    first_part = next(iter(bad_inv["parts"]))
    bad_inv["parts"][first_part][4] = "f" * 64
    m2, _ = HF.evaluate_staged_paths(base, rows, wpt, allowlist_cfg=al44, inventory_cfg=bad_inv)
    assert m2["counts"]["stale_or_unchecked"] == n and m2["counts"]["clear"] == 0

    # 4) Allowlist part-count mismatch
    bad_al = copy.deepcopy(al44)
    bad_al["parts"] = len(inv44["parts"]) + 1
    m3, _ = HF.evaluate_staged_paths(base, rows, wpt, allowlist_cfg=bad_al, inventory_cfg=inv44)
    assert m3["counts"]["stale_or_unchecked"] == n and m3["counts"]["clear"] == 0

    # 5) Single route 0.01 deg waypoint mutation -> only that route fails closed
    bad_wpt = copy.deepcopy(wpt)
    bad_wpt["paths"][0]["waypoints"][0]["q_deg"][0] += 0.01
    m4, e4 = HF.evaluate_staged_paths(base, rows, bad_wpt, allowlist_cfg=al44, inventory_cfg=inv44)
    assert m4["counts"]["clear"] == n - 1
    assert m4["counts"]["stale_or_unchecked"] == 1
    assert e4[0]["status"] == "STALE_OR_UNCHECKED"
    assert "waypoints_sha256 mismatch" in e4[0]["detail"]


def _made_up_clear(install, **sources):
    _, wpt, al, inv = _load_fixtures()
    al44, inv44 = _synthesize_repinned_all_clear(wpt, al, inv)
    guard = install(al44, inv44, **sources)
    base, rows = _manifest_from_inventory(inv44)

    def run(paths=wpt, allow=al44, pin=inv44):
        meta, evaluated = HF.evaluate_staged_paths(base, rows, paths, allowlist_cfg=allow, inventory_cfg=pin)
        return meta, [r["status"] for r in evaluated], evaluated

    return guard, wpt, al44, inv44, run


@pytest.mark.parametrize("name", ["slim/mechanical_digits.py", "slim/wiring/shapes.npz", "slim/architecture/profile.json"])
def test_changed_cad_wires_or_poses_show_nothing_as_clear(install, name):
    """The bypass this closes: both files fit each other and the export, but not this CAD."""
    *_, run = _made_up_clear(install, **{name: "0"})
    meta, statuses, _ = run()
    assert set(statuses) == {"STALE_OR_UNCHECKED"} and meta["counts"]["clear"] == 0
    assert "motion_guard refuses the stored audit" in meta["authority_detail"] and name in meta["authority_detail"]


def test_audit_without_sources_or_with_another_method_is_refused(install):
    guard, _, al, inv, run = _made_up_clear(install)
    assert set(run()[1]) == {"SAMPLE_CHECKED_CLEAR"}
    al["method_sha256"] = "0" * 64
    guard.ALLOWLIST.write_text(json.dumps(al))
    assert set(run()[1]) == {"STALE_OR_UNCHECKED"}
    del inv["sources_sha256"]
    al["inventory_sha256"] = guard._sha(inv)
    guard.INVENTORY.write_text(json.dumps(inv))
    guard.ALLOWLIST.write_text(json.dumps(al))
    meta, statuses, _ = run()
    assert set(statuses) == {"STALE_OR_UNCHECKED"} and "does not say which source files" in meta["authority_detail"]


def test_supplied_files_must_be_the_ones_the_guard_reads(install):
    _, wpt, al, _, run = _made_up_clear(install)
    other = copy.deepcopy(al)
    other["moves"][wpt["paths"][0]["id"]]["reasons"] = ["edited copy"]
    meta, statuses, _ = run(allow=other)
    assert set(statuses) == {"STALE_OR_UNCHECKED"} and "not the files motion_guard reads" in meta["authority_detail"]


def test_each_clear_route_needs_the_guards_own_answer(install, monkeypatch):
    """A route the guard refuses, or answers with other waypoints, is not shown as clear."""
    guard, wpt, _, _, run = _made_up_clear(install)
    first, second = wpt["paths"][0]["id"], wpt["paths"][1]["id"]
    real = guard.staged_move

    def answer(start, end, **kw):
        if f"{start}>{end}" == first:
            raise KeyError("refused in this test")
        row = real(start, end, **kw)
        return dict(row, waypoints=row["waypoints"][::-1]) if row["id"] == second else row

    monkeypatch.setattr(guard, "staged_move", answer)
    meta, statuses, rows = run()
    assert statuses[:2] == ["STALE_OR_UNCHECKED"] * 2 and set(statuses[2:]) == {"SAMPLE_CHECKED_CLEAR"}
    assert "refused in this test" in rows[0]["detail"] and "another route" in rows[1]["detail"]
    assert meta["counts"]["clear"] == len(statuses) - 2 and meta["counts"]["stale_or_unchecked"] == 2


def test_guard_that_cannot_be_loaded_blocks_every_route(install, monkeypatch):
    *_, run = _made_up_clear(install)
    monkeypatch.setitem(sys.modules, "slim.architecture.motion_guard", None)
    meta, statuses, _ = run()
    assert meta["authority_status"] == "BLOCKED_GUARD_UNAVAILABLE" and set(statuses) == {"BLOCKED_GUARD_UNAVAILABLE"}
    assert meta["counts"]["clear"] == 0 and meta["counts"]["stale_or_unchecked"] == len(statuses)


def test_script_copied_out_of_the_project_has_no_guard(tmp_path):
    """Alone, or with a `slim` from elsewhere on the path, the script must say so."""
    away = tmp_path / "tools" / "freecad"
    away.mkdir(parents=True)
    shutil.copy(HERE / "hand20_freecad.py", away)
    code = "import hand20_freecad as H; g, why = H.load_motion_guard(); print(g, why)"
    for path, words in ((str(away), "cannot be loaded"), (f"{away}:{HERE.parents[1]}", "another project")):
        run = subprocess.run([sys.executable, "-B", "-c", code], cwd=tmp_path, env={"PYTHONPATH": path},
                             capture_output=True, text=True, timeout=60)
        assert run.returncode == 0, run.stderr
        assert run.stdout.startswith("None ") and words in run.stdout and str(tmp_path) not in run.stdout


def test_hashes_match_motion_guard_module(install):
    root, wpt, al, inv = _load_fixtures()
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from slim.architecture import motion_guard as MG

    assert HF._canonical_sha256(inv) == al["inventory_sha256"]
    install(al, inv)
    assert HF._canonical_sha256(inv) == MG._sha(MG.pinned()) == al["inventory_sha256"]
    for row in wpt["paths"]:
        assert HF._waypoint_sha256(row) == MG._waypoint_sha(row)


def _make_working_export_dir(root: Path, skel_sha: str) -> tuple[Path, dict, dict]:
    """Synthesize a minimal valid 416-part tools.working_hand export directory for unit testing."""
    import hashlib

    exp = root / "working"
    (exp / "stl").mkdir(parents=True)
    (exp / "reference").mkdir(parents=True)
    rows = []

    def _add(name, link, group, process, material, color, meta=None):
        is_ref = process == "reference"
        rel = f"reference/{name}.stl" if is_ref else f"stl/{name}.stl"
        data = f"solid {name}\nendsolid {name}\n".encode()
        (exp / rel).write_bytes(data)
        rows.append({
            "name": name,
            "link": link,
            "group": group,
            "process": process,
            "material": material,
            "color": color,
            "solids": 1,
            "volume_mm3": 10.0,
            "center_mm": [0.0, 0.0, 0.0],
            "bounds_mm": [[-1.0, -1.0, -1.0], [1.0, 1.0, 1.0]],
            "stl_volume_relative_error": 0.0,
            "pose_mode": "posed_world" if name.startswith("loom_") else "rigid",
            "stl": rel,
            "stl_sha256": hashlib.sha256(data).hexdigest(),
            "meta": meta or {},
        })

    # 4 cast contact cups in group='mechanical'
    for f in ("index", "middle", "ring", "little"):
        _add(f"plate_{f}_dip_cup", f"{f}_dip", "mechanical", "cast", "elastomer, cast soft", "#EFECE6")
    # 1 cast thumb pad
    _add("thumb_ip_pad", "thumb_ip", "thumb", "cast", "elastomer, cast soft", "#EFECE6")
    # 1 wire loom + 1 keepout reference
    _add("loom_index_mcp", "index_spread", "electronics", "reference", "four loose insulated wires", "#1D5F63", {"role": "loom"})
    _add("tap_index_spread", "palm", "electronics", "reference", "insulated tap envelope", "#246F71", {"keepout": True})
    # Fill remaining bare parts up to 416 total
    for i in range(416 - len(rows)):
        _add(f"bare_part_{i:03d}", "palm", "palm", "machine", "Al 6061-T6", "#AEB6BE")

    motion = {
        "audited": False,
        "inherits_motion_pins": False,
        "plate_curl_gap_mm": 0.4,
        "rule": "The cups are on, so the Plate curl rule applies, not the bare one.",
    }
    step_bytes = b"ISO-10303-21;END-ISO-10303-21;\n"
    (exp / "assembly.step").write_bytes(step_bytes)
    manifest = {
        "schema": HF.SCHEMA,
        "variant": "working",
        "pose": "neutral",
        "profile": "slim",
        "units": "mm",
        "diagnostic": False,
        "errors": [],
        "step": "assembly.step",
        "skeleton_sha256": skel_sha,
        "motion": motion,
        "parts": rows,
    }
    m_bytes = (json.dumps(manifest, indent=2) + "\n").encode()
    (exp / "manifest.json").write_bytes(m_bytes)
    proof = {
        "schema": HF.WORKING_PROOF_SCHEMA,
        "variant": "working",
        "pose": "neutral",
        "parts": 416,
        "solids": 416,
        "manifest_sha256": hashlib.sha256(m_bytes).hexdigest(),
        "parents": {
            "bare_manifest_sha256": "a" * 64,
            "plate_manifest_sha256": "b" * 64,
            "skeleton_sha256": skel_sha,
            "wire_stamp": "d92f8d97ad3db549",
            "sources_table_sha256": "c" * 64,
        },
        "motion": motion,
    }
    (exp / "working_hand.json").write_text(json.dumps(proof, indent=2, sort_keys=True) + "\n")
    files = sorted(p for p in exp.rglob("*") if p.is_file() and p.name != "SHA256SUMS")
    sums = "".join(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(exp).as_posix()}\n" for p in files)
    (exp / "SHA256SUMS").write_text(sums)
    return exp, manifest, proof


def test_working_hand_416_never_inherits_plate_or_bare_pins(install, tmp_path):
    """416-part working hand must fail closed against 443-part Plate or 412-part bare audits."""
    _, wpt, al, inv = _load_fixtures()
    al44, inv_plate = _synthesize_repinned_all_clear(wpt, al, inv)
    install(al44, inv_plate)
    exp, manifest, _ = _make_working_export_dir(tmp_path, inv_plate["skeleton_sha256"])
    sets = HF.load([exp])
    _, base_m, rows = sets[0]
    assert base_m["variant"] == "working" and len(rows) == 416

    meta, evaluated = HF.evaluate_staged_paths(base_m, rows, wpt, allowlist_cfg=al44, inventory_cfg=inv_plate)
    assert meta["authority_status"] == "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
    assert "does not inherit" in meta["authority_detail"]
    assert meta["counts"]["clear"] == 0
    assert meta["counts"]["stale_or_unchecked"] == len(wpt["paths"])
    assert all(r["status"] == "STALE_OR_UNCHECKED_EXPORT_MISMATCH" for r in evaluated)
    assert not any(r["rigid_gap_mm"] for r in evaluated)


def test_working_hand_416_accepts_independent_working_motion_audit_and_blocks_substitutions(monkeypatch, tmp_path):
    """416-part working hand integrates directly with tools.working_hand.motion and rejects substituted exports."""
    _, wpt, al, inv = _load_fixtures()
    wguard, why = HF.load_working_motion_guard()
    assert wguard, why
    exp, _, proof = _make_working_export_dir(tmp_path / "orig", wguard.G.profile_sha())
    _, base_m, rows = HF.load([exp])[0]

    inv_work = {
        "schema": HF.WORKING_INVENTORY_SCHEMA,
        "variant": "working",
        "skeleton_sha256": wguard.G.profile_sha(),
        "manifest_sha256": base_m["_manifest_sha256"],
        "parents": copy.deepcopy(proof["parents"]),
        "sources_sha256": {"slim/palm.py": "1" * 64},
        "working_files_sha256": {"tools/working_hand/core.py": "2" * 64},
        "columns": list(wguard.COLUMNS),
        "mesh_allowance_mm": {},
        "parts": HF._working_export_inventory(rows),
    }
    al_work, _ = _synthesize_repinned_all_clear(wpt, al, inv)
    al_work["schema"] = HF.WORKING_ALLOWLIST_SCHEMA
    al_work["variant"] = "working"
    al_work["skeleton_sha256"] = wguard.G.profile_sha()
    al_work["inventory_sha256"] = HF._canonical_sha256(inv_work)
    al_work["parts"] = 416
    victim = wpt["paths"][0]["id"]
    al_work["moves"][victim]["verdict"] = "blocked"
    al_work["moves"][victim]["cause"] = "below_target"
    al_work["moves"][victim]["reasons"] = ["working 416 audit refusal"]

    # 1. Before any 416 pin exists on disk, real tools.working_hand.motion fails closed without raising
    meta_absent, eval_absent = HF.evaluate_staged_paths(base_m, rows, wpt, allowlist_cfg=al_work, inventory_cfg=inv_work)
    assert meta_absent["counts"]["clear"] == 0
    assert meta_absent["authority_status"] == "STALE_OR_UNCHECKED"

    # 2. Install verified 416 working audit via tools.working_hand.motion reader
    monkeypatch.setattr(wguard, "pinned", lambda: inv_work)
    monkeypatch.setattr(wguard, "allowlist", lambda: al_work)
    monkeypatch.setattr(wguard, "identity_errors", lambda m: [] if m.get("pose") == "neutral" else ["non-neutral pose"])

    def _fake_staged_move(start, end, *, fan="slim"):
        rid = f"{start}>{end}"
        row = next(r for r in wpt["paths"] if r["id"] == rid)
        entry = al_work["moves"][rid]
        if entry["verdict"] != "clear":
            raise KeyError(f"{rid} refused")
        return {**row, "guard": entry}

    monkeypatch.setattr(wguard, "staged_move", _fake_staged_move)

    meta, evaluated = HF.evaluate_staged_paths(base_m, rows, wpt, allowlist_cfg=al_work, inventory_cfg=inv_work)
    assert meta["authority_status"] == "EXACT_INVENTORY_MATCH"
    assert meta["counts"]["clear"] == len(wpt["paths"]) - 1
    assert meta["counts"]["blocked_below_target"] == 1
    by_id = {r["id"]: r for r in evaluated}
    assert by_id[victim]["status"].startswith("BLOCKED_BELOW_")

    # 3. Substituted export negative: different manifest_sha256 -> fails closed (0 clear)
    sub_msha = {**base_m, "_manifest_sha256": "f" * 64}
    m1, _ = HF.evaluate_staged_paths(sub_msha, rows, wpt, allowlist_cfg=al_work, inventory_cfg=inv_work)
    assert m1["authority_status"] == "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
    assert "manifest_sha256" in m1["authority_detail"] and m1["counts"]["clear"] == 0

    # 4. Substituted export negative: changed wrist/wire_stamp in working_hand.json -> fails closed (0 clear)
    bad_proof = copy.deepcopy(proof)
    bad_proof["parents"]["wire_stamp"] = "0000000000000000"
    sub_wire = {**base_m, "_working_proof": bad_proof}
    m2, _ = HF.evaluate_staged_paths(sub_wire, rows, wpt, allowlist_cfg=al_work, inventory_cfg=inv_work)
    assert m2["authority_status"] == "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
    assert "wire_stamp" in m2["authority_detail"] and m2["counts"]["clear"] == 0

    # 5. Substituted export negative: changed material on one part (8-column check) -> fails closed (0 clear)
    sub_rows = copy.deepcopy(rows)
    sub_rows[0]["material"] = "PLA_SUBSTITUTED"
    m3, _ = HF.evaluate_staged_paths(base_m, sub_rows, wpt, allowlist_cfg=al_work, inventory_cfg=inv_work)
    assert m3["authority_status"] == "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
    assert m3["counts"]["clear"] == 0

    # 6. Substituted export negative: non-neutral pose -> fails closed (0 clear)
    sub_pose = {**base_m, "pose": "hero"}
    m4, _ = HF.evaluate_staged_paths(sub_pose, rows, wpt, allowlist_cfg=al_work, inventory_cfg=inv_work)
    assert m4["authority_status"] == "STALE_OR_UNCHECKED_EXPORT_MISMATCH"
    assert "pose" in m4["authority_detail"] and m4["counts"]["clear"] == 0


def test_working_hand_classify_and_provenance_guards(tmp_path):
    """Verify cast cup classification and fail-closed provenance negative controls."""
    _, _, _, inv = _load_fixtures()
    skel = inv["skeleton_sha256"]
    exp, _, _ = _make_working_export_dir(tmp_path, skel)
    _, base_m, rows = HF.load([exp])[0]
    by_name = {r["name"]: r for r in rows}
    for f in ("index", "middle", "ring", "little"):
        assert HF.classify(by_name[f"plate_{f}_dip_cup"], "working") == ("mechanism", "real")
    assert HF.classify(by_name["loom_index_mcp"], "working") == ("wiring", "wiring")
    assert HF.classify(by_name["tap_index_spread"], "working") == ("reference", "keepout")

    # Negative control 1: missing working_hand.json
    bad1 = tmp_path / "bad_noproof"
    shutil.copytree(exp, bad1)
    (bad1 / "working_hand.json").unlink()
    with pytest.raises(SystemExit, match="working_hand.json"):
        HF.load([bad1])

    # Negative control 2: spoofed Plate sources_sha256 in working manifest
    bad2 = tmp_path / "bad_spoof"
    shutil.copytree(exp, bad2)
    m2 = json.loads((bad2 / "manifest.json").read_text())
    m2["sources_sha256"] = {"slim/palm.py": "0" * 64}
    (bad2 / "manifest.json").write_text(json.dumps(m2))
    with pytest.raises(SystemExit, match="sources_sha256"):
        HF.load([bad2])

    # Negative control 3: tampered SHA256SUMS
    bad3 = tmp_path / "bad_sums"
    shutil.copytree(exp, bad3)
    (bad3 / "assembly.step").write_bytes(b"TAMPERED")
    with pytest.raises(SystemExit, match="SHA256SUMS"):
        HF.load([bad3])

    # Negative control 4: unsafe relative STL path
    bad4 = tmp_path / "bad_stl"
    shutil.copytree(exp, bad4)
    m4 = json.loads((bad4 / "manifest.json").read_text())
    m4["parts"][0]["stl"] = "../escape.stl"
    (bad4 / "manifest.json").write_text(json.dumps(m4))
    with pytest.raises(SystemExit):
        HF.load([bad4])


def test_working_motion_reader_loads_without_cadquery_and_matches_motion(monkeypatch):
    """CadQuery-free working motion_reader must boot without cadquery and match motion.py verbatim."""
    root, wpt, _, _ = _load_fixtures()
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))

    # 1. Subprocess with cadquery explicitly blocked: must import and read all 44 routes.
    code = (
        "import sys; sys.modules['cadquery'] = None; "
        "import hand20_freecad as HF; "
        "g, why = HF.load_working_motion_guard(); "
        "assert g is not None, why; "
        "assert g.__name__.endswith('motion_reader'); "
        "pin = g.pinned(); al = g.allowlist(); "
        "assert len(al['moves']) == 44; "
        "print('OK', len(pin['parts']), len(al['moves']))"
    )
    run = subprocess.run(
        [sys.executable, "-B", "-c", code],
        env={"PYTHONPATH": f"{root}:{HERE}"},
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert run.returncode == 0, run.stderr
    assert run.stdout.strip() == "OK 416 44"

    # 2. Exact parity with tools.working_hand.motion (zero pin or method_sha drift).
    from slim import mechanical_digits
    from tools.working_hand import core as WC, motion as WM, motion_reader as WR

    assert WR.MODULES == WC.MODULES
    assert (WR.CUP_PROCESS, WR.CUP_MATERIAL) == (mechanical_digits.CUP_PROCESS, mechanical_digits.CUP_MATERIAL)
    assert WR.pinned() == WM.pinned()
    assert WR.allowlist() == WM.allowlist()
    al_w, pin_w = WR.allowlist(), WR.pinned()
    assert WR._method_sha(al_w["scene_sha256"], pin_w) == WM._method_sha(al_w["scene_sha256"], pin_w)
    first_id = wpt["paths"][0]["id"]
    a, b = first_id.split(">")
    assert WR.staged_move(a, b) == WM.staged_move(a, b)
