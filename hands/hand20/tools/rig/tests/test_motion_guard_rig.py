"""Revision-agnostic motion_guard integration tests for tools/rig (CPython & CPU Blender).

Ported onto the revision-agnostic `guard_bridge` API without losing coverage:
  - Zero hardcoded part counts (412/446/34), route counts (42/44), or named refusals.
  - Exercises live pre-repin state (real stale & clear paths), synthetic 44-clear
    allowlist, synthetic refused directed controls, tampered waypoint/hash negative
    controls, bare vs Plate qualification boundaries, cross-OS export rejection,
    and historical motion81 plan audit.

Run in CPython:
  HAND20_PROJECT=<HAND20_SRC> python3 -m pytest -v tests/test_motion_guard_rig.py

Run in stock headless CPU Blender:
  HAND20_PROJECT=<HAND20_SRC> blender -b --factory-startup --python-exit-code 1 -t 1 \
    -P tests/test_motion_guard_rig.py
"""
from __future__ import annotations

import contextlib
import copy
import json
import os
import sys
import tempfile
from pathlib import Path

RIG_DIR = Path(__file__).resolve().parents[1]
for folder in (RIG_DIR, RIG_DIR / "tests"):
    if str(folder) not in sys.path:
        sys.path.insert(0, str(folder))

import guard_bridge  # noqa: E402
import guard_contract  # noqa: E402
import staged_motion  # noqa: E402

try:
    import pytest
except ImportError:
    pytest = None


def _env_path(key: str) -> Path | None:
    val = os.environ.get(key)
    return Path(val) if val else None


def _project() -> Path:
    p = _env_path("HAND20_PROJECT")
    if p is None:
        if pytest is not None:
            pytest.skip("set HAND20_PROJECT to a HAND20 source tree")
        raise RuntimeError("set HAND20_PROJECT to a HAND20 source tree")
    return p


@contextlib.contextmanager
def _patch_attr(obj, name, value):
    old = getattr(obj, name)
    setattr(obj, name, value)
    try:
        yield
    finally:
        setattr(obj, name, old)


def _assert_raises(exc_type, match, fn, *args, **kwargs):
    try:
        fn(*args, **kwargs)
    except exc_type as exc:
        if match and match not in str(exc):
            raise AssertionError(f"Expected {match!r} in {str(exc)!r}") from exc
        return
    raise AssertionError(f"Expected {exc_type} matching {match!r}, but call succeeded")


def _manifest_from_pinned(pin: dict, *, drop_plate: bool = False) -> dict:
    parts = []
    for name, (link, group, pose_mode, role, stl_sha) in pin["parts"].items():
        if drop_plate and name.startswith("plate_"):
            continue
        parts.append({
            "name": name,
            "link": link,
            "group": group,
            "pose_mode": pose_mode,
            "meta": {"role": role} if role is not None else {},
            "stl_sha256": stl_sha,
        })
    return {"skeleton_sha256": pin["skeleton_sha256"], "parts": parts}


def _write_synthetic_allowlist(tmp: Path, proj: Path, *, refused_ids: set[str] = frozenset(), stale_ids: set[str] = frozenset()) -> Path:
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim import reach
    from slim.architecture import motion_guard as G

    pin = G.pinned()
    moves = {}
    for pid in reach.list_paths():
        a, b = pid.split(">")
        row = reach.get_path(a, b)
        sha = "f" * 64 if pid in stale_ids else G._waypoint_sha(row)
        is_refused = pid in refused_ids
        moves[pid] = {
            "verdict": "blocked" if is_refused else "clear",
            "cause": "below_target" if is_refused else None,
            "reasons": ["directed synthetic refusal"] if is_refused else [],
            "waypoints_sha256": sha,
        }
    doc = {
        "schema": G.ALLOW_SCHEMA,
        "moves": moves,
    }
    guard_contract.seal(proj, pin, doc)
    p = tmp / "motion_allowlist.json"
    p.write_text(json.dumps(doc))
    return p


@guard_contract.accepted_audit()
def test_default_staged_motion_is_100pct_plate_allowlisted():
    proj = _project()
    seq = [("open", "pinch_index"), ("pinch_index", "open"), ("open", "fist"), ("fist", "open")]
    plan = staged_motion.build_staged_motion(proj, seq)
    assert plan["all_transitions_plate_clear"] is True
    assert plan["motor_approval"] is False
    assert "bare_visual_playback_only" in plan["qualification_boundary"]
    res = guard_bridge.verify_motion_plan(plan, proj)
    assert res["ok"] is True
    assert res["refused_transitions"] == []
    assert [t["path_id"] for t in res["transitions_checked"]] == [
        "open>contact_index",
        "contact_index>open",
        "open>fist",
        "fist>open",
    ]


def test_live_pre_repin_stale_and_refused_paths_fail_closed():
    """Exercise live project state dynamically without hardcoding counts or path names."""
    proj = _project()
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim.architecture import motion_guard as G

    if guard_contract.live_refusal(proj):  # no audit for this CAD yet: nothing may come through
        guard_contract.assert_all_refused(proj)
        return
    st = guard_bridge.inspect_allowlist_status(proj)
    assert st["total_paths"] > 0 and len(st["clear"]) > 0

    for pid in st["stale"]:
        a, b = pid.split(">")
        _assert_raises(G.SceneError, "waypoints changed", staged_motion.build_staged_motion, proj, [(a, b)])
        _assert_raises(
            G.SceneError,
            "waypoints changed",
            staged_motion.build_staged_motion,
            proj,
            [(a, b)],
            allow_kinematic_unqualified=True,
        )

    for pid in st["refused"]:
        a, b = pid.split(">")
        _assert_raises(KeyError, "refused", staged_motion.build_staged_motion, proj, [(a, b)])
        plan = staged_motion.build_staged_motion(proj, [(a, b)], allow_kinematic_unqualified=True)
        assert plan["all_transitions_plate_clear"] is False
        assert plan["transitions"][0]["qualification_status"] == "unqualified_kinematic_only"
        _assert_raises(KeyError, "refused", guard_bridge.verify_motion_plan, plan, proj)


@guard_contract.accepted_audit()
def test_synthetic_all_clear_and_directed_refused_controls():
    """Exercises both 100% all-clear allowlist and directed refused/stale controls even after canonical repin."""
    proj = _project()
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim.architecture import motion_guard as G

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        # 1. Synthetic all-clear (all published routes clear, e.g. post-repin 44/44)
        all_clear = _write_synthetic_allowlist(tmp, proj)
        with _patch_attr(G, "ALLOWLIST", all_clear):
            st = guard_bridge.inspect_allowlist_status(proj)
            assert st["stale"] == [] and st["refused"] == [] and len(st["clear"]) == st["total_paths"]
            plan = staged_motion.build_staged_motion(proj, [("open", "pinch_index"), ("pinch_index", "fist"), ("fist", "open")])
            assert plan["all_transitions_plate_clear"] is True
            assert guard_bridge.verify_motion_plan(plan, proj)["ok"] is True

        # 2. Directed refused & stale controls (independent of canonical source state)
        directed = _write_synthetic_allowlist(tmp, proj, refused_ids={"rest>fist"}, stale_ids={"contact_index>fist"})
        with _patch_attr(G, "ALLOWLIST", directed):
            _assert_raises(KeyError, "refused", staged_motion.build_staged_motion, proj, [("rest", "fist")])
            opt_in = staged_motion.build_staged_motion(proj, [("rest", "fist")], allow_kinematic_unqualified=True)
            assert opt_in["all_transitions_plate_clear"] is False
            assert opt_in["transitions"][0]["qualification_status"] == "unqualified_kinematic_only"
            assert opt_in["transitions"][0]["plate_assured"] is False
            _assert_raises(KeyError, "refused", guard_bridge.verify_motion_plan, opt_in, proj)

            _assert_raises(G.SceneError, "waypoints changed", staged_motion.build_staged_motion, proj, [("pinch_index", "fist")])
            _assert_raises(
                G.SceneError,
                "waypoints changed",
                staged_motion.build_staged_motion,
                proj,
                [("pinch_index", "fist")],
                allow_kinematic_unqualified=True,
            )


@guard_contract.accepted_audit()
def test_negative_controls_name_only_spoofing_and_stale_hashes():
    proj = _project()
    plan = staged_motion.build_staged_motion(proj, [("open", "fist")])

    tampered = copy.deepcopy(plan)
    tampered["moves"][0]["deg"]["thumb_cmc"] += 0.01
    _assert_raises(ValueError, "waypoint vectors tampered/stale", guard_bridge.verify_motion_plan, tampered, proj)

    bad_skel = copy.deepcopy(plan)
    bad_skel["skeleton_sha256"] = "0" * 64
    _assert_raises(ValueError, "skeleton_sha256", guard_bridge.verify_motion_plan, bad_skel, proj)

    bad_inv = copy.deepcopy(plan)
    bad_inv["inventory_sha256"] = "0" * 64
    _assert_raises(ValueError, "inventory_sha256", guard_bridge.verify_motion_plan, bad_inv, proj)


@guard_contract.accepted_audit()
def test_export_inventory_binding_and_bare_vs_plate_distinction():
    proj = _project()
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim.architecture import motion_guard as G

    pin = G.pinned()
    total_parts = len(pin["parts"])
    plate_count = sum(1 for n in pin["parts"] if n.startswith("plate_"))
    bare_count = total_parts - plate_count

    # 1. Full Plate manifest -> plate_audited_geometry
    m_plate = _manifest_from_pinned(pin, drop_plate=False)
    info_plate = guard_bridge.verify_export_against_inventory(m_plate, proj)
    assert info_plate["qualification_boundary"] == "plate_audited_geometry"
    assert info_plate["plate_assured"] is True and info_plate["motor_approval"] is False
    assert info_plate["export_parts"] == total_parts and info_plate["missing_plate_parts"] == 0

    # 2. Bare subset -> bare_visual_subset_not_plate_assured
    m_bare = _manifest_from_pinned(pin, drop_plate=True)
    info_bare = guard_bridge.verify_export_against_inventory(m_bare, proj)
    assert info_bare["qualification_boundary"] == "bare_visual_subset_not_plate_assured"
    assert info_bare["plate_assured"] is False and info_bare["motor_approval"] is False
    assert info_bare["export_parts"] == bare_count and info_bare["missing_plate_parts"] == plate_count

    # 3. Negative controls: tampered stl_sha256 & unpinned part fail closed
    m_tamper = copy.deepcopy(m_bare)
    m_tamper["parts"][0]["stl_sha256"] = "0" * 64
    _assert_raises(ValueError, "differs from pinned Plate inventory", guard_bridge.verify_export_against_inventory, m_tamper, proj)

    m_extra = copy.deepcopy(m_bare)
    extra = copy.deepcopy(m_extra["parts"][0])
    extra["name"] = "unpinned_fake_part"
    m_extra["parts"].append(extra)
    _assert_raises(ValueError, "unpinned parts", guard_bridge.verify_export_against_inventory, m_extra, proj)


def test_optional_real_master58_and_motion81_audits():
    """When real external artifacts are provided via env, verify fail-closed cross-OS & motion81 checks."""
    proj = _project()
    exp_m = _env_path("HAND20_EXPORT_MANIFEST")
    if exp_m is not None and exp_m.is_file():
        m = json.loads(exp_m.read_text())
        _assert_raises(ValueError, "differs from pinned Plate inventory", guard_bridge.verify_export_against_inventory, m, proj)

    plan81_p = _env_path("HAND20_MOTION81_PLAN")
    if plan81_p is not None and plan81_p.is_file():
        plan81 = json.loads(plan81_p.read_text())
        # Fails closed either as refused (KeyError) or stale waypoints (SceneError) depending on allowlist state
        _assert_raises((KeyError, ValueError), "", guard_bridge.verify_motion_plan, plan81, proj)


def run_all():
    tests = [
        test_default_staged_motion_is_100pct_plate_allowlisted,
        test_live_pre_repin_stale_and_refused_paths_fail_closed,
        test_synthetic_all_clear_and_directed_refused_controls,
        test_negative_controls_name_only_spoofing_and_stale_hashes,
        test_export_inventory_binding_and_bare_vs_plate_distinction,
        test_optional_real_master58_and_motion81_audits,
    ]
    for fn in tests:
        fn()
        print(f"PASS {fn.__name__}", flush=True)
    print(f"ALL {len(tests)} PORTED MOTION_GUARD_RIG TESTS PASSED", flush=True)


if __name__ == "__main__":
    run_all()
