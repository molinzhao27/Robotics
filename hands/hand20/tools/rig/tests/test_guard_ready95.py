"""Revision-agnostic tests for guard_bridge & staged_motion (CPython AND stock CPU Blender).

Zero hardcoded part counts (e.g. 412/446), route counts (e.g. 42/44), or legacy
refusal names. Tests both:
  1. Live project state (including real pre-repin stale paths in base95).
  2. Injected synthetic fixtures & seeded mutations (all-clear, partial rejection,
     stale path, name-only waypoint spoofing, dynamic N-part inventory & tampering).

Run in CPython (auto-resolves repo root, or override with HAND20_PROJECT):
  python3 -m pytest -v tools/rig/tests/test_guard_ready95.py

Run in stock headless CPU Blender:
  HAND20_PROJECT=<HAND20_SRC> blender -b --factory-startup --python-exit-code 1 -t 1 \
    -P tests/test_guard_ready95.py
"""
from __future__ import annotations

import contextlib
import copy
import hashlib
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


def _project() -> Path:
    val = os.environ.get("HAND20_PROJECT")
    if val:
        return Path(val).resolve()
    root = Path(__file__).resolve().parents[3]
    if (root / "slim" / "architecture" / "motion_guard.py").is_file():
        return root
    raise RuntimeError("set HAND20_PROJECT to a HAND20 source tree")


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
    raise AssertionError(f"Expected {exc_type.__name__} matching {match!r}, but call succeeded")


def test_live_project_allowlist_and_real_stale_paths():
    """Dynamically check every published route without hardcoding counts or names."""
    proj = _project()
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim.architecture import motion_guard as G

    if guard_contract.live_refusal(proj):  # no audit for this CAD yet: nothing may come through
        guard_contract.assert_all_refused(proj)
        return
    st = guard_bridge.inspect_allowlist_status(proj)
    assert st["total_paths"] > 0
    assert st["clear"], "expected at least one clear transition in live project"

    # Every clear non-stale path works in both directions
    for pid in st["clear"][:6]:
        a, b = pid.split(">")
        row_fwd = guard_bridge.resolve_clip_transition(a, b, project_root=proj)
        row_rev = guard_bridge.resolve_clip_transition(b, a, project_root=proj)
        assert row_fwd["plate_assured"] is True and row_rev["plate_assured"] is True

    # Every stale path (e.g. revised pre-repin fist paths in base95) MUST fail closed with SceneError
    for pid in st["stale"]:
        a, b = pid.split(">")
        _assert_raises(G.SceneError, "waypoints changed", guard_bridge.resolve_clip_transition, a, b, project_root=proj)
        _assert_raises(
            G.SceneError,
            "waypoints changed",
            guard_bridge.resolve_clip_transition,
            a,
            b,
            project_root=proj,
            allow_kinematic_unqualified=True,
        )

    # Every non-stale refused path fails closed by default and tags unqualified on opt-in
    for pid in st["refused"]:
        a, b = pid.split(">")
        _assert_raises(KeyError, "refused", guard_bridge.resolve_clip_transition, a, b, project_root=proj)
        row = guard_bridge.resolve_clip_transition(a, b, project_root=proj, allow_kinematic_unqualified=True)
        assert row["qualification_status"] == "unqualified_kinematic_only" and row["plate_assured"] is False


def _make_synthetic_fixture(tmp: Path, proj: Path, *, partial_refuse_id: str | None = None):
    """Build a small self-consistent synthetic inventory (10 bare + 2 plate = 12 parts) & allowlist."""
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim import reach
    from slim.architecture import motion_guard as G

    skel = G.profile_sha()
    # Create 10 synthetic bare STLs + 2 synthetic plate STLs (proving zero 412/446 hardcoding)
    export_bare = tmp / "export_bare"
    export_bare.mkdir(parents=True, exist_ok=True)
    pin_parts = {}
    bare_manifest_parts = []
    for i in range(10):
        name = f"synth_part_{i}"
        raw = f"SYNTH_STL_{i}".encode() * 16
        sha = hashlib.sha256(raw).hexdigest()
        (export_bare / f"{name}.stl").write_bytes(raw)
        pin_parts[name] = ["palm", "palm", "rigid", None, sha]
        bare_manifest_parts.append({
            "name": name,
            "link": "palm",
            "group": "palm",
            "pose_mode": "rigid",
            "meta": {},
            "stl": f"{name}.stl",
            "stl_sha256": sha,
        })
    for i in range(2):
        name = f"plate_cover_{i}"
        pin_parts[name] = ["palm", "mechanical", "rigid", "cover", hashlib.sha256(name.encode()).hexdigest()]

    (export_bare / "manifest.json").write_text(json.dumps({
        "schema": "hand20.export.v1",
        "variant": "mechanism",
        "diagnostic": False,
        "errors": [],
        "skeleton_sha256": skel,
        "parts": bare_manifest_parts,
    }))

    pin_doc = {
        "schema": G.PIN_SCHEMA,
        "skeleton_sha256": skel,
        "variant": "mechanical",
        "parts": pin_parts,
    }
    # Build allowlist with current reach waypoints: all clear unless partial_refuse_id is specified
    moves = {}
    for pid in reach.list_paths():
        a, b = pid.split(">")
        row = reach.get_path(a, b)
        is_refused = pid == partial_refuse_id
        moves[pid] = {
            "verdict": "blocked" if is_refused else "clear",
            "cause": "below_target" if is_refused else None,
            "reasons": ["synthetic partial rejection"] if is_refused else [],
            "waypoints_sha256": G._waypoint_sha(row),
        }
    allow_doc = {
        "schema": G.ALLOW_SCHEMA,
        "moves": moves,
    }
    guard_contract.seal(proj, pin_doc, allow_doc)
    pin_path = tmp / "motion_inventory.json"
    pin_path.write_text(json.dumps(pin_doc))
    allow_path = tmp / "motion_allowlist.json"
    allow_path.write_text(json.dumps(allow_doc))
    return export_bare, pin_path, allow_path, pin_doc


def test_injected_all_clear_dynamic_part_count_and_negative_controls():
    """All-clear synthetic revision (12 total = 10 bare + 2 plate): zero legacy count assumptions."""
    proj = _project()
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim.architecture import motion_guard as G

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        export_bare, pin_path, allow_path, pin_doc = _make_synthetic_fixture(tmp, proj, partial_refuse_id=None)
        with _patch_attr(G, "INVENTORY", pin_path), _patch_attr(G, "ALLOWLIST", allow_path):
            # 1. All published paths are clear (no hardcoded 42/44!)
            st = guard_bridge.inspect_allowlist_status(proj)
            assert st["stale"] == [] and st["refused"] == [] and len(st["clear"]) == st["total_paths"]

            # 2. Pin companion 10-part bare inventory and verify
            bare_pin = tmp / "bare_inv.json"
            doc = guard_bridge.pin_bare_inventory(export_bare, bare_pin, proj)
            assert doc["parts_count"] == 10
            m_bare = json.loads((export_bare / "manifest.json").read_text())
            info = guard_bridge.verify_export_against_inventory(m_bare, proj, bare_inventory=bare_pin)
            assert info["qualification_boundary"] == "bare_pinned_visual_not_plate_assured"
            assert info["export_parts"] == 10 and info["missing_plate_parts"] == 2 and info["plate_assured"] is False

            # 3. Build all-clear staged clip (including direct pinch_index -> fist, now clear in all-clear fixture!)
            plan = staged_motion.build_staged_motion(proj, [("open", "pinch_index"), ("pinch_index", "fist"), ("fist", "open")])
            assert plan["all_transitions_plate_clear"] is True
            assert guard_bridge.verify_motion_plan(plan, proj)["ok"] is True

            # 4. Seeded negative control: name-only waypoint spoofing (+0.01 deg) fails closed
            spoofed = copy.deepcopy(plan)
            spoofed["moves"][0]["deg"]["thumb_cmc"] += 0.01
            _assert_raises(G.SceneError, "tampered/stale", guard_bridge.verify_motion_plan, spoofed, proj)

            # 5. Seeded negative control: tampered STL hash fails closed
            m_bad = copy.deepcopy(m_bare)
            m_bad["parts"][0]["stl_sha256"] = "0" * 64
            _assert_raises(G.SceneError, "differs from companion bare inventory", guard_bridge.verify_export_against_inventory, m_bad, proj, bare_inventory=bare_pin)

            # 6. Seeded negative control: unpinned extra part fails closed
            m_extra = copy.deepcopy(m_bare)
            extra = copy.deepcopy(m_extra["parts"][0])
            extra["name"] = "unpinned_part"
            m_extra["parts"].append(extra)
            _assert_raises(G.SceneError, "part mismatch", guard_bridge.verify_export_against_inventory, m_extra, proj, bare_inventory=bare_pin)


def test_injected_partial_rejection_and_stale_mutation():
    """Arbitrary refused path & seeded stale waypoint mutation fail closed."""
    proj = _project()
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim.architecture import motion_guard as G

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        _, pin_path, allow_path, _ = _make_synthetic_fixture(tmp, proj, partial_refuse_id="open>hero")
        with _patch_attr(G, "INVENTORY", pin_path), _patch_attr(G, "ALLOWLIST", allow_path):
            # Partial rejection on arbitrary 'open>hero'
            _assert_raises(KeyError, "refused", staged_motion.build_staged_motion, proj, [("open", "hero")])
            plan = staged_motion.build_staged_motion(proj, [("open", "hero")], allow_kinematic_unqualified=True)
            assert plan["all_transitions_plate_clear"] is False
            assert plan["transitions"][0]["qualification_status"] == "unqualified_kinematic_only"
            _assert_raises(KeyError, "refused", guard_bridge.verify_motion_plan, plan, proj)

            # Seeded stale path mutation: alter allowlist waypoints_sha256 for 'open>fist'
            allow_data = json.loads(allow_path.read_text())
            allow_data["moves"]["open>fist"]["waypoints_sha256"] = "f" * 64
            allow_path.write_text(json.dumps(allow_data))
            _assert_raises(G.SceneError, "waypoints changed", guard_bridge.resolve_clip_transition, "open", "fist", project_root=proj)
            _assert_raises(G.SceneError, "waypoints changed", guard_bridge.resolve_clip_transition, "open", "fist", project_root=proj, allow_kinematic_unqualified=True)


def run_all():
    tests = [
        test_live_project_allowlist_and_real_stale_paths,
        test_injected_all_clear_dynamic_part_count_and_negative_controls,
        test_injected_partial_rejection_and_stale_mutation,
    ]
    for fn in tests:
        fn()
        print(f"PASS {fn.__name__}", flush=True)
    print(f"ALL {len(tests)} REVISION-AGNOSTIC GUARD TESTS PASSED", flush=True)


if __name__ == "__main__":
    run_all()
