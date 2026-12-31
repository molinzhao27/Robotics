"""Made-up motion_guard files for the rig tests. Their verdicts are NOT results.

`motion_guard` accepts an audit only with the hashes of the skeleton, of every CAD, wire and
pose source, of the inventory and of the method. The fixtures here fill those in for this
checkout, in a scratch folder. The committed pin and allowlist are never written.
"""
from __future__ import annotations

import contextlib
import json
import os
import sys
import tempfile
from pathlib import Path

import guard_bridge


def modules(proj: Path):
    if str(proj) not in sys.path:
        sys.path.insert(0, str(proj))
    from slim import reach
    from slim.architecture import motion_guard, motion_sources

    return reach, motion_guard, motion_sources


def seal(proj: Path, pin: dict, allow: dict) -> None:
    """Fill in every field that binds the two documents to this checkout and to each other."""
    _, G, sources = modules(proj)
    pin.update(skeleton_sha256=G.profile_sha(), sources_sha256=sources.table())
    pin.setdefault("mesh_allowance_mm", {})
    allow.setdefault("scene_sha256", "synthetic scene")
    allow.update(
        skeleton_sha256=G.profile_sha(),
        inventory_sha256=guard_bridge._sha(pin),
        method_sha256=G._method_sha(allow["scene_sha256"], pin),
    )


def live_refusal(proj: Path) -> str:
    """Why motion_guard refuses the committed audit now. Empty if it accepts it."""
    _, G, _ = modules(proj)
    try:
        G.allowlist()
    except G.SceneError as exc:
        return str(exc)
    return ""


@contextlib.contextmanager
def accepted_audit():
    """The committed audit if it fits this checkout, else an all-clear stand-in with its part list.

    Also works as a decorator. Skips without HAND20_PROJECT, as the tests themselves do.
    """
    val = os.environ.get("HAND20_PROJECT")
    if not val:
        try:
            import pytest
        except ImportError:
            raise RuntimeError("set HAND20_PROJECT to a HAND20 source tree") from None
        pytest.skip("set HAND20_PROJECT to a HAND20 source tree")
    proj = Path(val)
    if not live_refusal(proj):
        yield
        return
    reach, G, _ = modules(proj)
    pin = json.loads(G.INVENTORY.read_text())
    allow = {"schema": G.ALLOW_SCHEMA, "moves": {}}
    for pid in reach.list_paths():
        row = reach.get_path(*pid.split(">"))
        allow["moves"][pid] = {"verdict": "clear", "cause": None, "reasons": [], "waypoints_sha256": G._waypoint_sha(row)}
    seal(proj, pin, allow)
    kept = G.INVENTORY, G.ALLOWLIST
    with tempfile.TemporaryDirectory() as td:
        G.INVENTORY, G.ALLOWLIST = Path(td) / "pin.json", Path(td) / "allow.json"
        G.INVENTORY.write_text(json.dumps(pin))
        G.ALLOWLIST.write_text(json.dumps(allow))
        try:
            yield
        finally:
            G.INVENTORY, G.ALLOWLIST = kept


def assert_all_refused(proj: Path) -> None:
    """With a stale audit no published route may come through the rig, not even as unqualified."""
    import staged_motion

    reach, G, _ = modules(proj)
    calls = [lambda: guard_bridge.inspect_allowlist_status(proj)]
    for pid in reach.list_paths():
        for ends in (pid.split(">"), pid.split(">")[::-1]):
            for loose in (False, True):
                calls.append(lambda e=ends, k=loose: guard_bridge.resolve_clip_transition(
                    *e, project_root=proj, allow_kinematic_unqualified=k))
    calls.append(lambda: staged_motion.build_staged_motion(proj, [("open", "fist")]))
    for call in calls:
        try:
            call()
        except G.SceneError:
            continue
        raise AssertionError("a route was given although motion_guard refuses the stored audit")
