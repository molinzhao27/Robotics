"""CadQuery-free read-only motion guard reader for the 416-part working hand.

Reads and verifies `motion_inventory.json` and `motion_allowlist.json` using
only stdlib, NumPy, `slim.architecture.motion_guard`, `motion_sources`, and
`slim.reach` so bundled interpreters without CadQuery (such as FreeCAD 26.3)
can validate pinned working-hand routes without modifying `motion.py` or any
existing pin hashes.
"""
from __future__ import annotations

from hashlib import sha256
import json
from numbers import Real
from pathlib import Path

import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G, motion_sources
from tools.tip_study.core import BARE_GUARD_SCREW_SPEC, GUARD_SCREW_IDS, _matches_guard_spec

HERE = Path(__file__).resolve().parent
INVENTORY = HERE / "motion_inventory.json"
ALLOWLIST = HERE / "motion_allowlist.json"
MOTION_FILE = HERE / "motion.py"
PIN_SCHEMA = "hand20.working_hand.motion_inventory.v1"
ALLOW_SCHEMA = "hand20.working_hand.motion_allowlist.v1"
COLUMNS = ["link", "group", "pose_mode", "role", "stl_sha256", "process", "material", "sku"]
VARIANT = "working"
EXPORT_SCHEMA = "hand20.export.v1"
MODULES = ("fingers", "thumb", "palm", "drives", "electronics", "fingertip_cups")
CUPS = {f"plate_{f}_dip_cup": f"{f}_dip" for f in P.FINGERS}
CUP_PROCESS = "cast"
CUP_MATERIAL = "Cast elastomer, nominal Shore A 40, soft warm white"
BARE_PART_IDS = (412, "c2505e9a7a862f3bef776fe2c364d8a5deeeeb58b83ac8898ed1facc662ac91d")
MOTION = {
    "audited": False,
    "inherits_motion_pins": False,
    "plate_curl_gap_mm": G.PLATE_CURL_GAP,
    "rule": "The cups are on, so the Plate curl rule applies, not the bare one. Results of the bare or the "
            "Plate hand are not results for this one.",
}


def _same(a, b) -> bool:
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_same(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(map(_same, a, b))
    if isinstance(a, float) or isinstance(b, float):
        return (
            isinstance(a, Real) and isinstance(b, Real)
            and not isinstance(a, bool) and not isinstance(b, bool)
            and bool(np.isclose(a, b, rtol=1e-6, atol=1e-6))
        )
    return type(a) is type(b) and a == b


def _part_ids(rows) -> tuple[int, str]:
    lines = sorted(f"{r['name']} {r['link']}" for r in rows)
    return len(lines), sha256("\n".join(lines).encode()).hexdigest()


def identity_errors(m) -> list[str]:
    """CadQuery-free equivalent of tools.working_hand.motion.identity_errors(m)."""
    if m.get("variant") != VARIANT:
        return [f"variant is {m.get('variant')!r}, not {VARIANT!r}"]
    want = {
        "schema": EXPORT_SCHEMA,
        "variant": VARIANT,
        "module": "all",
        "modules": list(MODULES),
        "pose": "neutral",
        "diagnostic": False,
        "errors": [],
        "units": "mm",
        "glb_units": "m",
        "step": "assembly.step",
        "glb": "assembly.glb",
        "skeleton_sha256": G.profile_sha(),
        "joint_degrees": P.pose("neutral"),
        "world_from_body": {k: v.tolist() for k, v in P.frames("neutral").items()},
    }
    errors = [
        f"{k} is not that of a complete neutral working hand of this checkout"
        for k, v in want.items()
        if not _same(m.get(k), v)
    ]
    if m.get("motion") != MOTION or "sources_sha256" in m:
        errors.append("motion policy differs, or the export carries the source table of a Plate hand")
    rows = {p["name"]: p for p in m["parts"]}
    if len(rows) != len(m["parts"]):
        errors.append("a part name is repeated")
    if _part_ids([p for p in m["parts"] if p["name"] not in CUPS]) != BARE_PART_IDS:
        errors.append("the parts besides the four cups are not the known bare hand")
    for name, link in CUPS.items():
        p = rows.get(name, {})
        if (p.get("link"), p.get("process"), p.get("material")) != (link, CUP_PROCESS, CUP_MATERIAL):
            errors.append(f"{name}: not the declared cast cup on {link}")
    errors += [
        f"{n}: not the short bare guard screw"
        for n in GUARD_SCREW_IDS
        if not _matches_guard_spec(rows.get(n, {}), BARE_GUARD_SCREW_SPEC)
    ]
    return errors


def _files_changed(recorded) -> list[str]:
    return sorted(k for k, v in recorded.items() if motion_sources.file_sha(motion_sources.PROJECT / k) != v)


def pinned() -> dict:
    """The one audited working hand. Raises unless every file behind it is still the audited one."""
    try:
        data = json.loads(INVENTORY.read_text())
    except OSError as exc:
        raise G.SceneError("the working hand has no motion inventory, pin and audit it") from exc
    if data.get("schema") != PIN_SCHEMA or data.get("variant") != VARIANT:
        raise G.SceneError(f"not an inventory of the working hand: {data.get('schema')!r}")
    if data["skeleton_sha256"] != G.profile_sha():
        raise G.SceneError("inventory was pinned for another skeleton, pin and audit again")
    if not data["sources_sha256"] or not data["working_files_sha256"]:
        raise G.SceneError("inventory does not name its source files")
    stale = motion_sources.changed(data["sources_sha256"]) + _files_changed(data["working_files_sha256"])
    if stale:
        raise G.SceneError(
            f"{len(stale)} source files changed since the audit: {G._names(stale)}. "
            "Export, pin and audit again"
        )
    return data


def _method_sha(scene: str, data) -> str:
    """Exact method digest matching tools.working_hand.motion._method_sha."""
    return G._sha([
        ALLOW_SCHEMA,
        G._method_sha(scene, data),
        data["manifest_sha256"],
        data["working_files_sha256"],
        motion_sources.file_sha(MOTION_FILE),
    ])


def allowlist() -> dict:
    """The list written for this hand, or SceneError. The list of the Plate hand is never read."""
    try:
        data = json.loads(ALLOWLIST.read_text())
    except OSError as exc:
        raise G.SceneError("the working hand has no motion allowlist, run its audit") from exc
    if data.get("schema") != ALLOW_SCHEMA or data.get("variant") != VARIANT:
        raise G.SceneError(f"not an allowlist of the working hand: {data.get('schema')!r}")
    now = pinned()
    if data["inventory_sha256"] != G._sha(now):
        raise G.SceneError("allowlist was made for another export, run the audit again")
    if data["method_sha256"] != _method_sha(data["scene_sha256"], now):
        raise G.SceneError("allowlist was made with other gaps or another method, run the audit again")
    from slim.reach import paths

    for row in paths.load_table(verify_endpoints=False)["paths"]:
        entry = data["moves"].get(row["id"])
        if entry and entry["verdict"] == "clear" and entry["waypoints_sha256"] == G._waypoint_sha(row):
            why = G._plate_refusal(tuple(tuple(w["q_deg"]) for w in row["waypoints"]))
            if why:
                raise G.SceneError(f"allowlist calls {row['id']} clear, but {why}")
    return data


def staged_move(start: str, end: str, *, fan: str = "slim") -> dict:
    """A `slim.reach` path, only if it was checked clear on the working hand."""
    from slim import reach

    listed, row = allowlist()["moves"], reach.get_path(start, end, fan=fan)
    stored = ">".join(reversed(row["id"].split(">"))) if row["reversed"] else row["id"]
    forward = dict(row, waypoints=row["waypoints"][::-1]) if row["reversed"] else row
    entry = listed.get(stored)
    if entry is None:
        raise KeyError(f"{row['id']} is not on the checked list")
    if entry["verdict"] != "clear":
        raise KeyError(f"{row['id']} was checked and refused, {entry['cause']}: {'; '.join(entry['reasons'])}")
    if entry["waypoints_sha256"] != G._waypoint_sha(forward):
        raise G.SceneError(f"{row['id']}: waypoints changed since they were checked")
    return dict(row, guard=entry)
