"""Fail-closed, revision-agnostic integration of slim.architecture.motion_guard for tools/rig.

Makes ZERO hardcoded assumptions about total part counts (e.g. 412/446), route
counts (e.g. 42/44), or specific refused path names. All expectations are derived
dynamically from the active `motion_guard.pinned()` inventory and `motion_guard.allowlist()`.

Supports EITHER/OR strict inventory binding:
  - Full Plate (`mechanical`) export -> must match `motion_guard.pinned()` 100%,
    yielding `plate_audited_geometry`.
  - Bare (`mechanism`) export -> must match an independently pinned companion
    `bare_inventory.json` (`hand20.rig.bare_inventory.v1`) 100% (covering bare
    fastener differences and host OCCT STL hashes), yielding
    `bare_pinned_visual_not_plate_assured`.

  - 416-part working hand (`working`) export -> must be the one manifest pinned by
    `tools.working_hand.motion`, yielding `working_hand_416_audited_geometry`. Its list is
    never used for a Plate or bare hand, and theirs never for it.

Runs natively inside ordinary CPython and stock headless Blender 5.3.1 Python (NumPy-only).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path
from typing import Mapping

BARE_PIN_SCHEMA = "hand20.rig.bare_inventory.v1"
GUARDS = ("plate", "working")
PROJECT_PACKAGES = ("handcad", "slim", "tools")


def _load_guard(project_root: Path | None = None):
    if project_root is not None and str(project_root) not in sys.path:
        sys.path.insert(0, str(project_root))
    from slim import profile as P  # noqa: E402
    from slim import reach  # noqa: E402
    from slim.architecture import motion_guard as G  # noqa: E402

    return P, reach, G


class _BlenderWorkingGuard:
    """Fail-closed reader of the tools.working_hand.motion pin and list, for a Python without CadQuery.

    Same refusals as the real `pinned`, `allowlist` and `staged_move`. `identity_errors` is shorter, because
    `verify_export_against_inventory` also wants the exact pinned manifest. It can never write a pin or a list.
    """

    PIN_SCHEMA = "hand20.working_hand.motion_inventory.v1"
    ALLOW_SCHEMA = "hand20.working_hand.motion_allowlist.v1"

    def __init__(self, project_root: Path, G, reach):
        self.root = Path(project_root)
        self.G = G
        self.reach = reach
        self.wh_dir = self.root / "tools/working_hand"
        self.inv_path = self.wh_dir / "motion_inventory.json"
        self.allow_path = self.wh_dir / "motion_allowlist.json"

    def _file_sha(self, rel: str) -> str:
        return hashlib.sha256((self.root / rel).read_bytes()).hexdigest()

    def inventory(self, manifest: Mapping) -> dict:
        rows = self.G.inventory(manifest)
        return {p["name"]: [*rows[p["name"]], p["process"], p["material"], p["sku"]] for p in manifest["parts"]}

    def identity_errors(self, m: Mapping) -> list[str]:
        errs = []
        if m.get("variant") != "working":
            errs.append(f"variant is {m.get('variant')!r}, not 'working'")
        if m.get("pose") != "neutral" or m.get("diagnostic") or m.get("errors"):
            errs.append("export is not a clean neutral non-diagnostic working hand")
        if "sources_sha256" in m:
            errs.append("export carries Plate sources_sha256")
        if (m.get("motion") or {}).get("inherits_motion_pins") is not False:
            errs.append("export motion.inherits_motion_pins must be false")
        return errs

    def _read(self, path: Path) -> dict:
        try:
            return json.loads(path.read_text())
        except OSError as exc:
            raise self.G.SceneError(f"the working hand has no {path.name}") from exc

    def _method_sha(self, scene: str, pin: Mapping) -> str:
        return self.G._sha([
            self.ALLOW_SCHEMA, self.G._method_sha(scene, pin), pin["manifest_sha256"],
            pin["working_files_sha256"], self._file_sha("tools/working_hand/motion.py"),
        ])

    def pinned(self) -> dict:
        from slim.architecture import motion_sources  # noqa: E402
        data = self._read(self.inv_path)
        if data.get("schema") != self.PIN_SCHEMA or data.get("variant") != "working":
            raise self.G.SceneError(f"not a working-hand motion inventory: {data.get('schema')!r}")
        if data["skeleton_sha256"] != self.G.profile_sha():
            raise self.G.SceneError("working-hand inventory was pinned for another skeleton")
        if not data.get("sources_sha256") or not data.get("working_files_sha256"):
            raise self.G.SceneError("working-hand inventory missing source hashes")
        stale = motion_sources.changed(data["sources_sha256"]) + sorted(
            k for k, v in data["working_files_sha256"].items() if motion_sources.file_sha(self.root / k) != v
        )
        if stale:
            raise self.G.SceneError(f"{len(stale)} source files changed since working-hand audit: {stale[:5]}")
        return data

    def allowlist(self) -> dict:
        data = self._read(self.allow_path)
        if data.get("schema") != self.ALLOW_SCHEMA or data.get("variant") != "working":
            raise self.G.SceneError(f"not a working-hand motion allowlist: {data.get('schema')!r}")
        now = self.pinned()
        if data["inventory_sha256"] != self.G._sha(now):
            raise self.G.SceneError("working-hand allowlist was made for another export")
        if data["method_sha256"] != self._method_sha(data["scene_sha256"], now):
            raise self.G.SceneError("working-hand allowlist was made with other gaps or another method")
        for pid in self.reach.list_paths():
            row, entry = self.reach.get_path(*pid.split(">")), data["moves"].get(pid)
            if entry and entry["verdict"] == "clear" and entry["waypoints_sha256"] == self.G._waypoint_sha(row):
                why = self.G._plate_refusal(tuple(tuple(w["q_deg"]) for w in row["waypoints"]))
                if why:
                    raise self.G.SceneError(f"working-hand allowlist calls {pid} clear, but {why}")
        return data

    def staged_move(self, start: str, end: str, *, fan: str = "slim") -> dict:
        listed = self.allowlist()["moves"]
        row = self.reach.get_path(start, end, fan=fan)
        stored = ">".join(reversed(row["id"].split(">"))) if row["reversed"] else row["id"]
        forward = dict(row, waypoints=row["waypoints"][::-1]) if row["reversed"] else row
        entry = listed.get(stored)
        if entry is None:
            raise KeyError(f"{row['id']} is not on the working-hand allowlist")
        if entry["verdict"] != "clear":
            raise KeyError(f"{row['id']} refused on working hand ({entry['cause']})")
        if entry["waypoints_sha256"] != self.G._waypoint_sha(forward):
            raise self.G.SceneError(f"{row['id']}: waypoints changed since working-hand audit")
        return dict(row, guard=entry)


def _load_working_guard(project_root: Path | None = None):
    """The real working-hand guard, or its reader where a CAD package is not installed.

    Only a package from outside the project may be missing. A project file that does not import is an
    error, never a reason to go on with the reader.
    """
    P, reach, G = _load_guard(project_root)
    try:
        from tools.working_hand import motion as WM  # noqa: E402
        return P, reach, G, WM
    except ModuleNotFoundError as exc:
        if (exc.name or "tools").split(".")[0] in PROJECT_PACKAGES:
            raise
        root = Path(project_root) if project_root is not None else Path(__file__).resolve().parents[2]
        return P, reach, G, _BlenderWorkingGuard(root, G, reach)


def load_named_guard(guard: str, project_root: Path | None = None):
    """(profile, reach, motion_guard, the module holding the pin and list of `guard`)."""
    if guard not in GUARDS:
        raise ValueError(f"guard must be one of {GUARDS}, got {guard!r}")
    if guard == "working":
        return _load_working_guard(project_root)
    P, reach, G = _load_guard(project_root)
    return P, reach, G, G


def _sha(data) -> str:
    raw = data if isinstance(data, bytes) else json.dumps(data, sort_keys=True).encode()
    return hashlib.sha256(raw).hexdigest()


def inspect_allowlist_status(project_root: Path | None = None) -> dict:
    """Dynamically classify every published slim.reach path against the active allowlist.

    Detects stale waypoints (hash mismatch vs allowlist) independently of verdict.
    """
    _, reach, G = _load_guard(project_root)
    allow = G.allowlist()
    moves = allow["moves"]
    clear, refused, stale, unlisted = [], [], [], []
    for pid in reach.list_paths():
        a, b = pid.split(">")
        row = reach.get_path(a, b)
        entry = moves.get(pid)
        if entry is None:
            unlisted.append(pid)
            continue
        if entry["waypoints_sha256"] != G._waypoint_sha(row):
            stale.append(pid)
        elif entry["verdict"] == "clear":
            clear.append(pid)
        else:
            refused.append(pid)
    return {
        "skeleton_sha256": G.profile_sha(),
        "total_paths": len(clear) + len(refused) + len(stale) + len(unlisted),
        "clear": sorted(clear),
        "refused": sorted(refused),
        "stale": sorted(stale),
        "unlisted": sorted(unlisted),
    }


def pin_bare_inventory(export_dir: Path, out_path: Path, project_root: Path | None = None) -> dict:
    """Author a companion bare inventory from one strict `--final` mechanism export.

    Derives expected bare part names dynamically as the non-`plate_*` subset of
    `motion_guard.pinned()["parts"]`, verifies every STL byte hash on disk, and
    stores zero absolute paths.
    """
    _, _, G = _load_guard(project_root)
    pin = G.pinned()
    G.allowlist()

    export_dir = Path(export_dir)
    m = json.loads((export_dir / "manifest.json").read_text())
    if m.get("diagnostic") or m.get("errors"):
        raise G.SceneError("refusing to pin diagnostic or failed export")
    if m.get("variant") != "mechanism":
        raise G.SceneError(f"bare inventory requires variant='mechanism', got {m.get('variant')!r}")
    if m.get("skeleton_sha256") != G.profile_sha():
        raise G.SceneError("export skeleton_sha256 does not match active profile")

    exp_inv = G.inventory(m)
    expected_bare_names = {n for n in pin["parts"] if not n.startswith("plate_")}
    if set(exp_inv) != expected_bare_names:
        extra = sorted(set(exp_inv) - expected_bare_names)[:5]
        missing = sorted(expected_bare_names - set(exp_inv))[:5]
        raise G.SceneError(f"bare part set mismatch (extra={extra}, missing={missing})")

    for part in m["parts"]:
        stl_path = export_dir / part["stl"]
        if not stl_path.is_file():
            raise G.SceneError(f"missing STL on disk: {part['stl']}")
        if _sha(stl_path.read_bytes()) != part["stl_sha256"]:
            raise G.SceneError(f"STL bytes differ from manifest for {part['name']}")

    bare_doc = {
        "schema": BARE_PIN_SCHEMA,
        "skeleton_sha256": m["skeleton_sha256"],
        "plate_inventory_sha256": _sha(pin),
        "variant": "mechanism",
        "parts_count": len(exp_inv),
        "columns": ["link", "group", "pose_mode", "role", "stl_sha256"],
        "note": (
            "Companion bare mechanism inventory pinned independently from a validated "
            "--final mechanism export. Visual kinematic study only — NOT Plate-cover assurance."
        ),
        "parts": dict(sorted(exp_inv.items())),
    }
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(bare_doc, indent=1) + "\n")
    return bare_doc


def _load_bare_inventory(path: Path, G, pin: dict) -> dict:
    data = json.loads(Path(path).read_text())
    if data.get("schema") != BARE_PIN_SCHEMA:
        raise G.SceneError(f"unsupported bare inventory schema {data.get('schema')!r}")
    if data.get("skeleton_sha256") != G.profile_sha():
        raise G.SceneError("bare inventory was pinned for another skeleton")
    if data.get("plate_inventory_sha256") != _sha(pin):
        raise G.SceneError("bare inventory was pinned against another Plate inventory")
    expected_bare_names = {n for n in pin["parts"] if not n.startswith("plate_")}
    if set(data.get("parts", {})) != expected_bare_names:
        raise G.SceneError("bare inventory part names do not match the non-plate subset of pinned inventory")
    return data


def verify_export_against_inventory(
    export_manifest: Mapping,
    project_root: Path | None = None,
    *,
    bare_inventory: Path | None = None,
    manifest_sha256: str | None = None,
) -> dict:
    """Verify an export manifest against the appropriate pinned inventory (fail-closed).

    A working-hand export also needs `manifest_sha256`, the hash of its manifest.json, because its audit
    holds for that one file.
    """
    _, _, G = _load_guard(project_root)

    exp_skel = export_manifest.get("skeleton_sha256")
    if exp_skel != G.profile_sha():
        raise G.SceneError(
            f"export skeleton_sha256 {exp_skel!r} does not match active profile {G.profile_sha()!r}"
        )

    if export_manifest.get("variant") == "working":
        if bare_inventory is not None:
            raise G.SceneError("cannot verify a working-hand export against a bare companion inventory")
        _, _, _, WM = _load_working_guard(project_root)
        wpin = WM.pinned()
        wall = WM.allowlist()
        id_errs = WM.identity_errors(export_manifest)
        if id_errs:
            raise G.SceneError(f"working-hand export identity failed: {'; '.join(id_errs[:5])}")
        exp_inv = WM.inventory(export_manifest)
        ref_parts = wpin["parts"]
        unpinned = sorted(set(exp_inv) - set(ref_parts))
        missing = sorted(set(ref_parts) - set(exp_inv))
        if unpinned or missing:
            raise G.SceneError(
                f"working-hand export part mismatch (unpinned={unpinned[:5]}, missing={missing[:5]})"
            )
        tampered = [n for n, row in exp_inv.items() if list(row) != list(ref_parts[n])]
        if tampered:
            raise G.SceneError(
                f"working-hand export differs from pinned 416 inventory on {len(tampered)} parts: {sorted(tampered)[:5]}"
            )
        if len(export_manifest["parts"]) != len(ref_parts):
            raise G.SceneError("working-hand export repeats a part name")
        if manifest_sha256 != wpin["manifest_sha256"]:
            raise G.SceneError(
                f"working-hand manifest.json {manifest_sha256!r} is not the pinned one {wpin['manifest_sha256']!r}"
            )
        return {
            "schema": "hand20.rig.guard_binding.v1",
            "guard": "working",
            "skeleton_sha256": exp_skel,
            "inventory_sha256": _sha(wpin),
            "pinned_manifest_sha256": wpin["manifest_sha256"],
            "allowlist_schema": wall["schema"],
            "export_parts": len(exp_inv),
            "pinned_parts": len(ref_parts),
            "missing_plate_parts": 0,
            "qualification_boundary": "working_hand_416_audited_geometry",
            "working_assured": True,
            "plate_assured": False,
            "motor_approval": False,
            "note": (
                f"Matches full {len(ref_parts)}-part pinned working-hand inventory "
                "(412 bare mechanism + 4 cast finger cups). NOT a Plate-cover check and NOT a motor approval."
            ),
        }

    pin = G.pinned()
    allow = G.allowlist()

    exp_inv = G.inventory(export_manifest)
    has_plate = any(n.startswith("plate_") for n in exp_inv)

    if bare_inventory is not None:
        if has_plate:
            raise G.SceneError("cannot verify a Plate-covered export against a bare companion inventory")
        bare_pin = _load_bare_inventory(bare_inventory, G, pin)
        ref_parts = bare_pin["parts"]
        unpinned = sorted(set(exp_inv) - set(ref_parts))
        missing = sorted(set(ref_parts) - set(exp_inv))
        if unpinned or missing:
            raise G.SceneError(f"bare export part mismatch (unpinned={unpinned[:5]}, missing={missing[:5]})")
        tampered = [n for n, row in exp_inv.items() if list(row) != list(ref_parts[n])]
        if tampered:
            raise G.SceneError(
                f"bare export differs from companion bare inventory on {len(tampered)} parts: {sorted(tampered)[:5]}"
            )
        return {
            "schema": "hand20.rig.guard_binding.v1",
            "skeleton_sha256": exp_skel,
            "inventory_sha256": _sha(bare_pin),
            "plate_inventory_sha256": _sha(pin),
            "allowlist_schema": allow["schema"],
            "export_parts": len(exp_inv),
            "pinned_parts": len(ref_parts),
            "missing_plate_parts": len(pin["parts"]) - len(exp_inv),
            "qualification_boundary": "bare_pinned_visual_not_plate_assured",
            "plate_assured": False,
            "motor_approval": False,
            "note": (
                f"Matches companion {len(exp_inv)}-part bare inventory. Bare visual kinematic study only — "
                "NOT Plate-cover clearance assurance and NOT a motor approval."
            ),
        }

    pin_parts = pin["parts"]
    unpinned = sorted(set(exp_inv) - set(pin_parts))
    if unpinned:
        raise G.SceneError(f"export contains {len(unpinned)} unpinned parts: {unpinned[:5]}")

    tampered = [n for n, row in exp_inv.items() if list(row) != list(pin_parts[n])]
    if tampered:
        hint = (
            " (for a bare mechanism export, author and pass a companion --bare-inventory)"
            if not has_plate
            else ""
        )
        raise G.SceneError(
            f"export differs from pinned Plate inventory on {len(tampered)} parts: {sorted(tampered)[:5]}{hint}"
        )

    missing = sorted(set(pin_parts) - set(exp_inv))
    non_plate_missing = [n for n in missing if not n.startswith("plate_")]
    if non_plate_missing:
        raise G.SceneError(f"export missing {len(non_plate_missing)} non-cover parts: {non_plate_missing[:5]}")

    boundary = "plate_audited_geometry" if not missing else "bare_visual_subset_not_plate_assured"
    return {
        "schema": "hand20.rig.guard_binding.v1",
        "skeleton_sha256": exp_skel,
        "inventory_sha256": _sha(pin),
        "allowlist_schema": allow["schema"],
        "export_parts": len(exp_inv),
        "pinned_parts": len(pin_parts),
        "missing_plate_parts": len(missing),
        "qualification_boundary": boundary,
        "plate_assured": not missing,
        "motor_approval": False,
        "note": (
            f"Matches full {len(pin_parts)}-part pinned Plate inventory. NOT a motor approval."
            if not missing
            else f"Bare {len(exp_inv)}-part subset of pinned Plate inventory. NOT Plate-cover clearance assurance."
        ),
    }


def resolve_clip_transition(
    start: str,
    end: str,
    *,
    fan: str = "slim",
    project_root: Path | None = None,
    allow_kinematic_unqualified: bool = False,
    guard: str = "plate",
) -> dict:
    """Resolve one staged transition through motion_guard or working_hand.motion (fail-closed).

    Always checks waypoint hash staleness first (even when `allow_kinematic_unqualified=True`),
    so stale pre-repin paths raise `SceneError` rather than silently passing.
    """
    _, reach, G, source = load_named_guard(guard, project_root)
    allow = source.allowlist()["moves"]
    clear_label = f"{guard}_allowlist_clear"
    row = reach.get_path(start, end, fan=fan)
    stored = ">".join(reversed(row["id"].split(">"))) if row["reversed"] else row["id"]
    forward = dict(row, waypoints=row["waypoints"][::-1]) if row["reversed"] else row
    entry = allow.get(stored)
    if entry is None:
        raise KeyError(f"{row['id']} is not on the audited allowlist")
    if entry["waypoints_sha256"] != G._waypoint_sha(forward):
        raise G.SceneError(f"{row['id']}: waypoints changed since allowlist audit (repin required)")

    if not allow_kinematic_unqualified:
        guarded = source.staged_move(start, end, fan=fan)
        return dict(
            guarded,
            qualification_status=clear_label,
            working_assured=(guard == "working"),
            plate_assured=(guard == "plate"),
            motor_approval=False,
        )

    is_clear = entry["verdict"] == "clear"
    return dict(
        row,
        guard=entry,
        qualification_status=clear_label if is_clear else "unqualified_kinematic_only",
        working_assured=(guard == "working" and is_clear),
        plate_assured=(guard == "plate" and is_clear),
        motor_approval=False,
    )


def verify_motion_plan(
    plan: Mapping,
    project_root: Path | None = None,
    *,
    allow_kinematic_unqualified: bool = False,
    guard: str | None = None,
) -> dict:
    """Fail-closed verification of a staged motion.json clip plan against motion_guard or working_hand.motion.

    `guard` is the list the caller needs. A plan that names another one is refused. Without it the plan's
    own name counts, and a plan from before the working hand is a Plate plan.
    """
    declared = plan.get("guard")
    if declared is None and plan.get("allowlist_schema") == _BlenderWorkingGuard.ALLOW_SCHEMA:
        declared = "working"
    use = guard or declared or "plate"
    P, _, G, source = load_named_guard(use, project_root)
    if declared not in (None, use):
        raise G.SceneError(f"motion plan was made with the {declared!r} guard, this hand needs {use!r}")
    pin, allow = source.pinned(), source.allowlist()
    clear_label = f"{use}_allowlist_clear"
    moves_table = allow["moves"]
    joints = list(P.JOINTS)

    if "skeleton_sha256" in plan and plan["skeleton_sha256"] != G.profile_sha():
        raise G.SceneError("motion plan skeleton_sha256 does not match active profile")
    if "inventory_sha256" in plan and plan["inventory_sha256"] != _sha(pin):
        raise G.SceneError("motion plan inventory_sha256 does not match active pinned inventory")

    moves = plan.get("moves", [])
    if not moves or not all("path_id" in m and "deg" in m for m in moves):
        raise G.SceneError("motion plan missing explicit staged path_id/deg waypoint segments")

    start_spec = plan["start"]
    cur_q = P.pose(start_spec) if isinstance(start_spec, str) else {j: float(start_spec[j]) for j in joints}

    groups: list[tuple[str, list[dict]]] = []
    for m in moves:
        pid = m["path_id"]
        if not groups or groups[-1][0] != pid:
            groups.append((pid, [m]))
        else:
            groups[-1][1].append(m)

    checked, refused_found = [], []
    for pid, segs in groups:
        wps_q = [[round(float(cur_q[j]), 6) for j in joints]]
        for seg in segs:
            nxt = {j: float(seg["deg"][j]) for j in joints}
            wps_q.append([round(nxt[j], 6) for j in joints])
            cur_q = nxt

        rev_pid = ">".join(reversed(pid.split(">")))
        if pid in moves_table:
            entry, forward_q = moves_table[pid], wps_q
        elif rev_pid in moves_table:
            entry, forward_q = moves_table[rev_pid], list(reversed(wps_q))
        else:
            raise KeyError(f"transition {pid!r} is not on the audited allowlist")

        actual_sha = _sha(forward_q)
        if actual_sha != entry["waypoints_sha256"]:
            raise G.SceneError(f"transition {pid!r} waypoint vectors tampered/stale")

        verdict = entry["verdict"]
        if verdict != "clear":
            refused_found.append({"path_id": pid, "verdict": verdict, "cause": entry["cause"], "reasons": entry["reasons"]})
            if not allow_kinematic_unqualified:
                raise KeyError(f"transition {pid!r} is refused by motion_guard ({entry['cause']})")

        checked.append({
            "path_id": pid,
            "verdict": verdict,
            "waypoints_sha256": actual_sha,
            "qualification_status": clear_label if verdict == "clear" else "unqualified_kinematic_only",
        })

    return {
        "schema": "hand20.rig.motion_plan_check.v1",
        "guard": use,
        "ok": len(refused_found) == 0,
        "skeleton_sha256": G.profile_sha(),
        "inventory_sha256": _sha(pin),
        "transitions_checked": checked,
        "refused_transitions": refused_found,
        "motor_approval": False,
    }


def main():
    p = argparse.ArgumentParser(prog="guard_bridge.py")
    sub = p.add_subparsers(dest="cmd", required=True)
    p_pin = sub.add_parser("pin-bare", help="pin companion bare inventory from --final mechanism export")
    p_pin.add_argument("--export", type=Path, required=True)
    p_pin.add_argument("--project", type=Path, required=True)
    p_pin.add_argument("--out", type=Path, required=True)
    p_stat = sub.add_parser("status", help="dynamically inspect allowlist clear/refused/stale path counts")
    p_stat.add_argument("--project", type=Path, required=True)
    a = p.parse_args()
    if a.cmd == "pin-bare":
        doc = pin_bare_inventory(a.export, a.out, a.project)
        print(f"PINNED_BARE {doc['parts_count']} parts -> {a.out.name} (sha256={_sha(doc)[:12]})")
    else:
        st = inspect_allowlist_status(a.project)
        print(json.dumps(st, indent=2))


if __name__ == "__main__":
    main()
