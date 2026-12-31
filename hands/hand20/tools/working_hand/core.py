"""Compose, export and prove the exposed working hand. All lengths in mm.

412 parts of the bare `mechanism` build, unchanged, and the four fingertip cups of the Plate build.
The shared builders and the shared exporter do the work. This file selects parts and proves every one
of them against a matched pair of parent exports: one bare, one Plate, same pose, same source files.
The caller names both parents and the SHA-256 of their manifests. No file hash is stored here.
"""
from __future__ import annotations

import csv
from dataclasses import dataclass
from hashlib import sha256
import json
from numbers import Real
from pathlib import Path
import re
from tempfile import TemporaryDirectory

import numpy as np

from handcad.assembly import Component
from handcad.export import SCHEMA, Project
from handcad.export import export as write
from slim import assembly, mechanical_digits, profile
from slim.architecture import motion_guard, motion_sources
from slim.export import SLIM
from tools.tip_study.core import BARE_GUARD_SCREW_SPEC, GUARD_SCREW_IDS, PLATE_GUARD_SCREW_SPEC, _matches_guard_spec

PROOF_SCHEMA = "hand20.working_hand.v2"
VARIANT = "working"                      # neither `mechanism` nor `mechanical`, so no reader takes it for one
POSES = ("neutral", "hero")
CUPS = {f"plate_{f}_dip_cup": f"{f}_dip" for f in profile.FINGERS}
THUMB_PAD = "thumb_ip_pad"               # the bare hand's own cast contact, nothing is added there
MODULES = (*assembly.MECHANISM, "fingertip_cups")
# Parts of each parent, and the SHA-256 of its sorted "name link" lines. Changes only when a part is
# added, removed, renamed or moved to another link, never with its shape.
PART_IDS = {
    "mechanism": (412, "c2505e9a7a862f3bef776fe2c364d8a5deeeeb58b83ac8898ed1facc662ac91d"),
    "mechanical": (443, "3915d6bb9ac1f23b6ad81ad3bd12b135a24dd0fd95c0b88c953852e85200deb3"),
}
BOM_FIELDS = ("name", "quantity", "sku", "process", "material", "group", "link", "stl")
MOTION = {
    "audited": False,
    "inherits_motion_pins": False,
    "plate_curl_gap_mm": motion_guard.PLATE_CURL_GAP,
    "rule": "The cups are on, so the Plate curl rule applies, not the bare one. Results of the bare or the "
            "Plate hand are not results for this one.",
}


class ProofError(ValueError):
    """The hand is not exactly the parts of its two parents."""


def _file(path: Path) -> str:
    return sha256(Path(path).read_bytes()).hexdigest()


def _json(path: Path) -> dict:
    return json.loads(Path(path).read_text())


def _stop(errors, label=""):
    if errors:
        more = f"; and {len(errors) - 8} more" if len(errors) > 8 else ""
        raise ProofError(label + "; ".join(errors[:8]) + more)


def _names(names) -> str:
    names = sorted(names)
    return ", ".join(names[:6]) + (f" and {len(names) - 6} more" if len(names) > 6 else "")


def _set_errors(names, want) -> list[str]:
    names, out = list(names), []
    for label, bad in (("missing", set(want) - set(names)), ("not allowed", set(names) - set(want)),
                       ("repeated", {n for n in names if names.count(n) > 1})):
        if bad:
            out.append(f"{label}: {_names(bad)}")
    return out


def part_ids(rows) -> tuple[int, str]:
    lines = sorted(f"{r['name']} {r['link']}" for r in rows)
    return len(lines), sha256("\n".join(lines).encode()).hexdigest()


def _same(a, b) -> bool:
    """Equal data. Measured numbers may differ in the last digits, nothing else may."""
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_same(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(map(_same, a, b))
    if isinstance(a, float) or isinstance(b, float):
        return (isinstance(a, Real) and isinstance(b, Real) and not isinstance(a, bool) and not isinstance(b, bool)
                and bool(np.isclose(a, b, rtol=1e-6, atol=1e-6)))
    return type(a) is type(b) and a == b


def _changed(a, b) -> list[str]:
    """Fields of two manifest rows that differ. Declared data must be equal to the last digit."""
    return sorted(k for k in {*a, *b} if k not in a or k not in b
                  or (a[k] != b[k] if k == "meta" else not _same(a[k], b[k])))


# ---- composition -----------------------------------------------------------
def cups():
    """The four cups from the live Plate builder. Their nails are left out."""
    out = []
    for name, joint in CUPS.items():
        found = [p for p in mechanical_digits.tip_parts(joint) if p.name == name]
        if len(found) != 1:
            raise ProofError(f"expected one {name}, the builder returned {len(found)}")
        out += found
    return out


class _Assembly:
    """What the shared exporter asks an assembly for."""

    GROUPS = assembly.GROUPS

    @staticmethod
    def selection(variant=VARIANT, modules=None):
        if variant != VARIANT or modules not in (None, "all", ["all"], ("all",), MODULES):
            raise ValueError("the working hand is exported whole")
        return MODULES

    @staticmethod
    def components(variant, pose, modules, *, cache=None, errors=None):
        _Assembly.selection(variant, modules)
        bare = assembly.components("mechanism", pose, None, cache=cache, errors=errors)
        return sorted((*bare, *(Component(p, False) for p in cups())), key=lambda c: c.part.name)


# ---- the files of any export -------------------------------------------------
def _glb_names(path: Path) -> list[str]:
    raw = Path(path).read_bytes()
    if raw[:4] != b"glTF" or raw[16:20] != b"JSON":
        raise ProofError(f"{path.name}: not a GLB")
    tree = json.loads(raw[20:20 + int.from_bytes(raw[12:16], "little")])
    return [n["name"] for n in tree["nodes"] if "mesh" in n]


def _head(variant: str, pose: str) -> dict:
    """What a complete export of this checkout must say about itself."""
    modules = MODULES if variant == VARIANT else assembly.selection(variant)
    return json.loads(json.dumps(dict(
        SLIM.extra, schema=SCHEMA, variant=variant, module="all", modules=list(modules), pose=pose, diagnostic=False,
        errors=[], units="mm", glb_units="m", step="assembly.step", glb="assembly.glb",
        skeleton_sha256=motion_guard.profile_sha(), joint_degrees=profile.pose(pose),
        world_from_body={k: v.tolist() for k, v in profile.frames(pose).items()})))


def _file_errors(root: Path, m: dict, variant: str, pose: str) -> list[str]:
    """Header, meshes, BOM, GLB and STEP record of one export, read back from its files."""
    want = _head(variant, pose)
    want.pop("not_checked")
    errors = [f"{k} is not that of a complete {variant} export at {pose} from this checkout"
              for k, v in want.items() if not _same(m.get(k), v)]
    rows, frames = m.get("parts", []), want["world_from_body"]
    names = [r["name"] for r in rows]
    if len(set(names)) != len(names):
        errors.append("a part name is repeated")
    for r in rows:
        path = root / r["stl"]
        if Path(r["stl"]).as_posix() not in (f"stl/{r['name']}.stl", f"reference/{r['name']}.stl") or not path.is_file():
            errors.append(f"{r['name']}: no mesh file")
        elif _file(path) != r["stl_sha256"]:
            errors.append(f"{r['name']}: mesh file differs from its manifest")
        if not _same(r["world_from_stl"], frames.get(r["link"])) or not _same(r["body_from_stl"], np.eye(4).tolist()):
            errors.append(f"{r['name']}: not on its link frame")
    lines = [{k: r[k] for k in BOM_FIELDS} for r in rows]
    if _json(root / "bom.json")["items"] != lines:
        errors.append("bom.json differs from the manifest")
    with (root / "bom.csv").open(newline="") as stream:
        if list(csv.DictReader(stream)) != [{k: "" if v is None else str(v) for k, v in line.items()} for line in lines]:
            errors.append("bom.csv differs from the manifest")
    errors += [f"GLB {e}" for e in _set_errors(_glb_names(root / "assembly.glb"), names)]
    solids = sum(r["solids"] for r in rows)
    if (m.get("step_readback") or {}).get("solids") != solids or not (root / "assembly.step").is_file():
        errors.append(f"no STEP with a readback of {solids} solids")
    return errors


# ---- the parents -------------------------------------------------------------
@dataclass(frozen=True)
class Parents:
    pose: str
    bare: dict               # name -> manifest row
    plate: dict
    sha256: dict             # manifest digests, as supplied and checked
    sources: dict            # the Plate export's own table of source files
    versions: dict
    wire_stamp: str

    @property
    def expected(self) -> dict:
        return {**self.bare, **{n: self.plate[n] for n in CUPS}}


def _parent(root: Path, variant: str, digest: str, pose: str) -> dict:
    label = f"{'bare' if variant == 'mechanism' else 'Plate'} parent: "
    if not re.fullmatch(r"[0-9a-f]{64}", str(digest)):
        raise ProofError(f"{label}give the full SHA-256 of its manifest.json, 64 lower-case hex digits")
    raw = (Path(root) / "manifest.json").read_bytes()
    if sha256(raw).hexdigest() != digest:
        raise ProofError(f"{label}manifest.json does not have the SHA-256 you gave")
    m = json.loads(raw)
    errors = _file_errors(Path(root), m, variant, pose)
    if part_ids(m["parts"]) != PART_IDS[variant]:
        errors.append(f"not the {PART_IDS[variant][0]} known parts and links")
    _stop(errors, label)
    return m


def _source_errors(recorded) -> list[str]:
    if not recorded:
        return ["Plate parent: does not name its source files, or one changed while it was built"]
    changed = motion_sources.changed(recorded)
    return [f"source files differ from those of the Plate parent: {_names(changed)}"] if changed else []


def _wire_stamp() -> str:
    """Stamp of the solved wires in this checkout. The table of source files ties the parents to them."""
    from slim.wiring import shapes, simulate
    try:
        shapes.world()
    except RuntimeError as exc:
        raise ProofError(str(exc)) from exc
    return simulate.stamp()


def load_parents(bare: Path, bare_sha256: str, plate: Path, plate_sha256: str, pose="neutral") -> Parents:
    """Read a matched pair, or raise. Both must be complete exports of this checkout at this pose."""
    check_pose(pose)
    b = _parent(bare, "mechanism", bare_sha256, pose)
    p = _parent(plate, "mechanical", plate_sha256, pose)
    errors = _source_errors(p.get("sources_sha256"))
    if b["versions"] != p["versions"]:
        errors.append("the parents were built with other package versions")
    rb, rp = ({r["name"]: r for r in m["parts"]} for m in (b, p))
    if set(rb) - set(rp) or set(CUPS) - set(rp) or set(CUPS) & set(rb):
        raise ProofError("the parents are not a bare hand and the same hand with its Plate cover")
    # The Plate export names its source files, the bare one does not. It is held by every part they share.
    differ = {n for n in rb if _changed(rb[n], rp[n])}
    if differ - set(GUARD_SCREW_IDS):
        errors.append(f"the parents hold different bare parts: {_names(differ - set(GUARD_SCREW_IDS))}")
    for n in GUARD_SCREW_IDS:
        if not _matches_guard_spec(rb[n], BARE_GUARD_SCREW_SPEC) or not _matches_guard_spec(rp[n], PLATE_GUARD_SCREW_SPEC):
            errors.append(f"{n}: not the bare and the Plate guard screw")
    for n in CUPS:
        if (rp[n]["process"], rp[n]["material"]) != (mechanical_digits.CUP_PROCESS, mechanical_digits.CUP_MATERIAL):
            errors.append(f"{n}: is {rp[n]['process']} {rp[n]['material']!r}, not the declared cup material")
    pad = rb.get(THUMB_PAD, {})
    if pad.get("process") != "cast" or "elastomer" not in pad.get("material", ""):
        errors.append(f"the bare hand has no cast {THUMB_PAD}")
    _stop(errors)
    return Parents(pose, rb, rp, {"bare": bare_sha256, "plate": plate_sha256}, p["sources_sha256"], b["versions"],
                   _wire_stamp())


# ---- before anything is written ----------------------------------------------
def check_pose(pose: str) -> None:
    """The bare screen and the stricter Plate curl rule. A quiet screen is not a clearance."""
    if pose not in POSES:
        raise ProofError(f"pose {pose!r} is not one of {', '.join(POSES)}")
    _stop([*profile.motion_warnings(pose), *motion_guard.plate_warnings(pose)])


def check_parts(sources, want: dict) -> list[str]:
    """The right parts, on the right links, with nothing altered."""
    errors = _set_errors((s.part.name for s in sources), want)
    for s in sources:
        p, row = s.part, want.get(s.part.name)
        if row is None:
            continue
        live = dict(link=p.link, group=p.group, process=p.process, material=p.material, color=p.color,
                    meta=json.loads(json.dumps(p.meta)), pose_mode="posed_world" if s.posed_world else "rigid")
        bad = [k for k, v in live.items() if row[k] != v]
        if bad:
            errors.append(f"{p.name}: {', '.join(bad)} differ from the parent")
        # The other parts are held by their mesh hash afterwards. A swapped cup is worth stopping for now.
        elif p.name in CUPS and not _same(float(p.shape.Volume(1e-6)), row["volume_mm3"]):
            errors.append(f"{p.name}: not the cup shape of the parent")
    return errors


# ---- proof of a written export -----------------------------------------------
def prove(root: Path, parents: Parents) -> dict:
    """Compare an export with its parents, part by part and file by file."""
    root, want = Path(root), parents.expected
    m = _json(root / "manifest.json")
    errors = _file_errors(root, m, VARIANT, parents.pose)
    errors += _source_errors(parents.sources)
    if "sources_sha256" in m:
        errors.append("carries the Plate source table, which would let a motion audit take it for a Plate hand")
    if m.get("motion") != MOTION or m.get("versions") != parents.versions:
        errors.append("motion policy or package versions differ")
    errors += _set_errors((r["name"] for r in m["parts"]), want)
    for r in m["parts"]:
        bad = _changed(r, want[r["name"]]) if r["name"] in want else ()
        if bad:
            errors.append(f"{r['name']}: {', '.join(bad)} differ from the parent")
    _stop(errors)
    rows = {r["name"]: r for r in m["parts"]}
    return {
        "schema": PROOF_SCHEMA, "variant": VARIANT, "pose": parents.pose, "parts": len(rows),
        "solids": sum(r["solids"] for r in rows.values()), "manifest_sha256": _file(root / "manifest.json"),
        "parents": {"bare_manifest_sha256": parents.sha256["bare"], "plate_manifest_sha256": parents.sha256["plate"],
                    "skeleton_sha256": m["skeleton_sha256"], "wire_stamp": parents.wire_stamp,
                    "sources_table_sha256": sha256(json.dumps(parents.sources, sort_keys=True).encode()).hexdigest()},
        "proof": {"identical_to_bare": len(rows) - len(CUPS), "identical_to_plate": len(CUPS), "altered": 0,
                  "removed": 0, "compared": "every manifest field, mesh bytes, BOM line and placement"},
        "contacts": {n: {"link": rows[n]["link"], "process": rows[n]["process"], "material": rows[n]["material"],
                         "stl_sha256": rows[n]["stl_sha256"], "from": "bare" if n == THUMB_PAD else "plate",
                         "mounted_on": "thumb_ip_tip" if n == THUMB_PAD else f"{CUPS[n]}_tip"}
                     for n in (*CUPS, THUMB_PAD)},
        "motion": MOTION,
    }


def _write_delta(path: Path, rows) -> None:
    """What to add to the bare BOM. Nothing is removed or replaced."""
    fields = ("change", "name", "quantity", "process", "material", "link", "mounted_on", "volume_mm3", "stl")
    with path.open("w", newline="") as stream:
        out = csv.DictWriter(stream, fields, lineterminator="\n")
        out.writeheader()
        for name, joint in CUPS.items():
            r = rows[name]
            out.writerow({"change": "add", "mounted_on": f"{joint}_tip", "volume_mm3": round(r["volume_mm3"], 2),
                          **{k: r[k] for k in ("name", "quantity", "process", "material", "link", "stl")}})


def _sums(root: Path) -> str:
    files = sorted(p for p in root.rglob("*") if p.is_file() and p.name != "SHA256SUMS")
    return "".join(f"{_file(p)}  {p.relative_to(root).as_posix()}\n" for p in files)


def verify(root: Path, parents: Parents) -> dict:
    """Prove a finished export again, with its proof files and checksums. Builds no CAD."""
    root = Path(root)
    proof = prove(root, parents)
    if _json(root / "working_hand.json") != proof:
        raise ProofError("working_hand.json does not describe this export and these parents")
    if (root / "SHA256SUMS").read_text() != _sums(root):
        raise ProofError("files differ from SHA256SUMS")
    return proof


# ---- export ----------------------------------------------------------------
def project(parents: Parents) -> Project:
    def check(sources, modules):
        return [*assembly.check(sources, assembly.MECHANISM), *check_parts(sources, parents.expected)]

    extra = {**SLIM.extra, "motion": MOTION, "not_checked": [
        *SLIM.extra["not_checked"], "cup retention, stretch, wear and grip", "motion of this 416-part hand"]}
    return Project(assembly=_Assembly, skeleton=profile, package="slim", title="hand20_slim", check=check, extra=extra)


def build(out: Path, parents: Parents) -> dict:
    """Export, prove, and only then move the result to `out`, which must be new or empty."""
    out = Path(out).expanduser().absolute()
    if out.is_symlink() or (out.exists() and (not out.is_dir() or any(out.iterdir()))):
        raise ProofError(f"{out} is not an empty directory")
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out.parent, prefix=".working-hand-") as tmp:
        ready = Path(tmp) / "ready"
        manifest = write(ready, VARIANT, None, parents.pose, project=project(parents))
        proof = prove(ready, parents)            # also stops if a source file changed during the build
        _write_delta(ready / "bom_delta.csv", {r["name"]: r for r in manifest["parts"]})
        (ready / "working_hand.json").write_text(json.dumps(proof, indent=2, sort_keys=True) + "\n")
        (ready / "SHA256SUMS").write_text(_sums(ready))
        verify(ready, parents)
        if out.exists():
            out.rmdir()
        ready.rename(out)
    return proof
