"""Finish the exposed working hand: one relieved little cup in, the stock one out, 415 parts byte for byte.

Reads a proven 416 export and writes a new one with its own name, variant and proof. The stock export is only read.
Nothing here is a clearance. `motion.py` checks the changed pairs.
"""
from __future__ import annotations

import csv
from hashlib import sha256
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np
import trimesh

from handcad import export as shared
from handcad.core import place
from handcad.export_mesh import write_glb, write_stl
from handcad.export_step import write_step
from slim.architecture import motion_sources
from tools.working_finish import cup, glb_bytes, step_text
from tools.working_hand import core as stock_hand

VARIANT = "working_little_relief"           # not `working`, so no reader takes it for the stock hand
SCHEMA = "hand20.working_finish.v1"
TITLE = "hand20_slim_working", f"hand20_slim_{VARIANT}"
STOCK_SHA256 = "270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d"  # R120 L8 neutral 416
# The STEP and GLB are spliced as bytes. Their contents are not hashed by manifest.json.
# The proof binds this hand to the exact two parent manifests and solved wire bank.
STOCK_FILES = {
    "working_hand.json": "0f2dccdf0235c0aad7e6f32da9d79d78d365fe7e12c9536486e8187547361afb",
    "assembly.step": "3c2bfec94d0f5ef0c38ff77b9272bb9f3b7638311201cb10ef64a5b23147d881",
    "assembly.glb": "441019c7d311b8a782b2dba4f17dd87bbaf0e0c53a344a59d22b83eb3edfdf91",
}
PART = Path("parts")                        # the relieved cup alone, in its link frame
MOTION = {
    "audited": False, "inherits_motion_pins": False, "plate_curl_gap_mm": stock_hand.MOTION["plate_curl_gap_mm"],
    "rule": "Relieved little cup. The lists of the stock 416 and the 443 hand do not name this part, so their "
            "readers refuse this export. Only the pairs of the changed cup were checked, see proof/.",
}
NOT_CHECKED = ("motion of this hand as its own pinned audit", "cup relief under load, casting or on a printed part")
WRITTEN = ("manifest.json", "bom.json", "bom.csv", "bom_delta.csv", "assembly.step", "assembly.glb", "finish.json",
           "SHA256SUMS")
GEOMETRY_FILES = ("cup.py", "core.py", "glb_bytes.py", "step_text.py")


class FinishError(ValueError):
    """The export is not the stock hand with only the little cup relieved."""


def sha(path) -> str:
    digest = sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read(path) -> dict:
    return json.loads(Path(path).read_text())


def _dump(path: Path, data) -> None:
    path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(data, indent=2, sort_keys=True, allow_nan=False) + "\n")


def _rows(manifest) -> dict:
    return {r["name"]: r for r in manifest["parts"]}


def module_files(names=GEOMETRY_FILES) -> dict:
    here = Path(__file__).resolve().parent
    return {f"tools/working_finish/{n}": motion_sources.file_sha(here / n) for n in names}


# ---- the stock hand ------------------------------------------------------------
def _check_stock(root: Path) -> None:
    if sha(Path(root) / "manifest.json") != STOCK_SHA256:
        raise FinishError("not the stock 416 export the relief belongs to")
    for name, digest in STOCK_FILES.items():
        if sha(Path(root) / name) != digest:
            raise FinishError(f"{name} is not from the selected R120 L8 working hand")


def load_stock(root: Path, parents) -> dict:
    """The selected 416 export, checked against its own two parents before use."""
    _check_stock(root)
    stock_hand.verify(root, parents)
    return read(Path(root) / "manifest.json")


def stock_cup(root: Path, row: dict) -> cq.Shape:
    """The exact solid inside the stock assembly.step, in assembly coordinates."""
    shape = cup.load(step_text.single((Path(root) / "assembly.step").read_bytes(), cup.STOCK))
    _fits_row(shape, row)
    return shape


def removed_mesh(root: Path) -> trimesh.Trimesh:
    """The material the relief takes out, in assembly coordinates."""
    _check_stock(root)
    row = _rows(read(Path(root) / "manifest.json"))[cup.STOCK]
    gone = cup._common(stock_cup(root, row), place(cup.cutter(), np.array(row["world_from_stl"])))
    vertices, faces = gone.tessellate(.01, .1)
    return trimesh.Trimesh([v.toTuple() for v in vertices], faces)


def _fits_row(shape, row):
    volume, centre = shape.Volume(1e-6), np.array(shape.Center().toTuple())
    if abs(volume - row["volume_mm3"]) > .01 or np.linalg.norm(centre - row["center_mm"]) > .001:
        raise FinishError(f"{row['name']}: the solid in the STEP is not the one of the manifest")


# ---- writing ---------------------------------------------------------------------
def _single(solid, row) -> cq.Assembly:
    """One named, coloured part, as the shared exporter adds it."""
    return cq.Assembly(name=row["name"] + "_file").add(solid, name=row["name"], color=cq.Color(row["color"]))


class _OnDisk:
    """Lets the shared STEP readback check a file that is already written."""

    def export(self, *args, **kwargs):
        pass


def _new_row(old: dict, solid, local, out: Path) -> dict:
    frame = np.array(old["world_from_stl"])
    row = json.loads(json.dumps(old)) | {"name": cup.RELIEVED, "stl": f"reference/{cup.RELIEVED}.stl",
                                         "builder": "tools.working_finish"}
    row["meta"]["relief"] = {
        "replaces": cup.STOCK, "candidate": "A2", "cylinder_radius_mm": cup.RADIUS, "x_mm": list(cup.X),
        "z_mm": list(cup.Z), "removed_mm3": cup.REMOVED, "frame": cup.LINK,
        "note": "Clears the cup from the last motor on its motor side. Not cast or loaded"}
    row["meta"]["mouth_can_radius_relieved_mm"] = cup.RADIUS
    row["volume_mm3"], row["center_mm"] = solid.Volume(1e-6), list(solid.Center().toTuple())
    row |= write_stl(out / row["stl"], local, row["volume_mm3"], False, frame)
    return row


def _delta(path: Path, old: dict, new: dict) -> None:
    fields = ("change", "name", "quantity", "process", "material", "link", "mounted_on", "volume_mm3", "stl")
    with path.open("w", newline="") as stream:
        out = csv.DictWriter(stream, fields, lineterminator="\n")
        out.writeheader()
        for change, r in (("remove", old), ("add", new)):
            out.writerow({"change": change, "mounted_on": cup.CORE, "volume_mm3": round(r["volume_mm3"], 2),
                          **{k: r[k] for k in ("name", "quantity", "process", "material", "link", "stl")}})


def _manifest(stock: dict, row: dict, readback: dict) -> dict:
    return {**stock, "variant": VARIANT, "motion": MOTION, "step_readback": readback,
            "parts": [row if r["name"] == cup.STOCK else r for r in stock["parts"]],
            "not_checked": [*stock["not_checked"], *NOT_CHECKED],
            "derived_from": {"variant": stock["variant"], "manifest_sha256": STOCK_SHA256,
                             "replaced": {cup.STOCK: cup.RELIEVED}}}


def build(stock_root: Path, parents, out: Path) -> dict:
    """Cut, splice, check, and only then move the result to `out`, which must be new or empty."""
    stock_root, out = Path(stock_root), Path(out).expanduser().absolute()
    if out.is_symlink() or (out.exists() and (not out.is_dir() or any(out.iterdir()))):
        raise FinishError(f"{out} is not an empty directory")
    stock = load_stock(stock_root, parents)
    old = _rows(stock)[cup.STOCK]
    frame = np.array(old["world_from_stl"])
    source = stock_cup(stock_root, old)
    solid, faces = cup.cut(source, frame)
    local = place(solid, np.linalg.inv(frame))
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out.parent, prefix=".working-finish-") as tmp:
        ready, one = Path(tmp) / "ready", Path(tmp) / "one"
        (ready / PART).mkdir(parents=True)
        one.mkdir()
        for name in ("stl", "reference"):
            shutil.copytree(stock_root / name, ready / name, ignore=shutil.ignore_patterns(f"{cup.STOCK}.stl"))
        row = _new_row(old, solid, local, ready)
        # The part alone, in its link frame, as STEP and STL.
        write_step(ready / PART / f"{cup.RELIEVED}.step", _single(local, row),
                   [row | {"center_mm": list(local.Center().toTuple())}])
        shutil.copy(ready / row["stl"], ready / PART / f"{cup.RELIEVED}.stl")
        # The assembly: the same part written once in place, then swapped in as bytes.
        write_step(one / "one.step", _single(solid, row), [row])
        (ready / "assembly.step").write_bytes(step_text.replace(
            (stock_root / "assembly.step").read_bytes(), cup.STOCK, cup.RELIEVED,
            (one / "one.step").read_bytes(), cup.RELIEVED, TITLE))
        write_glb(ready / "one.glb", [row])
        (ready / "assembly.glb").write_bytes(glb_bytes.replace(
            (stock_root / "assembly.glb").read_bytes(), cup.STOCK, cup.RELIEVED, (ready / "one.glb").read_bytes()))
        (ready / "one.glb").unlink()
        rows = [row if r["name"] == cup.STOCK else r for r in stock["parts"]]
        manifest = _manifest(stock, row, write_step(ready / "assembly.step", _OnDisk(), rows))
        shared._bom(ready, manifest["parts"])
        _dump(ready / "manifest.json", manifest)
        _delta(ready / "bom_delta.csv", old, row)
        proof = prove(ready, stock_root, parents) | {"cut": faces}
        _dump(ready / "finish.json", proof)
        write_sums(ready)
        if out.exists():
            out.rmdir()
        ready.rename(out)
    return proof


# ---- proof from the written files ----------------------------------------------------
def _loaded_mesh(path: Path, row: dict) -> trimesh.Trimesh:
    mesh = trimesh.load_mesh(path)
    if sha(path) != row["stl_sha256"] or not mesh.is_volume or mesh.body_count != 1 or mesh.euler_number != 2 \
            or len(mesh.faces) != row["triangles"]:
        raise FinishError(f"{path.name}: not the one closed mesh of the manifest")
    return mesh


def prove(root: Path, stock_root: Path, parents) -> dict:
    """Read every file back and compare it with the stock export. Uses nothing from the build."""
    root, stock_root = Path(root), Path(stock_root)
    stock, m = load_stock(stock_root, parents), read(root / "manifest.json")
    a, b = _rows(stock), _rows(m)
    if set(a) - {cup.STOCK} != set(b) - {cup.RELIEVED} or cup.RELIEVED not in b or len(m["parts"]) != len(stock["parts"]):
        raise FinishError("the parts differ by more than the little cup")
    changed = sorted(n for n in set(a) - {cup.STOCK} if a[n] != b[n])
    if changed:
        raise FinishError(f"{len(changed)} other manifest rows changed: {changed[0]}")
    old, row = a[cup.STOCK], b[cup.RELIEVED]
    if m != _manifest(stock, row, m["step_readback"]):
        raise FinishError("the manifest is not the stock one with the relieved cup and this variant's own labels")
    keep = ("link", "body", "group", "kind", "material", "process", "color", "pose_mode", "world_from_stl",
            "body_from_stl", "quantity", "sku", "printable", "solids")
    if any(old[k] != row[k] for k in keep) or {k: v for k, v in row["meta"].items() if k in old["meta"]} != old["meta"]:
        raise FinishError("the relieved cup changed link, placement, material or stock data")
    if row["stl_sha256"] == old["stl_sha256"]:
        raise FinishError("the relieved cup is the stock mesh under a new name")
    for n in set(a) - {cup.STOCK}:
        if sha(root / b[n]["stl"]) != a[n]["stl_sha256"]:
            raise FinishError(f"{n}: mesh differs from the stock export")
    with TemporaryDirectory() as tmp:                 # the lists follow from the rows
        shared._bom(Path(tmp), m["parts"])
        _delta(Path(tmp) / "bom_delta.csv", old, row)
        for n in ("bom.json", "bom.csv", "bom_delta.csv"):
            if (Path(tmp) / n).read_bytes() != (root / n).read_bytes():
                raise FinishError(f"{n} does not follow from the manifest")
    raw = (root / "assembly.step").read_bytes()
    step = step_text.untouched((stock_root / "assembly.step").read_bytes(), raw, cup.STOCK, cup.RELIEVED, TITLE)
    glb = glb_bytes.untouched((stock_root / "assembly.glb").read_bytes(), (root / "assembly.glb").read_bytes(),
                              cup.STOCK, cup.RELIEVED)
    # The solid as it stands in the finished assembly, judged against the solid in the stock assembly.
    frame = np.array(row["world_from_stl"])
    solid = cup.load(step_text.single(raw, cup.RELIEVED))
    _fits_row(solid, row)
    geometry = cup.check(stock_cup(stock_root, old), solid, frame)
    part = root / PART / cup.RELIEVED
    cup.same_solid(place(solid, np.linalg.inv(frame)), cup.load(part.with_suffix(".step").read_bytes()))
    if part.with_suffix(".stl").read_bytes() != (root / row["stl"]).read_bytes():
        raise FinishError("the two STL files of the cup differ")
    mesh = _loaded_mesh(root / row["stl"], row)
    in_glb = glb_bytes.contents((root / "assembly.glb").read_bytes())[cup.RELIEVED]
    if in_glb[3]["indices"][0]["count"] != 3 * row["triangles"]:
        raise FinishError("the GLB holds another mesh of the cup")
    versions = {"cadquery": cq.__version__, "trimesh": trimesh.__version__}
    return {
        "schema": SCHEMA, "variant": VARIANT, "pose": m["pose"], "parts": len(b), "solids": sum(r["solids"] for r in b.values()),
        "manifest_sha256": sha(root / "manifest.json"), "versions": versions,
        "provenance": {
            "stock_416_manifest_sha256": STOCK_SHA256, "bare_412_manifest_sha256": parents.sha256["bare"],
            "plate_443_manifest_sha256": parents.sha256["plate"], "skeleton_sha256": m["skeleton_sha256"],
            "wire_stamp": parents.wire_stamp, "recipe": f"padresolve233 candidate A2, {cup.CANDIDATE}",
            "recipe_step_sha256": cup.CANDIDATE_SHA256, "module_files_sha256": module_files()},
        "replaced": {"out": {k: old[k] for k in ("name", "stl_sha256", "volume_mm3")},
                     "in": {k: row[k] for k in ("name", "stl_sha256", "volume_mm3")}},
        "unchanged": {"manifest_rows_identical": len(a) - 1, "mesh_files_identical": len(a) - 1, "step": step, "glb": glb},
        "geometry": geometry | {"mesh_triangles": len(mesh.faces), "mesh_volume_mm3": round(float(mesh.volume), 3)},
        "step_readback": m["step_readback"],
        "scope": "Geometry of the files. Not a motion audit, not a load case and not a physical part."}


def write_sums(root: Path) -> None:
    (root / "SHA256SUMS").write_text(stock_hand._sums(root))


def motion_proofs(root: Path) -> dict:
    """The two results of motion.py, judged again and tied to this export and this code."""
    from tools.working_finish import motion
    out = {}
    for hand, name in motion.PROOFS.items():
        if not (root / name).is_file():
            raise FinishError(f"no {name}, run the motion step")
        r = read(root / name)
        want = {"416": STOCK_SHA256}.get(hand, read(root / "finish.json")["provenance"]["plate_443_manifest_sha256"])
        if r["finished_manifest_sha256"] != sha(root / "manifest.json") or r["stock_manifest_sha256"] != want or \
                r["hand"] != hand or r["module_files_sha256"] != module_files((*GEOMETRY_FILES, "motion.py")):
            raise FinishError(f"{name} belongs to another export or other code")
        if not r["passed"] or r["errors"] or motion.errors(r):
            raise FinishError(f"{name}: {(motion.errors(r) or r['errors'] or ['not passed'])[0]}")
        motion.check_provenance(hand, r)
        out[hand] = {"arcs": len(r["arcs"]), "paths": len(r["paths"]), "changed_pairs": r["changed_pairs"]}
    return out


def verify(root: Path, stock_root: Path, parents, candidate: Path | None = None) -> dict:
    """Prove a finished export again. Reads the whole STEP in the CAD kernel too."""
    root = Path(root)
    m = read(root / "manifest.json")
    listed = {r["stl"] for r in m["parts"]} | set(WRITTEN) | {
        (PART / f"{cup.RELIEVED}.{x}").as_posix() for x in ("step", "stl")} | {"proof/motion_416.json", "proof/motion_443.json"}
    extra = {p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()} ^ listed
    if extra:
        raise FinishError(f"files missing or not listed: {sorted(extra)[:4]}")
    if (root / "SHA256SUMS").read_text() != stock_hand._sums(root):
        raise FinishError("files differ from SHA256SUMS")
    proof, saved = prove(root, stock_root, parents), read(root / "finish.json")
    if {k: v for k, v in saved.items() if k != "cut"} != json.loads(json.dumps(proof)):
        raise FinishError("finish.json does not describe these files")
    pairs = motion_proofs(root)
    back = write_step(root / "assembly.step", _OnDisk(), m["parts"])
    if not stock_hand._same(back, m["step_readback"]):
        raise FinishError("the assembly reads back differently")
    if candidate:
        if sha(candidate) != cup.CANDIDATE_SHA256:
            raise FinishError("not the A2 candidate file")
        cup.same_solid(cup.load((root / PART / f"{cup.RELIEVED}.step").read_bytes()), cup.load(Path(candidate).read_bytes()))
    return saved | {"motion": pairs}
