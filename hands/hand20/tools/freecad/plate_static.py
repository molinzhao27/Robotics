"""Admission checks for the complete neutral R120 L8 Plate in FreeCAD.

This entry is tied to one reviewed bare/Plate pair. The bare export is evidence
of parentage only. Importing it as geometry would put two lengths of screw at
each of the four shield holes. No CadQuery or motion reader is required.
"""
import hashlib
import json
import math
import zipfile
from pathlib import Path
from xml.etree import ElementTree as ET


BARE_MANIFEST = "39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816"
BARE_STEP = "3cd65e14718ad695230af568ea33a27ba798a1bec36ed782e13af9b7aef331bd"
PLATE_MANIFEST = "a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f"
PLATE_STEP = "5785cd47a8dd40da276a7cfeaf92ddce51aa45968c176ebd1a34ffed2c3461f9"
SKELETON = "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e"
PROVENANCE = (
    f"R120 L8, static only. Plate manifest sha256 {PLATE_MANIFEST}\n"
    f"Bare parent (comparison only) manifest sha256 {BARE_MANIFEST}\n"
    f"Bare parent STEP sha256 {BARE_STEP}\n"
    "Skin: mechanical is the fitted cover. Its 31 parts include the shield.\n"
    "The four palm guard screws are ISO 14581 M2x8 in this assembly.\n"
    "Hiding the cover does not restore the bare screw lengths. No motion authority."
)

GUARDS = {
    f"palm_guard_{i}_screw": xy
    for i, xy in enumerate(((-22, 3.2), (23, 3.2), (-21, 44), (30, 27.5)), 1)
}
BARE_SKU, PLATE_SKU = "ISO 14581 M2x6", "ISO 14581 M2x8"
GUARD_DELTA = {"bounds_mm", "center_mm", "meta", "sku", "stl_sha256",
               "stl_volume_relative_error", "volume_mm3"}
COVERS = {
    f"plate_{digit}_{part}": f"{digit}_{part.split('_')[0]}"
    for digit in ("index", "middle", "ring", "little")
    for part in ("spread_cap", "mcp_back", "mcp_clamp", "pip_back", "dip_cup", "dip_nail")
}
COVERS.update({
    "plate_palm": "palm", "plate_palm_grip": "palm", "plate_shield": "palm",
    "plate_thumb_mcp_back": "thumb_mcp", "plate_thumb_mcp_clamp": "thumb_mcp",
    "plate_thumb_ip_shell": "thumb_ip", "plate_thumb_ip_nail": "thumb_ip",
})


def require(ok, reason):
    if not ok:
        raise SystemExit(f"Plate static: {reason}")


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _guard(row, xy, length):
    name = row["name"]
    sku = PLATE_SKU if length == 8 else BARE_SKU
    meta = row["meta"]
    require((row["group"], row["link"], row["body"], row["process"], row["material"],
             row["solids"], row["quantity"], row["sku"], meta.get("sku"), meta.get("grip_mm"),
             meta.get("replaces")) ==
            ("palm", "palm", "palm", "buy", "Steel", 1, 1, sku, sku,
             3.9 if length == 8 else 1.9, BARE_SKU if length == 8 else None),
            f"{name} must be the specified {sku} guard screw")
    x, y = xy
    lo, hi = row["bounds_mm"]
    # Exported bounds are float32 STL extrema. Verify the original axis, tip
    # plane and 3.8 mm head in addition to the nominal under-shield grip.
    target = [x, y, x - 1.9, y - 1.9, 4.1, x + 1.9, y + 1.9, 4.1 + length]
    values = [*row["center_mm"][:2], *lo, *hi]
    require(len(values) == len(target) and all(abs(a - b) <= 1e-5 for a, b in zip(values, target)),
            f"{name} axis, head, tip or length mismatch")


def validate_delta(bare, plate):
    """Verify the allowed differences independently of the byte pins."""
    tables = []
    for doc, variant, size, solids in ((bare, "mechanism", 412, 627), (plate, "mechanical", 443, 658)):
        require((doc["schema"], doc["units"], doc["variant"], doc["profile"], doc["pose"],
                 doc["module"], doc["step"], doc["skeleton_sha256"]) ==
                ("hand20.export.v1", "mm", variant, "slim", "neutral", "all", "assembly.step", SKELETON),
                f"unexpected {variant} identity or pose")
        require(doc["diagnostic"] is False and doc["errors"] == [], f"incomplete {variant} export")
        rows = {r["name"]: r for r in doc["parts"]}
        require(len(rows) == len(doc["parts"]) == size, f"missing or duplicate {variant} IDs")
        require(sum(r["solids"] for r in rows.values()) == doc["step_readback"]["solids"] == solids,
                f"{variant} STEP solid count")
        tables.append(rows)
    a, b = tables
    require(plate["modules"] == bare["modules"] + ["mechanical"], "unexpected modules")
    for key in (bare.keys() | plate.keys()) - {"parts", "variant", "modules", "step_readback", "sources_sha256"}:
        require(key in bare and key in plate and bare[key] == plate[key], f"parents disagree on {key}")
    require(len(bare["world_from_body"]) == 21 and len(bare["joint_degrees"]) == 20
            and not any(bare["joint_degrees"].values()), "need 21 common neutral body frames")
    require(a.keys() <= b.keys() and b.keys() - a.keys() == COVERS.keys(), "wrong Plate additions or IDs")
    for name, link in COVERS.items():
        r = b[name]
        require((r["group"], r["body"], r["link"], r["solids"], r["pose_mode"]) ==
                ("mechanical", link, link, 1, "rigid"), f"{name} cover attachment")
    require({n for n in a if a[n] != b[n]} == GUARDS.keys(), "exactly four guard substitutions required")
    for name, xy in GUARDS.items():
        before, after = a[name], b[name]
        require(before.keys() == after.keys() and {k for k in before if before[k] != after[k]} == GUARD_DELTA,
                f"{name} unexpected fields changed")
        _guard(before, xy, 6)
        _guard(after, xy, 8)
        require(abs(after["volume_mm3"] - before["volume_mm3"] - 2 * math.pi) < 1e-6,
                f"{name} added shank volume")
    return a, b


def validate_native(path, rows):
    """Reject live controls, extra solids and altered fastener metadata before opening."""
    with zipfile.ZipFile(path) as archive:
        require(archive.namelist().count("Document.xml") == 1, "expected one native document")
        root = ET.fromstring(archive.read("Document.xml"))
    declarations = root.findall("Objects/Object")
    kinds = {o.get("name"): o.get("type") for o in declarations}
    data = root.findall("ObjectData/Object")
    objects = {o.get("name"): o for o in data}
    require(len(declarations) == len(kinds) == len(data) and kinds.keys() == objects.keys(),
            "missing or duplicate native object")
    allowed = {"App::DocumentObjectGroup", "App::Line", "App::Link", "App::Origin", "App::Part",
               "App::Plane", "App::Point", "App::TextDocument", "Part::Feature"}
    require(set(kinds.values()) <= allowed and root.find(".//Expression") is None
            and not ({"JointPose", "PoseControl", "StagedPaths"} & kinds.keys()), "expected static objects only")
    geometry = {n for n, t in kinds.items() if t in ("Part::Feature", "App::Link")}
    require(rows.keys() <= geometry, "missing Plate geometry")
    masters = set()
    for name, row in rows.items():
        props = objects[name].find("Properties")
        for key, want in (("SKU", row["sku"] or ""), ("Notes", json.dumps(row["meta"], sort_keys=True))):
            field = props.find(f"Property[@name='{key}']/String")
            require(field is not None and field.get("value") == want, f"{name} changed {key}")
        if kinds[name] == "App::Link":
            link = props.find("Property[@name='LinkedObject']/XLink")
            require(link is not None and not link.get("file"), f"{name} must be an internal link")
            master = link.get("name", "")
            require(master.startswith("shared_") and kinds.get(master) == "Part::Feature",
                    f"{name} invalid shared solid")
            masters.add(master)
    require(geometry == rows.keys() | masters, "unexpected geometry outside the Plate inventory")


def load_pair(args, check_stl):
    """Return exactly one STEP input, after verifying both production receipts."""
    require(len(args.exports) == 2, "supply bare and Plate export directories in that order")
    require(getattr(args, "mode", "static") == "static" and not args.interim, "static, complete exports only")
    require(not any(getattr(args, opt, None) for opt in
                    ("profile_json", "waypoints_json", "allowlist_json", "inventory_json")),
            "no motion inputs accepted")
    bare, plate = (Path(d).resolve() for d in args.exports)
    docs = []
    for path, variant, manifest_hash, step_hash in (
        (bare, "bare", BARE_MANIFEST, BARE_STEP), (plate, "Plate", PLATE_MANIFEST, PLATE_STEP)
    ):
        raw = (path / "manifest.json").read_bytes()
        require(hashlib.sha256(raw).hexdigest() == manifest_hash, f"{variant} manifest SHA256 mismatch")
        require(sha256(path / "assembly.step") == step_hash, f"{variant} STEP SHA256 mismatch")
        docs.append(json.loads(raw))
    a, b = validate_delta(*docs)
    for path, rows in ((bare, a), (plate, b)):
        for row in rows.values():
            require(row["stl_sha256"] and check_stl(path, row, verify_hash=True), f"{row['name']} missing mesh")
    if not hasattr(args, "mode"):  # check subcommand
        validate_native(args.file, b)
    return plate, docs[1], docs[1]["parts"]
