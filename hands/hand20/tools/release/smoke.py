"""Print a reproducible evidence index. Add --exports OUT for a strict neutral
build.py --variant all tree. This checks file integrity, not mechanical fit.
"""

import argparse
import csv
import hashlib
import json
import re
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
VARIANTS = ("mechanism", "balanced", "organic", "mechanical")
GROUPS = {"drive", "transmission", "finger", "thumb", "palm", "electronics"}
FILES = ("manifest.json", "bom.csv", "bom.json", "assembly.step", "assembly.glb")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def evidence():
    files = ("config/actuator-evidence.json", "config/printer.json",
             "docs/evidence/actuator.md", "docs/evidence/printer.md")
    motor, printer = (json.loads((ROOT / name).read_bytes()) for name in files[:2])
    step = motor["step_check"]
    require([motor["diameter_mm"], motor["length_mm"]] == [16, 19.1]
            and step["ear_drive_x_mm"] == [0.75, 2.25]
            and step["output_holes_deg_from_plus_y_toward_plus_z"] == [30, 150, 210, 270, 330],
            "review J1506 interface against the CAD contract")
    require(motor["derived"]["modules_20_g"] == 20 * motor["mass_g"], "drive mass mismatch")
    require(printer["printer"]["model"] == "Anycubic Kobra X"
            and printer["volume_mm"]["nominal"] == [260, 260, 260]
            and printer["nozzle"]["assumed_default_diameter_mm"] == 0.4,
            "review Kobra X plate and nozzle assumptions")
    for name in files:
        data = (ROOT / name).read_text(encoding="utf-8")
        require(data.strip() and not re.search(r"/(?:Users|home|private/var|var/folders)/|file://", data),
                f"{name}: empty or contains a local path")
    return {name: digest(ROOT / name) for name in files}


def check_export(folder, skeleton_hash):
    manifest = json.loads((folder / "manifest.json").read_bytes())
    require(manifest["schema"] == "hand20.export.v1" and manifest["units"] == "mm"
            and manifest["diagnostic"] is False and manifest["errors"] == [],
            "expected a strict export with no errors")
    require(manifest["skeleton_sha256"] == skeleton_hash, "skeleton revision mismatch")
    require(manifest["step"] == "assembly.step" and manifest["glb"] == "assembly.glb",
            "missing assembly references")
    parts = manifest["parts"]
    names = [p["name"] for p in parts]
    require(names and names == sorted(set(names)), "empty, unsorted or duplicate part names")
    items = json.loads((folder / "bom.json").read_bytes())["items"]
    with (folder / "bom.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    fields = ("name", "quantity", "sku", "process", "material", "group", "link", "stl")
    require(items == [{k: p[k] for k in fields} for p in parts], "BOM JSON differs from manifest")
    require(rows == [{k: "" if v is None else str(v) for k, v in p.items()} for p in items],
            "BOM CSV differs from JSON")
    for part in parts:
        name = part["name"]
        printable = part["process"] == "print"
        path = f"{'stl' if printable else 'reference'}/{name}.stl"
        require(re.fullmatch("[a-z][a-z0-9_]*", name) and part["printable"] is printable
                and part["stl"] == path and digest(folder / path) == part["stl_sha256"],
                f"{name}: invalid mesh path, print classification or checksum")
    with (folder / "assembly.step").open("rb") as stream:
        require(stream.readline().strip() == b"ISO-10303-21;", "invalid STEP header")
        stream.seek(-64, 2)
        require(stream.read().rstrip().endswith(b"END-ISO-10303-21;"), "incomplete STEP")
    glb = folder / "assembly.glb"
    with glb.open("rb") as stream:
        magic, version, size, length, kind = struct.unpack("<4sIII4s", stream.read(20))
        require((magic, version, size, kind) == (b"glTF", 2, glb.stat().st_size, b"JSON")
                and length <= size - 20, "invalid GLB header")
        nodes = json.loads(stream.read(length))["nodes"]
        require(sorted(n["name"] for n in nodes if "mesh" in n) == names, "GLB names differ")
    return manifest


def check_variants(out):
    config = json.loads((ROOT / "config/skeleton.json").read_bytes())
    skeleton_hash = hashlib.sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()
    reports = {}
    for variant in VARIANTS:
        folder = out / variant
        manifest = check_export(folder, skeleton_hash)
        parts = manifest["parts"]
        require(manifest["variant"] == variant and manifest["module"] == "all"
                and manifest["pose"] == "neutral", f"{variant}: wrong export selection")
        expected = GROUPS if variant == "mechanism" else GROUPS | {variant}
        require({p["group"] for p in parts} == expected, f"{variant}: missing or mixed groups")
        require(sum(p["group"] == "drive" and p["process"] == "buy" for p in parts) == 20,
                f"{variant}: expected 20 purchased drives")
        shared = {p["name"]: (p["link"], p["stl_sha256"]) for p in parts if p["group"] in GROUPS}
        if variant == "mechanism":
            mechanism = shared
        else:
            require(shared == mechanism, f"{variant}: shared mechanism differs")
        reports[variant] = dict(parts=len(parts), printable=sum(p["printable"] for p in parts),
                                sha256={name: digest(folder / name) for name in FILES})
    return reports


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exports", type=Path, metavar="OUT")
    args = parser.parse_args()
    try:
        report = {"schema": "hand20.smoke.v1", "evidence_sha256": evidence()}
        if args.exports is not None:
            report["exports"] = check_variants(args.exports)
    except (OSError, KeyError, TypeError, ValueError, csv.Error, struct.error) as exc:
        raise SystemExit(f"HAND20 smoke failed: {exc}") from exc
    print(json.dumps(report, indent=2, sort_keys=True))
