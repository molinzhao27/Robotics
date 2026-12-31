"""Exercise both signed print scopes through the real R120 L8 stage input gate.

Supply --exports with the five named export directories, each containing its
unchanged manifest and the working proof. Only scratch copies are changed.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import re
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import assemble_stage
import check
import library
import restore_print
from common import HERE, SUMS, sha256

SLOTS = ("mechanism", "mechanical", "working", "balanced", "organic")
KIT = "8c-plate-digit-covers"
CASES = ("altered_plate", "renamed_plate", "swapped_plates", "powered_copy", "omitted_project",
         "wrong_role", "wrong_wire", "missing_sidecar", "powered_motion", "physical_claim", "unsigned_v39")


def stage(destination: Path, exports: Path, source: Path | None):
    argv = ["--base-hand20", str(HERE.parent), "--stage-out", str(destination), "--skip-build"]
    for slot in SLOTS:
        argv.extend([f"--{slot}-dir", str(exports / slot)])
    if source:
        argv.extend(["--print-dir", str(source)])
    log = io.StringIO()
    with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
        code = assemble_stage.assemble(assemble_stage.parse_args(argv))
    if code or any(p.is_symlink() for p in destination.rglob("*")):
        raise AssertionError(log.getvalue())


def mutate(folder: Path, case: str):
    path = folder / library.MANIFEST
    data = json.loads(path.read_bytes())
    kit = next(k for k in data["kits"] if k["id"] == KIT)
    first, second = library.CARRYOVER_PLATES.values()
    part = folder / first
    rows = {row["path"]: row for row in data["files"]}
    if case == "altered_plate":
        part.write_bytes(part.read_bytes() + b"\n")
    elif case == "renamed_plate":
        rel = KIT + "/relocated.3mf"
        part.rename(folder / rel)
        row = rows[first]
        row.update(path=rel, source="cache:" + rel)
        next(p for p in kit["projects"] if p["place"] == first)["place"] = rel
        page = folder / kit["page"]
        page.write_text(page.read_text().replace(part.name, Path(rel).name))
    elif case == "swapped_plates":
        other = folder / second
        left, right = part.read_bytes(), other.read_bytes()
        part.write_bytes(right)
        other.write_bytes(left)
    elif case == "powered_copy":
        rel = "8-slim-powered-parts/copied-clamps.3mf"
        copy = folder / rel
        copy.parent.mkdir(exist_ok=True)
        shutil.copyfile(part, copy)
        data["files"].append({"path": rel, "source": "cache:" + rel})
    elif case == "omitted_project":
        kit["projects"] = [p for p in kit["projects"] if p["place"] != second]
    elif case == "wrong_role":
        kit["role"] = "powered_parts"
    elif case == "wrong_wire":
        proof = folder / KIT / "audit/placement.json"
        record = json.loads(proof.read_bytes())
        record["wiring_stamp"] = "0" * 16
        proof.write_text(json.dumps(record))
    elif case == "missing_sidecar":
        rel = KIT + "/audit/projects_fit.json"
        (folder / rel).unlink()
        data["files"].remove(rows[rel])
        # Remove its link too, so only the pinned review can detect its absence.
        page = folder / kit["page"]
        html, count = re.subn(r'<a [^>]*href="audit/projects_fit\.json"[^>]*>.*?</a>', "", page.read_text())
        if count != 1:
            raise AssertionError("Expected one link to the alternate-mesh evidence")
        page.write_text(html)
    elif case == "powered_motion":
        data["powered_motion_authorized"] = True
    elif case == "physical_claim":
        data["physically_validated"] = True
    elif case == "unsigned_v39":
        data["edition"] = "v39"
        for key in ("release_id", "review_stage_sha256", "passive_review_sha256"):
            del data[key]
    else:
        raise AssertionError(case)
    for project in kit["projects"]:
        project["sha256"] = sha256(folder / project["place"])
    for row in data["files"]:
        row["sha256"] = sha256(folder / row["path"])
    path.write_text(json.dumps(data, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    (folder / SUMS).write_text(check.sums_text(folder), encoding="utf-8")


def exercise(root: Path, source: Path, scope: str):
    folder = root / "dist/print"
    with (folder / library.MANIFEST).open(encoding="utf-8") as file:
        manifest = json.load(file)
    if manifest["scope"] != scope or check.check_r120_only(root, {}) or restore_print.verify_print_dir(root)[0]:
        raise AssertionError(f"clean {scope} reader failure")
    result = {"scope": scope, "sums_sha256": sha256(folder / SUMS), "assembled": True, "rejected": {}}
    for case in CASES:
        shutil.rmtree(folder)
        shutil.copytree(source, folder)
        mutate(folder, case)
        expected = library.verify_release(folder)
        readers = {"release": check.check_library(root, {}),
                   "restore": restore_print.verify_print_dir(root)[0],
                   "r120": check.check_r120_only(root, {}),
                   "stage": assemble_stage.validate_r120_stage_inputs(root)}
        if not expected or any(errors != expected for errors in readers.values()):
            raise AssertionError((scope, case, expected, readers))
        result["rejected"][case] = {"readers": sorted(readers), "error": expected[0]}
    shutil.rmtree(folder)
    shutil.copytree(source, folder)
    # Keep the complete signed print release but substitute one staged parent.
    parent = root / "dist/slim/mechanical/manifest.json"
    parent.write_bytes(parent.read_bytes() + b"\n")
    for validator in (lambda p: check.check_library(p, {}), lambda p: check.check_r120_only(p, {}),
                      assemble_stage.validate_r120_stage_inputs):
        if not any("does not match the signed 8c review" in err for err in validator(root)):
            raise AssertionError(f"{scope} accepted wrong Plate parent")
    result["changed_plate_parent_rejected"] = True
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("exports", "all", "unpowered"):
        parser.add_argument("--" + name, required=True, type=Path)
    args = parser.parse_args()
    report = {"exports": {slot: sha256(args.exports / slot / "manifest.json") for slot in SLOTS}}
    with tempfile.TemporaryDirectory() as td:
        top = Path(td)
        stage(top / "no-print", args.exports, None)
        report["without_print"] = True
        for scope in ("all", "unpowered"):
            source = getattr(args, scope).resolve()
            root = top / scope
            stage(root, args.exports, source)
            report[scope] = exercise(root, source, scope)
    print(json.dumps(report, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
