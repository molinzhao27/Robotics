"""Create standalone zip archives from a whitelist. Never include scratch or vendor assets."""

from __future__ import annotations

import hashlib
import json
import posixpath
import re
from io import BytesIO
from pathlib import Path
from urllib.parse import unquote
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from pypdf import PdfReader

from deskarm.geometry import ROOT, SOURCE


def read_files(patterns, root=ROOT):
    result = {}
    for pattern in patterns:
        files = sorted(root.glob(pattern))
        if not files:
            raise FileNotFoundError(pattern)
        for f in files:
            if f.is_symlink() or f.resolve().parent != f.parent:
                raise ValueError(f"Archive requires regular files, found {f}")
            name = f.relative_to(root).as_posix()
            result[name] = f.read_bytes()
    return result


def verify_files(files):
    for key, data in files.items():
        if not data and Path(key).name != "__init__.py":
            raise ValueError(f"Empty file {key}")
        if str(ROOT).encode() in data or Path.home().as_uri().encode() in data:
            raise ValueError(f"Contains machine-local path in {key}")
        if key.endswith(".md"):
            for ref in re.findall(r"\]\(([^)]+)\)", data.decode()):
                if ref.startswith(("https://", "#")):
                    continue
                target = posixpath.normpath(
                    posixpath.join(posixpath.dirname(key), unquote(ref.split("#")[0]))
                )
                if target not in files:
                    raise ValueError(f"Missing local reference {key} to {ref}")
        if key.endswith(".3mf"):
            with ZipFile(BytesIO(data)) as plate:
                assert plate.testzip() is None
                assert "3D/3dmodel.model" in plate.namelist()
    for name, raw in files.items():
        if not name.endswith(".3mf"):
            continue
        with ZipFile(BytesIO(raw)) as plate:
            config = json.loads(plate.read("Metadata/project_settings.config"))
            assert config["printer_settings_id"] == "Anycubic Kobra X 0.4 nozzle"
            assert config["enable_support"] == (
                "1"
                if Path(name).stem
                in ("04_black_claw", "04_claw_only", "00_tip_fit", "00_black_fit", "06_black_hand")
                else "0"
            )
            assert not any(x.endswith(".gcode") for x in plate.namelist())


def check_book(raw):
    """Check page order, chapter links, form fields and all captions in the delivered PDF."""
    from scripts.assembly_book import STEPS, verify_data

    verify_data()
    pdf = PdfReader(BytesIO(raw), strict=True)
    assert len(pdf.pages) == 56
    assert len(pdf.get_fields()) == 11
    refs = {p.indirect_reference.idnum: n for n, p in enumerate(pdf.pages, 1)}

    def clean(t):
        return " ".join(t.split())

    rows = sum(STEPS.values(), [])
    for n, page in enumerate(pdf.pages, 1):
        t = clean(page.extract_text())
        assert t
        assert page.mediabox.width == 792 and page.mediabox.height == 612
        targets = []
        for ref in page.get("/Annots", []):
            annotation = ref.get_object()
            if annotation["/Subtype"] == "/Link":
                target = annotation["/Dest"][0]
                targets.append(refs[target.idnum])
        assert 2 in targets
        if 11 <= n <= 54:
            assert set(targets) == {2, 11, 24, 34, 44}
            row = rows[n - 11]
            for label in ["title", "text", "note"]:
                assert clean(row[label]) in t, (n, label, row[label], t)
            assert clean(row["inset"]["label"]) in t
            for _, quantity, label in row["tray"]:
                assert clean(label) in t and f"{quantity}×" in t, (n, label)
            assert len(page.images.keys()) >= 2
    steps = [d for chapter in pdf.outline if isinstance(chapter, list) for d in chapter]
    assert [pdf.get_destination_page_number(d) for d in steps] == list(range(10, 54))


def packed_subset(files):
    from cad.packed import PACKED
    from scripts.packed_projects import FOLDERS, verify_report

    info = json.loads(files["sim/packed.json"])
    verify_report(info)
    subset = {}
    for folder, names in FOLDERS.items():
        assert set(names) == set(info[folder])
        for stem in names:
            key = f"{folder}/{stem}.3mf"
            raw = files["print/" + key]
            if hashlib.sha256(raw).hexdigest() != info[folder][stem]["sha256"]:
                raise ValueError(f"Re-slice {key} with python -m scripts.packed_projects")
            subset[key] = raw
    for name in ["PRINT-FIRST.md", "hardware.csv", "parts.csv"]:
        subset[name] = files["print/" + name]
    for name in ["Assembly-book.pdf", "Shopping-list.pdf", "Desk-footprint.pdf"]:
        subset[name] = files["output/pdf/" + name]
    assert len([s for s in subset if s.startswith("Packed/")]) == len(PACKED) == 7
    check_book(subset["Assembly-book.pdf"])
    return subset


def verify(files):
    verify_files(files)
    packed_subset(files)
    assert len([k for k in files if k.startswith("print/Kobra-X/upgrade/")]) == 1
    checks = json.loads(files["sim/checks.json"])
    assert len(checks["transfers"]) == 90 and all(r["success"] for r in checks["transfers"])
    assert checks["keypad"]["keys"] == 35
    assert sum(k.endswith(".3mf") for k in files) == 25
    assert sum(k.startswith("print/stl/") for k in files) == 34
    for k, pages in [
        ("Build-guide", 9),
        ("Claw-fit", 1),
        ("Shopping-list", 2),
        ("Desk-footprint", 1),
    ]:
        pdf = PdfReader(BytesIO(files[f"output/pdf/{k}.pdf"]))
        assert len(pdf.pages) == pages
        assert all(page.extract_text().strip() for page in pdf.pages)
    payload = json.loads(files["sim/payload.json"])
    assert payload["xml_sha256"] == hashlib.sha256(files["sim/deskarm.xml"]).hexdigest()
    assert len(payload["trials"]) == 224
    from scripts.payload_chart import chart

    assert files["output/Payload.html"].decode() == chart(payload)
    paths = json.loads(files["sim/print-check.json"])
    projects = [k for k in files if k.startswith("print/Kobra-X/") and k.endswith(".3mf")]
    assert set(paths) == {Path(k).stem for k in projects}
    for project in projects:
        if paths[Path(project).stem]["sha256"] != hashlib.sha256(files[project]).hexdigest():
            raise ValueError(f"Re-slice {project} with python -m cad.toolpath_check")
    proofs = json.loads(files["sim/supports.json"])
    assert len(proofs) == 3
    for plate, proof in proofs.items():
        assert proof["sha256"] == hashlib.sha256(files[f"print/Kobra-X/{plate}.3mf"]).hexdigest()
    assert b"%%DATA%%" not in files["output/Deskarm-Talon.html"]
    assert files["output/Deskarm-Talon.png"].startswith(b"\x89PNG")
    assert files["output/Deskarm-Talon-reach.png"].startswith(b"\x89PNG")
    if any(k.startswith("assembly/Deskarm") and k.endswith(".step") for k in files):
        expected = {Path(k).stem for k in files if k.startswith("print/stl/")}
        actual = {Path(k).stem for k in files if k.startswith("assembly/parts/")}
        if expected != actual:
            raise ValueError(f"STEP part list differs from STL list {expected ^ actual}")
    if "sim/parts.json" in files:
        for part in json.loads(files["sim/parts.json"]):
            assert part["file"] in files
        for name in ("deskarm", "keypad"):
            for path in re.findall(r' file="([^"]+)"', files[f"sim/{name}.xml"].decode()):
                assert posixpath.normpath("sim/" + path) in files


def archive(label, files, *, extras=None, validate=verify):
    validate(files)
    if extras:
        files = {**extras, **{ROOT.name + "/" + name: raw for name, raw in files.items()}}
        for name, raw in files.items():
            assert str(SOURCE).encode() not in raw, name
            assert ".." not in Path(name).parts and not Path(name).is_absolute()
    path = ROOT / "output" / f"{label}.zip"
    lines = [
        f"{hashlib.sha256(data).hexdigest()}  {name}\n" for name, data in sorted(files.items())
    ]
    manifest = "".join(lines).encode()
    contents = {**files, "SHA256SUMS.txt": manifest}
    temp = path.with_suffix(".zip.tmp")
    try:
        with ZipFile(temp, "w") as z:
            for name, data in sorted(contents.items()):
                item = ZipInfo(f"{label}/{name}", (2026, 1, 1, 0, 0, 0))
                item.create_system = 3
                item.external_attr = 0o100644 << 16
                z.writestr(item, data, compress_type=ZIP_DEFLATED, compresslevel=7)
        with ZipFile(temp) as z:
            if z.testzip() is not None or len(z.infolist()) != len(contents):
                raise ValueError("Damaged archive")
            for name, data in contents.items():
                if z.read(f"{label}/{name}") != data:
                    raise ValueError(f"Release did not round trip {name}")
        temp.replace(path)
    finally:
        temp.unlink(missing_ok=True)
    print(f"{path.name} · {len(contents)} entries · {path.stat().st_size / 1e6:.2f} MB")


def package():
    kit = read_files(
        [
            "README.md",
            "print/*.csv",
            "print/PRINT-FIRST.md",
            "print/Packed/*.3mf",
            "print/Calibration/*.3mf",
            "print/Combine-PETG/*.3mf",
            "print/Kobra-X/*.3mf",
            "print/Kobra-X/upgrade/*.3mf",
            "print/stl/*.stl",
            "assembly/*.step",
            "assembly/parts/*.step",
            "assembly/*.glb",
            "sim/*.xml",
            "sim/*.json",
            "sim/reference/*.stl",
            "output/Talon-claw.html",
            "output/Deskarm-Talon.html",
            "output/Deskarm-Talon*.png",
            "output/Shopping-list.html",
            "output/Payload.html",
            "output/pdf/*.pdf",
        ]
    )
    archive("Deskarm-Talon", kit)
    archive("Talon-Print", packed_subset(kit), validate=verify_files)
    # Include everything required to reproduce CAD, project files and checks.
    # Exclude USB utilities, training assets and scratch files.
    src = read_files(
        [
            "pyproject.toml",
            "uv.lock",
            "cad/*.py",
            "tests/test_talon.py",
            "tests/test_fabrication.py",
            "tests/test_motion.py",
            "tests/test_grasp.py",
            "docs/TALON.md",
            "scripts/instructions/steps.json",
            "viewer/talon.js",
            "viewer/talon.html",
            "viewer/pose.js",
            "viewer/software.js",
            "viewer/package*.json",
            *[
                "deskarm/" + n + ".py"
                for n in (
                    "__init__",
                    "demo",
                    "env",
                    "geometry",
                    "grasp",
                    "keypad",
                    "payload",
                    "pivot",
                    "plant",
                    "reach",
                    "settings",
                    "turn",
                )
            ],
            *[
                "scripts/" + n + ".py"
                for n in (
                    "__init__",
                    "scene",
                    "section",
                    "talon_view",
                    "package",
                    "guide",
                    "assembly_book",
                    "book_art",
                    "packed_projects",
                    "claw_kit",
                    "footprint",
                    "kobra_projects",
                    "slice_estimates",
                    "payload_chart",
                )
            ],
        ],
        root=SOURCE,
    )
    src["README.md"] = src["docs/TALON.md"].replace(b"](../", b"](")
    # Plate layout tests use intermediate 3MFs. Keep them out of the printer kit.
    layouts = read_files(["print/plates/*.3mf", "print/alternate/*.3mf"])
    src.update({f"{ROOT.name}/{k}": v for k, v in layouts.items()})
    archive("Deskarm-Talon-project", kit, extras=src)


if __name__ == "__main__":
    package()
