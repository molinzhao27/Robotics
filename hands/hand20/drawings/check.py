"""Reopen published sheets and test them as files: python -m drawings.check [directory]"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path
from xml.etree import ElementTree

import ezdxf
import numpy as np
import pymupdf

MM = 72 / 25.4
# Published files must open anywhere: no home folders, file links or web links.
LOCAL = re.compile(r"/Users/|/home/|/private/|/tmp/|file:|[A-Z]:\\\\|href=", re.I)


def segments(page):
    for drawing in page.get_drawings():
        for item in drawing["items"]:
            if item[0] == "l":
                yield np.array([[p.x, page.rect.height - p.y] for p in item[1:3]]) / MM


def check(folder: Path):
    reports = [json.loads(p.read_text()) for p in sorted(folder.glob("H20*-*.json"))]
    assert reports, f"no sheets in {folder}"
    assert len({r["source_sha256"] for r in reports}) == 1, "sheets come from different CAD revisions"
    for report in reports:
        stem = next(folder.glob(f"{report['sheet']}*.json")).with_suffix("")
        assert not report["layout_faults"], report["layout_faults"]
        with pymupdf.open(stem.with_suffix(".pdf")) as pdf:
            assert len(pdf) == 1
            page = pdf[0]
            assert np.allclose(np.array(page.rect.br) / MM, (420, 297), atol=.01), page.rect
            words = page.get_text()
            assert report["sheet"] in words and "\ufffd" not in words
            assert not LOCAL.search(words + str(pdf.metadata)) and not page.get_links(), f"{report['sheet']} names a local path"
            series = report["sheet"].split("-")[0]
            other = {n for n in re.findall(r"\b(H20S?)-(?!TR)", words)} - {series}
            assert not other, f"{report['sheet']} refers to the {other} set"
            for row in report["dimensions"]:
                assert "label" in row and (not isinstance(row["value_mm"], float) or row["value_mm"] > 0)
                if not row["label"].startswith("loom clearance"):
                    assert row["label"] in words, f"{report['sheet']} lost {row['label']}"
            for item in report["bom"]:
                assert item["quantity"] == len(item["bom_names"]) > 0
            if probe := report["scale_probe"]:
                lines = np.array(list(segments(page)))
                a, b = np.array(probe["paper_mm"])
                # The rust cross at each axis is an independent pair of strokes in the PDF.
                hit = [lines[np.abs(lines.mean(1) - q).max(1) < .02].mean((0, 1)) for q in (a, b)]
                drawn = abs(hit[1][0] - hit[0][0])
                assert abs(drawn - probe["model_mm"]) < .02, (drawn, probe)
                bar = np.hypot(*np.diff(lines, axis=1)[:, 0].T)
                assert np.any(np.abs(bar - 100) < .01), "print check bar is not 100 mm"
                print(f"{report['sheet']}: {drawn:.3f} mm on paper for {probe['model_mm']:.3f} mm of model")
        ElementTree.parse(stem.with_suffix(".svg"))
        for suffix in (".svg", ".json"):
            assert not LOCAL.search(stem.with_suffix(suffix).read_text()), f"{stem.name}{suffix} names a local path"
    print(f"{len(reports)} sheets, one CAD revision {reports[0]['source_sha256'][:12]}")
    for book in folder.glob("H20*-drawings*.pdf"):
        with pymupdf.open(book) as pdf:
            found = [re.search(r"H20S?-[A-Z]{2}\d\d", p.get_text())[0] for p in pdf]
            assert sorted(found) == sorted(r["sheet"] for r in reports), (book.name, found)
            print(f"{book.name}: {len(found)} pages")
    wrist = next((r["sheet"] for r in reports if "-WR01" in r["sheet"]), None)
    if not wrist:
        return
    dxf = ezdxf.readfile(folder / f"{wrist}-arm-face.dxf")
    assert dxf.units == ezdxf.units.MM and not dxf.audit().errors
    inserts = sorted((round(c.dxf.center.x, 3), round(c.dxf.center.y, 3)) for c in dxf.modelspace().query("CIRCLE"))
    pitch = {r["value_mm"] for s in reports if s["sheet"] == wrist for r in s["dimensions"]
             if r["source"] == "arm insert axes"}
    assert len(inserts) == 4 and {float(np.ptp(v)) for v in np.array(inserts).T} == pitch, (inserts, pitch)
    print(f"DXF inserts {inserts}")


if __name__ == "__main__":
    check(Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / "sheets")
