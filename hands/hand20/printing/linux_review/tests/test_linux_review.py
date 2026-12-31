"""Portable unit tests for hand20.printing.linux_review (no slicer binary required)."""
from __future__ import annotations

import re
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

PKG_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG_ROOT.parents[1]))

from printing.linux_review import preflight, runner  # noqa: E402


def _make_sample_3mf(path: Path, *, plater_name: str = "", include_gcode: bool = False, leak: bool = False) -> None:
    model_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06">\n'
        ' <resources><object id="2" type="model"><components>'
        '<component p:path="/3D/Objects/part.stl_1.model" objectid="1" transform="1 0 0 0 1 0 0 0 1 130 130 15.5"/>'
        '</components></object></resources>\n'
        ' <build><item objectid="2" transform="1 0 0 0 1 0 0 0 1 0 0 0" printable="1"/></build>\n'
        '</model>\n'
    )
    obj_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n'
        ' <resources><object id="1" type="model"><mesh><vertices>'
        '<vertex x="-43.20323" y="-43.08274" z="-15.5"/>'
        '<vertex x="43.20323" y="43.08274" z="15.5"/>'
        '<vertex x="0" y="0" z="0"/>'
        '</vertices><triangles><triangle v1="0" v2="1" v3="2"/></triangles></mesh></object></resources>\n'
        '</model>\n'
    )
    extra = '<metadata key="note" value="/home/alice/secret.stl"/>' if leak else ""
    cfg_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<config><object id="2"><metadata key="name" value="palm_frame.stl"/>'
        '<part id="1" subtype="normal_part"><metadata key="name" value="palm_frame.stl"/>'
        '<metadata key="matrix" value="1 0 0 130 0 1 0 130 0 0 1 15.5 0 0 0 1"/>'
        f'{extra}</part></object>'
        f'<plate><metadata key="plater_id" value="1"/><metadata key="plater_name" value="{plater_name}"/></plate>'
        '</config>\n'
    )
    with ZipFile(path, "w", ZIP_DEFLATED) as z:
        z.writestr("3D/3dmodel.model", model_xml)
        z.writestr("3D/Objects/part.stl_1.model", obj_xml)
        z.writestr("Metadata/model_settings.config", cfg_xml)
        if include_gcode:
            z.writestr("Metadata/plate_1.gcode", "; fake gcode\nG0 X0 Y0\n")


class LinuxReviewTests(unittest.TestCase):
    def test_linux_only_guard(self) -> None:
        with mock.patch.object(runner.sys, "platform", "darwin"):
            with self.assertRaisesRegex(RuntimeError, "Linux-only"):
                runner.ensure_linux()

    def test_preflight_valid_and_rejections(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            good = t / "good.3mf"
            _make_sample_3mf(good)
            info = preflight.preflight_3mf(good)
            self.assertEqual(info["plates"], 1)
            self.assertEqual(info["plater_names"], [""])
            self.assertEqual(info["parts"], ["palm_frame.stl"])

            named = t / "named.3mf"
            _make_sample_3mf(named, plater_name="Plate 1")
            with self.assertRaisesRegex(ValueError, "plater_name must be blank"):
                preflight.preflight_3mf(named)

            with_gcode = t / "gcode.3mf"
            _make_sample_3mf(with_gcode, include_gcode=True)
            with self.assertRaisesRegex(ValueError, "G-code"):
                preflight.preflight_3mf(with_gcode)

            leaked = t / "leak.3mf"
            _make_sample_3mf(leaked, leak=True)
            with self.assertRaisesRegex(ValueError, "local filesystem path"):
                preflight.preflight_3mf(leaked)

    def test_inject_palm_wrist_blockers(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            src, dst = t / "src.3mf", t / "dst.3mf"
            _make_sample_3mf(src)
            info = preflight.inject_cylindrical_blockers(src, dst, stl_bounds_min=(-40.45, -25.0, -15.5))
            self.assertEqual(len(info["support_blockers"]), 4)
            self.assertEqual(info["plater_names"], [""])
            with ZipFile(dst) as z:
                cfg = ET.fromstring(z.read("Metadata/model_settings.config"))
                b_names = [
                    p.find("metadata[@key='name']").get("value")
                    for p in cfg.iter("part")
                    if p.get("subtype") == "support_blocker"
                ]
                self.assertEqual(
                    b_names,
                    [f"wrist_bore_blocker_{i}" for i in range(1, 5)],
                )

    def test_no_hardcoded_machine_paths_in_module(self) -> None:
        pattern = re.compile(r"/(home|mnt|Users)/")
        for py in PKG_ROOT.rglob("*.py"):
            if py.name == "test_linux_review.py":
                continue
            text = py.read_text()
            self.assertIsNone(pattern.search(text), f"hardcoded machine path in {py.name}")


if __name__ == "__main__":
    unittest.main()
