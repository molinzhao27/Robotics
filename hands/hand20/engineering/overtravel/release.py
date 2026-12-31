"""Read the released assembly STEP as named solids, then place limiter parts on it."""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import cadquery as cq
import numpy as np

from engineering.overtravel import limiter as L
from handcad.core import place
from slim.profile import DIGITS, FINGERS, drive_frame, joints

JOINT = {j.name: j for j in joints()}


def read_step(path: Path) -> dict[str, cq.Shape]:
    """Every named component, in world mm at zero pose."""
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

    doc = TDocStd_Document(TCollection_ExtendedString('step'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if int(reader.ReadFile(str(path))) != 1 or not reader.Transfer(doc):
        raise ValueError(f'Cannot read {path}')
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots, out = TDF_LabelSequence(), {}
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        parts = TDF_LabelSequence()
        XCAFDoc_ShapeTool.GetComponents_s(roots.Value(i), parts)
        for k in range(1, parts.Length() + 1):
            label, name = parts.Value(k), TDataStd_Name()
            label.FindAttribute(TDataStd_Name.GetID_s(), name)
            key = name.Get().ToExtString()
            if key in out:
                raise ValueError(f'Duplicate part {key}')
            out[key] = cq.Shape.cast(XCAFDoc_ShapeTool.GetShape_s(label))
    return out


def links_of(step: Path) -> dict[str, str]:
    """Part name to moving link, from the manifest beside the STEP."""
    manifest = json.loads((Path(step).parent / 'manifest.json').read_text())
    return {p['name']: p['link'] for p in manifest['parts']}


def subtree(link: str) -> set[str]:
    out = {link}
    for j in joints():
        if j.parent in out:
            out.add(j.child)
    return out


@dataclass(frozen=True)
class Added:
    name: str
    joint: str          # its frame
    link: str           # what it is fixed to
    local: cq.Shape
    material: str
    replaces: str | None = None

    @property
    def world(self) -> cq.Shape:
        return place(self.local, drive_frame(self.joint))


def additions(joints_: tuple[str, ...], bars: tuple[str, ...], release=None) -> list[Added]:
    """Limiter parts for the listed joints, on their parent links."""
    out = []
    for j in joints_:
        parent = JOINT[j].parent
        out.append(Added(f'limit_{j}_arch', j, parent, L.arch(j), '17-4PH H900 stainless steel'))
        out.append(Added(f'limit_{j}_screw', j, parent, L.arch_screw(j), 'SUSXM7 stainless steel',
                         L.replaced_screw(j)))
    for j in bars:
        parent = JOINT[j].parent
        old = f'{parent}_cheek'
        body = place(release[old], np.linalg.inv(drive_frame(j))) if release else None
        out.append(Added(f'limit_{j}_bar', j, parent, L.bar(j), 'PETG'))
        out.append(Added(f'limit_{parent}_cheek', j, parent, L.trial_cheek(j, body), 'PETG', old))
    return out


MIDDLE = ('middle_mcp', 'middle_pip', 'middle_dip')
BENDS = tuple(f'{f}_{s}' for f in FINGERS for s in ('mcp', 'pip', 'dip'))
PIPS = tuple(f'{f}_pip' for f in FINGERS)
__all__ = ['Added', 'BENDS', 'DIGITS', 'JOINT', 'MIDDLE', 'PIPS', 'additions', 'links_of', 'read_step', 'subtree']
