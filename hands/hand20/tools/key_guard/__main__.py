"""python -m tools.key_guard --out DIR  ->  STEP and STL of the guard, STEP of its screw, report.json"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq

from . import core


def main(argv=None):
    a = argparse.ArgumentParser(prog='python -m tools.key_guard', description=__doc__)
    a.add_argument('--out', type=Path, required=True)
    out = a.parse_args(argv).out
    out.mkdir(parents=True, exist_ok=True)
    g, s = core.guard(), core.screw()
    cq.exporters.export(cq.Workplane(obj=g), str(out / 'index_key_guard.step'))
    cq.exporters.export(cq.Workplane(obj=s), str(out / 'index_key_guard_screw.step'))
    # Print pose: the flat outer face on the bed.
    flat = g.rotate(cq.Vector(), cq.Vector(0, 1, 0), -90.)
    b = flat.BoundingBox()
    flat = flat.translate((-b.center.x, -b.center.y, -b.zmin))
    cq.exporters.export(cq.Workplane(obj=flat), str(out / 'index_key_guard_print.stl'), tolerance=.01,
                        angularTolerance=.1)
    b = g.BoundingBox()
    report = dict(
        frame='index_mcp bone-local mm: -X thumb, +Y distal, +Z back of hand',
        bounds=[[round(v, 3) for v in p] for p in ((b.xmin, b.ymin, b.zmin), (b.xmax, b.ymax, b.zmax))],
        volume_mm3=round(g.Volume(), 1), petg_mass_g=round(g.Volume() * 1.27e-3, 2),
        wall_mm=core.WALL, wire_gap_mm=round(core.GAP, 3), outer_x=round(core.OUTER, 3),
        screw=f'M1.6x{core.SCREW:g}, low head, replaces index_mcp_cheek_screw_1',
        sha256={p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(out.glob('index_key_guard*.st*'))})
    (out / 'report.json').write_text(json.dumps(report, indent=1) + '\n')
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()
