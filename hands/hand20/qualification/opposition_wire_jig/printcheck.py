"""Print check without a slicer: imitation toolpaths, judged by the repo's own audit.

Each part is cut into 0.20 mm layers and filled the way print-review176 did: 4 classic
walls of 0.42 mm, solid skins, sparse infill. printing.production.toolpaths then looks for
beads in air, long reaches, dropped walls and closed holes, with the same limits as for real
G-code. It is a design check. A real slice on the print PC still decides.

python -m qualification.opposition_wire_jig.printcheck --stl DIR --out FILE
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import shapely
import trimesh
from shapely import LineString, unary_union

from printing.production import toolpaths

LAYER, WIDTH, WALLS = .2, .42, 4
SPACING = WIDTH - LAYER * (1 - np.pi / 4)         # neighbouring beads overlap a little
SKIN = 4                                          # solid layers under and over every surface
DROPPED = .78                                     # classic walls thinner than this get no bead


def _lines(shape, pitch, angle):
    """Straight fill across a shape."""
    if shape.is_empty:
        return []
    c = (0, 0)
    turned = shapely.affinity.rotate(shape, -angle, origin=c)
    x0, y0, x1, y1 = turned.bounds
    # Sparse lines keep their direction and stack from layer to layer, much like gyroid does.
    rows = [LineString([(x0 - 1, y), (x1 + 1, y)]) for y in np.arange(np.floor(y0 / pitch) * pitch, y1 + pitch, pitch)]
    hits = shapely.intersection(np.array(rows), turned.buffer(0))
    return [shapely.affinity.rotate(g, angle, origin=c) for g in shapely.get_parts(hits)
            if g.geom_type == 'LineString' and g.length > .2]


def layers(mesh, name, infill):
    solid = toolpaths.manifold(mesh)
    n = int(np.floor(mesh.bounds[1, 2] / LAYER + .5 - 1e-6))
    cuts = [toolpaths.section(solid, (k + .5) * LAYER) for k in range(n)]
    out = []
    for k, cut in enumerate(cuts):
        layer = toolpaths.Layer(round((k + 1) * LAYER, 3), LAYER)
        paths = layer.model[name]
        thin = DROPPED / 2 - .001
        area = cut.buffer(-thin, join_style='mitre').buffer(thin, join_style='mitre')
        for w in range(WALLS):
            ring = area.buffer(-(WIDTH / 2 + w * SPACING), join_style='mitre')
            for p in toolpaths.pieces(ring):
                paths += [(WIDTH, list(r.coords)) for r in (p.exterior, *p.interiors)]
        inside = area.buffer(-(WIDTH / 2 + (WALLS - .5) * SPACING), join_style='mitre')
        if not inside.is_empty:
            near = [cuts[j] if 0 <= j < n else shapely.Polygon() for j in range(k - SKIN, k + SKIN + 1)]
            core = inside.intersection(shapely.intersection_all(near)).buffer(-.3).buffer(.3)
            for part, pitch in ((inside.difference(core), SPACING), (core, WIDTH / infill)):
                paths += [(WIDTH, list(g.coords)) for g in _lines(part, pitch, 45 if k % 2 and part is not core else -45)]
        out.append(layer)
    return out


def audit(mesh, name, infill=.25):
    """The repo's audit on the imitation, plus a reading of the bare shape without any infill."""
    m = mesh.copy()
    m.apply_translation(-m.bounds[0])
    seen = toolpaths.audit(SimpleNamespace(info=dict(name=name), mesh=m), layers(m, name, infill))
    solid = toolpaths.manifold(m)
    below, shape = None, []
    for k in range(seen['layers']):
        cut = toolpaths.section(solid, (k + .5) * LAYER)
        if below is not None:
            for piece in toolpaths.pieces(cut - below.buffer(toolpaths.OVERLAP), .01):
                far = toolpaths.reach(piece, below)
                shape.append(dict(z_mm=round((k + 1) * LAYER, 2), reach_mm=round(far, 2), mm2=round(piece.area, 2),
                                  box_mm=[round(v, 1) for v in piece.bounds]))
        below = cut
    holes = [h for h in seen['vertical_holes'] if h['clear_mm'] < .3] + \
            [h for h in seen['horizontal_bores'] if h['slicer_clear_mm'] < .3]
    return dict(layers=seen['layers'], bodies=seen['bodies'], floating=seen['floating'], uncovered=seen['missing_edge'],
                closed_holes=holes, reaches=seen['overhang'], shape_steps=sorted(shape, key=lambda r: -r['reach_mm']))


def short(name, r):
    big = lambda rows, key: max(rows, key=lambda q: q[key]) if rows else '-'
    return (f"{name:14s} bodies {r['bodies']}  air {len(r['floating'])}  uncovered {len(r['uncovered'])} {big(r['uncovered'], 'mm2')}\n"
            f"{'':14s} closed {r['closed_holes'] or 0}\n{'':14s} reach>1 {len(r['reaches'])} {r['reaches'][:1]}\n"
            f"{'':14s} bare shape steps {len(r['shape_steps'])} {r['shape_steps'][:4]}")


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--stl', type=Path, required=True)
    p.add_argument('--only', nargs='*')
    p.add_argument('--infill', type=float, default=.25)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    result = {}
    for f in sorted(a.stl.glob('*.stl')):
        if f.stem.startswith(('plate_all', 'review')) or a.only and f.stem not in a.only:
            continue
        result[f.stem] = audit(trimesh.load(f), f.stem, a.infill)
        print(short(f.stem, result[f.stem]), flush=True)
    if a.out:
        a.out.write_text(json.dumps(result, indent=1) + '\n')
