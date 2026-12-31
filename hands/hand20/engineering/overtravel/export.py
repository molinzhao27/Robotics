"""Write the trial files and read every one back.

python -m engineering.overtravel.export RELEASE/assembly.step --out DIR [--full | --rig-only]

middle_finger_trial.step   released middle finger with the limiters fitted
middle_finger_release.step the same finger unchanged, for comparison
hand_trial.step            whole released hand with the middle finger changed (--full)
parts/*.step               each new part in its own drive frame
rig/*.step, rig/*.stl      print rig, STL turned onto the bed (all that --rig-only writes)
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from shapely import Polygon
from shapely.ops import unary_union

from engineering.overtravel import check as C
from engineering.overtravel import limiter as L
from engineering.overtravel import release as R
from engineering.overtravel import rig as G

RED, SAND, STEEL, GREY = '#C8402F', '#D8B878', '#8FA3B5', '#C9CDD1'


def color(name, material):
    if name.startswith('limit_'):
        return SAND if name.endswith('_cheek') else RED
    return SAND if material == 'PETG' else STEEL if material[:4] in ('17-4', '7075') else GREY


def write(path: Path, shapes: dict, materials: dict | None = None) -> dict:
    """One named component per part, then check names, volumes and validity."""
    a = cq.Assembly(name=f'{path.stem}_file')
    for n, s in shapes.items():
        c = color(n, (materials or {}).get(n, ''))
        a.add(s, name=n, color=cq.Color(*[int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)]))
    path.parent.mkdir(parents=True, exist_ok=True)
    a.export(str(path), exportType='STEP')
    back = R.read_step(path)
    if list(back) != list(shapes):
        raise ValueError(f'{path.name}: names changed on the way')
    err = max(abs(back[n].Volume() / s.Volume() - 1) for n, s in shapes.items())
    move = max((back[n].Center() - s.Center()).Length for n, s in shapes.items())
    bad = [n for n, s in back.items() if not s.isValid()]
    if err > 1e-4 or move > 1e-3 or bad:
        raise ValueError(f'{path.name}: volume {err:.1e}, moved {move:.1e}, invalid {bad}')
    return {'parts': len(back), 'volume_error': float(f'{err:.1e}'), 'moved_mm': float(f'{move:.1e}'), 'sha256': sha(path)}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


SLOT = .4                   # one nozzle width. A narrower slot cannot be printed.
LAYER = .12


def section(m: trimesh.Trimesh, z: float):
    s = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if s is None:
        return Polygon()
    to = np.eye(4)
    to[2, 3] = -z
    return unary_union(s.to_2D(to_2D=to)[0].polygons_full)


def layers(m: trimesh.Trimesh) -> dict:
    """Slots too thin to print, loose pieces on the bed and islands that start in air."""
    slot, start, below = 0., 0, None
    first = None
    for z in np.arange(LAYER / 2, m.bounds[1, 2], LAYER):
        p = section(m, z)
        pieces = getattr(p, 'geoms', [p])
        first = first or len(pieces)
        shut = p.buffer(SLOT / 2, join_style='mitre').buffer(-SLOT / 2, join_style='mitre').difference(p)
        # Corners close a little too. A real slot has length and a mean width over 0.02.
        slot = max([slot] + [g.area for g in getattr(shut, 'geoms', [shut])
                             if g.length > 6 * SLOT and g.area > .01 * g.length])
        if below is not None:
            start += sum(not g.intersects(below) for g in pieces)
        below = p
    return {'thin_slot_mm2': round(slot, 3), 'bed_pieces': first, 'air_starts': int(start)}


def printable(shape: cq.Shape, path: Path) -> dict:
    """STL on the bed, then mesh checks. This is geometry only, nothing was sliced."""
    v, f = C.mesh(shape, .01)
    path.parent.mkdir(parents=True, exist_ok=True)
    trimesh.Trimesh(v, f).export(path)
    m = trimesh.load(path)
    n, tri = m.face_normals[:, 2], m.triangles
    bed = (n < -.99) & (tri[..., 2].max(1) < .01)
    level = (n < -.99) & (tri[..., 2].min(1) > .01)
    steep = (n < -np.sin(np.radians(45.5))) & (tri[..., 2].min(1) > .01)
    patches = trimesh.graph.connected_components(
        m.face_adjacency[steep[m.face_adjacency].all(1)], nodes=np.flatnonzero(steep), min_len=1)
    # A patch bridges across its short way.
    span = 0.
    for p in patches:
        q = tri[p][..., :2].reshape(-1, 2)
        w = [np.ptp(q @ [np.cos(t), np.sin(t)]) for t in np.linspace(0, np.pi, 37)]
        span = max(span, float(min(w)))
    return {'stl_sha256': sha(path), 'watertight': bool(m.is_watertight),
            'volume_error': round(abs(m.volume / shape.Volume() - 1), 5), 'size_mm': m.extents.round(2).tolist(),
            'bed_area_mm2': round(float(m.area_faces[bed].sum()), 1), 'widest_unsupported_mm': round(span, 2),
            'level_over_air_mm2': round(float(m.area_faces[level].sum()), 2), **layers(m)}


def hand(a, solids: dict, out: dict):
    """Everything but the rig."""
    rows = {q['name']: q for q in json.loads((a.step.parent / 'manifest.json').read_text())['parts']}
    extra = R.additions(R.MIDDLE, ('middle_pip',), solids)
    gone = {x.replaces for x in extra if x.replaces}
    mat = {**{n: r['material'] for n, r in rows.items()}, **{x.name: x.material for x in extra}}
    new = {x.name: x.world for x in extra}
    finger = {n: s for n, s in solids.items() if rows[n]['link'].startswith('middle_')}
    out['removed_from_release'] = sorted(gone)
    out['middle_finger_release.step'] = write(a.out / 'middle_finger_release.step', finger, mat)
    out['middle_finger_trial.step'] = write(
        a.out / 'middle_finger_trial.step', {**{n: s for n, s in finger.items() if n not in gone}, **new}, mat)
    if a.full:
        whole = {n: s for n, s in solids.items() if n not in gone}
        out['hand_trial.step'] = write(a.out / 'hand_trial.step', {**whole, **new}, mat)
    for x in extra:
        if not x.name.endswith('_screw'):
            r = write(a.out / 'parts' / f'{x.name}.step', {x.name: x.local}, mat)
            out[f'parts/{x.name}.step'] = {**r, 'material': x.material, 'volume_mm3': round(x.local.Volume(), 2)}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', type=Path)
    p.add_argument('--out', type=Path, required=True)
    some = p.add_mutually_exclusive_group()
    some.add_argument('--full', action='store_true')
    some.add_argument('--rig-only', action='store_true')
    a = p.parse_args()
    solids = R.read_step(a.step)
    out = {'release_step_sha256': sha(a.step)}
    if not a.rig_only:
        hand(a, solids, out)
    for n, s in G.parts(solids).items():
        r = write(a.out / 'rig' / f'{n}.step', {n: s}, {n: 'PETG'})
        out[f'rig/{n}'] = {**r, 'volume_mm3': round(s.Volume(), 1), **printable(G.flat(n, s), a.out / 'rig' / f'{n}.stl')}
    (a.out / 'files.json').write_text(json.dumps(out, indent=1) + '\n')
    for k, v in out.items():
        print(k, json.dumps(v) if not isinstance(v, dict) else json.dumps({q: w for q, w in v.items() if 'sha' not in q}))


if __name__ == '__main__':
    main()
