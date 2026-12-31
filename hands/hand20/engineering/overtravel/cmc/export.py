"""Write the thumb trial files and read every one back.

python -m engineering.overtravel.cmc.export RELEASE/assembly.step --out DIR [--full]

thumb_release.step      released thumb, for comparison
thumb_cmc_trial.step    the same thumb with both clips and their two longer screws
hand_cmc_trial.step     whole released hand with that thumb (--full)
parts/*.step            each new part in the thumb_cmc drive frame
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cadquery as cq

from engineering.overtravel.cmc import check as T
from engineering.overtravel.cmc import clip as K
from engineering.overtravel.cmc import common as C

COLOR = {'cmc_back_clip': '#D0452F', 'cmc_bend_clip': '#E08A1E', 'cmc_back_pin': '#5B6266', 'cmc_bend_pin': '#5B6266'}


def paint(name, material='') -> str:
    if name in COLOR:
        return COLOR[name]
    if name.startswith(('loom_', 'tap_')):
        return '#C9A227'
    return '#8EA4B8' if material.startswith('17-4') else '#B9C4AA' if material.startswith('7075') \
        else '#5B6266' if 'screw' in name else '#D5D8DA'


def write(path: Path, shapes: dict, materials: dict) -> dict:
    """One named component per part, then check names, volumes, places and validity."""
    a = cq.Assembly(name=f'{path.stem}_file')
    for n, s in shapes.items():
        c = paint(n, materials.get(n, ''))
        a.add(s, name=n, color=cq.Color(*[int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)]))
    path.parent.mkdir(parents=True, exist_ok=True)
    a.export(str(path), exportType='STEP')
    back = C.read_step(path)
    if list(back) != list(shapes):
        raise ValueError(f'{path.name}: names changed on the way')
    err = max(abs(back[n].Volume() / s.Volume() - 1) for n, s in shapes.items())
    move = max((back[n].Center() - s.Center()).Length for n, s in shapes.items())
    bad = [n for n, s in back.items() if not s.isValid() or s.Volume() <= 0]
    if err > 1e-4 or move > 1e-3 or bad:
        raise ValueError(f'{path.name}: volume {err:.1e}, moved {move:.1e}, invalid {bad}')
    return {'parts': len(back), 'volume_error': float(f'{err:.1e}'), 'moved_mm': float(f'{move:.1e}'), 'sha256': C.sha(path)}


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--full', action='store_true')
    a = p.parse_args()
    solids, rows = C.release(a.step)
    mat, new = {n: r['material'] for n, r in rows.items()}, T.parts()
    gone = [K.replaced(s) for s in K.SIDES]
    thumb = {n: s for n, s in solids.items() if rows[n]['link'].startswith('thumb') or 'thumb' in n}
    fit = lambda d: {**{n: s for n, s in d.items() if n not in gone}, **new}
    out = {'release_step_sha256': C.sha(a.step), 'removed_from_release': gone, 'added': list(new)}
    out['thumb_release.step'] = write(a.out / 'thumb_release.step', thumb, mat)
    out['thumb_cmc_trial.step'] = write(a.out / 'thumb_cmc_trial.step', fit(thumb), mat)
    if a.full:
        out['hand_cmc_trial.step'] = write(a.out / 'hand_cmc_trial.step', fit(solids), mat)
    for side in K.SIDES:
        s = K.clip(side)
        b = s.BoundingBox()
        out[f'parts/cmc_{side}_clip.step'] = {
            **write(a.out / 'parts' / f'cmc_{side}_clip.step', {f'cmc_{side}_clip': s}, {}),
            'volume_mm3': round(s.Volume(), 1), 'mass_g_at_7.8': round(s.Volume() * 7.8e-3, 2),
            'size_mm': [round(v, 2) for v in (b.xlen, b.ylen, b.zlen)]}
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / 'files.json').write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps({k: v if not isinstance(v, dict) else {q: w for q, w in v.items() if 'sha' not in q} for k, v in out.items()}))


if __name__ == '__main__':
    main()
