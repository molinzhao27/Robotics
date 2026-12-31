"""Pack the study output into the small files kept with the code: results.json, travel.csv, shapes65.npz.

python -m verification.cmc_equilibrium.collect --out DIR
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from slim.wiring import routes
from verification.cmc_equilibrium import solve as S
from verification.cmc_equilibrium.study import _sweep

HERE = Path(__file__).parent
ROOT = HERE.parents[1]
SOURCES = ('slim/architecture/profile.json', 'slim/palm.py', 'slim/electronics.py', 'slim/wiring/rod.py',
           'slim/wiring/routes.py', 'slim/wiring/shapes.py', 'slim/wiring/simulate.py', 'slim/wiring/shapes.npz',
           'slim/wiring/summary.json')
SECOND = 88                # grid whose opening run rests in the second shape at 65 degrees


def rounded(v):
    if isinstance(v, dict):
        return {k: rounded(x) for k, x in v.items()}
    if isinstance(v, list):
        return [rounded(x) for x in v]
    return float(f'{v:.4g}') if isinstance(v, float) else v


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    read = lambda n: json.loads((a.out / n).read_text())
    rows = []
    for planes in (True, False):
        for nodes in (44, 66, 88):
            for path in ('up', 'down'):
                for q, (_, r) in sorted(_sweep(a.out, path + ('' if planes else '_free'), nodes).items()):
                    rows.append(dict(planes=int(planes), nodes=nodes, path=path, deg=f'{q:g}', radius_mm=f"{r['R']:.3f}", energy=f"{r['energy']:.5f}",
                                     leftover_force=f"{r['residual']:.0e}", past_zone_mm=f"{r['past_zone']:.3f}"))
    with (HERE / 'travel.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, rows[0], lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
    first = _sweep(a.out, 'up_free', 44)[65.][0]
    second, info = S.settle(S.resample(_sweep(a.out, 'down_free', SECOND)[65.][0], 44), 65., planes=False)
    assert info['settled']
    np.savez_compressed(HERE / 'shapes65.npz', first=first, second=second, held=_sweep(a.out, 'up', 44)[65.][0])
    fits = {t: read(f'fit_{t}.json') for t in ('travel', 'poses_a', 'poses_b', 'other', 'plate')}
    summary = read('summary.json')
    result = dict(
        base='0404b41c32f5232c2d9801a32957a729f668460e',
        sources={n: hashlib.sha256((ROOT / n).read_bytes()).hexdigest() for n in SOURCES},
        wire=dict(od_mm=S.OD, cut_lengths_free_mm=[float(v) for v in S.lengths()]),
        basis='Radii to the wire centreline. past_zone is wire surface beyond the 1.70 mm rear zone, measured from the motor back (X -9.55). '
              'The solver planes are 1.30 mm from the motor back.',
        sweeps=summary['sweeps'], pairs=summary['pairs'],
        audit_release=read('audit_release.json'), audit_route168=read('audit_route168.json'),
        between_route168=read('between_route168.json'), past_limit=dict(planes=read('past.json'), free=read('past_free.json')),
        second_shape_65=dict(first=S.radius(first), second=S.radius(second), apart_mm=S.distance(first, second),
                             past_zone_first=S.zone(first, 65.)['past_zone'], past_zone_second=S.zone(second, 65.)['past_zone']),
        export_moving148=read('export.json'),
        fit={t: [dict(case=r['case'], q=r['q'], kind=r['kind'], past_zone=r['past_zone'], loom=r['loom'], nearest=r['parts'][:1]) for r in v] for t, v in fits.items()},
        covers={t: read(f'covers_{t}.json') for t in ('seam_neutral', 'seam_hero', 'pearl_neutral', 'pearl_hero')},
        layouts=dict(tried_single=len(read('layout_search.json')), four_wire=sorted(read('layout_four.json'), key=lambda m: m['past_zone'])),
    )
    (HERE / 'results.json').write_text(json.dumps(rounded(result), separators=(',', ':')) + '\n')
    print({f.name: f.stat().st_size for f in HERE.glob('*.*')})
    print(rounded(result['second_shape_65']))


if __name__ == '__main__':
    main()
