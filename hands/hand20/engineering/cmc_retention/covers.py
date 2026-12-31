"""Solve the two fabric covers from this source and keep one file per pose, posed in world mm.

    python -m engineering.cmc_retention.covers build DIR seam:rest pearl:rest

Plate has no part behind the thumb opposition and CMC motors, so only Seam and Pearl can
stop a wire that rides out there. Each file records the hashes of the source it came from.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

MODULE = {'seam': ('balanced', 'balanced_glove'), 'pearl': ('organic', 'organic_skin')}
SOURCES = ('slim/profile.py', 'slim/architecture/profile.json', 'slim/balanced.py', 'slim/organic.py',
           'handcad/balanced.py', 'handcad/organic.py')


def source_hashes():
    return {s: sha256(Path(s).read_bytes()).hexdigest() for s in SOURCES}


def build(folder: Path, family: str, pose: str):
    from importlib import import_module
    module, name = MODULE[family]
    out = folder / f'{family}_{pose}'
    if (out / 'source.json').exists():
        return
    t0, builder = time.time(), import_module(f'slim.{module}')
    if pose not in builder.SUPPORTED_POSES:
        raise SystemExit(f'{family} has no verified drape for {pose}')
    parts = {p.name: p for p in builder.build(pose)}
    out.mkdir(parents=True, exist_ok=True)
    parts[name].shape.exportBrep(str(out / 'skin.brep'))
    (out / 'source.json').write_text(json.dumps(dict(parts=sorted(parts), skin=name, sha256=source_hashes()), indent=1))
    print(family, pose, sorted(parts), f'{time.time() - t0:.0f} s', flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', choices=('build',))
    p.add_argument('folder', type=Path)
    p.add_argument('covers', nargs='+', help='family:pose')
    a = p.parse_args()
    for c in a.covers:
        build(a.folder, *c.split(':'))
