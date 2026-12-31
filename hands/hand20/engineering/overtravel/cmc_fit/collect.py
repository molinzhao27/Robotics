"""Join the check outputs into results.json, with the sources and inputs they belong to.

python -m engineering.overtravel.cmc_fit.collect DIR RELEASE/assembly.step COVERS --out engineering/overtravel/cmc_fit/results.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from engineering.overtravel.cmc.common import sha

HERE = Path(__file__).parent
SOURCES = ('clip.py', 'check.py', 'covers.py', 'strength.py', 'wires.py', 'budget.py', 'export.py')
REUSED = ('common.py', 'check.py', 'strength.py', 'export.py')        # of the first study
FILES = ('bench', 'rest', 'poses', 'fit', 'covers', 'wire_room', 'wires_free', 'wires_walls', 'strength_back', 'strength_bend',
         'mesh', 'first_pair', 'budget', 'files')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('dir', type=Path)
    p.add_argument('step', type=Path)
    p.add_argument('covers', type=Path)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    out = {'release_step_sha256': sha(a.step), 'sources_sha256': {n: sha(HERE / n) for n in SOURCES},
           'reused_sha256': {n: sha(HERE.parent / 'cmc' / n) for n in REUSED},
           'cover_brep_sha256': {f'{f.parent.name}/{f.name}': sha(f) for f in sorted(a.covers.glob('*/*.brep')) if 'nail' not in f.name}}
    out |= {n: json.loads((a.dir / f'{n}.json').read_text()) for n in FILES}
    if out['files']['release_step_sha256'] != out['release_step_sha256']:
        raise SystemExit('The exported trial came from another release STEP')
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
