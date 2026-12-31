"""Join the check outputs into results.json, with the sources they belong to.

python -m engineering.overtravel.cmc.collect DIR RELEASE/assembly.step --out engineering/overtravel/cmc/results.json
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from engineering.overtravel.cmc.common import sha

HERE = Path(__file__).parent
SOURCES = ('clip.py', 'room.json', 'common.py', 'check.py', 'fabric.py', 'strength.py', 'wires.py', 'bounds.py', 'export.py')
FILES = ('bench', 'rest', 'poses', 'fit', 'fabric', 'strength_back', 'strength_bend', 'strength_back_fine',
         'strength_bend_fine', 'wires', 'bounds', 'files')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('dir', type=Path)
    p.add_argument('step', type=Path)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    out = {'release_step_sha256': sha(a.step), 'sources_sha256': {n: sha(HERE / n) for n in SOURCES}}
    out |= {n: json.loads((a.dir / f'{n}.json').read_text()) for n in FILES}
    if out['files']['release_step_sha256'] != out['release_step_sha256']:
        raise SystemExit('The exported trial came from another release STEP')
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
