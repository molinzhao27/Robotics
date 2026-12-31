"""Write the trial files with this pair and read every one back.

python -m engineering.overtravel.cmc_fit.export RELEASE/assembly.step --out DIR [--full]

Same files and same read-back check as the first study. `parts/` also gets each clip as
it leaves the machine, with STOCK still on the end face.
"""
from __future__ import annotations

import json
import sys
from math import degrees
from pathlib import Path

from engineering.overtravel.cmc import export as E
from engineering.overtravel.cmc_fit import check, clip as K

E.K, E.T = K, check.T               # this process only


def main():
    E.main()
    out = Path(sys.argv[sys.argv.index('--out') + 1])
    log = json.loads((out / 'files.json').read_text())
    for s in K.SIDES:
        raw = K.clip(s, K.PAST - degrees(K.STOCK / K.ARM))
        n = f'cmc_{s}_clip_with_stock'
        log[f'parts/{n}.step'] = {**E.write(out / 'parts' / f'{n}.step', {n: raw}, {}), 'volume_mm3': round(raw.Volume(), 1)}
    (out / 'files.json').write_text(json.dumps(log, indent=1) + '\n')


if __name__ == '__main__':
    main()
