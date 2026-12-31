"""Join the separate check outputs into results.json, with the sources they belong to.

python -m engineering.overtravel.collect DIR RELEASE/assembly.step --out engineering/overtravel/results.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).parent
SOURCES = ('limiter.py', 'room.json', 'release.py', 'check.py', 'skin.py', 'strength.py', 'wires.py',
           'bounds.py', 'feasibility.py', 'rig.py', 'export.py')
FILES = ('bench', 'rest', 'poses', 'skin', 'rig', 'strength', 'strength_extra', 'bounds', 'wires', 'hits', 'faces', 'palm',
         'thumb_room', 'files')


def digest(name: str) -> str:
    return hashlib.sha256((HERE / name).read_bytes()).hexdigest()


def slim(name, data):
    """Keep the verdicts, drop the long per-pair lists."""
    if name == 'rest':
        pairs = {k: v for k, v in data.items() if 'gap_mm' in v}
        threads = {k: v['overlap_mm3'] for k, v in pairs.items() if k.split('/')[0][:-5] == k.split('/')[1][:-6]}
        clear = {k: v['gap_mm'] for k, v in pairs.items() if v['gap_mm'] > 0}
        return {'pairs_checked': len(pairs),
                'overlaps': {k: v['overlap_mm3'] for k, v in pairs.items() if v['overlap_mm3'] > 0 and k not in threads},
                'modelled_thread_mm3': max(threads.values()),
                'touching': sorted(k for k, v in pairs.items() if v['gap_mm'] == 0 and k not in threads),
                'smallest_gaps_mm': dict(sorted(clear.items(), key=lambda t: t[1])[:14]),
                'cheeks': {k: v for k, v in data.items() if 'added_mm3' in v}}
    if name == 'wires':
        return {'spare_length': data['spare_length'],
                'past_limit': {k: [[r['deg'], r['radius_mm']] for r in v] for k, v in data['past_limit'].items()}}
    if name == 'skin':
        return {c: dict(sorted(((k, v['radial_gap_mm']) for k, v in d.items()), key=lambda t: t[1])) for c, d in data.items()}
    if name == 'strength':
        return {j: {k: v for k, v in r.items() if k not in ('parent_at_xyz',)} for j, r in data.items()}
    return data


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('dir', type=Path)
    p.add_argument('step', type=Path)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    out = {'release_step_sha256': hashlib.sha256(a.step.read_bytes()).hexdigest(),
           'sources_sha256': {n: digest(n) for n in SOURCES}}
    for n in FILES:
        out[n] = slim(n, json.loads((a.dir / f'{n}.json').read_text()))
    if out['files']['release_step_sha256'] != out['release_step_sha256']:
        raise SystemExit('The exported trial came from another release STEP')
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
