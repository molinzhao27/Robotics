"""Copy the guide beside the exports and record every file with its hash."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import shutil
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from qualification.thumb_pad_tool.build import NAMES, sha

HOST = re.compile(rb'/Users/|/home/|/private/|/tmp/|[A-Z]:\\\\')


def write(out: Path) -> dict:
    proof = json.loads((out / 'verification.json').read_text())
    if not proof['passed']:
        raise SystemExit('verification.json does not pass')
    shutil.copyfile(Path(__file__).with_name('README.md'), out / 'GUIDE.md')
    (out / 'manifest.json').unlink(missing_ok=True)
    files = {p.relative_to(out).as_posix(): p for p in sorted(out.rglob('*')) if p.is_file()}
    leaks = [n for n, p in files.items() if HOST.search(p.read_bytes())]
    if leaks:
        raise SystemExit(f'host paths in {leaks}')
    parts = proof['build']['parts']
    data = {
        'name': 'hand20_slim_thumb_pad_mold', 'component': 'thumb_ip_pad', 'variant': 'Slim, bare',
        'status': 'Print development. CAD checked. Not sliced, printed or cast here',
        'does_not_release': 'Any OEM, powered or purchase hold. The pad geometry is unchanged',
        'print': {'printer': 'Anycubic Kobra X', 'material': 'PETG', 'nozzle_mm': .4, 'supports': 'none',
                  'start_from': {'layer_mm': .12, 'walls': 4, 'infill': '25% gyroid'},
                  'parts': {n: parts[n] for n in NAMES.values()}, 'plate': proof['build']['plate']},
        'hardware': '4 x M3x25 screws, nuts and washers', 'units': 'mm',
        'files': {n: {'bytes': p.stat().st_size, 'sha256': sha(p)} for n, p in files.items()}}
    (out / 'manifest.json').write_text(json.dumps(data, indent=1) + '\n')
    return data


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    print(f"{len(write(p.parse_args().out)['files'])} files recorded, no host paths")
