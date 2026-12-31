"""Build only the solids used by the full Plate reach check.

The native reach builder discards moving jackets and rear taps. Its twenty motor
tail keepouts remain active. This entry point computes the retained electronics
directly with the two original CAD constructors. The final independent export
binding verifies the inventory, link, volume and outer sizes of every hard and
soft part against the complete Plate hand, including all retained electronics.
"""
from hashlib import sha256
import argparse
import json
from pathlib import Path
import resource
from time import monotonic

import reach_bodies as B

# Changing the partition between the rigid and moving electronics requires a
# fresh review. These are the exact files whose selection was inspected.
ELECTRONICS = 'afaad1b8c78f693d4453ac2d336832be5e757e097568bca376ce6f6120deb28c'
REACH_BODIES = '537502ef056a66da020fde5e6530e62442b980518376c58c857df8e0d16a40c6'
KEPT = {'wrist_interposer', 'wrist_loom_band', *(f'interposer_j{i}' for i in range(1, 11))}


def digest(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def build(root, work):
    root = B.use_root(root)
    B.one_thread()
    from slim import electronics as E, profile as P
    from slim.wiring import feeds, wrist_feed

    if (digest(B.__file__) != REACH_BODIES or digest(E.__file__) != ELECTRONICS
            or Path(E.__file__).resolve() != root / 'slim/electronics.py'):
        raise ValueError('changed CAD selection, use the native builder with the current solved wire bank')

    def rigid_electronics():
        parts = [*E._board(), E._band()]
        if (len(parts) != len(KEPT) or {p.name for p in parts} != KEPT
                or any(p.link != 'palm' for p in parts)):
            raise ValueError('changed rigid electronics')
        return parts

    selection = dict(electronics=ELECTRONICS, reach_bodies=REACH_BODIES, adapter=digest(__file__),
                     fixed_electronics=sorted(KEPT), dynamic_excluded_by_native_builder=['loom', 'rear tap'],
                     fixed_inputs={str(Path(m.__file__).resolve().relative_to(root)): digest(m.__file__)
                                   for m in (feeds, wrist_feed)})
    old = work / 'cache/full_plate'
    if (old/'bodies.json').exists():
        if not (old/'selection.json').is_file() or json.loads((old/'selection.json').read_text()) != selection:
            raise ValueError('unattributed reach cache, use a new work directory')
    # This is a single-process, single-threaded builder. Limit the selection to
    # the native build call and restore the complete electronics for all audits.
    original = E.build
    try:
        E.build = rigid_electronics
        cache = B.build(root, 'full_plate', work / 'cache')
    finally:
        E.build = original
    rec = json.loads((cache / 'bodies.json').read_text())
    rows = rec['bodies']
    names = {r['name'] for r in rows}
    tails = {r['name'] for r in rows if r['cls'] == 'tail'}
    pads = {r['name'] for r in rows if r['cls'] == 'soft'}
    if (len(names) != len(rows) or len(rows) != 418 or tails != {j+'_tail' for j in P.JOINTS}
            or not KEPT <= names or pads != {'thumb_ip_pad', *(f'plate_{d}_dip_cup' for d in P.FINGERS)}
            or not {f'plate_{d}_dip_nail' for d in P.FINGERS} | {'plate_thumb_ip_nail'} <= names
            or any(n.startswith(('loom_', 'tap_')) for n in names)
            or rec['source_sha256'] != B.source_hashes(root) or rec['largest_deviation_mm'] > .035):
        raise ValueError(f'Plate inventory, sources or chord error changed. Review {cache.name} before use')
    (cache/'selection.json').write_text(json.dumps(selection, indent=2) + '\n')
    return rec


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[2])
    p.add_argument('--work', type=Path, required=True)
    args = p.parse_args()
    start = monotonic()
    print('Starting full Plate CAD and independent absolute-chord tessellation', flush=True)
    r = build(args.root, args.work)
    print(r['key'], len(r['bodies']), r['triangles'], r['largest_deviation_mm'],
          round(monotonic()-start,1), 's', resource.getrusage(resource.RUSAGE_SELF).ru_maxrss, 'KiB')
