"""Finger proportions of a real export against a Personal hand reference.

    python -m tools.proportions measure NAME EXPORT OUT [--hardware BARE_MANIFEST]     # one hand, under a minute, one core
    python -m tools.proportions sheet OUT --tag p58 [--personal personal.json] [--order NAME ...]

EXPORT is a Slim manifest.json or a Contour GLB in the neutral pose.
"""
from __future__ import annotations

import argparse
import html
import json
import re
from pathlib import Path

import numpy as np

from . import personal as person_file
from .hand import load, rig
from .measure import measure, pad_targets


def slug(name):
    return re.sub(r'[^a-z0-9]+', '_', name.lower()).strip('_')


def do_measure(a):
    from . import render, sheet
    a.out.mkdir(parents=True, exist_ok=True)
    hand = load(a.name, a.export, a.hardware)
    r = measure(hand)
    pic = {}
    for view, box in (('back', sheet.FRONT), ('side', sheet.SIDE)):
        z, s = render.raster(hand.tri, view, box)
        pic[f'{view}_rgba'] = (render.shade(z, s) * 255).astype(np.uint8)
        edges = render.outline(np.isfinite(z), box)
        pic[f'{view}_n'] = len(edges)
        pic |= {f'{view}_{i}': e for i, e in enumerate(edges)}
    (a.out / f'{slug(a.name)}.json').write_text(json.dumps(r) + '\n')
    np.savez_compressed(a.out / f'{slug(a.name)}.npz', **pic)
    print(f"{a.name}: registered, size {hand.fit['scale']:.4f}, turned {hand.fit['turn_deg']:+.2f} deg, shift {hand.fit['shift_mm']} mm")
    for f, t in pad_targets().items():
        p = r['digits'][f]['pad']
        print(f"  {f:7} pad {p['widest']:5.2f}  target {t[0]:.0f}  {p['over']:+.2f} mm")


def do_sheet(a):
    from . import sheet
    out = a.out
    rec = {json.loads(p.read_text())['name']: (json.loads(p.read_text()), p) for p in sorted(out.glob('*.json')) if not p.name.startswith(a.tag)}
    order = a.order or list(rec)
    who = person_file.load(a.personal) if a.personal else None
    covered = [(n, rec[n][0], c) for n, c in zip([n for n in order if rec[n][0]['covered']], sheet.SERIES)]
    pages = []
    if covered:
        sheet.taper_page(covered, who, 'HAND20 finger taper', out / f'{a.tag}_taper')
        sheet.tips_page(covered, 'HAND20 fingertips', out / f'{a.tag}_fingertips')
        pages += [('Finger taper and pad width', 'taper'), ('Fingertips against the approved line', 'fingertips')]
    diff = None
    if who:
        neutral, personal, spread, contour = rig('slim'), rig('slim', 'personal'), rig('slim', 'spread'), rig('contour')
        diff = person_file.differences(who, [
            ('Slim neutral, open-hand thumb', neutral, 'straight', 'open'), ('Contour neutral, open-hand thumb', contour, 'straight', 'open'),
            ('Slim personal pose, older thumb estimate', personal, 'straight', 'reach'), ('Slim spread pose, open-hand photo', spread, 'open', 'open')])
        sheet.joints_page(who, [('Slim neutral', neutral), ('Slim spread pose', spread), ('Contour neutral', contour)], diff,
                          'HAND20 joints against the Personal hand', out / f'{a.tag}_joints')
        pages.append(('Joint positions', 'joints'))
    for n in order:
        r, p = rec[n]
        z = np.load(p.with_suffix('.npz'))
        pic = {f'{v}_rgba': z[f'{v}_rgba'] for v in ('back', 'side')} | {f'{v}_edge': [z[f'{v}_{i}'] for i in range(int(z[f'{v}_n']))] for v in ('back', 'side')}
        sheet.hand_page(r, pic, who, n, out / f'{a.tag}_{slug(n)}')
        pages.append((n, slug(n)))
    keep = ('name', 'family', 'covered', 'source', 'registration', 'length', 'wrist_cut', 'knuckle_cut', 'knuckle_centres')
    small = {n: {k: rec[n][0][k] for k in keep} | {'digits': {d: {k: v for k, v in q.items() if 'profile' not in k}
             for d, q in rec[n][0]['digits'].items()}} for n in order}
    (out / f'{a.tag}_numbers.json').write_text(json.dumps({'units': 'mm', 'pad_target': pad_targets(), 'hands': small, 'joint_offsets_from_personal': diff}, indent=1) + '\n')
    body = ''.join(f'<section><h2>{html.escape(t)}</h2><a href="{a.tag}_{s}.pdf"><img src="{a.tag}_{s}.svg" alt="{html.escape(t)}"></a></section>' for t, s in pages)
    (out / f'{a.tag}.html').write_text('<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">'
        '<title>HAND20 proportions</title><style>body{margin:32px auto;max-width:420mm;padding:0 16px;font:15px/1.5 "Helvetica Neue",Arial,sans-serif;color:#191919;background:#fff}'
        'h1{font-size:26px;margin:0}h2{font-size:17px;margin:40px 0 8px}img{width:100%;border:1px solid #e9e9e6}@media print{@page{size:A3 landscape;margin:0}h1,h2,p{display:none}'
        'body{margin:0;padding:0;max-width:none}section{break-after:page}img{border:0;width:420mm}}</style>'
        f'<h1>HAND20 proportions</h1><p>Select a sheet to open its PDF. PDFs print at true size on A3 at 100 %.</p>{body}</html>\n')
    print(out / f'{a.tag}.html')


def main():
    ap = argparse.ArgumentParser(prog='python -m tools.proportions', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(required=True)
    m = sub.add_parser('measure')
    m.add_argument('name')
    m.add_argument('export', type=Path)
    m.add_argument('out', type=Path)
    m.add_argument('--hardware', type=Path, help='bare Slim manifest to put inside a cover-only export')
    m.set_defaults(run=do_measure)
    s = sub.add_parser('sheet')
    s.add_argument('out', type=Path)
    s.add_argument('--tag', default='proportions')
    s.add_argument('--personal', type=Path)
    s.add_argument('--order', nargs='+')
    s.set_defaults(run=do_sheet)
    a = ap.parse_args()
    a.run(a)


if __name__ == '__main__':
    main()
