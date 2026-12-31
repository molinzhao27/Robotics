"""Check the R120 L8 assembly card. Set HAND20_PASSIVE_KIT to the complete export."""
from __future__ import annotations

import copy
import os
from pathlib import Path

import numpy as np
import pytest

from qualification.passive_guide import card, figures, raster, source

KIT = os.environ.get('HAND20_PASSIVE_KIT')
needs_meshes = pytest.mark.skipif(not KIT, reason='set HAND20_PASSIVE_KIT to a complete R120 L8 export')
C = source.CARD
FLEX = [(d, j) for d in source.DIGITS for j in source.JOINTS[d][1:]]


@pytest.fixture(scope='session')
def parts():
    return source.load(Path(KIT))


@pytest.fixture(scope='session')
def built(tmp_path_factory):
    out = tmp_path_factory.mktemp('card')
    card.write(Path(KIT), out)
    return out


def test_counts_add_up():
    p, h, s = C['printed'], C['hardware'], C['solids']
    assert p['palm'] + p['links'] + p['swept_tips'] + p['wrist_halves'] == p['hand'] == 23
    assert h['M3x18']['hinges'] + h['M3x18']['wrist'] == h['M3x18']['hand'] == 17
    assert h['M3x14']['digit_bases'] == h['M3x14']['hand'] == 5
    assert h['washer']['hand'] == h['washer']['hinges'] == h['M3x18']['hinges'] == 15
    assert h['M3_locknut']['hand'] == h['M3x18']['hand'] + h['M3x14']['hand'] == 22
    assert h['stand_only']['M3_locknut'] == h['stand_only']['M3x12'] == 4
    assert s['hardware'] == sum(h[k]['hand'] for k in ('M3x18', 'M3x14', 'washer', 'M3_locknut')) == 59
    assert s['printed'] + s['hardware'] == s['hand'] == 82


def test_single_full_set():
    assert len(C['printed_stl_sha256']) == 24
    assert C['revision'] == 'r120l8'
    assert C['changed_in_r120l8'] == ['thumb_2_cross', 'passive_thumb_tip']
    assert not any('_4_' in n or 'short' in n for n in C['printed_stl_sha256'])
    assert C['printed']['stand'] == 0 and 'slicer_estimate' not in C


def test_hardware_matches_mockup_bom():
    """Hand and stand counts, line by line. The stand is the only user of M3 x 12."""
    import csv
    rows = list(csv.DictReader((source.HAND20 / 'slim/mockup/bom.csv').open()))
    h, stand = C['hardware'], C['hardware']['stand_only']
    want = {'M3 x 18 ': (h['M3x18']['hand'], 0), 'M3 x 14 ': (h['M3x14']['hand'], 0), 'M3 x 12 ': (0, stand['M3x12']),
            'DIN 985 M3 ': (h['M3_locknut']['hand'], stand['M3_locknut']), 'DIN 433 ': (h['washer']['hand'], 0)}
    for item, (hand, extra) in want.items():
        row, = [r for r in rows if r['item'].startswith(item)]
        assert (int(row['qty hand']), int(row['qty with stand'])) == (hand, hand + extra), item
    assert not any(r['item'].startswith('M3 x 16') for r in rows)


@needs_meshes
def test_files_reconcile_with_card(parts):
    source.check_inputs(Path(KIT))
    got = source.reconcile(parts)
    assert got['solids'] == C['solids'] == {'printed': 23, 'hardware': 59, 'hand': 82}


@needs_meshes
def test_only_the_bend_screws_have_washers(parts):
    """The STEP already carries the separate washers and split wrist."""
    assert {n for n in parts if n.endswith('_washer')} == {f'{d}_{j}_screw_washer' for d, j in FLEX}
    assert len(parts) == 83 and set(C['reference_only']) == {'slim_cuff_tongue_dryfit'}
    assert not {'stand', 'wrist', 'gauge'}.intersection(parts)


@needs_meshes
def test_wrist_halves_and_ring_stay_clear_of_the_option_c_palm(parts):
    for name in ('true_cuff_wrist_proximal', 'true_cuff_wrist_distal', 'slim_cuff_tongue_dryfit'):
        hit = source.trimesh.boolean.intersection([parts[name], parts['palm']], engine='manifold')
        assert abs(hit.volume) < .01, name


@needs_meshes
@pytest.mark.parametrize('digit,joint', FLEX)
def test_washer_sits_under_the_head(parts, digit, joint):
    """Head 1.10 mm and tail 0.30 mm below the 11.2 mm outer wall, washer on the 6.6 mm seat.

    Ring and little screws enter from the little-finger side, the others from the thumb side."""
    side = -1 if digit in ('ring', 'little') else 1
    T, k = source.P.frames('neutral')[f'{digit}_{joint}'], C['tail_limit_mm']
    x = {n: np.sort(side * source.local(parts[f'{digit}_{joint}_screw_{n}'], T).bounds[:, 0]) for n in ('bolt', 'washer', 'nut')}
    assert np.allclose(x['bolt'], (-11.2 - k['head_nominal'], 11.2 + k['nominal']), atol=.01)
    assert np.allclose(x['washer'], (-7.1, -6.6), atol=.01)
    assert x['bolt'][1] > x['nut'][1] > x['nut'][0] > 0          # through the whole nut, washer never on its side
    link = next(n for n in source.LINKS[digit] if n.startswith(str(source.JOINTS[digit].index(joint))))
    hit = source.trimesh.boolean.intersection([parts[f'{digit}_{joint}_screw_washer'], parts[f'{digit}_{link}']], engine='manifold')
    assert abs(hit.volume) < .01


@needs_meshes
@pytest.mark.parametrize('damage', ('misplaced washer', 'lost washer', 'wrist washer', 'swapped length'))
def test_wrong_hardware_is_caught(parts, damage):
    bad = dict(parts)
    if damage == 'misplaced washer':
        bad['index_dip_screw_washer'] = parts['index_dip_screw_washer'].copy().apply_translation([1., 0., 0.])
    elif damage == 'lost washer':
        del bad['ring_pip_screw_washer']
    elif damage == 'wrist washer':
        bad['wrist_screw_a_washer'] = bad.pop('ring_pip_screw_washer')
    else:
        bad['ring_spread_screw_bolt'] = parts['ring_pip_screw_bolt']
    assert source.count(parts)['hardware']['washer']['hand'] == 15
    try:
        got = source.count(bad)
    except ValueError:
        return
    assert got['hardware'] != source.count(parts)['hardware']


@needs_meshes
def test_printed_files_are_the_pinned_ones(tmp_path):
    import shutil
    assert source.check_kit(Path(KIT)) == 24
    for folder in ('stl', 'gauge'):
        (tmp_path / folder).mkdir()
        for f in (Path(KIT) / folder).glob('*.stl'):
            shutil.copyfile(f, tmp_path / folder / f.name)
    assert source.check_kit(tmp_path) == 24
    tip = tmp_path / 'stl/passive_thumb_tip.stl'
    extra = tmp_path / 'stl/thumb_4_short.stl'
    extra.write_bytes(tip.read_bytes())
    with pytest.raises(ValueError, match='inventory'):
        source.check_kit(tmp_path)
    extra.unlink()
    data = bytearray(tip.read_bytes())
    data[-10] ^= 1
    tip.write_bytes(data)
    with pytest.raises(ValueError, match='passive_thumb_tip'):
        source.check_kit(tmp_path)


@needs_meshes
def test_gauge_key_matches_the_printed_gauge():
    """Slots, nut pockets and holes grow away from the dot, the middle ones fit the hand, and no seat takes a washer."""
    import json
    fit = json.loads((source.HAND20 / 'slim/mockup/fit.json').read_text())
    assert (fit['tongue'] + 2 * fit['side_gap'], fit['nut_af'], fit['hole']) == pytest.approx((6.8, 5.7, 3.4))
    m, drawn = source.trimesh.load(Path(KIT) / 'gauge/gauge.stl'), figures.gauge_mesh()
    assert np.allclose(m.bounds, drawn.bounds, atol=.001) and abs(m.volume / drawn.volume - 1) < 1e-4

    def cut(axis, at):
        n = np.eye(3)[axis]
        keep = [[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1]] if axis == 0 else [[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]] if axis == 1 else np.eye(4)
        return m.section(plane_origin=n * at, plane_normal=n).to_2D(to_2D=np.array(keep, float))[0].polygons_full

    blocks = sorted(g.bounds for g in cut(2, 15.))
    assert np.allclose([b[0] - a[2] for a, b in zip(blocks, blocks[1:])], (6.6, 6.8, 7.0), atol=.01)
    dot, = [h for g in cut(2, 20.9) for h in g.interiors]
    assert dot.centroid.x < blocks[0][2]                          # the dot marks the small end
    pockets, holes = (sorted((h.bounds for g in cut(1, y) for h in g.interiors)) for y in (-5.9, 5.9))
    size = lambda b: (b[2] - b[0], b[3] - b[1])
    assert np.allclose([min(size(b)) for b in pockets], (5.6, 5.7, 5.8), atol=.01)
    assert np.allclose([max(size(b)) for b in pockets], np.array((5.6, 5.7, 5.8)) / np.cos(np.pi / 6), atol=.01)    # six-sided
    assert np.allclose([size(b) for b in holes], [[v, v] for v in (3.3, 3.4, 3.5)], atol=.02)
    assert all(min(size(b)) < 6. for b in pockets)                # a 6 mm washer cannot lie in the gauge


@needs_meshes
@pytest.mark.parametrize('damage', ('drop screw', 'short screw', 'stray part', 'one-piece wrist'))
def test_wrong_kits_are_caught(parts, damage):
    bad = dict(parts)
    if damage == 'drop screw':
        del bad['index_dip_screw_bolt']
    elif damage == 'stray part':
        bad['index_4_tip'] = parts['passive_index_tip']
    elif damage == 'one-piece wrist':
        bad['wrist'] = parts['true_cuff_wrist_proximal']
    else:
        bad['index_dip_screw_bolt'] = copy.deepcopy(parts['index_spread_screw_bolt'])
    try:
        got = source.count(bad)
    except ValueError:
        return
    assert got['hardware'] != source.count(parts)['hardware']


@needs_meshes
def test_numbers_printed_in_the_text(parts):
    """18 mm head depth, one thumb-side key, 55 mm ring opening, 93 mm palm."""
    head = parts['wrist_screw_a_bolt'].bounds[0, 1]
    assert round(head - parts['true_cuff_wrist_proximal'].bounds[0, 1]) == 18
    ring = parts['slim_cuff_tongue_dryfit'].section(plane_origin=(0, -2.6, 0), plane_normal=(0, 1, 0))
    x = ring.vertices[np.abs(ring.vertices[:, 2]) < 3][:, 0]
    assert round(x[x > 0].min(), 1) == 27.5                    # little-finger side: bead only
    cut = figures.section(parts)['slim_cuff_tongue_dryfit']
    tall = {s: max(float(np.ptp(np.array(g.exterior.coords)[:, 1][np.abs(np.array(g.exterior.coords)[:, 0]) < 28.0]))
                   for g in cut if s * g.centroid.x > 0) for s in (-1, 1)}
    assert tall[-1] > 3 > 1.1 > tall[1]                        # the key exists at -X only
    assert round(np.ptp(parts['palm'].bounds[:, 0])) == 93
    assert parts['index_mcp_screw_bolt'].bounds.mean(0)[0] < parts['index_mcp_screw_nut'].bounds.mean(0)[0]


def test_tips_too_close_to_tell_apart_are_named_by_place():
    """Index and ring tips differ by under a millimetre, so the card gives the plate order instead."""
    full = C['tip_length_mm']
    assert abs(full['index'] - full['ring']) < .7
    assert full['thumb'] == 34.4 and full['index'] == 34.2


def text_on_rules(pdf):
    """Words whose ink comes within 0.3 mm of a full-width divider."""
    bad = []
    for page in pdf:
        rules = [i[1].y for d in page.get_drawings() for i in d['items']
                 if i[0] == 'l' and abs(i[1].y - i[2].y) < .1 and abs(i[1].x - i[2].x) > 180 * card.MM]
        assert len(rules) == 2
        for b in page.get_text('dict')['blocks']:
            for s in (s for l in b.get('lines', ()) for s in l['spans'] if s['text'].strip()):
                y, h = s['origin'][1], s['size']
                bad += [s['text'] for r in rules if y - .75 * h - .3 * card.MM < r < y + .22 * h + .3 * card.MM]
    return bad


@needs_meshes
@pytest.mark.parametrize('paper', card.PAPERS)
def test_pdf_pages(built, paper):
    import pymupdf
    pdf = pymupdf.open(built / f'{card.NAME}-{paper}.pdf')
    assert len(pdf) == 4
    for page in pdf:
        assert np.allclose((page.rect.width / card.MM, page.rect.height / card.MM), card.PAPERS[paper], atol=.02)
        spans = [s for b in page.get_text('dict')['blocks'] for l in b.get('lines', ()) for s in l['spans'] if s['text'].strip()]
        assert min(s['size'] for s in spans) >= card.SMALL - .01
        margin = 9 * card.MM
        assert all(s['bbox'][0] >= margin and s['bbox'][2] <= page.rect.width - margin for s in spans)
        assert all('Card-' in f[3] and f[1] != 'n/a' for f in page.get_fonts())          # embedded
    assert not text_on_rules(pdf)
    sheets = [' '.join(p.get_text().split()) for p in pdf]
    need = (('R120 L8', 'unpowered right hand', 'Changed parts', 'T2', 'sculpted thumb', 'index, middle, ring, little, thumb from left to right',
             '23', '17', '22', '15', 'M3 × 18', 'M3 × 14', 'DIN 433', 'DIN 985', 'bend joints only',
             'M3 × 12 is only for the optional desk stand.', 'It takes 4, plus 4 more locknuts',
             'one trial joint first', 'Read the gauge', '6.6', '6.8', '7.0', 'nut 5.7', 'hole 3.4',
             'middle size should fit', 'Try the washer in I3, not here.'),
            ('full-length index tip', 'Drop in the washer', 'fall freely', 'round hole in I3', 'The gauge has no washer seat',
             'Never put it under the nut', 'nylon side out', 'all the way through', '0.30 mm below',
             'Flush or below', 'under a glove or sleeve', '0.25 mm out at most', 'bare joint only', 'No tape', 'from the palm side'),
            ('Build the lifted thumb', '34.446 mm', '28.396 mm', 'Fit T3 at the inclined end', 'Fit T1 at the square end',
             'tilted palm seat', 'M3 × 14 from the back', 'Stop at first touch',
             'Passive hand only. Move the thumb first, then curl the fingers.', 'Never use this sequence for motor control.'),
            ('TC-P', 'thumb side', 'no washers', 'Optional stand', 'four M3 × 12 screws', 'first touch',
             'Move the thumb first. Curl the fingers next. Stop at first touch.',
             'Round OK', 'rigid tips', 'Glove fit', 'only for the passive hand'))
    for text, words in zip(sheets, need):
        for want in words:
            assert want in text, want
        assert not any(w in text for w in ('older list', 'Try a washer, nut and screw', 'Option C', 'optional short', '.3mf', '.stl', '@', ':', ';', 'N·m', 'torque'))


def pixels(page, dpi, x0, y0, x1, y1, margin=24):
    """Pixels x0:x1, y0:y1 of the page at dpi, exactly as in a whole-page render.

    Clip before rasterizing. No full-resolution table or whole sheet is needed.
    Without the margin the clip cuts through pictures and their edge pixels resample differently."""
    import pymupdf
    pt = 72 / dpi
    clip = pymupdf.Rect((x0 - margin) * pt, (y0 - margin) * pt, (x1 + margin) * pt, (y1 + margin) * pt)
    im = page.get_pixmap(dpi=dpi, clip=clip & page.rect)
    a = np.frombuffer(im.samples_mv, np.uint8).reshape(im.height, im.width, 3)
    a = a[y0 - im.y:y1 - im.y, x0 - im.x:x1 - im.x].copy()
    assert a.shape == (y1 - y0, x1 - x0, 3)
    return a


@needs_meshes
@pytest.mark.parametrize('paper', card.PAPERS)
def test_full_size_pictures_are_full_size(built, parts, paper):
    """Measure the finished PDF: the 50 mm bar, the hardware, the gauge and every tip."""
    import pymupdf
    doc = pymupdf.open(built / f'{card.NAME}-{paper}.pdf')
    page, dpi = doc[0], 254
    left, top = ((p - v) / 2 for p, v in zip(card.PAPERS[paper], card.LIVE))
    k = dpi / 25.4
    edge = card.PAPERS[paper][0] - left
    look = lambda x0, x1, y0, y1: pixels(page, dpi, *(int(v * k) for v in (left + x0, top + y0, left + x1, top + y1)))
    dark = look(-left, 60, 196, 202).max(2) < 90
    bar = np.ptp(np.flatnonzero(dark[dark.sum(1).argmax()])) / k
    assert abs(bar - 50) < .6
    def runs(ink, least):
        cols = np.flatnonzero(np.diff(np.r_[0, ink.any(0), 0]))
        return [(x0, x1) for x0, x1 in cols.reshape(-1, 2) if x1 - x0 > least * k]

    hard = look(73, edge, 178.1, 183.9)
    wide = [(x1 - x0) / k for x0, x1 in runs(hard.min(2) < 200, 3)]
    assert len(wide) == 5                                          # two screws, nut, right and wrong washer
    assert np.allclose(wide[:2], (18 + 3, 14 + 3), atol=.35)
    nut = np.ptp(figures.full_size(parts)['nut'].bounds(), axis=0)[0]
    assert 5.4 < nut < 6.4 and abs(wide[2] - nut) < .35
    red = (hard[..., 0] > 170) & (hard[..., 1] < 110) & (hard[..., 2] < 90)
    x0, x1 = max(runs(red, .5), key=lambda r: red[:, r[0]:r[1]].sum())
    assert abs((x1 - x0) / k - 6) < .35
    line = look(-1, 70, 224.1, 224.3).min((0, 2)) < 90       # gauge outlines
    mid = np.flatnonzero(np.diff(np.r_[0, line, 0].astype(int))).reshape(-1, 2).mean(1) / k
    assert len(mid) == 8 and abs(mid[-1] - mid[0] - 66) < .1
    assert np.allclose([mid[i + 1] - mid[i] for i in (1, 3, 5)], (6.6, 6.8, 7.0), atol=.12)
    ink = look(75, edge, 213.0, 250.).min(2) < 200                  # from just under the divider
    spans = runs(ink, 8)
    assert len(spans) == 5
    for (x0, x1), d in zip(spans, source.DIGITS):
        tall = np.flatnonzero(ink[:, x0:x1].any(1))
        assert abs(np.ptp(tall) / k - C['tip_length_mm'][d]) < .4, d


def test_render_cache_tells_pictures_apart():
    import trimesh
    box = trimesh.creation.box((6, 4, 1))
    shot = lambda color, dx=0.: np.asarray(raster.Shot((0, 0, 1), (0, 1, 0), 1.).add(box, color).add(box, color, (dx, 0, 2)).draw())
    first = shot('#FF0000')
    assert np.array_equal(first, shot('#FF0000'))
    assert not np.array_equal(first, shot('#0000FF'))
    assert first.shape != shot('#FF0000', 3.).shape


def test_renderer_scale_and_occlusion():
    import trimesh
    near = trimesh.creation.box((4, 4, 1)).apply_translation((0, 0, 5))
    far = trimesh.creation.box((10, 10, 1))
    s = raster.Shot((0, 0, 1), (0, 1, 0), 1., line=.05).add(far, '#FF0000').add(near, '#0000FF')
    im = np.asarray(s.draw())
    x, y = (int(v * 150 / 25.4) for v in s.at((0, 0, 0)))
    assert im[y, x, 2] > im[y, x, 0]
    wide = np.ptp(np.flatnonzero(im[..., 3].any(0))) / 150 * 25.4
    assert abs(wide - 10) < .25
