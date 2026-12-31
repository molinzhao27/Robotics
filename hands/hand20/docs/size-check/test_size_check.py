"""Tests for the width extraction and page 4. Small made-up boxes stand in for the hand.

    python -m pytest docs/size-check/test_size_check.py

Set HAND20_PASSIVE_C to the Option C unpowered print set to also read its real parts.
"""
import copy
import hashlib
import json
import os
import shutil
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True

import make  # noqa: E402
import measure_widths as W  # noqa: E402

PROFILE, SKELETON = W.profile_of(ROOT)
POINTS = W.neutral_points(PROFILE)
IDENTITY = np.eye(4).tolist()
PASSIVE = os.environ.get('HAND20_PASSIVE_C')
needs_passive = pytest.mark.skipif(not PASSIVE, reason='HAND20_PASSIVE_C is not set')


def box(lo, hi):
    """Twelve triangles of an axis-aligned box."""
    c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], float)
    faces = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))
    return c[np.array([t for a, b, x, d in faces for t in ((a, b, x), (a, x, d))])]


def stl(path, tri):
    body = b''.join(struct.pack('<12fH', 0, 0, 0, *t.ravel(), 0) for t in tri)
    path.write_bytes(bytes(80) + struct.pack('<I', len(tri)) + body)


def frame(at):
    T = np.eye(4)
    T[:3, 3] = at
    return T.tolist()


def bone_box(digit, s0, s1, width):
    """A box of the given width along the hinge axis, from s0 to s1 mm past the last bend."""
    o, tip = np.array(POINTS[digit][3]), np.array(POINTS[digit][4])
    u = (tip - o) / np.linalg.norm(tip - o)
    a = np.array([1.0, 0, 0]) - u * u[0]
    a /= np.linalg.norm(a)
    c = np.cross(a, u)
    unit = box((-width / 2, s0, -1), (width / 2, s1, 1))
    return o + unit @ np.array([a, u, c])


def joint_box(digit, joint, width):
    """A 6 mm long box of the given width centred on one bend axis."""
    i = W.joint_names(digit).index(f'{digit}_{joint}') + 1
    o, along = np.array(POINTS[digit][i]), np.array(POINTS[digit][i + 1]) - POINTS[digit][i]
    u = along / np.linalg.norm(along)
    a = np.array([1.0, 0, 0]) - u * u[0]
    a /= np.linalg.norm(a)
    return o + box((-width / 2, -3, -1), (width / 2, 3, 1)) @ np.array([a, u, np.cross(a, u)])


def export(folder, parts, variant='mechanical', module='all'):
    """parts is (name, link, group, triangles)."""
    folder.mkdir(parents=True, exist_ok=True)
    listed = []
    for name, link, group, tri in parts:
        stl(folder / f'{name}.stl', tri)
        flat = W.read_stl(folder / f'{name}.stl').reshape(-1, 3)
        listed.append({'name': name, 'link': link, 'group': group, 'stl': f'{name}.stl',
                       'stl_sha256': W.sha(folder / f'{name}.stl'), 'world_from_stl': IDENTITY,
                       'bounds_mm': [flat.min(0).tolist(), flat.max(0).tolist()]})
    bodies = {joint: frame(POINTS[d][i + 1]) for d in make.DIGITS for i, joint in enumerate(W.joint_names(d))}
    manifest = {'schema': 'hand20.export.v1', 'units': 'mm', 'profile': 'slim', 'variant': variant, 'module': module,
                'pose': 'neutral', 'skeleton_sha256': SKELETON, 'joint_degrees': {'index_mcp': 0.0},
                'diagnostic': False, 'errors': [], 'world_from_body': bodies, 'parts': listed}
    path = folder / 'manifest.json'
    path.write_text(json.dumps(manifest))
    return path


def hand(tip_width=18.0, joint_width=21.0):
    """Every required part, with a known tip width and joint width on each digit."""
    out = []
    for name in sorted(W.required_robot_parts()):
        bare = name.removeprefix('plate_').removeprefix('drive_')
        digit = bare.split('_')[0]
        end = 'ip' if digit == 'thumb' else 'dip'
        length = PROFILE['digits'][digit]['lengths'][2]
        group = 'mechanical' if name.startswith('plate_') else 'drive' if name.startswith('drive_') else 'finger'
        if name.startswith('drive_'):
            joint = bare.split('_')[1]
            link, tri = f'{digit}_{joint}', joint_box(digit, joint, joint_width)
        elif 'back' in name or 'cap' in name:
            link, tri = f'{digit}_mcp', bone_box(digit, -30, -25, 5)
        else:
            link, tri = f'{digit}_{end}', bone_box(digit, 0.3 * length, 0.7 * length, tip_width)
        out.append((name, link, group, tri))
    return out


def test_one_full_export_is_measured(tmp_path):
    parts, frames, info = W.load_robot([export(tmp_path, hand())], ROOT, final=True)
    got = W.widths(parts, frames, POINTS)
    for d in make.DIGITS:
        assert got[d]['pad'] == pytest.approx(18.0, abs=0.01)
    assert got['index']['DIP'] == pytest.approx(21.0, abs=0.01)
    assert got['thumb']['IP'] == pytest.approx(21.0, abs=0.01)
    assert info['inputs'][0]['parts_used'] == len(parts) and len(info['geometry_sha256']) == 64


def test_neighbour_joint_housing_stays_out_of_the_tip(tmp_path):
    length = PROFILE['digits']['index']['lengths'][2]
    wide = ('index_pip_link', 'index_pip', 'finger', bone_box('index', 0, 0.45 * length, 30))
    parts, frames, _ = W.load_robot([export(tmp_path, [*hand(), wide])], ROOT)
    got = W.widths(parts, frames, POINTS)['index']
    assert got['pad'] == pytest.approx(18.0, abs=0.01) and got['DIP'] == pytest.approx(30.0, abs=0.01)


def test_wires_do_not_count(tmp_path):
    loom = ('loom_index_dip', 'index_dip', 'electronics', bone_box('index', -2, 12, 40))
    parts, frames, _ = W.load_robot([export(tmp_path, [*hand(), loom])], ROOT)
    assert W.widths(parts, frames, POINTS)['index']['DIP'] == pytest.approx(21.0, abs=0.01)


def test_mechanism_plus_covers_is_provisional_only(tmp_path):
    parts = hand()
    a = export(tmp_path / 'a', [p for p in parts if p[2] != 'mechanical'], 'mechanism')
    b = export(tmp_path / 'b', [p for p in parts if p[2] == 'mechanical'], module='mechanical')
    assert len(W.load_robot([a, b], ROOT)[0]) == len(parts)
    with pytest.raises(W.Rejected, match='full mechanical'):
        W.load_robot([a, b], ROOT, final=True)
    with pytest.raises(W.Rejected, match='required parts are missing'):
        W.load_robot([a], ROOT)
    with pytest.raises(W.Rejected, match='more than one manifest'):
        W.load_robot([a, a], ROOT)


@pytest.mark.parametrize('change, message', [
    (lambda m: m['parts'][0].update(stl_sha256='0' * 64), 'digest'),
    (lambda m: m['parts'][0]['world_from_stl'][0].__setitem__(0, 1.1), 'rigid'),
    (lambda m: m['parts'][0]['world_from_stl'][0].__setitem__(3, 2.0), 'bounds'),
    (lambda m: m['world_from_body']['index_pip'][1].__setitem__(3, 0.0), 'not where the profile'),
    (lambda m: m.update(pose='rest'), 'neutral'),
    (lambda m: m['joint_degrees'].update(index_mcp=5.0), 'neutral'),
    (lambda m: m.update(skeleton_sha256='0' * 64), 'different Slim profile'),
    (lambda m: m.update(variant='balanced'), 'not the Plate hand'),
    (lambda m: m['parts'][0].update(group='organic'), 'not part of the Plate hand'),
    (lambda m: m.update(diagnostic=True), 'diagnostic'),
])
def test_bad_exports_are_rejected(tmp_path, change, message):
    path = export(tmp_path, hand())
    manifest = json.loads(path.read_text())
    change(manifest)
    path.write_text(json.dumps(manifest))
    with pytest.raises(W.Rejected, match=message):
        W.load_robot([path], ROOT)


def test_cover_outline_follows_the_middle_cover(tmp_path):
    length = PROFILE['digits']['middle']['lengths'][2]
    cover = ('plate_middle_dip_cup', 'middle_dip', 'mechanical', bone_box('middle', 10, length, 18))
    nail = ('plate_middle_dip_nail', 'middle_dip', 'mechanical', bone_box('middle', 14, length - 2, 8))
    outline = W.tip_outline([(n, link, t) for n, link, _, t in (cover, nail)], POINTS)
    assert outline[0][0] == W.CAP_START and outline[-1][0] == pytest.approx(length - 0.05, abs=0.01)
    assert all(back == pytest.approx(1, abs=0.01) and palm == pytest.approx(-1, abs=0.01) for _, back, palm in outline)
    with pytest.raises(W.Rejected, match='no middle fingertip cover'):
        W.tip_outline([], POINTS)


def test_a_different_passive_format_is_rejected(tmp_path):
    (tmp_path / 'manifest.json').write_text(json.dumps({'schema': 'hand20.passive_kit.manifest.v3'}))
    with pytest.raises(W.Rejected, match='different format or profile'):
        W.load_passive(tmp_path, ROOT)


@needs_passive
def test_real_passive_set_is_read():
    parts, info = W.load_passive(Path(PASSIVE), ROOT)
    assert {n for n, _, _ in parts} in (W.PASSIVE_PARTS, W.PASSIVE_KIT_PARTS) and info['parts_used'] == 20
    assert not any('short' in n or n in ('palm', 'wrist', 'stand') for n, _, _ in parts)
    committed = json.loads(make.WIDTHS.read_text())['passive']
    assert committed['manifest_sha256'] == info['manifest_sha256']
    assert committed['assembly_step_sha256'] == info['assembly_step_sha256']


@needs_passive
@pytest.mark.parametrize('damage, message', [('mesh', 'mesh does not match'), ('source', 'different part sources')])
def test_altered_passive_set_is_rejected(tmp_path, damage, message):
    kit = tmp_path / 'kit'
    shutil.copytree(PASSIVE, kit, ignore=shutil.ignore_patterns('plates', 'SHA256SUMS'))
    if damage == 'mesh':
        file = kit / 'stl/passive_index_tip.stl'
        if not file.is_file():
            file = kit / 'stl/index_4_tip.stl'
        file.write_bytes(file.read_bytes()[:-1] + b'x')
    else:
        m = json.loads((kit / 'manifest.json').read_text())
        if m.get('schema') == W.PASSIVE_KIT_SCHEMA:
            m['generator_hashes']['slim_mockup_source_sha256'] = 'not-a-sha'
        else:
            m['source_sha256'] = '0' * 64
        (kit / 'manifest.json').write_text(json.dumps(m))
    with pytest.raises(W.Rejected, match=message):
        W.load_passive(kit, ROOT)


def page_text(data):
    return '\n'.join(make.page_widths(data, 'Letter').ops)


def test_page_four_shows_the_measured_widths_and_status():
    data = make.load(ROOT)
    measured = data['widths']
    text = page_text(data)
    assert ('PROVISIONAL' in text) == (measured['status'] == 'provisional')
    for side, label in (('passive', 'PASSIVE'), ('robot', 'POWERED')):
        for band in ('MCP', 'PIP', 'DIP', 'pad'):
            assert f'({label} {measured[side]["widths"]["middle"][band]:.1f})' in text
        for d in make.DIGITS:
            assert f'({measured[side]["widths"][d]["pad"]:.1f})' in text
    for status, shown in (('final', False), ('provisional', True)):
        other = copy.deepcopy(data)
        other['widths']['status'] = status
        assert ('PROVISIONAL' in page_text(other)) == shown == ('provisional' in page_text(other))


def test_reach_is_kept_while_knuckles_move():
    data = make.load(ROOT)
    for f in make.FINGERS:
        assert 3.4 < data['knuckle_shift'][f] < 4.1
        tip = data['slim']['personal'][f][4]
        assert np.linalg.norm(np.array(tip) - data['personal']['straight'][f]) < 0.3


def test_widths_cover_every_digit_and_watch_the_sources():
    measured = json.loads(make.WIDTHS.read_text())
    sources = make.width_sources()
    assert measured['skeleton_sha256'] == SKELETON and set(sources) == set(measured['sources']) == set(W.SOURCES)
    for side in ('robot', 'passive'):
        assert set(measured[side]['widths']) == set(make.DIGITS)
    assert '/Users/' not in make.WIDTHS.read_text()
    for name, digest in sources.items():
        assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest, name


def test_same_numbers_from_a_new_export_keep_widths_json(tmp_path):
    data = json.loads(make.WIDTHS.read_text())
    out = tmp_path / 'widths.json'
    assert W.save(data, out) == out
    first = out.read_bytes()
    assert make.width_sources(out) == data['sources']

    again = copy.deepcopy(data)
    again['robot']['inputs'][0]['manifest_sha256'] = '0' * 64
    again['sources']['slim/links.py'] = '1' * 64
    note = W.save(again, out)
    assert note == tmp_path / 'widths.recheck.json' and out.read_bytes() == first
    assert make.width_sources(out) == again['sources']

    # A note for other bytes is ignored.
    out.write_bytes(first + b'\n')
    assert make.width_sources(out) == data['sources']


@pytest.mark.parametrize('change', [
    lambda d: d['robot']['widths']['index'].update(pad=19.0),
    lambda d: d['passive'].update(manifest_sha256='0' * 64),
    lambda d: d['robot']['inputs'][0].update(parts_used=1),
])
def test_new_numbers_rewrite_widths_json_and_drop_the_note(tmp_path, change):
    data = json.loads(make.WIDTHS.read_text())
    out = tmp_path / 'widths.json'
    W.save(data, out)
    note = make.recheck_path(out)
    note.write_text('{}')
    change(data)
    assert W.save(data, out) == out and not note.exists()
    assert json.loads(out.read_text()) == data
