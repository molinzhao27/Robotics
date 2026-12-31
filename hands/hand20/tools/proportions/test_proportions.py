"""Checks on made-up hands of known size. No export or personal file is needed."""
import hashlib
import json

import numpy as np
import pytest

from tools.proportions import hand as H
from tools.proportions import measure as M
from tools.proportions import personal, render, sheet
from tools.proportions.sections import Cuts, stations

W, D = 18., 16.


def tube(o, a, d, u, s0, s1, w, h, n=48, rows=40):
    """Closed oval tube with a round tip that ends exactly at s1."""
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    s = np.r_[np.linspace(s0, s1 - 8, rows), s1 - 8 * (1 - np.sin(np.linspace(0, np.pi / 2, 12)[1:-1]))]
    k = np.sqrt(np.clip(1 - np.clip((s - s1 + 8) / 8, 0, 1) ** 2, 0, 1))
    P = np.array([o + u * x + np.outer(np.cos(t), a) * w / 2 * c + np.outer(np.sin(t), d) * h / 2 * c for x, c in zip(s, k)])
    V = np.vstack([P.reshape(-1, 3), o + u * s0, o + u * s1])
    F = []
    for i in range(len(s) - 1):
        for j in range(n):
            p, q = i * n + j, i * n + (j + 1) % n
            F += [(p, q, q + n), (p, q + n, p + n)]
    last = (len(s) - 1) * n
    F += [((j + 1) % n, j, len(V) - 2) for j in range(n)] + [(last + j, last + (j + 1) % n, len(V) - 1) for j in range(n)]
    return V[np.array(F)]


def made(family='slim', extra=None, w=W):
    g = H.rig(family)
    tri = [tube(q.points[0], q.a, q.d, q.u, -4., q.lengths.sum(), w, D) for q in g.values()]
    if extra is not None:
        tri.append(extra)
    tri = np.concatenate(tri)
    return H.Hand('made', family, g, tri, np.ones(len(tri), bool), np.full(len(tri), -1))


@pytest.mark.parametrize('family', ['slim', 'contour'])
def test_known_size_is_read_back(family):
    h = H.check(made(family))
    assert abs(h.fit['scale'] - 1) < 1e-3
    for d in H.DIGITS:
        c = Cuts(h, d)
        for k in ('PIP', 'DIP', 'pad centre'):
            r = c.at(stations(h.rig[d])[k])
            assert (r.width, r.depth, r.joined) == (pytest.approx(W, abs=.05), pytest.approx(D, abs=.05), False)
        assert c.end() == pytest.approx(h.rig[d].lengths.sum(), abs=1e-6)


def test_a_shifted_glove_is_not_excused_by_the_hand_inside():
    h = made()
    inner = made(w=W - 2)
    h.tri = np.concatenate([h.tri + [0, 0, .9], inner.tri])
    h.cover, h.nail = np.repeat([True, False], len(inner.tri)), np.full(len(h.tri), -1)
    with pytest.raises(H.NotRegistered):
        H.check(h)


def move(scale=1., shift=(0, 0, 0), turn=0., mirror=False, about=(0, 0, 1)):
    h = made()
    T = np.array(H_turn(about, turn)) * scale
    h.tri = h.tri @ T.T + shift
    if mirror:
        h.tri = h.tri * [-1, 1, 1]
    return h


def H_turn(axis, deg):
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0.]])
    a = np.radians(deg)
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


@pytest.mark.parametrize('bad', [
    {'scale': 1.01}, {'scale': .99}, {'scale': 1.005}, {'scale': .001}, {'scale': 1000.}, {'scale': 25.4}, {'scale': 1.0517},
    {'shift': (1, 0, 0)}, {'shift': (0, 1, 0)}, {'shift': (0, 0, 1)}, {'shift': (0, -.8, 0)}, {'shift': (24, 0, 0)},
    {'turn': .5}, {'turn': 1., 'about': (1, 0, 0)}, {'turn': 1., 'about': (0, 1, 0)}, {'mirror': True}], ids=str)
def test_wrong_size_or_place_is_rejected(bad):
    with pytest.raises(H.NotRegistered):
        H.check(move(**bad))


def test_the_other_family_is_rejected():
    h = made('contour')
    h.rig = H.rig('slim')
    with pytest.raises(H.NotRegistered):
        H.check(h)


def test_a_tiny_error_is_tolerated():
    H.check(move(scale=1.001, shift=(.1, .1, .1)))


def test_joined_skin_is_not_a_finger_width():
    """A web between index and middle must not widen either finger."""
    g = H.rig('slim')
    m = (g['index'].points[1] + g['middle'].points[1]) / 2
    web = tube(m - [0, 30, 0], np.array([1., 0, 0]), np.array([0, 0, 1.]), np.array([0, 1., 0]), 0., 36., 50., 20.)
    c = Cuts(made(extra=web), 'index')
    s = c.g.lengths[0]
    assert c.at(s - 10).joined
    assert not c.at(s + 15).joined and c.at(s + 15).width == pytest.approx(W, abs=.05)


def test_short_finger_does_not_borrow_its_neighbour():
    c = Cuts(made(), 'little')
    assert c.at(c.L + 3) is None


def test_pad_margin_and_window():
    h = H.check(made())
    pad = M.digit(h, 'little')['pad']
    assert pad['target'] == 16 and pad['widest'] == pytest.approx(W, abs=.05) and pad['over'] == pytest.approx(W - 16, abs=.05)


def test_targets_come_from_the_silhouette_file():
    assert [M.pad_targets()[f][0] for f in H.FINGERS] == [17, 17, 17, 16]


def test_taut_outline_spans_hollows_only():
    s = np.arange(5.)
    assert M.taut(s, np.array([4., 1., 2., 1., 0.])).tolist() == pytest.approx([4, 3, 2, 1, 0])
    bump = np.array([1., 3., 3., 2., 0.])
    assert M.taut(s, bump).tolist() == pytest.approx(bump.tolist())


def test_approved_line_matches_the_frozen_curve():
    rows = np.genfromtxt(M.ROOT / 'verification/fingertips/data/middle.csv', delimiter=',', skip_header=1)[::25, :3]
    assert abs(M.approved('middle', rows[:, 0])[:, 1:3] - rows[:, 1:]).max() < .01


def test_lip_sign_and_size():
    """A profile 0.3 mm outside the approved line on both sides must read +0.3."""
    A = M.approved('index')
    k = slice(120, 330)
    n = np.gradient(A[:, 1:3], A[:, 0], axis=0)
    grow = .3 * np.sqrt(1 + n ** 2)
    P = np.column_stack([A[:, 0], A[:, 3], A[:, 3], A[:, 1] + grow[:, 0], -(A[:, 2] - grow[:, 1]), 0 * A[:, 0]])[k]
    r = M.lip(P, 0., 'index')
    assert r['palm_side']['mean'] == pytest.approx(.3, abs=.02) and r['nail_side']['mean'] == pytest.approx(.3, abs=.02)
    assert r['width']['most'] == pytest.approx(0, abs=.02)


# ---------------------------------------------------------------- files

def export(tmp_path, change=lambda m: None, bytes_change=lambda b: b):
    t = made().tri.astype('<f4')
    row = np.zeros(len(t), np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    row['v'] = t
    raw = b'\0' * 80 + len(t).to_bytes(4, 'little') + row.tobytes()
    part = {'name': 'skin', 'group': 'organic', 'stl': 'skin.stl', 'stl_sha256': hashlib.sha256(raw).hexdigest(),
            'world_from_stl': np.eye(4).tolist(), 'bounds_mm': [t.min((0, 1)).tolist(), t.max((0, 1)).tolist()]}
    bare = part | {'name': 'bone', 'group': 'finger'}
    m = {'schema': 'hand20.export.v1', 'units': 'mm', 'skeleton_sha256': H.slim_profile_sha(), 'joint_degrees': {'index_mcp': 0.},
         'pose': 'neutral', 'variant': 'organic', 'errors': [], 'parts': [part, bare]}
    change(m)
    (tmp_path / 'skin.stl').write_bytes(bytes_change(raw))
    (tmp_path / 'manifest.json').write_text(json.dumps(m))
    return tmp_path / 'manifest.json'


def test_a_good_export_loads(tmp_path):
    h = H.load('ok', export(tmp_path))
    assert h.covered and not h.cover.all()


def _scaled(m):
    for p in m['parts']:
        p['world_from_stl'] = np.diag([1.02, 1.02, 1.02, 1]).tolist()


@pytest.mark.parametrize('change', [
    lambda m: m.update(units='m'), lambda m: m.update(schema='other'), lambda m: m.update(skeleton_sha256='0' * 64),
    lambda m: m['joint_degrees'].update(index_mcp=5.), lambda m: m.update(errors=['x']), _scaled],
    ids=['metres', 'schema', 'other revision', 'bent', 'errors', 'part scaled'])
def test_a_wrong_export_is_rejected(tmp_path, change):
    with pytest.raises(H.NotRegistered):
        H.load('bad', export(tmp_path, change))


def test_a_swapped_mesh_is_rejected(tmp_path):
    with pytest.raises(H.NotRegistered):
        H.load('bad', export(tmp_path, bytes_change=lambda b: b[:-1] + b'\1'))


def reference(k=1., mirror=1.):
    pts = lambda x, y: {n: [mirror * k * x, k * v, 0.] for n, v in zip(('MCP', 'PIP', 'DIP', 'TIP'), (y, y + 50, y + 77, y + 103))}
    f = {d: pts(x, y) for d, x, y in (('index', -30, 92), ('middle', -5, 95), ('ring', 17, 90), ('little', 36, 79))}
    t = {n: [mirror * k * x, k * y, 0.] for n, x, y in (('CMC', -27, 25), ('MCP', -60, 60), ('IP', -75, 86), ('TIP', -86, 111))}
    v = {'value': 20., 'u95': 1.}
    return {'schema': 'personal-hand-reference/1', 'units': 'mm, degrees', 'handedness': 'right', 'sources': ['/private/place'],
            'landmarks_mm': {'existing_mechanism_reachable': {'straight': f | {'thumb': t}}, 'measured_pose_skeleton': {'spread': f | {'thumb': t}}},
            'design_skeleton_slim': {'digits': {d: {'outer_widths': {'MCP': 20, 'TIP_PAD': 17}} for d in H.DIGITS}},
            'photo_measurements_u95': {'finger_widths': {d: {q: v for q in personal.AT} for d in ('index', 'middle', 'ring', 'pinky')},
                                       'thumb_and_side_view': {'thumb': {'width_ip': v}, 'index': {'depth_pip': v}},
                                       'palm_view_checks': {'wrist_crease_breadth': v}, 'palm': {'breadth_mcp_with_soft_tissue': v}}}


def test_personal_file_is_checked_and_its_text_dropped(tmp_path):
    p = tmp_path / 'p.json'
    p.write_text(json.dumps(reference()))
    assert '/private' not in repr(personal.load(p))
    for bad in (reference(.1), reference(1 / 25.4), reference(mirror=-1.)):
        p.write_text(json.dumps(bad))
        with pytest.raises(ValueError):
            personal.load(p)


# ---------------------------------------------------------------- drawing

def test_one_millimetre_is_one_millimetre_on_the_page(tmp_path):
    pg = sheet.Page('t', 'n')
    a, b = pg.ax.transData.transform([(0, 0), (100, 100)]) / pg.fig.dpi * 25.4
    assert (b - a).tolist() == pytest.approx([100, 100], abs=1e-6)
    pg.ax.imshow(np.zeros((4, 4, 4)), extent=(0, 9, 0, 9))
    pg.ax.set(xlim=(0, pg.w), ylim=(0, pg.h))
    pg.save(tmp_path / 'p', dpi=50)
    svg = (tmp_path / 'p.svg').read_text()
    assert f'width="{420 / 25.4 * 72:.3f}'[:12] in svg


@pytest.mark.parametrize('view', ['back', 'side'])
def test_outline_is_the_true_silhouette(view):
    box = (-20., 20., -10., 40.)
    t = tube(np.zeros(3), np.array([1., 0, 0]), np.array([0, 0, 1.]), np.array([0, 1., 0]), 0., 30., W, D)
    z, _ = render.raster(t, view, box)
    e = render.outline(np.isfinite(z), box)
    assert len(e) == 1
    want = [W if view == 'back' else D, 30.]
    assert np.ptp(e[0], axis=0).tolist() == pytest.approx(want, abs=.15)
    assert e[0].min(0).tolist() == pytest.approx([-want[0] / 2, 0], abs=.1)
