"""Slim electronics solids. Builds every wire, about ten seconds."""
import math
from collections import Counter

import cadquery as cq
import numpy as np
import pytest

from slim import electronics as e
from slim.architecture import stack
from slim.profile import JOINTS, Part, delta, joints
from slim.wiring import shapes


@pytest.fixture(scope='module')
def neutral():
    return {p.name: p for p in e.build()}


def test_records(neutral):
    assert len(neutral) == 57 and all(type(p) is Part and p.group == 'electronics' for p in neutral.values())
    kinds = Counter(n.split('_')[0] for n in neutral)
    assert kinds == {'wrist': 2, 'interposer': 10, 'tap': 20, 'loom': 25}
    assert {n for n in neutral if n.startswith('tap')} == {f'tap_{j}' for j in JOINTS}
    assert all(p.shape.isValid() for p in neutral.values())


def test_wires_are_one_hundred_separate_solids(neutral):
    area = math.pi * e.routes.OD**2 / 4
    looms = [p for n, p in neutral.items() if n.startswith('loom')]
    assert sum(len(p.shape.Solids()) for p in looms) == 100
    for p in looms:
        for s, length in zip(p.shape.Solids(), p.meta['drawn_length_mm']):
            assert s.Volume() == pytest.approx(area * length, rel=.004)


def test_taps_fit_the_seat_bore_and_the_rear_zone(neutral):
    parent = {j.name: j.parent for j in joints()}
    for j in JOINTS:
        assert neutral[f'tap_{j}'].link == parent[j]
        b = e.tap(j).BoundingBox()
        assert b.xmin >= stack.TAIL_BACK + .39 and b.xmax <= stack.REAR + 1e-6
    # Motor plus tap enters the seat from +X. Only the clamp corners need a look.
    bore = stack.axial(-13., 0., stack.BORE_R)
    assert all(e.tap(j).cut(bore).Volume() < 1e-6 for j in JOINTS)


def test_tap_does_not_touch_its_wires(neutral):
    for j in ('index_mcp', 'index_pip', 'little_dip', 'thumb_mcp'):
        i = JOINTS.index(j)
        near = [f'loom_{j}'] + ([f'loom_{JOINTS[i+1]}'] if i % 4 != 3 else [])
        for n in near:
            common = neutral[f'tap_{j}'].shape.intersect(neutral[n].shape)
            assert (common.Volume() if common else 0) < .02, (j, n)


def test_posed_wires_reach_both_taps():
    q = {'little_mcp': 55., 'little_pip': 95., 'index_spread': -9., 'thumb_cmc': 41., 'thumb_opposition': 33.}
    parts = {p.name: p for p in e.build(q)}
    for a, b in (('little_mcp', 'little_pip'), ('little_pip', 'little_dip'), ('thumb_cmc', 'thumb_mcp')):
        loom = parts[f'loom_{b}'].shape
        for j in (a, b):
            # The drawn wire runs through the clamp slot, 0.05 clearance.
            assert loom.distance(parts[f'tap_{j}'].shape) < .08


def test_neutral_parts_must_not_be_posed_rigidly(neutral):
    q, name = {'index_pip': 90.}, 'loom_index_dip'
    M = delta(q)[neutral[name].link]
    rest, right = (shapes.world(p)[name][:, [0, -1]] for p in ('neutral', q))
    rigid = rest @ M[:3, :3].T + M[:3, 3]
    ends = np.linalg.norm(rigid - right, axis=2).max(0)
    assert max(ends) > 3 and min(ends) < .01            # one end follows, one tears off


def test_coupon_leaves_the_wires_free():
    from slim.wiring import coupon
    solids, lengths = coupon.parts()
    assert all(s.isValid() for s in solids.values()) and lengths == sorted(lengths)
    for gaps in coupon.clearances(steps=3).values():
        assert gaps['roof'] > .4 and min(gaps['base'], gaps['arm']) > -.02


def test_bare_plug_passes_the_closed_palm_gaps():
    pytest.importorskip('slim.palm')
    from slim.wiring import check, feeds
    for plug in (feeds.PLUG_MAX, feeds.PLUG_AH_MAX):
        gaps = check.plug_gaps(plug=plug)
        assert set(gaps) == {'middle', 'ring', 'little'} and min(g for g, _ in gaps.values()) > .3


def test_wrist_feeds_and_band_clear_palm(neutral):
    palm = pytest.importorskip('slim.palm')
    from slim.wiring import wrist_feed

    pframe = next(p for p in palm.build() if p.name == 'palm_frame')
    band = neutral['wrist_loom_band'].shape
    bb = band.BoundingBox()
    # Emitted band must match wrist-flush A-A-52081-C-3 Size 3 CAD (not legacy top=3.96).
    assert bb.ymin == pytest.approx(wrist_feed.SLOT_Y[0], abs=1e-3)
    assert bb.ymax == pytest.approx(wrist_feed.SLOT_Y[0] + wrist_feed.TAPE_W_NOM, abs=1e-3)
    assert bb.zmax > 5.4

    def _clash_vol(a, b):
        inter = a.intersect(b)
        return float(inter.Volume()) if inter.Solids() else 0.0

    # Intentional zero-clash seating at Y=1.00 wall; centered max Size 3 still clears >0.30 mm.
    assert _clash_vol(band, pframe.shape) == 0.0
    band_max, _ = wrist_feed.lashing(width=wrist_feed.TAPE_W_MAX, thickness=wrist_feed.TAPE_T_MAX)
    assert _clash_vol(band_max, pframe.shape) == 0.0
    band_centered_max, _ = wrist_feed.lashing(
        width=wrist_feed.TAPE_W_MAX, thickness=wrist_feed.TAPE_T_MAX, y_center=2.5
    )
    assert band_centered_max.distance(pframe.shape) > .30

    # Negative controls for wrong seat: proximal intrusion into Y=1.00 wall & legacy Z drop clash.
    assert _clash_vol(band.translate((0.0, -0.30, 0.0)), pframe.shape) > .01
    assert any(_clash_vol(band.translate((0.0, 0.0, -1.54)), neutral[f'loom_j{i}'].shape) > .01
               for i in range(1, 6))

    # Separate untrapped wrist duct (Y <= 1.0) from intentional saddle/band guide seating (Y > 1.0).
    duct_box = cq.Solid.makeBox(80, 29, 40, (-40, -28, -20))
    palm_duct = pframe.shape.intersect(duct_box)
    for i in range(1, 6):
        solid = neutral[f'loom_j{i}'].shape
        assert solid.intersect(duct_box).distance(palm_duct) > .30
        assert solid.distance(pframe.shape) > .01
        assert solid.distance(band) > .05
        assert _clash_vol(solid, band_max) == 0.0
    # Untrapped digit feeds clear palm_frame by >= 0.25 mm on actual swept solids.
    for name in ('loom_thumb_opposition', 'loom_index_spread', 'loom_middle_spread',
                 'loom_ring_spread', 'loom_little_spread'):
        assert neutral[name].shape.distance(pframe.shape) > .25, name
