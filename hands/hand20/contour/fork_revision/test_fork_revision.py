"""Quick geometry tests for the little finger. Run from hand20: python -m pytest contour/fork_revision"""
import cadquery as cq
import numpy as np
import pytest
from . import form as G, parts as P, walls


@pytest.fixture(scope='module')
def little(): return P.fork('little').val(), P.cap('little').val(), P.screw().val()


def overlap(a, b): return abs(a.intersect(b).Volume())


def test_solids_and_fit(little):
    f, c, s = little
    assert all(x.isValid() and len(x.Solids()) == 1 for x in little)
    assert max(overlap(f, c), overlap(c, s), overlap(f, s), overlap(c, P.driver().val())) < 1e-6
    assert c.distance(s) < 1e-6 and c.distance(f) < 1e-6                       # head and tang are seated, not floating


def test_fit_check_can_fail(little):
    f, c, _ = little
    assert overlap(c.translate(cq.Vector(0, 0, -.05)), f) > .1                 # cap set low
    assert overlap(P.cyl('Z', .79, P.SEAT - 4, P.SEAT, (0, P.SCREW_Y, 0)).val(), f) > .1   # 4 mm screw bottoms out


def test_seat_clears_the_head_fillet(little):
    f, c, s = little; k = walls.seat(c, s, f)
    assert k['fillet_gap_radial_mm'] >= .1 and k['bearing_width_mm'] >= .25


def test_little_stays_inside_pure_panel_a(little):
    p = walls.mesh(little[1], .03, .15).vertices
    assert G.Cover('little')(p).min() > .75
    old = np.array([[0., 18.9, -2.3]]); assert G.Cover('little')(old)[0] < 0    # where the current cap sticks out
    assert abs(p[:, 1].max() - G.LITTLE_TIP) < .03


def test_walls(little):
    w = walls.measure('little', *little[:2])
    assert w['cap_skin_to_nose_socket'] > .95 and w['cap_floor_under_head'] >= 1.1
    assert w['fork_thread_to_bay'] > .6 and w['fork_slot_to_bay'] > 1 and w['thread_engagement'] >= 1.69
    k = walls.stack()
    assert all(v['inside_full_thread'] and v['to_flat_bottom_mm'] >= .34 for v in k.values()) and k['short_thick_floor']['engaged_mm'] > 1.35


@pytest.mark.parametrize('d', G.FINGERS)
def test_metal_behind_the_slot_is_untouched(d):
    a, b = G.M.distal(G.M.digit(d)).val(), P.fork(d).val(); back = P.box(-20, 20, -20, P.SLOT_Y - .01, -20, 20).val()
    assert abs(a.intersect(back).Volume() - b.intersect(back).Volume()) < 1e-4
