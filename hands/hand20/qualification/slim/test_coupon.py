"""Operation of the Slim one-motor coupon in CAD, with controls that must fail."""
import hashlib
import json
import sys
from itertools import product
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))
from qualification.slim import coupon as c  # noqa: E402
from qualification.slim.lead_budget import BUDGET, EAR_TO_REAR, GAP, judge  # noqa: E402
from slim import drives, links  # noqa: E402
from slim.architecture import stack  # noqa: E402

S = drives.local_shapes()
BLOCK, KEY, CUP = c.tail_gauge(), c.step_key(), c.cup()


def common(a, b):
    return a.intersect(b).Volume()


def edge(y):
    """Steel rule standing on both rails at one Y station."""
    return c.box(c.RAIL_X - 10, c.RAIL_X, y - .5, y + .5, -13, 13)


def reading(thing, y):
    """Gap below the rule. Negative when the thing pushes the rule up."""
    t = thing.intersect(c.box(-40, 5, y - .5, y + .5, -13, 13)).BoundingBox().xmin
    return t - c.RAIL_X


def test_numbers_follow_the_contract():
    assert c.CONFIG['schema'] == 'hand20.slim.v0.2'
    assert (EAR_TO_REAR, BUDGET, GAP) == pytest.approx((c.SEAT_X - c.DECK_X, c.BUDGET, c.GAP))
    assert c.HEIGHT == pytest.approx(12.)
    assert c.STEPS == pytest.approx((1.20, 1.70, 3.15))
    assert stack.FRONT - stack.ROOT_BACK == pytest.approx(1.65)


def test_block_uses_the_metal_seat_datum():
    for shape in S.values():
        assert common(BLOCK, shape) < 1e-6
    assert BLOCK.distance(S['stator']) < 1e-6
    # Area carried by the four lugs, from a 0.01 push onto the ears.
    lugs = common(BLOCK.translate((.01, 0, 0)), S['stator']) / .01
    assert lugs > 10
    assert stack.seat().BoundingBox().xmax == pytest.approx(BLOCK.BoundingBox().xmax)
    for x in np.linspace(0, 24, 13):  # The block lifts straight off the back.
        assert common(BLOCK.translate((-x, 0, 0)), S['stator']) < 1e-6
    # The cup below holds the motor by its fixed rim with room for the ears.
    assert common(BLOCK, c.cup(c.TRIAL)) < 1e-9
    assert BLOCK.distance(c.cup(c.TRIAL)) > 1.9


@pytest.mark.parametrize('step, gap, verdict', [
    (0, .50, 'fits'), (1, 0., 'fails'), (2, -1.45, 'fails')])
def test_step_key_and_verdicts(step, gap, verdict):
    y = -9. + 9 * step
    assert reading(KEY, y) == pytest.approx(gap, abs=1e-6)
    assert (common(KEY, edge(y)) > 1) == (gap < 0)
    assert common(KEY, BLOCK) < 1e-6
    r = judge(c.HEIGHT, c.BUDGET, reading(KEY, y))
    assert r['verdict'] == verdict
    assert r['tail_needed'] == pytest.approx(c.STEPS[step] + GAP, abs=1e-3)


def test_four_wires_leave_through_the_gate():
    # Contract maximum: 0.50 joint plus 0.80 wire, 0.9 pitch, both directions.
    top = c.DECK_X - .5 - .8
    wires = [c.box(top, top + .8, -30, 30, z - .4, z + .4) for z in (-1.35, -.45, .45, 1.35)]
    for w in wires:
        assert common(w, BLOCK) < 1e-9
        assert reading(w, 14.5) == pytest.approx(GAP)
    assert common(c.box(top, top + .8, -30, 30, 6.1, 6.9), BLOCK) > 1  # outside the lane


def test_gauge_height_error_cancels_and_doubt_is_reported():
    a, b = judge(12., 1.70, .50), judge(12.10, 1.80, .60)
    assert a == b and a['verdict'] == 'fits'
    # Without the measured height the same print would hide 0.10.
    assert judge(12., 1.80, .60)['lead_above_seat'] != a['lead_above_seat']
    assert judge(12., 1.70, .42)['verdict'] == 'unresolved'
    assert judge(12., 1.70, .40)['verdict'] == 'unresolved'  # exactly at the limit
    assert judge(12., 1.70, .30)['verdict'] == 'fails'
    for bad in ((12., 1.7, .5, 0.), (13., 1.7, .5), (12., -.1, .5)):
        with pytest.raises(ValueError):
            judge(*bad)


def test_root_trial_checks_clocking_and_collar_room():
    real, trial = stack.root(16., c.NECK), c.root_trial()
    a, b = real.BoundingBox(), trial.BoundingBox()
    assert (a.xmin, a.xmax, a.ymin, a.ymax, a.zlen) == pytest.approx(
        (b.xmin, b.xmax, b.ymin, b.ymax, b.zlen))
    assert common(trial, real) == pytest.approx(trial.Volume(), rel=1e-6)
    assert common(trial, S['stator']) < 1e-9 and common(trial, S['rotor']) < 1e-6
    assert trial.distance(S['stator']) > .35
    # Collar underside to the fixed rim, the slot a feeler goes into.
    assert stack.NECK_BACK - c.SHOULDER == pytest.approx(.50)
    pins = [c.rod(drives.FRONT - 2., 15, 1.2, y, z) for y, z in drives.OUTPUT_HOLES]
    assert sum(common(p, trial) + common(p, S['rotor']) for p in pins) < 1e-9
    assert sum(common(p, drives.over_depth()) for p in pins) < 1e-9
    for turn in (60, 180):
        wrong = trial.rotate((0, 0, 0), (1, 0, 0), turn)
        assert sum(common(p, wrong) for p in pins) > 1


@pytest.mark.parametrize('size', [c.MASTER, c.TRIAL])
def test_cup_fits_the_s02_root_and_motor(size):
    cup = c.cup(size)
    roots = [stack.root(16., c.NECK), links.root(-6.6, 6.6)]
    for other in (*S.values(), *roots, stack.seat(), *stack.ear_screws(), *stack.rotor_screws()):
        assert common(cup, other) < 1e-6
    assert cup.distance(S['stator']) < 1e-6           # stops on the fixed rim
    assert cup.distance(S['rotor']) > .3              # never on the turning face
    lanes = [c.rod(stack.FRONT, 52, 3., y, z) for y, z in stack.ROTOR_YZ]
    assert max(common(cup, lane) for lane in lanes) < 1e-9
    for x in (.5, 1.5, 3, 6, 10.5):                   # pulls off along +X
        for other in (S['stator'], *roots):
            assert common(cup.translate((x, 0, 0)), other) < 1e-6
    # It does stop sideways movement of the root.
    for y, z in ((-.3, 0), (0, .3), (0, -.3)):
        assert common(cup, roots[0].translate((0, y, z))) > .01


def test_original_g2_does_not_fit():
    old = c.gauges.cup(c.gauges.CUP)
    assert common(old, stack.root()) > 10             # collar alone
    assert common(old, stack.root(16., c.NECK)) > 25  # collar and neck


def test_cup_play():
    p = c.play()
    assert max(p['-Y'], p['Z']) <= .105
    assert p['+Y'] > .15                              # why the README says push


def test_exported_files():
    folder = HERE / 'exports'
    m = json.loads((folder / 'manifest.json').read_text())
    assert m['contract'] == c.CONFIG['schema'] and not m['physical_test']
    solids = {n: s for n, (s, _) in c.shapes().items()}
    assert {p['name'] for p in m['parts']} == set(solids)
    for p in m['parts']:
        back = c.cq.importers.importStep(str(folder / p['step'])).val()
        assert back.isValid() and back.Volume() == pytest.approx(solids[p['name']].Volume(), rel=1e-6)
        assert np.linalg.det(np.array(p['stl_to_drive'])[:3, :3]) == pytest.approx(1)
        if p['printable']:
            stl = folder / p['stl']
            assert hashlib.sha256(stl.read_bytes()).hexdigest() == p['stl_sha256']
    mesh = c.gauges.trimesh.load_mesh(folder / 'tail_gauge.stl')
    z = np.unique(mesh.vertices[:, 2].round(4))
    assert {0., 10.3, 12.} <= set(z.tolist())
    assert c.gauges.trimesh.load_mesh(folder / 'plate.stl').body_count == 4
