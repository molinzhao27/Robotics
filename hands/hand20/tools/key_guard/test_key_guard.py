import json
from functools import lru_cache

import numpy as np
import pytest
import trimesh

from slim import links
from slim.architecture import stack
from slim.profile import delta
from tools.key_guard import core, load
from tools.key_guard.__main__ import main


@lru_cache(maxsize=1)
def skin():
    return load.mesh(core.guard())


def air(points):
    """Clear air from each wire surface to the guard. Negative inside it."""
    d = trimesh.proximity.closest_point(skin(), points)[1]
    return np.where(skin().contains(points), -d, d) - core.routes.OD / 2


def test_one_printable_solid_inside_its_envelope():
    g, b = core.guard(), core.guard().BoundingBox()
    assert g.isValid() and len(g.Solids()) == 1 and skin().is_watertight
    assert b.xmin == pytest.approx(-12.08, abs=.01) and b.xmax == pytest.approx(core.FLOOR, abs=.01)
    assert -8.51 < b.zmin and b.zmax < 9.38


def test_sits_on_real_floors_and_touches_nothing_else():
    g = core.guard()
    cheek, metal = links._cheek(core.JOINT, core.TARGET), links._metal(core.JOINT, core.TARGET)
    assert g.intersect(cheek).Volume() < 1e-3 and g.distance(cheek) < 1e-6
    for side in (-1, 1):                    # both feet land on cheek material at the screw floor
        probe = stack.axial(core.FLOOR - .05, core.FLOOR + .05, 4., core.SCREW_Y, side * 7.5)
        a, b = g.intersect(probe), cheek.intersect(probe)
        assert a.Volume() > .05 and b.Volume() > .05
        assert a.translate((.05, 0, 0)).intersect(b).Volume() > .02
    assert g.distance(metal) > 1.5
    dorsal = stack._screw(4., core.FLOOR, False).translate((0, core.SCREW_Y, core.SCREW_Z))
    assert g.distance(dorsal) > .2
    # Control: pushed in by 0.2 the overlap is seen.
    assert g.translate((.2, 0, 0)).intersect(cheek).Volume() > .1


def test_screw_reaches_the_stock_thread_and_hides_its_head():
    s, b = core.screw(), core.screw().BoundingBox()
    assert b.xmax - links.SPLIT == pytest.approx(2.20, abs=1e-6) and 2.20 < links.TAP_DEPTH
    assert b.xmin > core.OUTER + 1.
    assert s.intersect(core.guard()).Volume() < 1e-3
    assert s.intersect(links._cheek(core.JOINT, core.TARGET)).Volume() < 1e-3


def test_every_wire_clears_through_both_hinges():
    low = 9.
    for _, _, x in core.sweep(mcp=np.arange(-5., 95.1, 10.), pip=(0., 40., 80., 110.)):
        x = x[(x[:, 1] > 6.) & (x[:, 1] < 44.) & (abs(x[:, 2]) < 14.)][::2]
        if len(x):
            low = min(low, air(x).min())
    assert low > core.GAP - .01
    x = core.wires('loom_index_pip', {core.JOINT: 0.})
    x = x[(x[:, 1] > 15.) & (x[:, 1] < 30.)]
    assert air(x - [.5, 0, 0]).min() < 0.   # control: the check does see a clash


def test_next_bone_stays_clear_through_the_pip():
    g = core.world(core.guard())
    for q in (0., 55., 110.):
        d = delta({core.TARGET: q})['index_pip']
        for part in links.phalanx('index_pip', 'index_dip')[:2]:
            assert links.place(part.shape, d).distance(g) > 2.


def test_press_leaves_air_where_the_thumb_reaches():
    m, mask = load.Model(.5), load.swept_mask()
    # Controls: heavier presses dip more, and push back balances no more than the press.
    a, b = m.press(25., 1., 6.), m.press(25., 1., 17.5)
    assert 0 < m.dip(a) < m.dip(b)
    for y in (20., 25., 30., 34.):
        for z in (-2., 1., 4.):
            assert m.dip(m.press(y, z, 17.5), mask) < .36
            assert m.dip(m.press(y, z, 6.), mask) < .24


def test_export(tmp_path):
    main(['--out', str(tmp_path)])
    r = json.loads((tmp_path / 'report.json').read_text())
    assert len(r['sha256']) == 3
    t = trimesh.load(tmp_path / 'index_key_guard_print.stl')
    assert t.is_watertight and t.volume == pytest.approx(r['volume_mm3'], rel=.005)
    assert abs(t.bounds[0][2]) < 1e-3
