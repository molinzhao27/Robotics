"""Guards for the little_pip_link wall study, with cases that must fail. About 15 s."""
import json

import cadquery as cq
import pytest

from engineering.small_taps import small_taps as taps
from engineering.small_taps.little_wall import little_wall as w


def test_pad_only_adds_metal_where_the_wall_is_thin():
    c = w.checks()
    assert c['valid'] and c['solids'] == 1
    assert c['removed_mm3'] < 1e-6 and c['box_change'] < 1e-6 and c['outside_seat_outline_mm3'] < 1e-6
    before, after = c['wall']['6H limit, sharp V'].values()
    assert before == pytest.approx(.0776, abs=1e-3) and after == pytest.approx(.8194, abs=1e-3)


def test_pad_clears_the_motor_and_a_wider_one_does_not():
    assert w.added().distance(w.motor(30.)) > w.MIN_GAP
    assert w.added(1.9).distance(w.motor(30.)) < w.MIN_GAP
    assert w.motor(30.).distance(w.current()) < 1e-6                # the ear face still seats on the plate


def test_pad_stays_out_of_the_zone_the_next_link_uses():
    # Turning about its own axis, the next link has no metal at X < STEP inside R12.
    child = w.links._distal(w.NEXT, w.lengths('little')[2])
    assert child.intersect(w.stack.axial(-14., w.links.STEP, w.links.OUTER)).Volume() < 1e-6
    axis = cq.Edge.makeLine(cq.Vector(w.SEAT, w.SPAN, 0), cq.Vector(w.TOP, w.SPAN, 0))
    assert max(axis.distance(cq.Vertex.makeVertex(*p.toTuple())) for p in w.added().tessellate(.05)[0]) < w.links.OUTER
    assert w.TOP < w.EAR_FRONT < w.links.STEP


def test_cutter_reaches_the_pad_and_a_gouge_is_seen():
    assert w.cutter()['clash_mm3'] < 1e-6 and w.cutter()['positions'] > 30
    assert w.cutter(off=.5)['clash_mm3'] > .1


def test_scan_sees_a_block_in_the_way():
    solids = {p.name: p for p in w.links.phalanx(w.JOINT, w.NEXT)[1:]}
    assert 'little_pip_cheek_screw_2' in solids
    block = cq.Solid.makeBox(.5, .5, .5, (1., 15.9, 5.8))           # inside the motor ear
    keep = w.group
    w.group = lambda name: [p for p in w.drives.build() if p.name == 'drive_little_dip_stator']
    try:
        assert w.scan('pip_cover', block)['nearest']['drive_little_dip_stator']['gap'] == 0.
    finally:
        w.group = keep


def test_saved_results_match_this_source():
    root = w.HERE.parents[2]
    saved = json.loads((w.HERE / 'results.json').read_text())
    for path, digest in saved['sources'].items():
        assert w.hashlib.sha256((root / path).read_bytes()).hexdigest() == digest, path
    assert saved['pad'] == dict(radius=w.PAD_R, fillet=w.FILLET, top_x=w.TOP, height=round(w.TOP - w.SEAT, 4))
    scan = json.loads((w.HERE / 'scan.json').read_text())
    assert set(scan) == set(w.GROUPS)
    assert all(v['overlap_mm3'] == 0. and v['gap'] > .3 for g in scan.values() for v in g['nearest'].values())
