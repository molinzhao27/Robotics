"""Slim thumb part list, interfaces, fits and tool access."""
from __future__ import annotations

from collections import Counter
from functools import lru_cache
from itertools import combinations

import cadquery as cq
import numpy as np
import pytest
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

from handcad.core import place
from slim import drives, thumb
from slim.architecture import stack
from slim.profile import CONFIG, JOINTS, Part, drive_frame, joints, lengths

THUMB = tuple(n for n in JOINTS if n.startswith('thumb_'))
PARENT = {j.name: j.parent for j in joints()}
CARRIES = {PARENT[j]: j for j in THUMB if PARENT[j] in THUMB}


@lru_cache(maxsize=1)
def parts() -> dict[str, Part]:
    built = thumb.build()
    assert len({p.name for p in built}) == len(built)
    return {p.name: p for p in built}


def link_parts(link: str) -> dict[str, cq.Shape]:
    return {n: p.shape for n, p in parts().items() if p.link == link}


def common(a: cq.Shape, b: cq.Shape) -> float:
    return sum(s.Volume() for s in a.intersect(b).Solids())


def exact_box(shape: cq.Shape) -> cq.BoundBox:
    """Exact B-Rep bounds, unaffected by coarse triangulation cached on shared TShapes."""
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, box, False, False)
    return cq.BoundBox(box)


def local(joint: str) -> dict[str, cq.Shape]:
    inv = np.linalg.inv(drive_frame(joint))
    return {n: place(s, inv) for n, s in link_parts(joint).items()}


def test_every_part_is_one_valid_solid_on_the_thumb():
    for p in parts().values():
        assert type(p) is Part and p.group == 'thumb' and p.link in THUMB
        assert p.shape.isValid() and len(p.shape.Solids()) == 1, p.name


def test_fastener_count_stations_and_lengths():
    count = Counter(n.rsplit('_', 1)[0] for n in parts() if '_screw_' in n)
    assert count == {**{f'{j}_rotor_screw': 5 for j in THUMB},
                     **{f'{j}_ear_screw': 4 for j in THUMB[1:]}, 'thumb_ip_tip_screw': 2}
    for joint in THUMB:
        inv = np.linalg.inv(drive_frame(joint))
        kinds = [('rotor', stack.ROTOR_YZ, joint, 3.)]
        if joint != 'thumb_opposition':
            kinds.append(('ear', stack.EAR_YZ, PARENT[joint], 4.))
        for kind, holes, link, length in kinds:
            for i, (y, z) in enumerate(holes, 1):
                p = parts()[f'{joint}_{kind}_screw_{i}']
                b = place(p.shape, inv).BoundingBox()
                assert p.link == link and p.process == 'buy' and p.meta['length_mm'] == length
                assert np.allclose((b.center.y, b.center.z), (y, z), atol=.01)
                assert b.xlen == pytest.approx(length + .5, abs=.01)


@pytest.mark.parametrize('link', THUMB)
def test_no_common_volume_on_a_link(link):
    """Real motor, seat and root included. Screw threads in taps are intended."""
    shapes = link_parts(link)
    stator = drives.local_shapes()['stator']
    if link in CARRIES:
        shapes[f'drive_{CARRIES[link]}_stator'] = place(stator, drive_frame(CARRIES[link]))
    shapes['rotor'] = place(drives.local_shapes()['rotor'], drive_frame(link))
    for (a, sa), (b, sb) in combinations(shapes.items(), 2):
        threaded = ('_ear_screw_' in a + b and 'stator' in a + b
                    or '_rotor_screw_' in a + b and 'rotor' in (a, b)
                    or '_tip_screw_' in a + b and 'blade' in a + b)
        if not threaded:
            assert common(sa, sb) < 1e-3, (a, b)


@pytest.mark.parametrize('link', THUMB[:3])
def test_next_motor_slides_in_from_its_output_side(link):
    yoke, frame = parts()[f'{link}_yoke'].shape, drive_frame(CARRIES[link])
    stator = drives.local_shapes()['stator']
    for travel in np.linspace(.5, 24., 24):
        assert common(yoke, place(stator.translate((travel, 0, 0)), frame)) < 1e-3, travel


@pytest.mark.parametrize('joint', THUMB)
def test_drivers_reach_every_screw(joint):
    """Ø3 shaft and Ø13 handle at 60 for rotor screws, Ø3.4 lane for ear screws."""
    shapes = {n: s for n, s in local(joint).items() if '_rotor_screw_' not in n}
    if joint in CARRIES:
        to = np.linalg.inv(drive_frame(joint)) @ drive_frame(CARRIES[joint])
        shapes['motor'] = place(drives.local_shapes()['stator'], to)
    for y, z in stack.ROTOR_YZ:
        tool = stack.axial(stack.FRONT + .01, 60., 1.5, y, z).fuse(stack.axial(60., 90., 6.5, y, z))
        for n, s in shapes.items():
            assert common(tool, s) < 1e-3, n
    if joint == 'thumb_opposition':
        return
    inv = np.linalg.inv(drive_frame(joint))
    body = place(parts()[f'{PARENT[joint]}_yoke'].shape, inv)
    for y, z in stack.EAR_YZ:
        assert common(stack.axial(-60., stack.SEAT_BACK - .02, 1.5, y, z), body) < 1e-3


@pytest.mark.parametrize('joint', THUMB)
def test_link_respects_the_shared_zones(joint):
    name = f'{joint}_yoke' if joint != 'thumb_ip' else 'thumb_ip_blade'
    body = local(joint)[name]
    assert common(body, stack.axial(-40., 2.64, 11.99)) < 1e-3
    assert common(body, stack.axial(2.64, 9.54, 8.49)) < 1e-3
    if joint in ('thumb_mcp', 'thumb_ip'):       # Parallel links stay inside the stack
        assert exact_box(body).xmax <= stack.FRONT + 1e-6
    if joint == 'thumb_opposition':              # Free space agreed with the palm
        assert exact_box(body).xmin > thumb.PALM_X


def test_shared_zone_bounds_ignore_tessellation_and_catch_overhang():
    """Coarse prior tessellation must not inflate exact bounds; real overhang must fail."""
    for joint, name in (('thumb_mcp', 'thumb_mcp_yoke'), ('thumb_ip', 'thumb_ip_blade')):
        body = local(joint)[name]
        body.tessellate(.1, .3)
        assert exact_box(body).xmax <= stack.FRONT + 1e-6
        assert common(body, cq.Solid.makeBox(10., 200., 200., (stack.FRONT + 1e-6, -100., -100.))) < 1e-9
        # Negative control: a 0.005 mm overhang past stack.FRONT is strictly caught.
        shifted = body.translate((.005, 0., 0.))
        assert exact_box(shifted).xmax > stack.FRONT + 1e-6


def test_core_and_pad_slide_on_from_the_end():
    """Buttons are already in the core, so both move as one along -Y."""
    body = local('thumb_ip')
    for travel in (0., .5, 1., 2., 4., 7., 11., 16.):
        for name in ('thumb_ip_tip', 'thumb_ip_pad'):
            assert common(body[name].translate((0, travel, 0)), body['thumb_ip_blade']) < 1e-3, (name, travel)


def test_core_still_fits_when_printed_coarse():
    """PETG at +-0.20 against the slot roof, where the screws clamp it."""
    body = local('thumb_ip')
    core, blade = body['thumb_ip_tip'], body['thumb_ip_blade']
    for x, y, z in ((.19, 0, 0), (-.19, 0, 0), (0, .39, 0), (0, -.25, 0), (0, 0, .39)):
        assert common(core.translate((x, y, z)), blade) < 1e-3, (x, y, z)


def test_tip_screw_grips_the_blade_and_stops_above_the_floor():
    body = local('thumb_ip')
    core, blade = body['thumb_ip_tip'], body['thumb_ip_blade']
    motor = drives.local_shapes()['stator']
    for (x, y), name in zip(thumb._SCREWS, ('thumb_ip_tip_screw_1', 'thumb_ip_tip_screw_2')):
        assert parts()[name].meta['accept_length_mm'] == [4.8, 5.1]
        seat = thumb._HEAD_SEAT
        z = {n: cq.Solid.makeCylinder(.95, seat + 4., (x, y, -4.)).intersect(s).BoundingBox().zmax
             for n, s in (('floor', core.intersect(cq.Solid.makeBox(40, 40, 3, (-20, 0, -5))),),)}
        top, bottom = thumb._BLADE_Z[1], thumb._BLADE_Z[0]
        assert min(top - (seat - 4.8), top - bottom) >= 2.95        # 7 pitches of M2x0.4
        assert (seat - 5.1) - z['floor'] >= .29                     # Longest accepted screw
        # Largest head sits below the skin side, a driver and Ø10 handle reach it.
        assert body[name].BoundingBox().zmax <= core.BoundingBox().zmax - .09
        tool = cq.Solid.makeCylinder(1.9, 36., (x, y, 4.)).fuse(cq.Solid.makeCylinder(5., 40., (x, y, 40.)))
        for n, s in (*body.items(), ('motor', motor)):
            assert common(tool, s) < 1e-3, n


def test_soft_tip_leads_everywhere_a_grip_lands():
    body = local('thumb_ip')
    box = {n: exact_box(body[n]) for n in ('thumb_ip_tip', 'thumb_ip_pad')}
    end = lengths('thumb')[2] - CONFIG['interface']['tip_allowance']
    pad, core = box['thumb_ip_pad'], box['thumb_ip_tip']
    assert pad.ymax == pytest.approx(end, abs=.02)
    assert pad.ymax - core.ymax >= 2.9
    assert core.zmin - pad.zmin >= 2.0 and pad.xmax > stack.FRONT + .5
    # The soft crest stands 0.6 over the metal. It guards the tip side, not a tilted object.
    heads = max(s.BoundingBox().xmax for n, s in body.items() if '_rotor_screw_' in n)
    assert pad.xmax - heads >= .6


def test_core_prints_standing_without_support():
    """0.05 raster of every 0.2 layer, built along +Y on a 0.42 bead."""
    trimesh = pytest.importorskip('trimesh')
    nd = pytest.importorskip('scipy.ndimage')
    from matplotlib.path import Path
    v, f = local('thumb_ip')['thumb_ip_tip'].tessellate(.01, .1)
    mesh = trimesh.Trimesh(np.array([p.toTuple() for p in v]), np.array(f))
    step, x, z = .05, np.arange(-8, 8, .05), np.arange(-6, 6, .05)
    grid = np.stack(np.meshgrid(x, z, indexing='ij'), -1).reshape(-1, 2)

    def disc(r):
        k = int(r / step)
        a, b = np.mgrid[-k:k + 1, -k:k + 1]
        return a * a + b * b <= (r / step) ** 2

    below = None
    low, high = mesh.bounds[:, 1]
    for y in np.arange(low + .1, high, .2):
        layer = np.zeros(len(grid), bool)
        for ring in mesh.section([0, 1, 0], [0, y, 0]).discrete:
            layer ^= Path(ring[:, [0, 2]]).contains_points(grid)
        layer = layer.reshape(len(x), -1)
        # What two beads side by side cannot fill. Only hole cusps remain.
        lost = layer & ~nd.binary_dilation(nd.binary_opening(layer, disc(.42)), disc(.12))
        assert lost.sum() * step ** 2 < .35, y
        if below is None:
            assert layer.sum() * step ** 2 > 55.    # 10.5 tall, with a brim
        else:                                 # Slot end is a 3.6 bridge, held on both sides
            assert nd.distance_transform_edt(~below)[layer].max() * step < 1.85, y
        below = layer
