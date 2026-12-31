"""Slim finger solids, interfaces and tool access. Nominal CAD, no sample measured."""
from collections import Counter
from functools import lru_cache
from math import hypot

import cadquery as cq
import numpy as np
import pytest
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

from handcad.core import place
from slim import drives, fingers, links
from slim.architecture import stack
from slim.profile import CONFIG, FINGERS, Part, drive_frame, joints, lengths

BY = {j.name: j for j in joints()}


@lru_cache(maxsize=1)
def parts():
    return {p.name: p for p in fingers.build()}


def local(part, joint=None):
    joint = joint or part.meta['joint']
    return place(part.shape, np.linalg.inv(drive_frame(joint)))


def common(a, b):
    return a.intersect(b).Volume()


def made(kind):
    return [p for p in parts().values() if p.process == kind]


def test_bill_of_solids():
    P = parts()
    assert len(P) == 4 * 45 and all(isinstance(p, Part) and p.group == 'finger' for p in P.values())
    assert Counter(p.process for p in P.values()) == {'buy': 152, 'machine': 16, 'print': 12}
    assert Counter(p.meta['sku'] for p in made('buy')) == {'SNZCXS-M1.6-3': 80, 'SNZCXS-M1.6-4': 72}
    for d in FINGERS:
        for s in ('spread', 'mcp', 'pip', 'dip'):
            j = f'{d}_{s}'
            assert all(P[f'{j}_rotor_screw_{i}'].link == j for i in range(1, 6))
            if s != 'spread':
                assert all(P[f'{j}_ear_screw_{i}'].link == BY[j].parent for i in range(1, 5))
    assert not any('spread_ear' in n for n in P), 'The palm owns the base ear screws'


def test_valid_single_solids():
    for p in parts().values():
        assert p.shape.isValid() and len(p.shape.Solids()) == 1, p.name


def test_envelope_and_tip_reach():
    lo, hi = -11.25, 11.20
    for p in made('machine') + made('print'):
        if 'yoke' in p.name:
            continue
        b = local(p).BoundingBox(1e-3)
        assert b.xmin > lo and b.xmax < hi + .01, p.name
        if p.name.endswith('_tip'):
            digit = p.name.split('_')[0]
            assert max(-b.xmin, b.xmax) <= (6.505 if digit == 'little' else 7.005)
            assert b.ymax == pytest.approx(lengths(digit)[2] - 2., abs=.02)
        if p.name.endswith('_cheek'):
            assert b.xmin >= -9.55, 'Rear wire lane must stay open'


@pytest.mark.parametrize('digit', FINGERS)
def test_child_stays_off_fixed_drive(digit):
    """Contract radii, 12.0 below X 2.65 and 8.5 (R0.5 corner) up to the neck."""
    core = [stack.axial(-14, 2.60, 11.95), stack.axial(-14, 9.40, 8.45), stack.axial(9.4, 9.9, 7.95)]
    land = stack.axial(9.50, 9.95, stack.ROOT_R + .01).fuse(links._land_fillet())
    for p in made('machine') + made('print'):
        if not p.name.startswith(digit):
            continue
        shape = local(p)
        assert sum(common(shape, c) for c in core[:2]) < 1e-6, p.name
        assert common(shape, core[2].cut(land)) < 1e-6, p.name


def test_screws_fit_their_holes():
    for p in made('buy'):
        mates = [m for m in made('machine') + made('print')
                 if m.name.startswith(p.name.split('_')[0]) and m.link == p.link]
        assert sum(common(p.shape, m.shape) for m in mates) < 1e-4, p.name


def test_rotor_screw_depth_and_rim():
    screws = [s for s in stack.rotor_screws()]
    assert min(s.BoundingBox().xmin for s in screws) == pytest.approx(7.65, abs=.01)
    assert all(common(s, drives.over_depth()) < 1e-6 for s in screws)
    r = max(hypot(y, z) for y, z in stack.ROTOR_YZ) + stack.CBORE_R
    assert links.FLANGE_R - r >= .80


@pytest.mark.parametrize('digit', FINGERS)
def test_bench_tool_and_motor_paths(digit):
    """One finger off the palm. The cheek goes on after the ear screws."""
    P = parts()
    own = lambda link, *names: [p for p in P.values() if p.link == link and p.process in names]
    for s in ('spread', 'mcp', 'pip', 'dip'):
        joint = f'{digit}_{s}'
        T = drive_frame(joint)
        blades = [stack.axial(11.2, 51.2, 1.25, y, z) for y, z in stack.ROTOR_YZ]
        for part in own(joint, 'machine', 'print'):
            assert sum(common(place(t, T), part.shape) for t in blades) < 1e-6, part.name
        if s == 'spread':
            continue
        lanes = [stack.axial(-42.3, -2.3, 1.5, y, z) for y, z in stack.EAR_YZ]
        # The motor slides in from +X, barrel first, ears in their 16 mm square.
        motor = [stack.axial(-12, 30, 8.02), cq.Solid.makeBox(29, 16.04, 16.04, (.76, -8.02, -8.02))]
        for part in own(BY[joint].parent, 'machine'):
            assert sum(common(place(t, T), part.shape) for t in lanes + motor) < 1e-6, part.name
    for s in ('mcp', 'pip'):
        joint = f'{digit}_{s}'
        y, z = links._cheek_fixings(joint, f"{digit}_{'pip' if s == 'mcp' else 'dip'}")
        for i in (-1, 1):
            lane = place(stack.axial(-45, -4.2, 1.3, y, i * z), drive_frame(joint))
            assert sum(common(lane, p.shape) for p in own(joint, 'machine', 'print')) < 1e-6
    joint, y = f'{digit}_dip', links._tip_screw_y(lengths(digit)[2])
    for i in (-1, 1):
        lane = cq.Solid.makeCylinder(1.3, 40, (i * links.TIP_SCREW_X, y, 3.5))
        assert common(place(lane, drive_frame(joint)), P[f'{joint}_tip'].shape) < 1e-6


@pytest.mark.parametrize('digit', FINGERS)
def test_cheek_screw_walls(digit):
    """Print left beside each head recess, and metal left beside each tap."""
    for s, t in (('mcp', 'pip'), ('pip', 'dip')):
        joint, target = f'{digit}_{s}', f'{digit}_{t}'
        span = float(BY[target].origin[1, 3])
        y, z = links._cheek_fixings(joint, target)
        own, barrel = hypot(y, z) - links.OUTER, hypot(span - y, z) - links.GAP
        ear = min(hypot(span + v - y, abs(w) - z) for v, w in stack.EAR_YZ if v < 0)
        b = links._relief(target)
        facet = (b * (span - y) - z) / hypot(1., b)
        assert min(own, barrel, facet) - 1.4 >= .5 and ear - 1.4 - 1.6 >= .5, (joint, own, barrel, ear, facet)
        assert min(own, barrel, facet, ear - .7) - .8 >= 1., (joint, 'tap wall')


@pytest.mark.parametrize('digit', FINGERS)
def test_print_error_leaves_room(digit):
    """0.2 oversize metal side by side with an undersize print, and the longest 4 mm screw."""
    assert links.SLIDE * 2 - .2 >= .15
    for s, t in (('mcp', 'pip'), ('pip', 'dip')):
        joint, target = f'{digit}_{s}', f'{digit}_{t}'
        y, z = links._cheek_fixings(joint, target)
        metal = local(parts()[f'{joint}_link'])
        deep = links.SPLIT - (links.FLOOR - .26) + 4.24
        for i in (-1, 1):
            # The longest tip still has open thread ahead of it, and solid metal round and past the tap.
            assert common(stack.axial(links.SPLIT, deep + .4, .79, y, i * z), metal) < 1e-6
            end = links.SPLIT + links.TAP_DEPTH
            core = stack.axial(end + .01, end + 1., .8, y, i * z)
            assert common(core, metal) == pytest.approx(core.Volume(), rel=1e-6), joint
            # 0.95 all round where the screw holds. On the little PIP link the blind
            # end beyond the seat plate runs 0.16 from the link end, past the nominal tip.
            for stop, wall in ((links.SPLIT + 2.45, .95), (end, .15)):
                sleeve = stack.axial(links.SPLIT + .01, stop, .8 + wall, y, i * z).cut(
                    stack.axial(links.SPLIT, stop, .801, y, i * z))
                assert common(sleeve, metal) == pytest.approx(sleeve.Volume(), rel=1e-4), (joint, wall)
    # Tip screws stay inside the 2.6 thick tongue after the tip is pulled down.
    for i in (1, 2):
        joint = f'{digit}_dip'
        low = local(parts()[f'{joint}_tip_screw_{i}'], joint).BoundingBox().zmin
        assert low - links.SLIDE >= -links.TONGUE_Z


def test_print_poses_have_a_flat_bed():
    """Local print-up direction, bed area and no wall thinner than the pocket allows."""
    for p in made('print'):
        up = p.meta['print_up_local']
        shape = local(p)
        bed = [f for f in shape.Faces() if f.geomType() == 'PLANE'
               and np.dot(f.normalAt().toTuple(), up) < -.999]
        low = min(np.dot(f.Center().toTuple(), up) for f in bed)
        area = sum(f.Area() for f in bed if abs(np.dot(f.Center().toTuple(), up) - low) < .01)
        assert area > 25., (p.name, area)


def _moduli(shape, y):
    """Worst elastic moduli for side load and for finger flexion load."""
    cut = cq.Face.makePlane(60, 60, (0, y, 0), (0, 1, 0)).intersect(shape)
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(cut.wrapped, g)
    c, M, A = g.CentreOfMass(), g.MatrixOfInertia(), g.Mass()
    # Planar face normal to Y, so Ixx holds z squared and Izz holds x squared.
    b = cut.BoundingBox(1e-3)
    side = M.Value(3, 3) / max(b.xmax - c.X(), c.X() - b.xmin)
    flex = M.Value(1, 1) / max(b.zmax - c.Z(), c.Z() - b.zmin)
    return side, flex, A


def test_nominal_bending_at_ten_newton():
    """Straight finger, 10 N at the finished tip, no stress concentration."""
    for digit in FINGERS:
        a, b, c = lengths(digit)
        for s, reach, span in (('mcp', a + b + c, a), ('pip', b + c, b), ('dip', c, None)):
            shape = local(parts()[f'{digit}_{s}_link'])
            end = span - 8.6 if span else 12.
            worst = {}
            for y in (7.4, 8.0, *np.linspace(9.1, end, 7)):
                side, flex, _ = _moduli(shape, y)
                for name, w in (('side', side), ('flex', flex)):
                    worst[name] = max(worst.get(name, (0, 0)), (10. * (reach - y) / w, float(y)))
            print(digit, s, 'MPa', {k: (round(v[0]), round(v[1], 1)) for k, v in worst.items()})
            assert max(v[0] for v in worst.values()) < 330., (digit, s, worst)
        # The yoke sees the same palmar load as face bending of its neck.
        shape = local(parts()[f'{digit}_spread_yoke'])
        stress = max(10. * (24. + a + b + c - y) / _moduli(shape, y)[0]
                     for y in (7.4, 8., 9.1, 11., 13., 14.8))
        print(digit, 'spread MPa', round(stress))
        assert stress < 400.


def test_running_and_slide_gaps_are_exact():
    """Purchased J1506 bezel to root, and metal to printed tip, from the B-reps."""
    stator = drives.local_shapes()['stator']
    for digit in FINGERS:
        for s in ('spread', 'mcp', 'pip', 'dip'):
            j = f'{digit}_{s}'
            part = parts()[f'{j}_yoke' if s == 'spread' else f'{j}_link']
            gap = local(part, j).distance(stator)
            assert gap >= .4 - 1e-9, (part.name, gap)
            root = links.root(-6.6, 6.6).distance(stator)
            assert root == pytest.approx(hypot(.15, .38), abs=1e-5)
        link, tip = parts()[f'{digit}_dip_link'], parts()[f'{digit}_dip_tip']
        assert link.shape.distance(tip.shape) == pytest.approx(links.SLIDE, abs=1e-6)


def test_trimmed_land_keeps_the_screw_seat():
    """The trim stays outside every screw head and leaves the collar alone."""
    disc = links.root(-6.6, 6.6)
    face = [f for f in disc.Faces() if f.geomType() == 'PLANE'
            and abs(f.Center().x - stack.ROOT_BACK) < 1e-6]
    old = [f for f in stack.root().Faces() if f.geomType() == 'PLANE'
           and abs(f.Center().x - stack.ROOT_BACK) < 1e-6]
    ratio = sum(f.Area() for f in face) / sum(f.Area() for f in old)
    assert .985 < ratio <= 1. + 1e-9
    head = hypot(*stack.ROTOR_YZ[0]) + CONFIG['interface']['head_diameter'] / 2
    assert links.LAND_R - head > .2
    rim = links.FLANGE_R - hypot(*stack.ROTOR_YZ[0]) - stack.CBORE_R
    assert rim == pytest.approx(.875, abs=1e-6)
