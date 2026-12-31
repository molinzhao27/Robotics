"""Scoped strength-revision checks for HAND20 Slim finger metal links.

Verifies that real machined concave radii (R0.3 at the Ø13.14 land step and
R0.5 at the Y=8.50 arm step) are present in the actual B-rep solids of all 16
machined finger links, preserve exact >=0.40 mm running clearances and keepouts,
and fail diagnostic negative controls when fillets are removed or tolerances
are violated.
"""
from math import hypot, sqrt
from pathlib import Path
import tempfile

import cadquery as cq
import numpy as np
import pytest
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Torus
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCP.TopExp import TopExp
from OCP.TopoDS import TopoDS
from OCP.TopTools import TopTools_IndexedDataMapOfShapeListOfShape

from handcad.core import place
from slim import drives, fingers, links
from slim.architecture import stack
from slim.profile import FINGERS, drive_frame


def _local(part, joint=None):
    joint = joint or part.meta['joint']
    return place(part.shape, np.linalg.inv(drive_frame(joint)))


def _land_torus_faces(shape, r=links.LAND_FILLET):
    out = []
    for f in shape.Faces():
        surf = BRepAdaptor_Surface(f.wrapped)
        if surf.GetType() != GeomAbs_Torus:
            continue
        tor = surf.Torus()
        loc = tor.Location()
        if (abs(tor.MinorRadius() - r) < 1e-3
                and abs(tor.MajorRadius() - (links.LAND_R + r)) < 1e-3
                and abs(loc.X() - (links.NECK - r)) < 1e-3
                and hypot(loc.Y(), loc.Z()) < 1e-3):
            out.append(f)
    return out


def _arm_cylinder_faces(shape, r=links.ARM_FILLET):
    out = []
    for f in shape.Faces():
        surf = BRepAdaptor_Surface(f.wrapped)
        if surf.GetType() != GeomAbs_Cylinder:
            continue
        cyl = surf.Cylinder()
        loc = cyl.Location()
        axis = cyl.Axis().Direction()
        if (abs(cyl.Radius() - r) < 1e-3
                and abs(axis.Z()) > .999
                and abs(loc.X() - (links.NECK - r)) < 1e-3
                and abs(loc.Y() - (links.START - r)) < 1e-3):
            out.append(f)
    return out


def _rolled_torus_faces(shape, r=links.ARM_FILLET, r_yz=links.ARM_YZ_R):
    out = []
    for f in shape.Faces():
        surf = BRepAdaptor_Surface(f.wrapped)
        if surf.GetType() != GeomAbs_Torus:
            continue
        tor = surf.Torus()
        axis = tor.Axis().Direction()
        if (abs(tor.MinorRadius() - r) < 1e-3
                and abs(tor.MajorRadius() - (r_yz + r)) < 1e-3
                and abs(axis.X()) > .999):
            out.append(f)
    return out


def _reentrant_palmar_edges(shape, y_lo=7.8, y_hi=12.5, z_hi=-3.5, x_lo=8.0, min_deg=5.):
    ef_map = TopTools_IndexedDataMapOfShapeListOfShape()
    TopExp.MapShapesAndAncestors_s(shape.wrapped, TopAbs_EDGE, TopAbs_FACE, ef_map)
    found = []
    for i in range(1, ef_map.Extent() + 1):
        edge = cq.Edge(TopoDS.Edge_s(ef_map.FindKey(i)))
        c = edge.Center()
        if not (y_lo <= c.y <= y_hi and c.z < z_hi and c.x >= x_lo):
            continue
        flist = ef_map.FindFromIndex(i)
        if flist.Extent() != 2:
            continue
        f1 = cq.Face(TopoDS.Face_s(flist.First()))
        f2 = cq.Face(TopoDS.Face_s(flist.Last()))
        n1 = np.array(f1.normalAt(c).toTuple())
        n2 = np.array(f2.normalAt(c).toTuple())
        ang = float(np.degrees(np.arccos(np.clip(np.dot(n1, n2), -1., 1.))))
        if ang < min_deg:
            continue
        p_test = cq.Vector(*(np.array(c.toTuple()) + .03 * n2 - .009 * n1))
        if shape.isInside(p_test):
            found.append((ang, edge.Length(), c.toTuple()))
    return found


def _sharp_arm_edges(shape):
    return [e for e in shape.Edges() if e.geomType() == 'LINE' and e.Length() > .1
            and abs(e.Center().x - links.NECK) < 1e-2 and abs(e.Center().y - links.START) < 1e-2]


def _section_area_and_side_modulus(shape, y):
    cut = cq.Face.makePlane(60, 60, (0, y, 0), (0, 1, 0)).intersect(shape)
    g = GProp_GProps()
    BRepGProp.SurfaceProperties_s(cut.wrapped, g)
    c, M, A = g.CentreOfMass(), g.MatrixOfInertia(), g.Mass()
    b = cut.BoundingBox(1e-3)
    side = M.Value(3, 3) / max(b.xmax - c.X(), c.X() - b.xmin)
    return A, side


@pytest.fixture(scope='module')
def finger_parts():
    return {p.name: p for p in fingers.build()}


@pytest.mark.parametrize('digit', FINGERS)
@pytest.mark.parametrize('suffix', ('spread_yoke', 'mcp_link', 'pip_link', 'dip_link'))
def test_all_16_metal_links_have_real_fillets(finger_parts, digit, suffix):
    part = finger_parts[f'{digit}_{suffix}']
    shape = _local(part)
    assert shape.isValid() and len(shape.Solids()) == 1, part.name
    tor_faces = _land_torus_faces(shape)
    cyl_faces = _arm_cylinder_faces(shape)
    assert len(tor_faces) >= 1, f'{part.name}: missing R{links.LAND_FILLET} land torus'
    assert len(cyl_faces) >= 1, f'{part.name}: missing R{links.ARM_FILLET} arm cylinder'
    assert sum(f.Area() for f in cyl_faces) > 6.0, f'{part.name}: arm fillet area too small'
    assert not _sharp_arm_edges(shape), f'{part.name}: sharp re-entrant arm edge still present'


def test_fillets_preserve_exact_bezel_and_keepout_clearances(finger_parts):
    stator = drives.local_shapes()['stator']
    keepout = links.own_keepout()
    assert links.NECK - links.LAND_FILLET - stack.ROOT_BACK == pytest.approx(.10, abs=1e-6)
    for digit in FINGERS:
        for s, suffix in (('spread', 'yoke'), ('mcp', 'link'), ('pip', 'link'), ('dip', 'link')):
            part = finger_parts[f'{digit}_{s}_{suffix}']
            gap = _local(part, f'{digit}_{s}').distance(stator)
            assert gap == pytest.approx(hypot(.15, .38), abs=1e-5), (part.name, gap)
    # Standalone R0.5 arm-step prism must stay completely outside own_keepout() and >=0.50 from stator.
    c = links.ARM_FILLET * (1. - sqrt(.5))
    rib = (cq.Workplane('XY').moveTo(links.NECK, links.START)
           .lineTo(links.NECK - links.ARM_FILLET, links.START)
           .threePointArc((links.NECK - c, links.START - c), (links.NECK, links.START - links.ARM_FILLET))
           .close().extrude(13.2).translate((0, 0, -6.6)).val())
    assert rib.intersect(keepout).Volume() < 1e-6
    assert rib.distance(stator) >= .50


def test_cross_section_grows_through_arm_fillet(finger_parts):
    for name in ('middle_spread_yoke', 'middle_mcp_link', 'little_mcp_link'):
        shape = _local(finger_parts[name])
        a_neck, w_neck = _section_area_and_side_modulus(shape, 7.75)
        a_mid, w_mid = _section_area_and_side_modulus(shape, 8.25)
        a_near, w_near = _section_area_and_side_modulus(shape, 8.40)
        assert a_mid > a_neck + .3 and a_near > a_mid + 1.0, (name, a_neck, a_mid, a_near)
        assert w_mid > w_neck * 1.08 and w_near > w_neck * 1.25, (name, w_neck, w_mid, w_near)


def test_diagnostic_negative_controls():
    stator = drives.local_shapes()['stator']
    # Control A: unfilleted stack.root() has no R0.3 land torus.
    assert not _land_torus_faces(stack.root())
    # Control B: an unfilleted sharp body+root has a sharp arm edge and no R0.5 cylinder.
    sharp_box = cq.Solid.makeBox(links.FRONT - links.STEP, 10., 12., (links.STEP, links.START, -6.))
    sharp_root = links.root(-6., 6.)
    sharp = sharp_box.fuse(sharp_root).clean()
    assert len(_sharp_arm_edges(sharp)) == 1
    assert not _arm_cylinder_faces(sharp)
    # Control C: a 1.35 mm neck (NECK_BACK=9.85) drops below 0.35 mm under held axial tolerance (0.04+0.05).
    y = 2.
    z = sqrt(links.FLANGE_R ** 2 - y ** 2)
    neck_135 = (cq.Workplane('YZ', origin=(9.85, 0, 0)).moveTo(y, z)
                .threePointArc((-links.FLANGE_R, 0.), (y, -z)).lineTo(links.NECK_Y, -6.6)
                .lineTo(links.NECK_Y, 6.6).close().extrude(links.FRONT - 9.85).val())
    assert neck_135.distance(stator) == pytest.approx(.40, abs=1e-5)
    assert neck_135.translate((-.09, 0, 0)).distance(stator) < .35
    # Control D: an oversize R0.45 land fillet would protrude past ROOT_BACK=9.55 into the rotor plane.
    oversize = links._land_fillet(.45)
    assert oversize.BoundingBox().xmin < stack.ROOT_BACK - .04


def test_mcp_links_use_17_4ph_h900_and_pip_dip_stay_7075(finger_parts):
    for digit in FINGERS:
        assert finger_parts[f'{digit}_spread_yoke'].material == links.HARD
        assert finger_parts[f'{digit}_mcp_link'].material == links.HARD
        assert finger_parts[f'{digit}_pip_link'].material == links.ALLOY
        assert finger_parts[f'{digit}_dip_link'].material == links.ALLOY


@pytest.mark.parametrize('digit', FINGERS)
@pytest.mark.parametrize('stage', ('mcp', 'pip'))
def test_candidate_d_rolled_torus_and_zero_palmar_reentrant_edges(finger_parts, digit, stage):
    part = finger_parts[f'{digit}_{stage}_link']
    shape = _local(part)
    tor = _rolled_torus_faces(shape)
    assert len(tor) >= 1 and sum(f.Area() for f in tor) > .80, (part.name, len(tor))
    reentrant = _reentrant_palmar_edges(shape)
    assert not reentrant, f'{part.name}: re-entrant palmar edges remain: {reentrant}'
    assert min(e.Length() for e in shape.Edges()) >= .025, f'{part.name}: sliver edge'
    assert min(f.Area() for f in shape.Faces()) >= .015, f'{part.name}: sliver face'


def test_candidate_d_step_roundtrip(finger_parts):
    with tempfile.TemporaryDirectory() as tmp:
        for name in ('middle_mcp_link', 'little_pip_link'):
            shape = _local(finger_parts[name])
            p = Path(tmp) / f'{name}.step'
            cq.exporters.export(shape, str(p))
            reimp = cq.importers.importStep(str(p)).val()
            assert reimp.isValid() and len(reimp.Solids()) == 1, name
            assert abs(reimp.Volume() - shape.Volume()) < 1e-3, name


def test_negative_control_unrolled_prism_triggers_reentrant_detector():
    sharp_box = cq.Solid.makeBox(links.FRONT - links.STEP, 10., 11., (links.STEP, links.START, -5.5))
    sharp_root = links.root(-6.5, 5.5)
    unrolled = links._arm_fillet(sharp_box.fuse(sharp_root).clean())
    assert _reentrant_palmar_edges(unrolled), 'Detector must catch unrolled 90 deg strip-end step'
    assert not _rolled_torus_faces(unrolled)
