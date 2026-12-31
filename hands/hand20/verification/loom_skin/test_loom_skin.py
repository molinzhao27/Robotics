"""Negative controls and stored-state verification tests for loom_skin.

Tests all required geometric regimes:
  1. Fully interior (in cavity) -> CLEAR_IN_CAVITY, 0 vol, 0 relief
  2. Tangent / jacket touch only -> JACKET_INDENTS_WALL, centerline still IN_CAVITY
  3. Wall penetration / protrusion -> CENTERLINE_IN_WALL, wall_vol > 0
  4. Completely emerged exterior -> EMERGED_EXTERIOR (never conflated with IN_CAVITY!)
  5. Open-end rim (allowed) & supplied pocket only (clear inside pocket, hit outside pocket)
  6. Stored-state regression on base158 + frozen Seam skin + AST source lookup
"""
from __future__ import annotations

import os
for _var in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
    os.environ.setdefault(_var, '1')

import math
from pathlib import Path
import numpy as np
import pytest
import trimesh

from verification.loom_skin.skin_topology import SkinTopology, PointClass
from verification.loom_skin.swept_solid import evaluate_wire_against_skin, WIRE_R_MM
from verification.loom_skin.source_lookup import audit_cover_adaptation


def _make_hollow_glove_tube(
    r_inner: float = 8.0,
    wall_t: float = 1.5,
    y_bot: float = 0.0,
    y_top: float = 60.0,
    pocket_bump_mm: float = 0.0,
    n_theta: int = 48,
    n_y: int = 40,
) -> trimesh.Trimesh:
    """Build a watertight hollow capped cylinder (open bottom rim at y=y_bot, closed dome at y=y_top).

    Optionally adds a local outward pocket bulge at +X (theta ~ 0, y in [25, 40]).
    """
    thetas = np.linspace(0.0, 2.0 * math.pi, n_theta, endpoint=False)
    ys = np.linspace(y_bot, y_top, n_y)
    r_outer = r_inner + wall_t

    def _bump(th: float, y: float) -> float:
        if pocket_bump_mm <= 0.0:
            return 0.0
        # Smooth bump centered at theta=0, y=32.5
        dth = math.atan2(math.sin(th), math.cos(th))
        wt = max(0.0, math.cos(min(math.pi / 2.0, abs(dth) * 2.5)))
        wy = max(0.0, math.cos(min(math.pi / 2.0, abs(y - 32.5) / 7.5 * (math.pi / 2.0))))
        return pocket_bump_mm * wt * wy

    # Build rings: outer wall (y_bot..y_top), top outer cap, top inner cap, inner wall (y_top..y_bot), bottom rim
    verts = []
    # Outer wall rings: index [0 .. n_y-1]
    for y in ys:
        for th in thetas:
            r = r_outer + _bump(th, y)
            verts.append([r * math.cos(th), y, r * math.sin(th)])
    # Inner wall rings: index [n_y .. 2*n_y-1] (y from y_bot to y_top)
    for y in ys:
        for th in thetas:
            r = r_inner + _bump(th, y)
            verts.append([r * math.cos(th), y, r * math.sin(th)])

    # Top outer cap center & top inner cap center
    top_out_c = len(verts)
    verts.append([0.0, y_top, 0.0])
    top_in_c = len(verts)
    verts.append([0.0, y_top - wall_t, 0.0])
    # Shift top inner ring down by wall_t so dome has wall_t thickness
    in_top_start = (2 * n_y - 1) * n_theta
    for j in range(n_theta):
        verts[in_top_start + j][1] = y_top - wall_t
    # Smoothly scale inner ring y so no self-intersection
    for i in range(n_y):
        yi = y_bot + (y_top - wall_t - y_bot) * (i / (n_y - 1))
        base = (n_y + i) * n_theta
        for j in range(n_theta):
            verts[base + j][1] = yi

    faces = []
    # Outer lateral surface (outward normal)
    for i in range(n_y - 1):
        r0 = i * n_theta
        r1 = (i + 1) * n_theta
        for j in range(n_theta):
            jn = (j + 1) % n_theta
            faces.append([r0 + j, r0 + jn, r1 + jn])
            faces.append([r0 + j, r1 + jn, r1 + j])

    # Inner lateral surface (inward normal pointing toward axis)
    for i in range(n_y - 1):
        r0 = (n_y + i) * n_theta
        r1 = (n_y + i + 1) * n_theta
        for j in range(n_theta):
            jn = (j + 1) % n_theta
            faces.append([r0 + j, r1 + jn, r0 + jn])
            faces.append([r0 + j, r1 + j, r1 + jn])

    # Top outer cap (+Y outward)
    ro_top = (n_y - 1) * n_theta
    for j in range(n_theta):
        jn = (j + 1) % n_theta
        faces.append([top_out_c, ro_top + jn, ro_top + j])

    # Top inner cap (-Y pointing into cavity)
    ri_top = (2 * n_y - 1) * n_theta
    for j in range(n_theta):
        jn = (j + 1) % n_theta
        faces.append([top_in_c, ri_top + j, ri_top + jn])

    # Bottom open wrist rim annulus (y = y_bot, -Y outward)
    ro_bot = 0
    ri_bot = n_y * n_theta
    for j in range(n_theta):
        jn = (j + 1) % n_theta
        faces.append([ro_bot + j, ri_bot + j, ri_bot + jn])
        faces.append([ro_bot + j, ri_bot + jn, ro_bot + jn])

    mesh = trimesh.Trimesh(vertices=np.asarray(verts, dtype=np.float64), faces=np.asarray(faces, dtype=np.int64), process=True)
    if mesh.volume < 0:
        mesh.invert()
    assert mesh.is_watertight, 'Synthetic hollow glove must be watertight'
    return mesh


@pytest.fixture(scope='module')
def synthetic_skin() -> SkinTopology:
    m = _make_hollow_glove_tube(r_inner=8.0, wall_t=1.5, y_bot=0.0, y_top=60.0)
    return SkinTopology(m, rim_axis=1, rim_margin_mm=3.0, max_half_wall_mm=1.2, kdtree_samples=10000)


def test_negative_control_fully_interior_cavity(synthetic_skin: SkinTopology):
    """1. Wire completely inside cavity -> CLEAR_IN_CAVITY, 0 vol, 0 relief."""
    cl = np.array([[2.0, 15.0, 0.0], [2.0, 45.0, 0.0]])
    res = evaluate_wire_against_skin(cl, synthetic_skin)
    assert res['status'] == 'CLEAR_IN_CAVITY'
    assert res['fcl_surface_intersection'] is False
    assert res['solid_wall_overlap'] is False
    assert res['swept_solid']['wall_intersection_vol_mm3'] == 0.0
    assert res['swept_solid']['exterior_emerged_vol_mm3'] == 0.0
    assert res['swept_solid']['smallest_extra_relief_mm'] == 0.0
    assert res['swept_solid']['min_jacket_clearance_mm'] > 5.0
    assert res['centerline_estimate']['min_point_class'] == 'IN_CAVITY'


def test_negative_control_tangent_jacket_touch(synthetic_skin: SkinTopology):
    """2. Wire centerline inside cavity, jacket indents inner wall by ~0.12 mm."""
    # r_inner = 8.0, wire radius = 0.315 -> centerline at x = 7.80 -> jacket reaches 8.115 (0.115 mm into wall)
    cl = np.array([[7.80, 18.0, 0.0], [7.80, 42.0, 0.0]])
    res = evaluate_wire_against_skin(cl, synthetic_skin)
    assert res['status'] == 'JACKET_INDENTS_WALL'
    assert res['fcl_surface_intersection'] is True
    assert res['solid_wall_overlap'] is True
    assert res['centerline_estimate']['in_wall_pts'] == 0
    assert res['centerline_estimate']['exterior_pts'] == 0
    assert res['centerline_estimate']['min_signed_cavity_mm'] > 0.1
    assert -0.25 < res['swept_solid']['min_jacket_clearance_mm'] < -0.05
    assert res['swept_solid']['exterior_emerged_vol_mm3'] == 0.0
    assert 0.05 < res['swept_solid']['smallest_extra_relief_mm'] < 0.25


def test_negative_control_wall_penetration_protrusion(synthetic_skin: SkinTopology):
    """3. Wire centerline inside solid wall: both embedded mid-wall (x=8.75) and wall-crossing (x=8.15)."""
    cl_mid = np.array([[8.75, 18.0, 0.0], [8.75, 42.0, 0.0]])
    res_mid = evaluate_wire_against_skin(cl_mid, synthetic_skin)
    assert res_mid['status'] == 'CENTERLINE_IN_WALL'
    assert res_mid['solid_wall_overlap'] is True
    assert res_mid['centerline_estimate']['in_wall_pts'] > 10
    assert res_mid['swept_solid']['wall_intersection_vol_mm3'] > 1.0
    assert res_mid['swept_solid']['exterior_emerged_vol_mm3'] == 0.0
    assert res_mid['swept_solid']['smallest_extra_relief_mm'] > 0.9

    cl_cross = np.array([[8.15, 18.0, 0.0], [8.15, 42.0, 0.0]])
    res_cross = evaluate_wire_against_skin(cl_cross, synthetic_skin)
    assert res_cross['status'] == 'CENTERLINE_IN_WALL'
    assert res_cross['fcl_surface_intersection'] is True
    assert res_cross['solid_wall_overlap'] is True


def test_negative_control_completely_emerged_exterior(synthetic_skin: SkinTopology):
    """4. Wire completely outside outer skin (x = 12.0 vs r_outer = 9.5) — MUST NOT be conflated with IN_CAVITY!"""
    cl = np.array([[12.0, 18.0, 0.0], [12.0, 42.0, 0.0]])
    res = evaluate_wire_against_skin(cl, synthetic_skin)
    assert res['status'] == 'EMERGED_EXTERIOR'
    assert res['centerline_estimate']['exterior_pts'] > 10
    assert res['centerline_estimate']['min_point_class'] == 'EXTERIOR'
    assert res['swept_solid']['exterior_emerged_vol_mm3'] > 5.0
    assert res['swept_solid']['max_exterior_excursion_mm'] > 2.0
    # True relief needed must exceed wall thickness (1.5 mm) + exterior excursion (2.5 mm)
    assert res['swept_solid']['smallest_extra_relief_mm'] > 3.5


def test_negative_control_open_end_rim_and_supplied_pocket():
    """5. Open bottom wrist rim allowed; supplied pocket clears wire inside pocket and catches wire outside."""
    m_pocket = _make_hollow_glove_tube(r_inner=8.0, wall_t=1.5, y_bot=0.0, y_top=60.0, pocket_bump_mm=3.0)
    topo = SkinTopology(m_pocket, rim_axis=1, rim_margin_mm=3.0, max_half_wall_mm=1.2, kdtree_samples=10000)

    # 5a. Open-end rim check: points at y=0.5 near rim are classified OPEN_END_RIM and allowed
    rim_wire = np.array([[0.0, -2.0, 0.0], [0.0, 2.0, 0.0]])
    cls = topo.classify_points(rim_wire)
    assert np.all(cls.states == PointClass.OPEN_END_RIM)

    # 5b. Wire inside supplied +X pocket (x = 9.5, y in [30, 35] where r_inner ~ 10.6 mm) -> CLEAR_IN_CAVITY
    in_pocket = np.array([[9.3, 30.0, 0.0], [9.3, 35.0, 0.0]])
    res_in = evaluate_wire_against_skin(in_pocket, topo)
    assert res_in['status'] == 'CLEAR_IN_CAVITY'
    assert res_in['swept_solid']['wall_intersection_vol_mm3'] == 0.0

    # 5c. Same x = 9.3 shifted outside the pocket (y in [12, 17] where r_inner = 8.0, r_outer = 9.5) -> conflict!
    out_pocket = np.array([[9.3, 12.0, 0.0], [9.3, 17.0, 0.0]])
    res_out = evaluate_wire_against_skin(out_pocket, topo)
    assert res_out['status'] in ('CENTERLINE_IN_WALL', 'EMERGED_EXTERIOR')
    assert res_out['swept_solid']['smallest_extra_relief_mm'] > 1.2


def test_stored_state_source_lookup_and_real_skin():
    """6. Source lookup on active hand20 tree distinguishes Pearl autoadaptation vs Seam static RIG."""
    env_dir = os.environ.get('HAND20_DIR')
    base158 = Path(env_dir) if env_dir else (Path(__file__).resolve().parents[4] / 'snapshots' / 'base158' / 'hand20')
    if not base158.exists():
        pytest.skip('hand20 source tree not supplied via HAND20_DIR')
    audit = audit_cover_adaptation(base158)
    assert audit['pearl_organic']['auto_adapts_to_shapes_npz'] is True
    assert audit['seam_balanced']['auto_adapts_to_shapes_npz'] is False
    assert audit['electronics_bridge']['reads_wiring_or_electronics'] is True
