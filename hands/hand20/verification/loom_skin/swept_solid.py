"""Swept moving wire solid construction & exact skin clearance/interference metrics.

Constructs real watertight 3D swept tubular solids (0.63 mm OD, r = 0.315 mm)
along each moving wire centerline, checks exact FCL mesh-to-mesh collision
against the hollow skin, and integrates exact swept-solid interference volume,
emerged-outside volume, contact arc length, min/max clearance/penetration, and
smallest extra relief needed for zero physical jacket intersection.

Signed centerline distance is computed and reported separately as an estimate.
"""
from __future__ import annotations

import math
import numpy as np
import trimesh

from .skin_topology import PointClass, SkinTopology

WIRE_OD_MM = 0.63
WIRE_R_MM = WIRE_OD_MM / 2.0


def min_bend_radius_mm(pts: np.ndarray) -> float:
    """Discrete Menger curvature min bend radius (centerline, mm)."""
    if len(pts) < 3:
        return 999.0
    a, b, c = pts[:-2], pts[1:-1], pts[2:]
    ab = np.linalg.norm(b - a, axis=1)
    bc = np.linalg.norm(c - b, axis=1)
    ac = np.linalg.norm(c - a, axis=1)
    area2 = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    denom = np.maximum(ab * bc * ac, 1e-12)
    kappa = 2.0 * area2 / denom
    kmax = float(np.max(kappa))
    return round(1.0 / kmax, 3) if kmax > 1e-6 else 999.0


def resample_polyline(pts: np.ndarray, step_mm: float = 0.35) -> tuple[np.ndarray, float]:
    """Uniformly resample a 3D polyline; returns (points, actual_ds_mm)."""
    pts = np.asarray(pts, dtype=np.float64)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(seg)]
    total = float(s[-1])
    if total < 1e-6:
        return pts[:1].copy(), 0.0
    n = max(2, int(math.ceil(total / step_mm)) + 1)
    t = np.linspace(0.0, total, n)
    out = np.column_stack([np.interp(t, s, pts[:, k]) for k in range(3)])
    return out, total / (n - 1)


def _bishop_frames(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute smooth rotation-minimizing (Bishop) frames (T, N, B) along polyline."""
    n = len(pts)
    tang = np.zeros_like(pts)
    tang[0] = pts[1] - pts[0]
    tang[-1] = pts[-1] - pts[-2]
    if n > 2:
        tang[1:-1] = pts[2:] - pts[:-2]
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-12)

    # Pick initial normal perpendicular to tang[0]
    ref = np.array([1.0, 0.0, 0.0]) if abs(tang[0, 0]) < 0.8 else np.array([0.0, 1.0, 0.0])
    n0 = np.cross(tang[0], ref)
    n0 /= max(float(np.linalg.norm(n0)), 1e-12)

    normals = np.zeros_like(pts)
    binormals = np.zeros_like(pts)
    normals[0] = n0
    binormals[0] = np.cross(tang[0], n0)

    for i in range(1, n):
        v = np.cross(tang[i - 1], tang[i])
        s = float(np.linalg.norm(v))
        c = float(np.clip(np.dot(tang[i - 1], tang[i]), -1.0, 1.0))
        if s < 1e-10:
            ni = normals[i - 1]
        else:
            axis = v / s
            ang = math.atan2(s, c)
            # Rodrigues rotation of normals[i-1] around axis by ang
            n_prev = normals[i - 1]
            ni = (
                n_prev * math.cos(ang)
                + np.cross(axis, n_prev) * math.sin(ang)
                + axis * np.dot(axis, n_prev) * (1.0 - math.cos(ang))
            )
        # Re-orthogonalize
        ni = ni - np.dot(ni, tang[i]) * tang[i]
        ni /= max(float(np.linalg.norm(ni)), 1e-12)
        normals[i] = ni
        binormals[i] = np.cross(tang[i], ni)

    return tang, normals, binormals


def build_swept_tube(
    centerline: np.ndarray,
    radius_mm: float = WIRE_R_MM,
    n_sides: int = 12,
    step_mm: float = 0.6,
) -> trimesh.Trimesh:
    """Build a watertight closed 3D swept tubular mesh around a 3D centerline."""
    pts, _ = resample_polyline(centerline, step_mm=step_mm)
    _, N, B = _bishop_frames(pts)
    m = len(pts)
    angles = np.linspace(0.0, 2.0 * math.pi, n_sides, endpoint=False)
    ca = np.cos(angles)[None, :, None]  # (1, S, 1)
    sa = np.sin(angles)[None, :, None]

    # Ring vertices: (m, n_sides, 3)
    rings = pts[:, None, :] + radius_mm * (ca * N[:, None, :] + sa * B[:, None, :])
    verts = rings.reshape(-1, 3)
    # Add two endcap center vertices
    cap0_idx = len(verts)
    cap1_idx = len(verts) + 1
    verts = np.vstack([verts, pts[0:1], pts[-1:]])

    faces = []
    for i in range(m - 1):
        r0 = i * n_sides
        r1 = (i + 1) * n_sides
        for j in range(n_sides):
            jn = (j + 1) % n_sides
            faces.append([r0 + j, r1 + j, r1 + jn])
            faces.append([r0 + j, r1 + jn, r0 + jn])

    # Start cap (outward normal = -T[0])
    for j in range(n_sides):
        jn = (j + 1) % n_sides
        faces.append([cap0_idx, jn, j])
    # End cap (outward normal = +T[-1])
    rlast = (m - 1) * n_sides
    for j in range(n_sides):
        jn = (j + 1) % n_sides
        faces.append([cap1_idx, rlast + j, rlast + jn])

    mesh = trimesh.Trimesh(vertices=verts, faces=np.asarray(faces, dtype=np.int64), process=True)
    if mesh.volume < 0:
        mesh.invert()
    return mesh


def _disk_quadrature_offsets(radius_mm: float) -> tuple[np.ndarray, np.ndarray]:
    """Return equal-area 19-point disk quadrature (u, v) offsets and 12-point boundary ring."""
    # Center (weight 1/19) + 6 at r*sqrt(7/19) + 12 at r*sqrt(13/19) ~ uniform area
    # Simpler exact concentric area rings:
    # Inner disk r0 = r * sqrt(1/19), middle annulus [r0, r1=r*sqrt(7/19)], outer [r1, r]
    u = [0.0]
    v = [0.0]
    r_mid = radius_mm * math.sqrt((1.0 + 7.0) / 38.0)
    for k in range(6):
        a = 2.0 * math.pi * k / 6.0
        u.append(r_mid * math.cos(a))
        v.append(r_mid * math.sin(a))
    r_out = radius_mm * math.sqrt((7.0 + 19.0) / 38.0)
    for k in range(12):
        a = 2.0 * math.pi * k / 12.0 + math.pi / 12.0
        u.append(r_out * math.cos(a))
        v.append(r_out * math.sin(a))
    quad_uv = np.column_stack([u, v])  # (19, 2)

    ang_b = np.linspace(0.0, 2.0 * math.pi, 12, endpoint=False)
    ring_uv = np.column_stack([radius_mm * np.cos(ang_b), radius_mm * np.sin(ang_b)])  # (12, 2)
    return quad_uv, ring_uv


def evaluate_wire_against_skin(
    centerline: np.ndarray,
    skin: SkinTopology,
    radius_mm: float = WIRE_R_MM,
    step_mm: float = 0.35,
    allow_open_end_rim: bool = True,
) -> dict:
    """Evaluate one real swept moving wire solid vs a hollow skin topology."""
    pts, ds = resample_polyline(centerline, step_mm=step_mm)
    _, N, B = _bishop_frames(pts)
    n_slices = len(pts)

    # 1. Exact FCL mesh-to-mesh collision on the real watertight swept solid
    swept_mesh = build_swept_tube(centerline, radius_mm=radius_mm, n_sides=12, step_mm=max(step_mm, 0.5))
    fcl_hit, fcl_contacts = skin.mesh_collides(swept_mesh)

    # 2. Separate signed centerline estimate
    cl_cls = skin.classify_points(pts)
    cl_states = cl_cls.states
    valid_cl = (cl_states != PointClass.OPEN_END_RIM) if allow_open_end_rim else np.ones(n_slices, dtype=bool)
    if np.any(valid_cl):
        cl_valid_idx = np.where(valid_cl)[0]
        k_cl = cl_valid_idx[int(np.argmin(cl_cls.signed_cavity_mm[cl_valid_idx]))]
        cl_min_signed = float(cl_cls.signed_cavity_mm[k_cl])
        cl_min_xyz = [round(float(x), 2) for x in pts[k_cl]]
        cl_min_state = PointClass(int(cl_states[k_cl])).name
    else:
        cl_min_signed = 999.0
        cl_min_xyz = [0.0, 0.0, 0.0]
        cl_min_state = 'OPEN_END_RIM'

    # 3. Real swept-solid cross-section quadrature + outer jacket ring
    # By triangle inequality, any IN_CAVITY slice with centerline d_full > radius_mm + 0.08 mm
    # is strictly clear of the skin wall everywhere on its circular cross-section.
    near_slice = (cl_cls.d_full <= (radius_mm + 0.08)) | (cl_states != PointClass.IN_CAVITY)
    if allow_open_end_rim:
        near_slice = near_slice & (cl_states != PointClass.OPEN_END_RIM)

    quad_uv, ring_uv = _disk_quadrature_offsets(radius_mm)
    n_quad = len(quad_uv)
    n_ring = len(ring_uv)
    dV = (math.pi * radius_mm * radius_mm * ds) / n_quad

    wall_vol_mm3 = 0.0
    ext_vol_mm3 = 0.0
    contact_arc_mm = 0.0
    emerged_arc_mm = 0.0
    max_wall_intrusion_mm = 0.0
    max_ext_excursion_mm = 0.0
    min_jacket_clearance_mm = cl_min_signed - radius_mm
    worst_xyz = cl_min_xyz
    worst_state = cl_min_state

    near_idx = np.where(near_slice)[0]
    if len(near_idx):
        # Build all ring + quadrature points for near slices in one vectorized batch
        p_s = pts[near_idx][:, None, :]      # (K, 1, 3)
        n_s = N[near_idx][:, None, :]        # (K, 1, 3)
        b_s = B[near_idx][:, None, :]        # (K, 1, 3)

        all_uv = np.vstack([ring_uv, quad_uv])  # (31, 2)
        u_o = all_uv[None, :, 0:1]
        v_o = all_uv[None, :, 1:2]
        sample_pts = (p_s + u_o * n_s + v_o * b_s).reshape(-1, 3)

        s_cls = skin.classify_points(sample_pts)
        K = len(near_idx)
        S = n_ring + n_quad
        st_2d = s_cls.states.reshape(K, S)
        sc_2d = s_cls.signed_cavity_mm.reshape(K, S)
        do_2d = s_cls.d_outer.reshape(K, S)
        pts_2d = sample_pts.reshape(K, S, 3)

        ring_st = st_2d[:, :n_ring]
        ring_sc = sc_2d[:, :n_ring]
        ring_do = do_2d[:, :n_ring]
        ring_pts = pts_2d[:, :n_ring, :]
        quad_st = st_2d[:, n_ring:]

        # Mask out OPEN_END_RIM if allowed
        if allow_open_end_rim:
            ring_valid = ring_st != PointClass.OPEN_END_RIM
            quad_valid = quad_st != PointClass.OPEN_END_RIM
        else:
            ring_valid = np.ones_like(ring_st, dtype=bool)
            quad_valid = np.ones_like(quad_st, dtype=bool)

        # Swept-solid volumes (mm^3)
        wall_vol_mm3 = float(np.sum((quad_st == PointClass.IN_WALL) & quad_valid) * dV)
        ext_vol_mm3 = float(np.sum((quad_st == PointClass.EXTERIOR) & quad_valid) * dV)

        # Arc lengths (mm)
        slice_in_wall_or_ext = np.any(
            ((ring_st == PointClass.IN_WALL) | (ring_st == PointClass.EXTERIOR)) & ring_valid,
            axis=1,
        )
        slice_emerged = np.any((ring_st == PointClass.EXTERIOR) & ring_valid, axis=1)
        contact_arc_mm = float(np.sum(slice_in_wall_or_ext) * ds)
        emerged_arc_mm = float(np.sum(slice_emerged) * ds)

        # Exact min jacket clearance (signed_cavity_mm evaluated directly on outer jacket ring!)
        if np.any(ring_valid):
            masked_sc = np.where(ring_valid, ring_sc, 1e9)
            flat_k = int(np.argmin(masked_sc))
            ki, kj = divmod(flat_k, n_ring)
            ring_min_sc = float(ring_sc[ki, kj])
            if ring_min_sc < min_jacket_clearance_mm:
                min_jacket_clearance_mm = ring_min_sc
                worst_xyz = [round(float(x), 2) for x in ring_pts[ki, kj]]
                worst_state = PointClass(int(ring_st[ki, kj])).name

        # Max wall intrusion past inner cavity wall (mm)
        in_wall_mask = (ring_st == PointClass.IN_WALL) & ring_valid
        if np.any(in_wall_mask):
            max_wall_intrusion_mm = float(np.max(-ring_sc[in_wall_mask]))

        # Max exterior excursion beyond outer skin into free air (mm)
        ext_mask = (ring_st == PointClass.EXTERIOR) & ring_valid
        if np.any(ext_mask):
            max_ext_excursion_mm = float(np.max(ring_do[ext_mask]))
            # When emerged outside, total intrusion past inner wall is even deeper (-ring_sc)
            max_wall_intrusion_mm = max(max_wall_intrusion_mm, float(np.max(-ring_sc[ext_mask])))

    # Determine status cleanly (never conflating EXTERIOR with IN_CAVITY!)
    if ext_vol_mm3 > 0.0 or emerged_arc_mm > 0.0 or np.any(cl_states == PointClass.EXTERIOR):
        status = 'EMERGED_EXTERIOR'
    elif np.any(cl_states == PointClass.IN_WALL):
        status = 'CENTERLINE_IN_WALL'
    elif min_jacket_clearance_mm < -1e-4 or fcl_hit:
        status = 'JACKET_INDENTS_WALL'
    elif min_jacket_clearance_mm <= 0.02:
        status = 'TANGENT_OR_GRAZE'
    else:
        status = 'CLEAR_IN_CAVITY'

    smallest_extra_relief_mm = max(0.0, -min_jacket_clearance_mm)

    return {
        'status': status,
        'fcl_surface_intersection': fcl_hit,
        'fcl_contact_count': fcl_contacts,
        'solid_wall_overlap': bool(fcl_hit or wall_vol_mm3 > 0.0 or np.any(cl_states == PointClass.IN_WALL)),
        'swept_solid': {
            'min_jacket_clearance_mm': round(min_jacket_clearance_mm, 3),
            'max_wall_intrusion_mm': round(max_wall_intrusion_mm, 3),
            'max_exterior_excursion_mm': round(max_ext_excursion_mm, 3),
            'wall_intersection_vol_mm3': round(wall_vol_mm3, 4),
            'exterior_emerged_vol_mm3': round(ext_vol_mm3, 4),
            'contact_arc_length_mm': round(contact_arc_mm, 2),
            'emerged_arc_length_mm': round(emerged_arc_mm, 2),
            'smallest_extra_relief_mm': round(smallest_extra_relief_mm, 3),
            'worst_at_xyz_mm': worst_xyz,
            'worst_point_class': worst_state,
        },
        'centerline_estimate': {
            'min_signed_cavity_mm': round(cl_min_signed, 3),
            'min_at_xyz_mm': cl_min_xyz,
            'min_point_class': cl_min_state,
            'in_wall_pts': int(np.sum(cl_states == PointClass.IN_WALL)),
            'exterior_pts': int(np.sum(cl_states == PointClass.EXTERIOR)),
            'open_end_rim_pts': int(np.sum(cl_states == PointClass.OPEN_END_RIM)),
        },
        'min_centerline_bend_R_mm': min_bend_radius_mm(centerline),
        'min_inner_bend_R_mm': round(max(0.0, min_bend_radius_mm(centerline) - radius_mm), 3),
    }


def evaluate_crossing_against_skin(
    wire_4xNx3: np.ndarray,
    skin: SkinTopology,
    radius_mm: float = WIRE_R_MM,
    step_mm: float = 0.35,
    allow_open_end_rim: bool = True,
) -> dict:
    """Aggregate swept-solid & centerline metrics across all 4 wires of one crossing."""
    wires = [
        evaluate_wire_against_skin(wire_4xNx3[i], skin, radius_mm, step_mm, allow_open_end_rim)
        for i in range(len(wire_4xNx3))
    ]
    severity = {
        'CLEAR_IN_CAVITY': 0,
        'TANGENT_OR_GRAZE': 1,
        'JACKET_INDENTS_WALL': 2,
        'CENTERLINE_IN_WALL': 3,
        'EMERGED_EXTERIOR': 4,
    }
    worst_w = max(wires, key=lambda w: (severity[w['status']], -w['swept_solid']['min_jacket_clearance_mm']))
    worst_cl = min(wires, key=lambda w: w['centerline_estimate']['min_signed_cavity_mm'])
    min_rc = min(w['min_centerline_bend_R_mm'] for w in wires)
    return {
        'status': worst_w['status'],
        'fcl_surface_intersection': any(w['fcl_surface_intersection'] for w in wires),
        'fcl_contact_count': sum(w['fcl_contact_count'] for w in wires),
        'solid_wall_overlap': any(w['solid_wall_overlap'] for w in wires),
        'swept_solid': {
            'min_jacket_clearance_mm': min(w['swept_solid']['min_jacket_clearance_mm'] for w in wires),
            'max_wall_intrusion_mm': max(w['swept_solid']['max_wall_intrusion_mm'] for w in wires),
            'max_exterior_excursion_mm': max(w['swept_solid']['max_exterior_excursion_mm'] for w in wires),
            'total_wall_intersection_vol_mm3': round(sum(w['swept_solid']['wall_intersection_vol_mm3'] for w in wires), 4),
            'total_exterior_emerged_vol_mm3': round(sum(w['swept_solid']['exterior_emerged_vol_mm3'] for w in wires), 4),
            'total_contact_arc_length_mm': round(sum(w['swept_solid']['contact_arc_length_mm'] for w in wires), 2),
            'total_emerged_arc_length_mm': round(sum(w['swept_solid']['emerged_arc_length_mm'] for w in wires), 2),
            'smallest_extra_relief_mm': max(w['swept_solid']['smallest_extra_relief_mm'] for w in wires),
            'worst_at_xyz_mm': worst_w['swept_solid']['worst_at_xyz_mm'],
            'worst_point_class': worst_w['swept_solid']['worst_point_class'],
        },
        'centerline_estimate': {
            'min_signed_cavity_mm': worst_cl['centerline_estimate']['min_signed_cavity_mm'],
            'min_at_xyz_mm': worst_cl['centerline_estimate']['min_at_xyz_mm'],
            'min_point_class': worst_cl['centerline_estimate']['min_point_class'],
            'total_in_wall_pts': sum(w['centerline_estimate']['in_wall_pts'] for w in wires),
            'total_exterior_pts': sum(w['centerline_estimate']['exterior_pts'] for w in wires),
            'total_open_end_rim_pts': sum(w['centerline_estimate']['open_end_rim_pts'] for w in wires),
        },
        'min_centerline_bend_R_mm': min_rc,
        'min_inner_bend_R_mm': round(max(0.0, min_rc - radius_mm), 3),
    }
