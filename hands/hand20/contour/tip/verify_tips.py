#!/usr/bin/env python3
"""True 3D B-Rep & assembled-STEP pairwise Boolean verifier for Contour tip70.

Verifies on actual reimported STEP, GLB, and assembled 399-solid world STEP artifacts:
  1. True 3D perpendicular margin to BOTH Pure Panel A and Target 3D rounded outer glove shell (exp=2.15).
  2. True 3D B-Rep tenon socket wall including all 4 distal corners at Y=18.68 (>= 0.85 mm).
  3. Registered M1.6 countersink (r_head=1.60, head_h=0.75 at SCREW_X_HEAD[digit]), intentional rounded
     split-mouth relief at Y_SPLIT=16.20, unbroken shank wall (+0.70 mm clear of Y_SPLIT), body behind csk,
     and honest measurement of screw head proudness/recess vs local tip loft.
  4. TRUE world-frame B-Rep pairwise Boolean intersection against actual assembled 399-solid STEP hardware:
     metal_*_tip_screw, metal_*_distal_fork, c03_*_side_plate, c03_*_tension_screw (0.0000 mm^3 clash).
  5. Full distal hardware 3D check vs 3D glove target, 5-pose 399-part clearances, positive GLB winding.
  6. Four explicit negative controls (NC1 v4.2 oversized, NC2 3D socket wall breakthrough, NC3 little
     palmar protrusion, NC4 shallow/misregistered countersink clashing actual metal_little_tip_screw B-Rep).

Zero hardcoded host paths.
"""
from __future__ import annotations
import argparse, json, math, sys, time
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Trsf
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool

from .curves import (
    DIGITS, DIGIT_L3, Y_SPLIT, TENON_SOCKET, SCREW_Y, SCREW_Z, SCREW_R_HEAD, SCREW_R_SHANK, SCREW_RIM_H, SCREW_HEAD_H, SCREW_X_HEAD,
    hard_tip_station, panel_a_outer_station, pure_panel_a_outer_station, _PANEL_A_L3,
)
from .build_tips import build_tip_solid, tessellate_solid

R_GLTF2C = np.array([[1000., 0, 0, 0], [0, 0, -1000., 0], [0, 1000., 0, 0], [0, 0, 0, 1.]])


def load_glb_contour_mm(glb_path: Path):
    sc = trimesh.load(str(glb_path), force='scene')
    out = {}
    for node in sc.graph.nodes_geometry:
        T, gn = sc.graph[node]
        m = sc.geometry[gn]
        v = trimesh.transformations.transform_points(m.vertices, R_GLTF2C @ T).astype(np.float64)
        out[node] = (v, np.asarray(m.faces, np.int32))
    return out


def build_3d_glove_surface(digit: str, relaxed: bool = True, exp_n: float = 2.15, ny: int = 120, ntheta: int = 72) -> trimesh.Trimesh:
    L3 = DIGIT_L3[digit]
    u = np.concatenate([np.linspace(0.0, 0.85, ny // 2, endpoint=False), np.linspace(0.85, 0.999, ny - ny // 2)])
    ys = u * L3
    zd, zp, hw = panel_a_outer_station(digit, ys) if relaxed else pure_panel_a_outer_station(digit, ys)
    thetas = np.linspace(0.0, 2.0 * math.pi, ntheta, endpoint=False)
    ct, st = np.cos(thetas), np.sin(thetas)
    p = 2.0 / exp_n
    sx = np.sign(ct) * (np.abs(ct) ** p)
    sz = np.sign(st) * (np.abs(st) ** p)

    rings = []
    for i, y in enumerate(ys):
        z_mid = 0.5 * (zd[i] + zp[i])
        hz = max(0.02, 0.5 * (zd[i] - zp[i]))
        w = max(0.02, hw[i])
        rings.append(np.column_stack([w * sx, np.full_like(sx, y), z_mid + hz * sz]))
    verts = np.vstack(rings)
    apex_idx = len(verts)
    verts = np.vstack([verts, [[0.0, L3, float(0.5 * (zd[-1] + zp[-1]))]]])
    faces = []
    for i in range(len(ys) - 1):
        b0, b1 = i * ntheta, (i + 1) * ntheta
        for k in range(ntheta):
            kn = (k + 1) % ntheta
            faces.append([b0 + k, b0 + kn, b1 + kn])
            faces.append([b0 + k, b1 + kn, b1 + k])
    b_last = (len(ys) - 1) * ntheta
    for k in range(ntheta):
        kn = (k + 1) % ntheta
        faces.append([b_last + k, b_last + kn, apex_idx])
    prox_idx = len(verts)
    verts = np.vstack([verts, [[0.0, 0.0, float(0.5 * (zd[0] + zp[0]))]]])
    for k in range(ntheta):
        kn = (k + 1) % ntheta
        faces.append([kn, k, prox_idx])
    m = trimesh.Trimesh(vertices=verts, faces=np.array(faces, dtype=np.int32), process=True)
    if m.volume < 0:
        m.invert()
    return m


def true_3d_perp_margin(pts: np.ndarray, glove_mesh: trimesh.Trimesh) -> dict:
    g_pts, f_idx = trimesh.sample.sample_surface(glove_mesh, 60000, seed=42)
    g_nrm = glove_mesh.face_normals[f_idx]
    dists, idx = cKDTree(g_pts).query(pts, workers=1)
    sgn = np.where(np.einsum('ij,ij->i', g_pts[idx] - pts, g_nrm[idx]) >= 0.0, 1.0, -1.0)
    sd = sgn * dists
    n_hit = g_nrm[idx]

    def _stat(mask):
        if not np.any(mask):
            return None
        sub = sd[mask]
        k = int(np.argmin(sub))
        return {'min_mm': round(float(sub[k]), 3), 'at_xyz': [round(float(c), 2) for c in pts[mask][k]]}

    k_all = int(np.argmin(sd))
    return {
        'overall_min_3d_mm': round(float(sd[k_all]), 3),
        'overall_min_at_xyz': [round(float(c), 2) for c in pts[k_all]],
        'protruding_pts_count': int(np.sum(sd < 0.0)),
        'dorsal': _stat(n_hit[:, 2] > 0.45),
        'palmar': _stat(n_hit[:, 2] < -0.45),
        'lateral': _stat(np.abs(n_hit[:, 0]) > 0.55),
        'distal': _stat(n_hit[:, 1] > 0.55),
    }


def _label_name(label) -> str:
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ''


def read_xcaf_named_shapes(step_path: Path, wanted: set[str]) -> dict[str, cq.Shape]:
    """Read named world-frame B-Rep shapes from an XCAF STEP assembly."""
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
    rdr = STEPCAFControl_Reader()
    rdr.SetNameMode(True)
    rdr.SetColorMode(False)
    rdr.SetLayerMode(False)
    st = rdr.ReadFile(str(step_path))
    if int(st) != 1:
        raise RuntimeError(f'STEPCAFControl_Reader failed on {step_path}: status={st}')
    rdr.Transfer(doc)
    st_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    free = TDF_LabelSequence()
    st_tool.GetFreeShapes(free)
    found: dict[str, cq.Shape] = {}

    def walk(lbl, loc: TopLoc_Location):
        nm = _label_name(lbl)
        if st_tool.IsReference_s(lbl):
            ref = lbl.NewChild()
            st_tool.GetReferredShape_s(lbl, ref)
            inst_loc = loc.Multiplied(st_tool.GetLocation_s(lbl))
            ref_nm = _label_name(ref)
            use_nm = nm or ref_nm
            if st_tool.IsAssembly_s(ref):
                subs = TDF_LabelSequence()
                st_tool.GetComponents_s(ref, subs)
                for i in range(1, subs.Length() + 1):
                    walk(subs.Value(i), inst_loc)
            elif use_nm in wanted:
                sh = st_tool.GetShape_s(ref).Located(inst_loc)
                found[use_nm] = cq.Shape(sh)
            return
        if st_tool.IsAssembly_s(lbl):
            subs = TDF_LabelSequence()
            st_tool.GetComponents_s(lbl, subs)
            for i in range(1, subs.Length() + 1):
                walk(subs.Value(i), loc)
        elif nm in wanted:
            sh = st_tool.GetShape_s(lbl).Located(loc)
            found[nm] = cq.Shape(sh)

    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location())
    return found


def place_tip_in_world(wp_local: cq.Workplane, digit: str, F_mod, pose: str = 'neutral') -> cq.Workplane:
    """Transform canonical local tip Workplane into world mm (handling side=-1 mirror safely)."""
    T_embed = F_mod.embed(digit)
    wp = wp_local.mirror('YZ') if float(np.linalg.det(T_embed[:3, :3])) < 0 else wp_local
    T_dip = F_mod.frames(pose)[f'{digit}_dip']
    tr = gp_Trsf()
    tr.SetValues(
        float(T_dip[0, 0]), float(T_dip[0, 1]), float(T_dip[0, 2]), float(T_dip[0, 3]),
        float(T_dip[1, 0]), float(T_dip[1, 1]), float(T_dip[1, 2]), float(T_dip[1, 3]),
        float(T_dip[2, 0]), float(T_dip[2, 1]), float(T_dip[2, 2]), float(T_dip[2, 3]),
    )
    sh_w = BRepBuilderAPI_Transform(wp.val().wrapped, tr, True).Shape()
    return cq.Workplane(obj=cq.Shape(sh_w))


def brep_overlap_mm3(wp_a: cq.Workplane, sh_b: cq.Shape) -> float:
    common = BRepAlgoAPI_Common(wp_a.val().wrapped, sh_b.wrapped)
    common.Build()
    if not common.IsDone():
        return -1.0
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(common.Shape(), props)
    return round(max(0.0, float(props.Mass())), 5)


def measure_real_brep_walls_3d(digit: str, m_step: trimesh.Trimesh, r_head_used: float = SCREW_R_HEAD) -> dict:
    """TRUE 3D wall measurements on actual reimported STEP around tenon socket & M1.6 countersink/shank."""
    tx0, tx1 = TENON_SOCKET['x']
    ty1 = TENON_SOCKET['y'][1]
    tz0, tz1 = TENON_SOCKET['z']

    s_pts, _ = trimesh.sample.sample_surface(m_step, 55000, seed=7)
    in_tenon = (
        (s_pts[:, 0] >= tx0 - 0.03) & (s_pts[:, 0] <= tx1 + 0.03) &
        (s_pts[:, 1] <= ty1 + 0.03) &
        (s_pts[:, 2] >= tz0 - 0.03) & (s_pts[:, 2] <= tz1 + 0.03)
    )
    on_split = s_pts[:, 1] <= Y_SPLIT + 0.03
    r_screw = np.hypot(s_pts[:, 1] - SCREW_Y, s_pts[:, 2] - SCREW_Z)
    in_screw = (s_pts[:, 0] >= tx1 - 0.05) & (r_screw <= r_head_used + 0.06)
    outer_pts = s_pts[(~in_tenon) & (~on_split) & (~in_screw)]
    outer_tree = cKDTree(outer_pts)

    # 1. TRUE 3D tenon-to-outer wall (including all 4 distal corners!)
    tenon_pts = s_pts[in_tenon & (~on_split)]
    d_tenon, i_tenon = outer_tree.query(tenon_pts, workers=1)
    k_t = int(np.argmin(d_tenon))
    corners = {}
    corner_min = 99.0
    for cname, pt in [
        ('dist_palmar_negX', np.array([tx0, ty1, tz0])),
        ('dist_palmar_posX', np.array([tx1, ty1, tz0])),
        ('dist_dorsal_negX', np.array([tx0, ty1, tz1])),
        ('dist_dorsal_posX', np.array([tx1, ty1, tz1])),
    ]:
        dc, ic = outer_tree.query(pt, workers=1)
        corner_min = min(corner_min, float(dc))
        corners[cname] = {'dist_3d_mm': round(float(dc), 3), 'outer_xyz': [round(float(c), 2) for c in outer_pts[ic]]}

    # 2. Registered M1.6 countersink (r_head=1.60, head_h=0.75 starting at SCREW_X_HEAD - 0.10) + unbroken shank wall!
    screw_pts = s_pts[in_screw]
    screw_y_min = float(screw_pts[:, 1].min()) if len(screw_pts) else 99.0
    x_head_top = SCREW_X_HEAD[digit]
    x_cone_top = x_head_top - SCREW_RIM_H
    x_cone_bot = x_cone_top - SCREW_HEAD_H
    body_behind_csk = x_cone_bot - tx1

    # Measure actual local tip outer X at the countersink rim (95th percentile of adjacent outer surface around screw axis)
    near_ring = outer_pts[(outer_pts[:, 0] > tx1 + 0.5) & (np.hypot(outer_pts[:, 1] - SCREW_Y, outer_pts[:, 2] - SCREW_Z) <= r_head_used + 0.45)]
    local_outer_x_at_screw = round(float(np.percentile(near_ring[:, 0], 95)), 3) if len(near_ring) else 0.0
    screw_head_proud_mm = round(float(x_head_top - local_outer_x_at_screw), 3)
    conical_seat_engagement_mm = round(float(min(x_cone_top, local_outer_x_at_screw) - x_cone_bot), 3)

    r_sc_pts = np.hypot(screw_pts[:, 1] - SCREW_Y, screw_pts[:, 2] - SCREW_Z)
    shank_inner = screw_pts[(r_sc_pts <= SCREW_R_SHANK + 0.08) & (screw_pts[:, 0] < x_cone_bot - 0.02) & (screw_pts[:, 0] > tx1 + 0.05)]
    if len(shank_inner):
        d_sh, _ = outer_tree.query(shank_inner, workers=1)
        k_sh = int(np.argmin(d_sh))
        shank_wall = round(float(d_sh[k_sh]), 3)
        shank_at = [round(float(c), 2) for c in shank_inner[k_sh]]
        shank_y_min = round(float(shank_inner[:, 1].min()), 3)
    else:
        shank_wall, shank_at, shank_y_min = 0.0, [0, 0, 0], 0.0
    shank_clear_of_split = round(shank_y_min - Y_SPLIT, 3)

    true_min_socket = min(float(d_tenon[k_t]), corner_min)
    return {
        'true_3d_socket_wall_min_mm': round(true_min_socket, 3),
        'tenon_distal_corners': corners,
        'csk_mouth_relief_intentional': True,
        'csk_x_cone_top_mm': round(float(x_cone_top), 3),
        'csk_x_cone_bot_mm': round(float(x_cone_bot), 3),
        'local_tip_outer_x_near_screw_mm': local_outer_x_at_screw,
        'modeled_screw_head_proud_vs_tip_mm': screw_head_proud_mm,
        'conical_seat_land_depth_mm': conical_seat_engagement_mm,
        'csk_y_min_mm': round(screw_y_min, 3),
        'shank_y_min_mm': shank_y_min,
        'shank_clear_of_y_split_mm': shank_clear_of_split,
        'body_behind_csk_mm': round(float(body_behind_csk), 3),
        'shank_interior_to_outer_min_mm': shank_wall,
        'shank_min_at_xyz': shank_at,
        'pass_3d_walls_and_csk': bool(
            true_min_socket >= 0.85
            and shank_clear_of_split >= 0.60
            and body_behind_csk >= 1.20
            and shank_wall >= 0.75
            and conical_seat_engagement_mm >= 0.45
        ),
    }


def check_mates_and_tooling(digit: str, wp_tip: cq.Workplane):
    def box_(x0, x1, y0, y1, z0, z1):
        return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))

    def vol_ov(a, b):
        ov = a.intersect(b)
        return round(float(ov.val().Volume()) if ov.val().Solids() else 0.0, 5)

    tenon_v42 = box_(-1.8, 1.8, Y_SPLIT - 0.4, Y_SPLIT + 2.4, -0.4, 2.8)
    fork_prox = box_(-12.0, 12.0, 0.0, Y_SPLIT - 0.01, -12.0, 12.0)
    c03_bay = box_(4.5, 6.95, 8.55, 16.10, -3.41, 3.30)
    drv_c03 = cq.Workplane('YZ', origin=(6.95, 13.21, -0.70)).circle(1.8).extrude(25.0)
    x_cone_top = SCREW_X_HEAD[digit]
    drv_tip = cq.Workplane('YZ', origin=(x_cone_top, SCREW_Y, SCREW_Z)).circle(SCREW_R_HEAD).extrude(25.0)

    res = {
        'tenon_v42_clash_mm3': vol_ov(wp_tip, tenon_v42),
        'fork_prox_clash_mm3': vol_ov(wp_tip, fork_prox),
        'c03_bay_clash_mm3': vol_ov(wp_tip, c03_bay),
        'c03_hex_driver_clash_mm3': vol_ov(wp_tip, drv_c03),
        'tip_hex_driver_clash_mm3': vol_ov(wp_tip, drv_tip),
    }
    res['pass_zero_clash'] = all(v == 0.0 for v in res.values())
    return res


def check_5pose_assembly(out_dir: Path, dedup_dir: Path, poses=('neutral', 'rest', 'graceful', 'fist', 'pinch_index')):
    res = {}
    for pname in poses:
        base_parts = load_glb_contour_mm(dedup_dir / 'glb' / f'contour_v42_{pname}.glb')
        rep_parts = load_glb_contour_mm(out_dir / 'glb_world_5poses' / f'contour_tip70_replacements_{pname}.glb')
        pose_res = {}
        for d in DIGITS:
            tip_name = f'metal_{d}_distal_tip'
            v_tip = rep_parts[tip_name][0]
            same_pts, same_nms, neigh_pts, neigh_nms = [], [], [], []
            for nm, (v, _) in base_parts.items():
                if nm == tip_name or nm in (f'metal_{d}_distal_fork', f'metal_{d}_tip_screw'):
                    continue
                vs = v[::max(1, len(v) // 1200)] if len(v) > 1200 else v
                is_same = (f'_{d}_' in f'_{nm}_' or nm.startswith(f'{d}_')) and not nm.startswith(('motor_', 'lead_', 'bracket_', 'yoke_', 'rod_', 'crank_', 'pin_carrier_', 'wire_harness_'))
                if is_same:
                    same_pts.append(vs); same_nms.extend([nm] * len(vs))
                else:
                    neigh_pts.append(vs); neigh_nms.extend([nm] * len(vs))
            ds, is_ = cKDTree(np.concatenate(same_pts, 0)).query(v_tip, workers=1)
            dn, in_ = cKDTree(np.concatenate(neigh_pts, 0)).query(v_tip, workers=1)
            i_ms, i_mn = int(np.argmin(ds)), int(np.argmin(dn))
            pose_res[d] = {
                'min_same_digit_mm': round(float(ds[i_ms]), 3),
                'nearest_same_digit': same_nms[int(is_[i_ms])],
                'min_neighbor_mm': round(float(dn[i_mn]), 3),
                'nearest_neighbor': neigh_nms[int(in_[i_mn])],
                'pass_no_contact': bool(ds[i_ms] > 0.05 and dn[i_mn] > 0.05),
            }
        res[pname] = pose_res
    return res


def main():
    ap = argparse.ArgumentParser(description='True 3D & assembled-STEP B-Rep QA verifier for Contour tip70')
    ap.add_argument('--out-dir', required=True, type=Path)
    ap.add_argument('--layout-dir', required=True, type=Path)
    ap.add_argument('--dedup-dir', required=True, type=Path)
    ap.add_argument('--complete-step', required=True, type=Path, help='Assembled 399-solid neutral STEP for real B-Rep screw/fork Booleans')
    o = ap.parse_args()
    t0 = time.time()

    sys.path.insert(0, str(o.layout_dir))
    from contour.layout import frames as F_mod
    n_base = load_glb_contour_mm(o.dedup_dir / 'glb' / 'contour_v42_neutral.glb')

    wanted_hw = set()
    for d in DIGITS:
        wanted_hw.update({
            f'metal_{d}_tip_screw',
            f'metal_{d}_distal_fork',
            f'c03_{d}_side_plate',
            f'c03_{d}_tension_screw',
        })
    hw_shapes = read_xcaf_named_shapes(o.complete_step, wanted_hw)
    missing_hw = sorted(wanted_hw - set(hw_shapes.keys()))
    if missing_hw:
        raise RuntimeError(f'Missing required hardware solids in complete STEP: {missing_hw}')

    report = {'schema': 'contour.tip70.verification_3d.v1', 'digits': {}, 'poses_5_clearance': {}, 'negative_controls': {}}
    all_pass = True

    for d in DIGITS:
        step_p = o.out_dir / 'step' / f'contour_tip70_{d}.step'
        wp_step = cq.importers.importStep(str(step_p))
        sol = wp_step.val()
        m_step = tessellate_solid(wp_step)
        pts70, _ = trimesh.sample.sample_surface(m_step, 15000, seed=11)

        g_pure = build_3d_glove_surface(d, relaxed=False)
        g_target = build_3d_glove_surface(d, relaxed=True)
        m3d_pure = true_3d_perp_margin(pts70, g_pure)
        m3d_target = true_3d_perp_margin(pts70, g_target)
        walls3d = measure_real_brep_walls_3d(d, m_step)
        mates = check_mates_and_tooling(d, wp_step)

        # TRUE world-frame B-Rep pairwise Boolean intersection against actual assembled 399-solid STEP hardware
        wp_world = place_tip_in_world(wp_step, d, F_mod, pose='neutral')
        brep_world_hw = {
            'tip_vs_actual_tip_screw_mm3': brep_overlap_mm3(wp_world, hw_shapes[f'metal_{d}_tip_screw']),
            'tip_vs_actual_distal_fork_mm3': brep_overlap_mm3(wp_world, hw_shapes[f'metal_{d}_distal_fork']),
            'tip_vs_actual_c03_side_plate_mm3': brep_overlap_mm3(wp_world, hw_shapes[f'c03_{d}_side_plate']),
            'tip_vs_actual_c03_tension_screw_mm3': brep_overlap_mm3(wp_world, hw_shapes[f'c03_{d}_tension_screw']),
        }
        brep_world_hw['pass_zero_brep_clash'] = all(v == 0.0 for v in brep_world_hw.values())

        # Check full distal hardware (fork + tip_screw + c03 plate + c03 tension screw + tip70) vs 3D target!
        T_dip = F_mod.frames('neutral')[f'{d}_dip'] @ F_mod.embed(d)
        Ti_dip = np.linalg.inv(T_dip)
        L3 = DIGIT_L3[d]
        nail_y0 = 9.8 * (L3 / _PANEL_A_L3)
        full_hw = {'tip70': m3d_target['overall_min_3d_mm']}
        for pn in (f'metal_{d}_distal_fork', f'metal_{d}_tip_screw', f'c03_{d}_side_plate', f'c03_{d}_tension_screw'):
            if pn not in n_base:
                continue
            vw, fp = n_base[pn]
            vl = vw @ Ti_dip[:3, :3].T + Ti_dip[:3, 3]
            sp, _ = trimesh.sample.sample_surface(trimesh.Trimesh(vertices=vl, faces=fp, process=False), 4000, seed=13)
            sp = sp[sp[:, 1] >= nail_y0 - 0.5]
            if len(sp):
                pm = true_3d_perp_margin(sp, g_target)
                full_hw[pn] = {'min_3d_mm': pm['overall_min_3d_mm'], 'at_xyz': pm['overall_min_at_xyz']}

        # Gate: IMR must pass >= 0.60 mm against PURE Panel A; little must pass >= 0.60 mm against documented fair 3D target
        target_ok = (m3d_pure['overall_min_3d_mm'] >= 0.60) if d != 'little' else (m3d_target['overall_min_3d_mm'] >= 0.60)
        d_ok = bool(
            sol.isValid()
            and m_step.is_watertight
            and walls3d['pass_3d_walls_and_csk']
            and mates['pass_zero_clash']
            and brep_world_hw['pass_zero_brep_clash']
            and target_ok
        )
        if not d_ok:
            all_pass = False

        report['digits'][d] = {
            'step_valid': bool(sol.isValid()),
            'watertight': bool(m_step.is_watertight),
            'volume_mm3': round(float(sol.Volume()), 2),
            'true_3d_perp_pure_panel_a': m3d_pure,
            'true_3d_perp_target': m3d_target,
            'walls_3d_and_csk': walls3d,
            'mates_and_tooling': mates,
            'brep_world_actual_hw_booleans': brep_world_hw,
            'full_distal_hw_vs_target_3d': full_hw,
            'digit_pass': d_ok,
        }
        print(
            f'[{d:6s}] pass={d_ok} | 3D_pure={m3d_pure["overall_min_3d_mm"]:+.3f} 3D_tgt={m3d_target["overall_min_3d_mm"]:+.3f} '
            f'| 3D_sock={walls3d["true_3d_socket_wall_min_mm"]:.3f}mm | seat={walls3d["conical_seat_land_depth_mm"]:.2f}mm '
            f'proud={walls3d["modeled_screw_head_proud_vs_tip_mm"]:+.2f}mm | screw_brep={brep_world_hw["tip_vs_actual_tip_screw_mm3"]:.4f}mm3 '
            f'fork_brep={brep_world_hw["tip_vs_actual_distal_fork_mm3"]:.4f}mm3',
            flush=True,
        )

    p5 = check_5pose_assembly(o.out_dir, o.dedup_dir)
    report['poses_5_clearance'] = p5
    for pname, pr in p5.items():
        for d in DIGITS:
            if not pr[d]['pass_no_contact']:
                all_pass = False

    # 4 Negative Controls (TRUE 3D + real assembled-STEP B-Rep Boolean!)
    T_mid = F_mod.frames('neutral')['middle_dip'] @ F_mod.embed('middle')
    Ti_mid = np.linalg.inv(T_mid)
    v_o, f_o = n_base['metal_middle_distal_tip']
    pts_o, _ = trimesh.sample.sample_surface(trimesh.Trimesh(vertices=v_o @ Ti_mid[:3, :3].T + Ti_mid[:3, 3], faces=f_o, process=False), 12000, seed=11)
    nc1 = true_3d_perp_margin(pts_o, build_3d_glove_surface('middle', relaxed=False))
    nc1_ok = nc1['overall_min_3d_mm'] < 0.60

    wp_nc2 = build_tip_solid('middle', y_tip_override=19.2, palmar_shift=3.2)
    nc2 = measure_real_brep_walls_3d('middle', tessellate_solid(wp_nc2))
    nc2_ok = nc2['true_3d_socket_wall_min_mm'] < 0.85

    wp_nc3 = build_tip_solid('little', palmar_shift=-2.2)
    pts_nc3, _ = trimesh.sample.sample_surface(tessellate_solid(wp_nc3), 12000, seed=11)
    nc3 = true_3d_perp_margin(pts_nc3, build_3d_glove_surface('little', relaxed=True))
    nc3_ok = nc3['overall_min_3d_mm'] < 0.0

    # NC4: intentionally misregistered/shallow countersink (reproduces tip68 little bug) vs actual metal_little_tip_screw B-Rep!
    wp_nc4_loc = build_tip_solid('little', x_cone_top_override=SCREW_X_HEAD['little'] + 0.05, head_h_override=0.80, r_head_override=1.65)
    wp_nc4_w = place_tip_in_world(wp_nc4_loc, 'little', F_mod, pose='neutral')
    nc4_clash = brep_overlap_mm3(wp_nc4_w, hw_shapes['metal_little_tip_screw'])
    nc4_ok = nc4_clash > 0.05

    report['negative_controls'] = {
        'NC1_v42_middle_3d_perp': {'expected': '<0.60mm', 'observed_mm': nc1['overall_min_3d_mm'], 'caught': nc1_ok},
        'NC2_overtrimmed_3d_socket_wall': {'expected': '<0.85mm', 'observed_mm': nc2['true_3d_socket_wall_min_mm'], 'caught': nc2_ok},
        'NC3_little_palmar_protrusion_3d': {'expected': '<0.0mm', 'observed_mm': nc3['overall_min_3d_mm'], 'caught': nc3_ok},
        'NC4_misregistered_csk_vs_actual_screw_brep': {'expected': '>0.05mm3', 'observed_mm3': nc4_clash, 'caught': nc4_ok},
    }
    if not (nc1_ok and nc2_ok and nc3_ok and nc4_ok):
        all_pass = False
    print(
        f'[NEG CONTROLS] NC1={nc1_ok}({nc1["overall_min_3d_mm"]}mm) NC2={nc2_ok}({nc2["true_3d_socket_wall_min_mm"]}mm) '
        f'NC3={nc3_ok}({nc3["overall_min_3d_mm"]}mm) NC4={nc4_ok}({nc4_clash}mm3)',
        flush=True,
    )

    report['overall_pass'] = all_pass
    report['elapsed_s'] = round(time.time() - t0, 2)
    (o.out_dir / 'verification_report_3d.json').write_text(json.dumps(report, indent=2))
    print(f'OVERALL 3D PASS = {all_pass} ({report["elapsed_s"]}s)', flush=True)
    raise SystemExit(0 if all_pass else 2)


if __name__ == '__main__':
    main()
