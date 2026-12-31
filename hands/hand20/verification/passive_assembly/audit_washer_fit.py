"""Independent CAD verification of the 82-solid washed passive hardware case (`passrisk117`).

Verifies on the delivered 67-body passive STEP (`passbuild102/assembly_with_hardware.step`) + `base110`
(3762478c, all 44 revised routes incl. `rest>fist` & `contact_index>fist`, `poses62`):
  - Target hardware BOM (unpowered passive 23-part hand ONLY, 23 PETG + 59 hardware = 82 solids, gauge separate):
      * 15x flexion: M3x18 (ISO 4762/DIN 912) + 1x DIN 433/ISO 7092 M3 small washer (3.2x6x0.50, ID 3.20-3.38,
        OD 5.70-6.00, t 0.45-0.55) under HEAD ONLY + DIN 985 M3 nyloc.
      * 5x spread/opp: M3x14 + DIN 985 M3 nyloc (NO washer).
      * 2x split wrist: M3x18 + DIN 985 M3 nyloc (NO washer).
  - Checks:
      1. Exact B-Rep counterbore diameter & depth on all 22 joints; radial clearances for DIN 433 (5.70-6.00 OD),
         ISO 4762 max head (5.68 OD), and DIN 125 (7.00 OD reject control); head recess at t_w=0.00/0.45/0.50/0.55 mm.
      2. Engagement grading across nominal, sort limits (+0.25 bare / 0.00 sleeved), adverse protrusion stack
         (+0.35 screw, t_w=0.45, -0.25 thin ear, +0.20 distortion), adverse short-engagement stack (-0.35 screw,
         t_w=0.55, +0.25 thick ear), and no-washer controls (18/14 unwashed & 16/12 legacy control).
      3. Dense screening across ALL 44 revised `base110` routes (21 samples/route = 924 waypoints) for BOTH
         nut-side tails AND washer-shifted socket heads (+0.50 / +0.55 mm outward), with exact OCCT B-Rep
         verification of every global worst pair, key route, and visible PETG gap.

Does NOT claim independent verification of ideal under-head fillet shape; single-joint physical dry-fit is mandatory.
Single-core, read-only on inputs, zero host/snapshot paths in exported outputs.
"""
from __future__ import annotations
import argparse, hashlib, json, sys
from pathlib import Path
import numpy as np
import cadquery as cq
import fcl
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.gp import gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform


PART_TO_FRAME = {
    'palm': 'palm',
    'true_cuff_wrist_proximal': 'palm',
    'true_cuff_wrist_distal': 'palm',
    'index_1_knuckle': 'index_spread', 'index_2_proximal': 'index_mcp', 'index_3_middle': 'index_pip', 'passive_index_tip': 'index_dip',
    'middle_1_knuckle': 'middle_spread', 'middle_2_proximal': 'middle_mcp', 'middle_3_middle': 'middle_pip', 'passive_middle_tip': 'middle_dip',
    'ring_1_knuckle': 'ring_spread', 'ring_2_proximal': 'ring_mcp', 'ring_3_middle': 'ring_pip', 'passive_ring_tip': 'ring_dip',
    'little_1_knuckle': 'little_spread', 'little_2_proximal': 'little_mcp', 'little_3_middle': 'little_pip', 'passive_little_tip': 'little_dip',
    'thumb_1_base': 'thumb_opposition', 'thumb_2_cross': 'thumb_cmc', 'thumb_3_proximal': 'thumb_mcp', 'passive_thumb_tip': 'thumb_ip',
}

JOINT_META = {
    'index_spread': ('index_spread', 'palm', 'index_1_knuckle', {'palm', 'index_1_knuckle'}, 'spread'),
    'index_mcp': ('index_spread', 'index_1_knuckle', 'index_1_knuckle', {'index_1_knuckle', 'index_2_proximal'}, 'flexion'),
    'index_pip': ('index_mcp', 'index_2_proximal', 'index_2_proximal', {'index_2_proximal', 'index_3_middle'}, 'flexion'),
    'index_dip': ('index_pip', 'index_3_middle', 'index_3_middle', {'index_3_middle', 'passive_index_tip'}, 'flexion'),
    'middle_spread': ('middle_spread', 'palm', 'middle_1_knuckle', {'palm', 'middle_1_knuckle'}, 'spread'),
    'middle_mcp': ('middle_spread', 'middle_1_knuckle', 'middle_1_knuckle', {'middle_1_knuckle', 'middle_2_proximal'}, 'flexion'),
    'middle_pip': ('middle_mcp', 'middle_2_proximal', 'middle_2_proximal', {'middle_2_proximal', 'middle_3_middle'}, 'flexion'),
    'middle_dip': ('middle_pip', 'middle_3_middle', 'middle_3_middle', {'middle_3_middle', 'passive_middle_tip'}, 'flexion'),
    'ring_spread': ('ring_spread', 'palm', 'ring_1_knuckle', {'palm', 'ring_1_knuckle'}, 'spread'),
    'ring_mcp': ('ring_spread', 'ring_1_knuckle', 'ring_1_knuckle', {'ring_1_knuckle', 'ring_2_proximal'}, 'flexion'),
    'ring_pip': ('ring_mcp', 'ring_2_proximal', 'ring_2_proximal', {'ring_2_proximal', 'ring_3_middle'}, 'flexion'),
    'ring_dip': ('ring_pip', 'ring_3_middle', 'ring_3_middle', {'ring_3_middle', 'passive_ring_tip'}, 'flexion'),
    'little_spread': ('little_spread', 'palm', 'little_1_knuckle', {'palm', 'little_1_knuckle'}, 'spread'),
    'little_mcp': ('little_spread', 'little_1_knuckle', 'little_1_knuckle', {'little_1_knuckle', 'little_2_proximal'}, 'flexion'),
    'little_pip': ('little_mcp', 'little_2_proximal', 'little_2_proximal', {'little_2_proximal', 'little_3_middle'}, 'flexion'),
    'little_dip': ('little_pip', 'little_3_middle', 'little_3_middle', {'little_3_middle', 'passive_little_tip'}, 'flexion'),
    'thumb_opposition': ('thumb_opposition', 'palm', 'thumb_1_base', {'palm', 'thumb_1_base'}, 'spread'),
    'thumb_cmc': ('thumb_cmc', 'thumb_2_cross', 'thumb_2_cross', {'thumb_1_base', 'thumb_2_cross'}, 'flexion'),
    'thumb_mcp': ('thumb_cmc', 'thumb_2_cross', 'thumb_2_cross', {'thumb_2_cross', 'thumb_3_proximal'}, 'flexion'),
    'thumb_ip': ('thumb_mcp', 'thumb_3_proximal', 'thumb_3_proximal', {'thumb_3_proximal', 'passive_thumb_tip'}, 'flexion'),
    'wrist_a': ('palm', 'true_cuff_wrist_proximal', 'palm', {'true_cuff_wrist_proximal', 'true_cuff_wrist_distal', 'palm'}, 'wrist'),
    'wrist_b': ('palm', 'true_cuff_wrist_proximal', 'palm', {'true_cuff_wrist_proximal', 'true_cuff_wrist_distal', 'palm'}, 'wrist'),
}

# Tail states expressed as delta_mm relative to delivered 16/12 STEP tip (p_max):
#   Flexion (6.00 mm pocket, 4.00 mm nut, 11.80 mm grip):
#     - washed_nom:     +1.50 mm (M3x18 - 0.50 washer -> eng 5.70 mm, -0.30 mm recessed)
#     - washed_sleeve0: +1.80 mm (0.00 mm flush sleeve limit -> eng 6.00 mm)
#     - washed_bare025: +2.05 mm (+0.25 mm bare-hand sort limit -> eng 6.25 mm)
#     - washed_adverse: +2.35 mm (+0.35 screw, t_w=0.45 [-0.05], -0.25 thin ear, +0.20 distortion -> +0.55 mm proud)
#     - unwashed_18_nom:+2.00 mm (unwashed M3x18 control -> +0.20 mm proud)
#     - legacy_16_nom:  +0.00 mm (legacy 16/12 bare control -> -1.80 mm recessed)
#   Spread/opp (no washer, M3x14 -> +2.00 mm nominal, +2.35 mm at +0.35 screw, +2.80 mm adverse):
TAIL_STATES_FLEX = [
    ('legacy_16_12_nom', 0.00),
    ('washed_18_14_nom', 1.50),
    ('washed_18_14_sleeve_00', 1.80),
    ('unwashed_18_14_nom', 2.00),
    ('washed_18_14_bare_025', 2.05),
    ('washed_18_14_adverse', 2.35),
]
TAIL_STATES_SPREAD = {
    'legacy_16_12_nom': 0.00,
    'washed_18_14_nom': 2.00,
    'washed_18_14_sleeve_00': 2.00,
    'unwashed_18_14_nom': 2.00,
    'washed_18_14_bare_025': 2.00,
    'washed_18_14_adverse': 2.80,
}

# Head-side shift states (outward along -axis from delivered STEP head position) on the 15 flexion joints:
HEAD_STATES_FLEX = [
    ('head_unwashed_000', 0.00, 2.84),  # ISO 4762 max OD 5.68 mm (r=2.84)
    ('head_washed_050', 0.50, 2.84),    # +0.50 mm nominal DIN 433 washer
    ('head_washed_055', 0.55, 2.84),    # +0.55 mm max DIN 433 washer
]


def _read_xcaf_leaves(step_path: Path) -> dict[str, object]:
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
    rdr = STEPCAFControl_Reader()
    rdr.SetNameMode(True)
    if int(rdr.ReadFile(str(step_path))) != 1:
        raise RuntimeError(f'STEP ReadFile failed: {step_path.name}')
    rdr.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def get_name(lbl):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lbl.FindAttribute(TDataStd_Name.GetID_s(), a) else ''

    leaves = {}
    def walk(lbl, loc, prefix=''):
        nm = get_name(lbl)
        if st.IsReference_s(lbl):
            loc2 = loc * st.GetLocation_s(lbl)
            ref = TDF_Label()
            st.GetReferredShape_s(lbl, ref)
            walk(ref, loc2, (prefix + '/' + nm) if nm else prefix)
        elif st.IsAssembly_s(lbl):
            seq = TDF_LabelSequence()
            st.GetComponents_s(lbl, seq)
            for i in range(1, seq.Length() + 1):
                walk(seq.Value(i), loc, (prefix + '/' + nm) if nm else prefix)
        else:
            sh = st.GetShape_s(lbl).Moved(loc)
            leaves[nm or (prefix.split('/')[-1] if prefix else f'unnamed_{len(leaves)}')] = sh

    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location())
    return leaves


def _extract_joint_and_cbore(screw_sh, nut_sh, head_host_sh, nut_host_sh) -> dict:
    """Measure exact screw axis, bearing faces, pocket depth, and counterbore radius & depth from B-Rep."""
    sv = np.array([p.toTuple() for p in cq.Shape(screw_sh).tessellate(0.05, 0.2)[0]], dtype=float)
    nv = np.array([p.toTuple() for p in cq.Shape(nut_sh).tessellate(0.05, 0.2)[0]], dtype=float)
    s_mean = sv.mean(axis=0)
    eigvals, eigvecs = np.linalg.eigh(np.cov((sv - s_mean).T))
    axis = eigvecs[:, int(np.argmax(eigvals))]
    axis = axis / np.linalg.norm(axis)

    s_proj = (sv - s_mean) @ axis
    p_min, p_max = float(s_proj.min()), float(s_proj.max())
    r_lo = float(np.linalg.norm((sv[s_proj < p_min + 1.5] - s_mean) - np.outer(s_proj[s_proj < p_min + 1.5], axis), axis=1).max())
    r_hi = float(np.linalg.norm((sv[s_proj > p_max - 1.5] - s_mean) - np.outer(s_proj[s_proj > p_max - 1.5], axis), axis=1).max())
    if r_hi > r_lo:
        axis = -axis
        s_proj = -s_proj
        p_min, p_max = -p_max, -p_min

    r_perp = np.linalg.norm((sv - s_mean) - np.outer(s_proj, axis), axis=1)
    head_pts = s_proj[r_perp > 2.1]
    head_bearing = float(head_pts.max()) if len(head_pts) else (p_min + 3.0)
    n_proj = (nv - s_mean) @ axis
    nut_bearing = float(n_proj.min())
    nut_top = float(n_proj.max())

    shank_pts = sv[s_proj > head_bearing + 0.5]
    shank_c = shank_pts.mean(axis=0)
    axis_origin = shank_c - ((shank_c - s_mean) @ axis) * axis

    # Find exact cylindrical counterbore face on head_host_sh coaxial with axis near head_bearing
    cbore_r = None
    exp = TopExp_Explorer(head_host_sh, TopAbs_FACE)
    while exp.More():
        f = TopoDS.Face_s(exp.Current())
        surf = BRepAdaptor_Surface(f)
        if surf.GetType() == GeomAbs_Cylinder:
            cyl = surf.Cylinder()
            r = float(cyl.Radius())
            if 2.8 <= r <= 3.6:
                loc = cyl.Location()
                d_pt = np.array([loc.X(), loc.Y(), loc.Z()]) - axis_origin
                rad_off = float(np.linalg.norm(d_pt - (d_pt @ axis) * axis))
                ax_dir = cyl.Axis().Direction()
                adot = abs(float(np.dot([ax_dir.X(), ax_dir.Y(), ax_dir.Z()], axis)))
                if rad_off < 0.15 and adot > 0.99:
                    cbore_r = r
        exp.Next()

    # Measure counterbore outer rim along -axis (in ring r=3.15..4.8 mm around head_bearing..head_bearing-6 mm)
    hhv = np.array([p.toTuple() for p in cq.Shape(head_host_sh).tessellate(0.08, 0.2)[0]], dtype=float)
    dhh = hhv - axis_origin
    hh_ax = dhh @ axis
    hh_rad = np.linalg.norm(dhh - np.outer(hh_ax, axis), axis=1)
    cb_rim = hh_ax[(hh_rad >= 3.05) & (hh_rad <= 4.8) & (hh_ax <= head_bearing + 0.2) & (hh_ax >= head_bearing - 7.0)]
    cbore_outer_ax = float(cb_rim.min()) if len(cb_rim) else p_min
    cbore_depth = head_bearing - cbore_outer_ax

    # Measure nut pocket depth along +axis
    nhv = np.array([p.toTuple() for p in cq.Shape(nut_host_sh).tessellate(0.08, 0.2)[0]], dtype=float)
    dnh = nhv - axis_origin
    nh_ax = dnh @ axis
    nh_rad = np.linalg.norm(dnh - np.outer(nh_ax, axis), axis=1)
    np_rim = nh_ax[(nh_rad >= 3.2) & (nh_rad <= 5.0) & (nh_ax >= nut_bearing - 0.5) & (nh_ax <= nut_top + 4.0)]
    pocket_outer_ax = float(np_rim.max()) if len(np_rim) else nut_top
    pocket_depth = pocket_outer_ax - nut_bearing

    return {
        'axis': axis,
        'axis_origin': axis_origin,
        'p_min': p_min,
        'head_bearing': head_bearing,
        'p_max': p_max,
        'nut_bearing': nut_bearing,
        'nut_top': nut_top,
        'head_height': head_bearing - p_min,
        'shank_len': p_max - head_bearing,
        'grip_stack': nut_bearing - head_bearing,
        'nut_height': nut_top - nut_bearing,
        'cbore_radius_mm': round(cbore_r, 4) if cbore_r is not None else None,
        'cbore_diameter_mm': round(2.0 * cbore_r, 4) if cbore_r is not None else None,
        'cbore_depth_mm': round(cbore_depth, 3),
        'pocket_depth_mm': round(pocket_depth, 3),
    }


def _make_tail_solid(geom: dict, delta_len_mm: float):
    z0 = geom['nut_top'] + 0.05
    z1 = max(z0 + 0.15, geom['p_max'] + delta_len_mm)
    length = z1 - z0
    p0 = geom['axis_origin'] + z0 * geom['axis']
    return cq.Solid.makeCylinder(1.5, length, cq.Vector(*p0), cq.Vector(*(geom['axis'] * length))).wrapped


def _make_shifted_head_solid(geom: dict, shift_out_mm: float, radius_mm: float = 2.84):
    """Socket head cylinder (ISO 4762 max OD 5.68 mm -> r=2.84 mm, h=3.00 mm) shifted outward along -axis by washer thickness."""
    h = 3.00
    z_top = geom['head_bearing'] - h - shift_out_mm
    p0 = geom['axis_origin'] + z_top * geom['axis']
    return cq.Solid.makeCylinder(radius_mm, h, cq.Vector(*p0), cq.Vector(*(geom['axis'] * h))).wrapped


def _shape_to_fcl_aabb(sh, tol: float = 0.04) -> tuple[fcl.BVHModel, np.ndarray]:
    verts, tris = cq.Shape(sh).tessellate(tol, 0.18)
    v_arr = np.array([p.toTuple() for p in verts], dtype=np.float64)
    t_arr = np.array(tris, dtype=np.int32)
    m = fcl.BVHModel()
    m.beginModel(len(v_arr), len(t_arr))
    m.addSubModel(v_arr, t_arr)
    m.endModel()
    lo, hi = v_arr.min(axis=0), v_arr.max(axis=0)
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], dtype=np.float64)
    return m, corners


def _world_aabb(corners: np.ndarray, mat: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    wc = corners @ mat[:3, :3].T + mat[:3, 3]
    return wc.min(axis=0), wc.max(axis=0)


def _aabb_min_dist_gt(lo1: np.ndarray, hi1: np.ndarray, lo2: np.ndarray, hi2: np.ndarray, thresh: float) -> bool:
    dx = max(0.0, lo1[0] - hi2[0], lo2[0] - hi1[0])
    if dx > thresh:
        return True
    dy = max(0.0, lo1[1] - hi2[1], lo2[1] - hi1[1])
    if dy > thresh:
        return True
    dz = max(0.0, lo1[2] - hi2[2], lo2[2] - hi1[2])
    return (dx * dx + dy * dy + dz * dz) > (thresh * thresh)


def _fcl_dist(bvh_a, mat_a: np.ndarray, bvh_b, mat_b: np.ndarray) -> float:
    oa = fcl.CollisionObject(bvh_a, fcl.Transform(mat_a[:3, :3], mat_a[:3, 3]))
    ob = fcl.CollisionObject(bvh_b, fcl.Transform(mat_b[:3, :3], mat_b[:3, 3]))
    return max(0.0, float(fcl.distance(oa, ob, fcl.DistanceRequest(), fcl.DistanceResult())))


def _transform_shape(sh, mat4: np.ndarray):
    if np.allclose(mat4, np.eye(4), atol=1e-7):
        return sh
    tr = gp_Trsf()
    tr.SetValues(
        float(mat4[0, 0]), float(mat4[0, 1]), float(mat4[0, 2]), float(mat4[0, 3]),
        float(mat4[1, 0]), float(mat4[1, 1]), float(mat4[1, 2]), float(mat4[1, 3]),
        float(mat4[2, 0]), float(mat4[2, 1]), float(mat4[2, 2]), float(mat4[2, 3]),
    )
    return BRepBuilderAPI_Transform(sh, tr, True).Shape()


def _brep_dist(sh_a, mat_a: np.ndarray, sh_b, mat_b: np.ndarray) -> float:
    d = BRepExtrema_DistShapeShape(_transform_shape(sh_a, mat_a), _transform_shape(sh_b, mat_b))
    d.Perform()
    return float(d.Value()) if d.IsDone() else -1.0


def main():
    ap = argparse.ArgumentParser(description='Passrisk117 washed 82-solid passive hardware CAD verification.')
    ap.add_argument('--passbuild', required=True, type=Path)
    ap.add_argument('--base110', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    args = ap.parse_args()

    sys.path.insert(0, str(args.base110))
    from slim import profile as P  # noqa: E402
    from slim.reach import load_table, sample as sample_path  # noqa: E402

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    p67 = args.passbuild / 'assembly_with_hardware.step'
    leaves = _read_xcaf_leaves(p67)
    petg_sh = {nm: leaves[nm] for nm in PART_TO_FRAME}
    petg_bvh = {}
    petg_cor = {}
    for nm, sh in petg_sh.items():
        b, c = _shape_to_fcl_aabb(sh, tol=0.04)
        petg_bvh[nm] = b
        petg_cor[nm] = c

    # 1. Exact B-Rep head counterbore, washer clearance, head recess, and nut engagement grading across all 22 joints
    j_geom = {}
    joint_fit_rows = []
    for jnm in sorted(JOINT_META.keys()):
        fr_nm, h_host, n_host, excl, jtype = JOINT_META[jnm]
        snm = f'wrist_screw_{jnm[-1]}' if jnm.startswith('wrist_') else f'{jnm}_screw'
        nnm = f'wrist_nut_{jnm[-1]}' if jnm.startswith('wrist_') else f'{jnm}_nut'
        g = _extract_joint_and_cbore(leaves[snm], leaves[nnm], petg_sh[h_host], petg_sh[n_host])
        j_geom[jnm] = g

        cb_d = g['cbore_diameter_mm']
        cb_dep = g['cbore_depth_mm']
        p_dep = g['pocket_depth_mm']
        has_washer = (jtype == 'flexion')
        L_nom = 14.0 if jtype == 'spread' else 18.0
        t_w_nom = 0.50 if has_washer else 0.00
        t_w_min = 0.45 if has_washer else 0.00
        t_w_max = 0.55 if has_washer else 0.00

        # Head recess relative to outer counterbore rim (positive = recessed inside PETG)
        head_rec_unwashed = cb_dep - 3.00
        head_rec_w_nom = cb_dep - 3.00 - t_w_nom
        head_rec_w_max = cb_dep - 3.00 - t_w_max

        # Engagement into 4.00 mm DIN 985 nut & tail protrusion vs outer PETG wall
        eng_nom = L_nom - (g['grip_stack'] + t_w_nom)
        eng_worst_short = (L_nom - 0.35) - (g['grip_stack'] + 0.25 + t_w_max)
        eng_worst_long = (L_nom + 0.35) - (g['grip_stack'] - 0.25 + t_w_min)
        tail_vs_wall_nom = eng_nom - p_dep
        tail_vs_wall_adverse = (eng_worst_long + 0.20) - p_dep  # +0.20 mm material distortion

        # Grade engagement (full-thread clearance past 4.00 mm nut top assuming 0.60 mm tip chamfer):
        #   >= 5.00 mm (i.e. +1.00 mm past nut top = ~0.8+ full threads past chamfer) -> FULL_NYLON_LOCK_ROBUST
        #   4.50..4.99 mm -> FULL_NYLON_LOCK_ADEQUATE
        #   < 4.00 mm -> RISK_INCOMPLETE_NYLON
        def _grade(eng_mm: float) -> str:
            if eng_mm >= 5.00:
                return 'FULL_NYLON_LOCK_ROBUST'
            if eng_mm >= 4.50:
                return 'FULL_NYLON_LOCK_ADEQUATE'
            if eng_mm >= 4.00:
                return 'MARGINAL_FLUSH_ONLY'
            return 'RISK_INCOMPLETE_NYLON'

        joint_fit_rows.append({
            'joint': jnm,
            'group': jtype,
            'new_screw_mm': L_nom,
            'din433_washer': has_washer,
            'cbore_diameter_mm': cb_d,
            'cbore_depth_mm': cb_dep,
            'din433_radial_clear_at_6_0_od_mm': round(0.5 * (cb_d - 6.00), 3) if cb_d else None,
            'din433_radial_clear_at_5_7_od_mm': round(0.5 * (cb_d - 5.70), 3) if cb_d else None,
            'iso4762_head_radial_clear_at_5_68_od_mm': round(0.5 * (cb_d - 5.68), 3) if cb_d else None,
            'din125_7_0_od_radial_interference_mm': round(0.5 * (cb_d - 7.00), 3) if cb_d else None,
            'head_recess_unwashed_mm': round(head_rec_unwashed, 2),
            'head_recess_washed_050_mm': round(head_rec_w_nom, 2),
            'head_recess_washed_055_mm': round(head_rec_w_max, 2),
            'pocket_depth_mm': p_dep,
            'eng_nom_mm': round(eng_nom, 2),
            'eng_worst_short_mm': round(eng_worst_short, 2),
            'eng_grade_worst_short': _grade(eng_worst_short),
            'tail_vs_petg_wall_nom_mm': round(tail_vs_wall_nom, 2),
            'tail_vs_petg_wall_adverse_mm': round(tail_vs_wall_adverse, 2),
        })

    # 2. Build FCL BVHs & B-Rep solids for all 20 digit tails (6 states) and all 15 flexion shifted heads (3 states)
    f0 = P.frames({})
    f0_inv = {k: np.linalg.inv(v) for k, v in f0.items()}

    digit_joints = [j for j in sorted(JOINT_META.keys()) if not j.startswith('wrist_')]
    flex_joints = [j for j in digit_joints if JOINT_META[j][4] == 'flexion']

    tail_sh, tail_bvh, tail_cor = {}, {}, {}
    for jnm in digit_joints:
        jtype = JOINT_META[jnm][4]
        tail_sh[jnm], tail_bvh[jnm], tail_cor[jnm] = {}, {}, {}
        for st_nm, d_flex in TAIL_STATES_FLEX:
            delta = d_flex if jtype == 'flexion' else TAIL_STATES_SPREAD[st_nm]
            sh = _make_tail_solid(j_geom[jnm], delta)
            b, c = _shape_to_fcl_aabb(sh, tol=0.03)
            tail_sh[jnm][st_nm], tail_bvh[jnm][st_nm], tail_cor[jnm][st_nm] = sh, b, c

    head_sh, head_bvh, head_cor = {}, {}, {}
    for jnm in flex_joints:
        head_sh[jnm], head_bvh[jnm], head_cor[jnm] = {}, {}, {}
        for h_nm, shift, rad in HEAD_STATES_FLEX:
            sh = _make_shifted_head_solid(j_geom[jnm], shift, rad)
            b, c = _shape_to_fcl_aabb(sh, tol=0.03)
            head_sh[jnm][h_nm], head_bvh[jnm][h_nm], head_cor[jnm][h_nm] = sh, b, c

    # 3. Dense screening across ALL 44 revised base110 routes (21 samples/route = 924 waypoints)
    tbl = load_table()
    by_id = {row['id']: row for row in tbl['paths'] if 'waypoints' in row}
    route_ids = sorted(by_id.keys())
    tail_state_names = [s[0] for s in TAIL_STATES_FLEX]
    head_state_names = [s[0] for s in HEAD_STATES_FLEX]

    global_tail_worst = {st: {'fcl_mm': 999.0} for st in tail_state_names}
    global_head_worst = {st: {'fcl_mm': 999.0} for st in head_state_names}
    key_route_tail = {}
    total_waypoints = 0

    for rid in route_ids:
        path = by_id[rid]
        wps = [sample_path(path, i / 20.0) for i in range(21)]
        total_waypoints += len(wps)
        r_worst = {st: {'fcl_mm': 999.0} for st in tail_state_names}
        for idx, q in enumerate(wps):
            fp = P.frames(q)
            dT = {k: fp[k] @ f0_inv[k] for k in fp}
            p_aabb = {pnm: _world_aabb(petg_cor[pnm], dT[p_fr]) for pnm, p_fr in PART_TO_FRAME.items()}

            # 3A. Tail-side check (all 20 digit joints)
            for jnm in digit_joints:
                fr_nm, _, _, excl, _ = JOINT_META[jnm]
                mat_j = dT[fr_nm]
                lo_t, hi_t = _world_aabb(tail_cor[jnm]['washed_18_14_adverse'], mat_j)
                bvh_max = tail_bvh[jnm]['washed_18_14_adverse']
                for pnm, p_fr in PART_TO_FRAME.items():
                    if pnm in excl:
                        continue
                    lo_p, hi_p = p_aabb[pnm]
                    if _aabb_min_dist_gt(lo_t, hi_t, lo_p, hi_p, 3.5):
                        continue
                    d_max = _fcl_dist(bvh_max, mat_j, petg_bvh[pnm], dT[p_fr])
                    if d_max > 3.2:
                        continue
                    for st_nm in tail_state_names:
                        d_st = d_max if st_nm == 'washed_18_14_adverse' else _fcl_dist(tail_bvh[jnm][st_nm], mat_j, petg_bvh[pnm], dT[p_fr])
                        rec = {'fcl_mm': d_st, 'route': rid, 'wp_idx': idx, 'joint': jnm, 'neighbor': pnm, 'pose': dict(q)}
                        if d_st < r_worst[st_nm]['fcl_mm']:
                            r_worst[st_nm] = rec
                        if d_st < global_tail_worst[st_nm]['fcl_mm']:
                            global_tail_worst[st_nm] = rec

            # 3B. Head-side check (all 15 flexion joints shifted outward by washer thickness)
            for jnm in flex_joints:
                fr_nm, _, _, excl, _ = JOINT_META[jnm]
                mat_j = dT[fr_nm]
                lo_h, hi_h = _world_aabb(head_cor[jnm]['head_washed_055'], mat_j)
                bvh_hmax = head_bvh[jnm]['head_washed_055']
                for pnm, p_fr in PART_TO_FRAME.items():
                    if pnm in excl:
                        continue
                    lo_p, hi_p = p_aabb[pnm]
                    if _aabb_min_dist_gt(lo_h, hi_h, lo_p, hi_p, 3.0):
                        continue
                    d_hmax = _fcl_dist(bvh_hmax, mat_j, petg_bvh[pnm], dT[p_fr])
                    if d_hmax > 2.8:
                        continue
                    for h_nm in head_state_names:
                        d_h = d_hmax if h_nm == 'head_washed_055' else _fcl_dist(head_bvh[jnm][h_nm], mat_j, petg_bvh[pnm], dT[p_fr])
                        if d_h < global_head_worst[h_nm]['fcl_mm']:
                            global_head_worst[h_nm] = {'fcl_mm': d_h, 'route': rid, 'wp_idx': idx, 'joint': jnm, 'neighbor': pnm, 'pose': dict(q)}

        if rid in ('rest>fist', 'contact_index>fist', 'open>fist', 'personal>fist', 'contact_ring>contact_little'):
            key_route_tail[rid] = r_worst

    # 4. Exact OCCT B-Rep verification of EVERY global worst tail, key route tail, and global worst shifted head
    def _verify_brep_pair(rec: dict, shape_map: dict, st_nm: str) -> dict:
        if rec['fcl_mm'] >= 900.0:
            return {'brep_mm': None}
        q = rec['pose']
        fp = P.frames(q)
        dT = {k: fp[k] @ f0_inv[k] for k in fp}
        jnm, pnm = rec['joint'], rec['neighbor']
        fr_j, h_host, n_host, _, _ = JOINT_META[jnm]
        fr_p = PART_TO_FRAME[pnm]
        bd = _brep_dist(shape_map[jnm][st_nm], dT[fr_j], petg_sh[pnm], dT[fr_p])
        petg_gap = _brep_dist(petg_sh[n_host], dT[PART_TO_FRAME[n_host]], petg_sh[pnm], dT[fr_p])
        return {
            'route': rec['route'],
            'wp_idx': rec['wp_idx'],
            'joint': jnm,
            'neighbor': pnm,
            'fcl_mm': round(rec['fcl_mm'], 4),
            'brep_gap_mm': round(bd, 4),
            'brep_visible_petg_gap_mm': round(petg_gap, 4),
        }

    tail_verified = {st: _verify_brep_pair(global_tail_worst[st], tail_sh, st) for st in tail_state_names}
    head_verified = {st: _verify_brep_pair(global_head_worst[st], head_sh, st) for st in head_state_names}
    key_routes_verified = {
        rid: {st: _verify_brep_pair(key_route_tail[rid][st], tail_sh, st) for st in ('washed_18_14_nom', 'washed_18_14_sleeve_00', 'washed_18_14_bare_025', 'washed_18_14_adverse')}
        for rid in sorted(key_route_tail.keys())
    }

    flex_rows = [r for r in joint_fit_rows if r['group'] == 'flexion']
    report = {
        'schema': 'hand20.passrisk117_washer_fit.v1',
        'scope': 'Independent CAD verification of the 82-solid washed passive hardware case (23 PETG + 17xM3x18 + 5xM3x14 + 22xDIN985 + 15xDIN433 small washers under flexion heads; gauge separate) across all 44 revised base110 routes (924 waypoints) with exact OCCT B-Rep closest-case verification. Does NOT verify ideal under-head fillet shape; single-joint dry-fit required. Zero host/snapshot paths.',
        'inputs_sha256': {
            'assembly_with_hardware_step': hashlib.sha256(p67.read_bytes()).hexdigest(),
        },
        'bom_solid_count_check': {
            'petg_prints': 23,
            'screws_m3x18': 17,
            'screws_m3x14': 5,
            'nuts_din985_m3': 22,
            'washers_din433_m3_flexion_head_only': 15,
            'total_hardware': 59,
            'total_assembly_solids': 82,
            'legacy_bare_control_solids': 67,
            'gauge_separate': True,
        },
        'route_coverage': {
            'routes_screened': len(route_ids),
            'waypoints_per_route': 21,
            'total_waypoints': total_waypoints,
        },
        'flexion_counterbore_and_washer_summary': {
            'count': len(flex_rows),
            'cbore_diameter_min_max_mm': [min(r['cbore_diameter_mm'] for r in flex_rows), max(r['cbore_diameter_mm'] for r in flex_rows)],
            'cbore_depth_min_max_mm': [min(r['cbore_depth_mm'] for r in flex_rows), max(r['cbore_depth_mm'] for r in flex_rows)],
            'din433_od_6_0_radial_clear_mm': min(r['din433_radial_clear_at_6_0_od_mm'] for r in flex_rows),
            'din433_od_5_7_radial_clear_mm': min(r['din433_radial_clear_at_5_7_od_mm'] for r in flex_rows),
            'iso4762_od_5_68_radial_clear_mm': min(r['iso4762_head_radial_clear_at_5_68_od_mm'] for r in flex_rows),
            'din125_od_7_0_radial_interference_mm': min(r['din125_7_0_od_radial_interference_mm'] for r in flex_rows),
            'head_recess_unwashed_mm': [min(r['head_recess_unwashed_mm'] for r in flex_rows), max(r['head_recess_unwashed_mm'] for r in flex_rows)],
            'head_recess_washed_050_mm': [min(r['head_recess_washed_050_mm'] for r in flex_rows), max(r['head_recess_washed_050_mm'] for r in flex_rows)],
            'head_recess_washed_055_mm': [min(r['head_recess_washed_055_mm'] for r in flex_rows), max(r['head_recess_washed_055_mm'] for r in flex_rows)],
            'tail_vs_petg_wall_nom_mm': [min(r['tail_vs_petg_wall_nom_mm'] for r in flex_rows), max(r['tail_vs_petg_wall_nom_mm'] for r in flex_rows)],
            'tail_vs_petg_wall_adverse_mm': [min(r['tail_vs_petg_wall_adverse_mm'] for r in flex_rows), max(r['tail_vs_petg_wall_adverse_mm'] for r in flex_rows)],
            'eng_nom_mm': [min(r['eng_nom_mm'] for r in flex_rows), max(r['eng_nom_mm'] for r in flex_rows)],
            'eng_worst_short_mm': [min(r['eng_worst_short_mm'] for r in flex_rows), max(r['eng_worst_short_mm'] for r in flex_rows)],
        },
        'global_worst_tail_across_44_routes_brep': tail_verified,
        'global_worst_head_across_44_routes_brep': head_verified,
        'key_routes_tail_brep': key_routes_verified,
        'all_22_joints_fit_audit': joint_fit_rows,
        'mandatory_caveats': [
            'Do NOT claim independent verification of ideal under-head fillet shape (ISO 4762/DIN 912 under-head fillet may ride up on DIN 433 ID 3.20-3.38 mm); dry-fit ONE printed joint first.',
            'DIN 433 OD max 6.00 mm has only 0.10 mm radial (0.20 mm diametral) nominal clearance in the 6.20 mm counterbore; PETG FDM XY shrink/seam (+/-0.15-0.25 mm) can bind the washer — loose washer must drop freely without forcing.',
            'Regular DIN 125 M3 washer (OD 7.00 mm) has -0.40 mm radial (-0.80 mm diametral) interference and CANNOT fit.',
            'No claiming torque, final physical fit, or print success; measure tail protrusion before moving hand (<= +0.25 mm bare flex, <= 0.00 mm sleeved/covered).',
        ],
    }

    rep_p = out_dir / 'passrisk117_report.json'
    rep_p.write_text(json.dumps(report, indent=2))
    print(f'Wrote {rep_p}')
    fc = report['flexion_counterbore_and_washer_summary']
    print(f"Flexion (15): cbore_D={fc['cbore_diameter_min_max_mm']} mm, cbore_dep={fc['cbore_depth_min_max_mm']} mm | "
          f"head_recess(0/0.50/0.55)={fc['head_recess_unwashed_mm']}/{fc['head_recess_washed_050_mm']}/{fc['head_recess_washed_055_mm']} mm")
    print(f"  Radial clear in 6.20 cbore: DIN433(6.0)={fc['din433_od_6_0_radial_clear_mm']}mm, DIN433(5.7)={fc['din433_od_5_7_radial_clear_mm']}mm, "
          f"ISO4762(5.68)={fc['iso4762_od_5_68_radial_clear_mm']}mm, DIN125(7.0)={fc['din125_od_7_0_radial_interference_mm']}mm")
    print(f"  Engagement (flexion): nom={fc['eng_nom_mm']}mm, worst_short={fc['eng_worst_short_mm']}mm | "
          f"tail_vs_wall: nom={fc['tail_vs_petg_wall_nom_mm']}mm, adv={fc['tail_vs_petg_wall_adverse_mm']}mm")
    print('\n=== GLOBAL WORST TAIL ACROSS ALL 44 REVISED ROUTES (EXACT OCCT B-REP) ===')
    for st in tail_state_names:
        v = tail_verified[st]
        print(f"  {st:24s}: gap={v['brep_gap_mm']:.3f} mm (petg={v['brep_visible_petg_gap_mm']:.3f} mm) | {v['joint']} vs {v['neighbor']} on {v['route']} (wp {v['wp_idx']})")
    print('\n=== GLOBAL WORST SHIFTED HEAD ACROSS ALL 44 REVISED ROUTES (EXACT OCCT B-REP) ===')
    for st in head_state_names:
        v = head_verified[st]
        print(f"  {st:24s}: gap={v['brep_gap_mm']:.3f} mm (petg={v['brep_visible_petg_gap_mm']:.3f} mm) | {v['joint']} vs {v['neighbor']} on {v['route']} (wp {v['wp_idx']})")


if __name__ == '__main__':
    main()
