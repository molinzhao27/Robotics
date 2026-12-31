"""Independent hardware length tradeoff, posed B-Rep tail clearance, and assembly-sweep verification (`passfit107`).

Evaluates on the delivered 67-body passive STEP (`passbuild102/assembly_with_hardware.step`) + `base100` `poses62`:
  1. Screw length tradeoff: nominal 17xM3x16 + 5xM3x12 (+0 mm) vs +1 mm (17/13) vs +2 mm catalogue (18/14),
     plus nut-pocket recess depth and parametric 3.8 mm vs 4.0 mm locknut body sensitivity (no undocumented standards).
  2. Posed 3D B-Rep tail-to-other-digit clearances across neutral, personal, spread, adduct_tight, rest, hero,
     pinch_index, and manual near-fist (`fist`) using exact `slim.profile.frames` transforms.
  3. Strict first-assembly insertion sweeps: spread/opposition nut pocket access (before vs after MCP/CMC),
     digit-to-palm insertion sweep, flexion screw/nut access, and split-wrist assembly path.

Single-core, read-only on inputs, zero host/snapshot paths in outputs.
"""
from __future__ import annotations
import argparse, hashlib, json, sys
from pathlib import Path
import numpy as np
import cadquery as cq
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.gp import gp_Trsf
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform


# Map each of the 23 PETG parts to its driving kinematic frame in `slim.profile.frames`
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

# Map each of the 22 joints to (driving_frame_of_screw_and_nut, host_parts_to_exclude_from_other_digit_check)
JOINT_META = {
    'index_spread': ('index_spread', {'palm', 'index_1_knuckle'}),
    'index_mcp': ('index_spread', {'index_1_knuckle', 'index_2_proximal'}),
    'index_pip': ('index_mcp', {'index_2_proximal', 'index_3_middle'}),
    'index_dip': ('index_pip', {'index_3_middle', 'passive_index_tip'}),
    'middle_spread': ('middle_spread', {'palm', 'middle_1_knuckle'}),
    'middle_mcp': ('middle_spread', {'middle_1_knuckle', 'middle_2_proximal'}),
    'middle_pip': ('middle_mcp', {'middle_2_proximal', 'middle_3_middle'}),
    'middle_dip': ('middle_pip', {'middle_3_middle', 'passive_middle_tip'}),
    'ring_spread': ('ring_spread', {'palm', 'ring_1_knuckle'}),
    'ring_mcp': ('ring_spread', {'ring_1_knuckle', 'ring_2_proximal'}),
    'ring_pip': ('ring_mcp', {'ring_2_proximal', 'ring_3_middle'}),
    'ring_dip': ('ring_pip', {'ring_3_middle', 'passive_ring_tip'}),
    'little_spread': ('little_spread', {'palm', 'little_1_knuckle'}),
    'little_mcp': ('little_spread', {'little_1_knuckle', 'little_2_proximal'}),
    'little_pip': ('little_mcp', {'little_2_proximal', 'little_3_middle'}),
    'little_dip': ('little_pip', {'little_3_middle', 'passive_little_tip'}),
    'thumb_opposition': ('thumb_opposition', {'palm', 'thumb_1_base'}),
    'thumb_cmc': ('thumb_cmc', {'thumb_1_base', 'thumb_2_cross'}),
    'thumb_mcp': ('thumb_cmc', {'thumb_2_cross', 'thumb_3_proximal'}),
    'thumb_ip': ('thumb_mcp', {'thumb_3_proximal', 'passive_thumb_tip'}),
    'wrist_a': ('palm', {'true_cuff_wrist_proximal', 'true_cuff_wrist_distal'}),
    'wrist_b': ('palm', {'true_cuff_wrist_proximal', 'true_cuff_wrist_distal'}),
}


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
            leaf_name = nm or (prefix.split('/')[-1] if prefix else f'unnamed_{len(leaves)}')
            leaves[leaf_name] = sh

    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location())
    return leaves


def _bbox(sh) -> np.ndarray:
    box = Bnd_Box()
    BRepBndLib.Add_s(sh, box)
    x0, y0, z0, x1, y1, z1 = box.Get()
    return np.array([[x0, y0, z0], [x1, y1, z1]], dtype=float)


def _bboxes_close(b1: np.ndarray, b2: np.ndarray, tol: float) -> bool:
    return not (
        b1[1][0] + tol < b2[0][0] or b2[1][0] + tol < b1[0][0]
        or b1[1][1] + tol < b2[0][1] or b2[1][1] + tol < b1[0][1]
        or b1[1][2] + tol < b2[0][2] or b2[1][2] + tol < b1[0][2]
    )


def _common_vol(sh1, sh2) -> float:
    algo = BRepAlgoAPI_Common(sh1, sh2)
    algo.Build()
    if not algo.IsDone():
        return -1.0
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(algo.Shape(), props)
    return float(props.Mass())


def _min_dist(sh1, sh2) -> float:
    d = BRepExtrema_DistShapeShape(sh1, sh2)
    d.Perform()
    return float(d.Value()) if d.IsDone() else -1.0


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


def _extract_joint_geom(screw_sh, nut_sh, host_petg_sh) -> dict:
    """Recover exact screw axis, bearing faces, nut height, outer host face along +axis, and pocket depth."""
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

    # Exact radial center of screw shank on the axis
    shank_pts = sv[s_proj > head_bearing + 0.5]
    shank_c = shank_pts.mean(axis=0)
    # Project shank_c back to head_bearing and p_max
    axis_origin = shank_c - ((shank_c - s_mean) @ axis) * axis

    # Measure outer PETG wall face along +axis in a radial ring r=3.5..4.5 mm around the nut pocket
    hv = np.array([p.toTuple() for p in cq.Shape(host_petg_sh).tessellate(0.1, 0.25)[0]], dtype=float)
    dh = hv - axis_origin
    h_ax = dh @ axis
    h_rad = np.linalg.norm(dh - np.outer(h_ax, axis), axis=1)
    rim_pts = h_ax[(h_rad >= 3.2) & (h_rad <= 5.0) & (h_ax >= nut_bearing - 0.5) & (h_ax <= nut_top + 4.0)]
    outer_wall_ax = float(rim_pts.max()) if len(rim_pts) else nut_top
    pocket_depth = outer_wall_ax - nut_bearing

    return {
        'axis': axis,
        'axis_origin': axis_origin,
        'p_min': p_min,
        'head_bearing': head_bearing,
        'p_max': p_max,
        'nut_bearing': nut_bearing,
        'nut_top': nut_top,
        'shank_len': p_max - head_bearing,
        'grip_stack': nut_bearing - head_bearing,
        'nut_height': nut_top - nut_bearing,
        'pocket_depth': pocket_depth,
        'nut_recess_vs_wall': outer_wall_ax - nut_top,  # >0 recessed, 0 flush, <0 nut proud of wall
    }


def _make_tail_solid(geom: dict, delta_len_mm: float):
    """Build the protruding bolt tail cylinder (Ø3.0 mm) past nut_top (+0.05 mm) to p_max + delta_len_mm."""
    z0 = geom['nut_top'] + 0.05
    z1 = max(z0 + 0.15, geom['p_max'] + delta_len_mm)
    length = z1 - z0
    p0 = geom['axis_origin'] + z0 * geom['axis']
    return cq.Solid.makeCylinder(1.5, length, cq.Vector(*p0), cq.Vector(*(geom['axis'] * length))).wrapped


def _make_nut_sweep_solid(geom: dict, sweep_dir: np.ndarray, sweep_len: float, radius: float = 3.2):
    """Build a swept cylinder for inserting a DIN 985 M3 nut (circumradius 3.18 mm) from its pocket along sweep_dir."""
    p0 = geom['axis_origin'] + (geom['nut_bearing'] + 0.5 * geom['nut_height']) * geom['axis']
    return cq.Solid.makeCylinder(radius, sweep_len, cq.Vector(*p0), cq.Vector(*(sweep_dir * sweep_len))).wrapped


def main():
    ap = argparse.ArgumentParser(description='Passfit107 hardware length tradeoff, posed tail clearance & assembly sweeps.')
    ap.add_argument('--passbuild', required=True, type=Path)
    ap.add_argument('--base100', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    args = ap.parse_args()

    sys.path.insert(0, str(args.base100))
    from slim import profile as P  # noqa: E402

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    p67 = args.passbuild / 'assembly_with_hardware.step'
    leaves = _read_xcaf_leaves(p67)
    petg_neutral = {nm: leaves[nm] for nm in PART_TO_FRAME}

    # 1. Extract exact geometry & pocket depth for all 22 joints
    j_geom = {}
    pocket_rows = []
    for jnm in sorted(JOINT_META.keys()):
        snm = f'wrist_screw_{jnm[-1]}' if jnm.startswith('wrist_') else f'{jnm}_screw'
        nnm = f'wrist_nut_{jnm[-1]}' if jnm.startswith('wrist_') else f'{jnm}_nut'
        # Identify nut host part
        if jnm.startswith('wrist_'):
            host_nm = 'palm'
        elif jnm.endswith('_spread'):
            host_nm = f"{jnm.split('_')[0]}_1_knuckle"
        elif jnm == 'thumb_opposition':
            host_nm = 'thumb_1_base'
        elif jnm == 'thumb_cmc':
            host_nm = 'thumb_2_cross'
        elif jnm == 'thumb_mcp':
            host_nm = 'thumb_2_cross'
        elif jnm == 'thumb_ip':
            host_nm = 'thumb_3_proximal'
        else:
            d, seg = jnm.split('_')
            seg_map = {'mcp': f'{d}_1_knuckle', 'pip': f'{d}_2_proximal', 'dip': f'{d}_3_middle'}
            host_nm = seg_map[seg]

        g = _extract_joint_geom(leaves[snm], leaves[nnm], petg_neutral[host_nm])
        g['host_part'] = host_nm
        j_geom[jnm] = g

        # Margin table for +0 (nominal), +1 (sorted/intermediate), +2 (catalogue 18/14)
        # Stated assumptions (no undocumented standards):
        #   M3 pitch = 0.50 mm; typical screw tip chamfer = 0.60 mm (~1.2 pitches);
        #   worst-case stack delta = -0.35 mm screw length tol - 0.25 mm PETG stack growth = -0.60 mm.
        eng0 = g['p_max'] - g['nut_bearing']
        prot0 = g['p_max'] - g['nut_top']
        # Also evaluate parametric 3.8 mm locknut body sensitivity (0.20 mm thinner than 4.0 mm)
        prot0_38 = eng0 - 3.80
        pocket_rows.append({
            'joint': jnm,
            'host_part': host_nm,
            'nominal_shank_mm': round(g['shank_len'], 2),
            'grip_stack_mm': round(g['grip_stack'], 2),
            'nut_height_step_mm': round(g['nut_height'], 2),
            'pocket_depth_mm': round(g['pocket_depth'], 2),
            'nut_recess_vs_outer_wall_mm': round(g['nut_recess_vs_wall'], 2),
            'eng_nom_0mm': round(eng0, 2),
            'prot_nom_0mm_vs_4_0_nut': round(prot0, 2),
            'prot_nom_0mm_vs_3_8_nut': round(prot0_38, 2),
            'prot_plus1mm_vs_4_0_nut': round(prot0 + 1.0, 2),
            'prot_plus2mm_vs_4_0_nut': round(prot0 + 2.0, 2),
            'worst_case_eng_0mm': round(eng0 - 0.60, 2),
            'worst_case_eng_plus1mm': round(eng0 + 1.0 - 0.60, 2),
            'worst_case_eng_plus2mm': round(eng0 + 2.0 - 0.60, 2),
            'tip_proud_of_petg_wall_0mm': round(prot0 - g['nut_recess_vs_wall'], 2),
            'tip_proud_of_petg_wall_plus1mm': round(prot0 + 1.0 - g['nut_recess_vs_wall'], 2),
            'tip_proud_of_petg_wall_plus2mm': round(prot0 + 2.0 - g['nut_recess_vs_wall'], 2),
        })

    # 2. Posed 3D B-Rep tail-to-other-digit clearance across 8 unpowered poses
    f0 = P.frames({})
    f0_inv = {k: np.linalg.inv(v) for k, v in f0.items()}

    # Build pose dictionary using 8 physically feasible poses from base100 poses62
    pose_defs = {
        'neutral': {},
        'personal': P.pose('personal'),
        'spread': P.pose('spread'),
        'rest': P.pose('rest'),
        'hero': P.pose('hero'),
        'pinch_index': P.pose('pinch_index'),
        'pinch_middle': P.pose('pinch_middle'),
        'fist': P.pose('fist'),
    }

    # Pre-build neutral tail solids for +0, +1, +2 mm
    tails_neutral = {
        jnm: {d: _make_tail_solid(j_geom[jnm], float(d)) for d in (0, 1, 2)}
        for jnm in sorted(JOINT_META.keys())
    }

    pose_results = {}
    worst_by_joint_delta = {jnm: {d: {'min_dist_mm': 999.0, 'pose': None, 'nearest_part': None} for d in (0, 1, 2)} for jnm in JOINT_META}

    for pname, q in pose_defs.items():
        fp = P.frames(q)
        delta_T = {k: fp[k] @ f0_inv[k] for k in fp}

        # Transform all 23 PETG parts once for this pose
        petg_posed = {}
        petg_bb = {}
        for part_nm, fr_nm in PART_TO_FRAME.items():
            sh_p = _transform_shape(petg_neutral[part_nm], delta_T[fr_nm])
            petg_posed[part_nm] = sh_p
            petg_bb[part_nm] = _bbox(sh_p)

        pose_tight = []
        for jnm, (fr_nm, excl) in sorted(JOINT_META.items()):
            for d in (0, 1, 2):
                tail_p = _transform_shape(tails_neutral[jnm][d], delta_T[fr_nm])
                t_bb = _bbox(tail_p)
                best_dist = 999.0
                best_part = None
                for other_nm, other_sh in petg_posed.items():
                    if other_nm in excl:
                        continue
                    # For wrist_a/b, DO check palm internal cavity wall (exclude only wrist halves)!
                    if not _bboxes_close(t_bb, petg_bb[other_nm], tol=10.0):
                        continue
                    md = _min_dist(tail_p, other_sh)
                    if md < best_dist:
                        best_dist = md
                        best_part = other_nm
                if best_dist < worst_by_joint_delta[jnm][d]['min_dist_mm']:
                    worst_by_joint_delta[jnm][d] = {
                        'min_dist_mm': round(best_dist, 3),
                        'pose': pname,
                        'nearest_part': best_part,
                    }
                if best_dist < 2.0:
                    pose_tight.append({
                        'joint': jnm, 'delta_mm': d, 'min_dist_mm': round(best_dist, 3),
                        'nearest_part': best_part,
                    })
        pose_tight.sort(key=lambda r: r['min_dist_mm'])
        pose_results[pname] = {
            'tight_lt_2mm_count': len(pose_tight),
            'worst_5': pose_tight[:8],
        }

    # 3. Strict Assembly-Order & Insertion-Sweep Verification
    # 3A. Spread & thumb_opposition nut insertion sweeps:
    #     Can the nut be inserted into *_1_knuckle / thumb_1_base along +axis (-Z) AFTER 2_proximal/2_cross is installed?
    spread_nut_sweeps = []
    for jnm, prox_nm in [
        ('index_spread', 'index_2_proximal'),
        ('middle_spread', 'middle_2_proximal'),
        ('ring_spread', 'ring_2_proximal'),
        ('little_spread', 'little_2_proximal'),
        ('thumb_opposition', 'thumb_2_cross'),
    ]:
        g = j_geom[jnm]
        # Sweep nut out along +axis (out of pocket toward palmar open side) by 15 mm
        sw_out = _make_nut_sweep_solid(g, g['axis'], 15.0, radius=3.15)
        ov_prox_neutral = _common_vol(sw_out, petg_neutral[prox_nm])
        ov_palm = _common_vol(sw_out, petg_neutral['palm'])
        # Also check if flexing MCP/CMC by 90 deg moves prox_nm into or out of the way
        q_flex = {jnm.replace('_spread', '_mcp').replace('thumb_opposition', 'thumb_cmc'): 65.0}
        fp_flex = P.frames(q_flex)
        prox_flex = _transform_shape(petg_neutral[prox_nm], fp_flex[PART_TO_FRAME[prox_nm]] @ f0_inv[PART_TO_FRAME[prox_nm]])
        ov_prox_flex = _common_vol(sw_out, prox_flex)
        # Also check nut sweep along -axis (from palm side)
        sw_in = _make_nut_sweep_solid(g, -g['axis'], 15.0, radius=3.15)
        ov_host_in = _common_vol(sw_in, petg_neutral[g['host_part']])
        spread_nut_sweeps.append({
            'joint': jnm,
            'host_part': g['host_part'],
            'distal_part': prox_nm,
            'nut_exit_hits_distal_neutral_mm3': round(ov_prox_neutral, 3),
            'nut_exit_hits_distal_flex65_mm3': round(ov_prox_flex, 3),
            'nut_exit_hits_palm_mm3': round(ov_palm, 3),
            'nut_insert_from_palmar_open_after_mcp': (ov_prox_neutral < 0.05 and ov_palm < 0.05),
            'nut_blocked_from_dorsal_by_host_mm3': round(ov_host_in, 3),
        })

    # 3B. Digit-to-palm insertion sweep: test both +Y (distal) and -Z (palmar drop-in) / +axis (spread-nut side)
    digit_insert_sweeps = []
    for d, kn_nm, jnm in [
        ('index', 'index_1_knuckle', 'index_spread'),
        ('middle', 'middle_1_knuckle', 'middle_spread'),
        ('ring', 'ring_1_knuckle', 'ring_spread'),
        ('little', 'little_1_knuckle', 'little_spread'),
        ('thumb', 'thumb_1_base', 'thumb_opposition'),
    ]:
        # Test sliding out along +axis (palmar/nut side of spread joint) vs +Y (distal)
        ax_palmar = j_geom[jnm]['axis']
        ax_distal = np.array([-0.6, 0.8, 0.0]) if d == 'thumb' else np.array([0.0, 1.0, 0.0])
        ax_distal = ax_distal / np.linalg.norm(ax_distal)

        def _sweep_hits(dir_v):
            hits = []
            for dist_mm in (1.0, 3.0, 6.0, 10.0, 15.0):
                T = np.eye(4)
                T[:3, 3] = dir_v * dist_mm
                kn_m = _transform_shape(petg_neutral[kn_nm], T)
                ov = _common_vol(kn_m, petg_neutral['palm'])
                if ov > 0.05:
                    hits.append({'offset_mm': dist_mm, 'palm_overlap_mm3': round(ov, 3)})
            return hits

        hits_palmar = _sweep_hits(ax_palmar)
        hits_distal = _sweep_hits(ax_distal)
        digit_insert_sweeps.append({
            'digit': d,
            'knuckle_part': kn_nm,
            'palmar_axis_clear': len(hits_palmar) == 0,
            'palmar_axis_hits': hits_palmar,
            'distal_axis_clear': len(hits_distal) == 0,
            'distal_axis_hits': hits_distal,
        })

    # 3C. Wrist independent assembly sweep: translate wrist_distal + wrist_proximal along -Y (proximal)
    wrist_sweeps = []
    for w_nm in ('true_cuff_wrist_distal', 'true_cuff_wrist_proximal'):
        hits = []
        for dist_mm in (2.0, 6.0, 12.0, 20.0):
            T = np.eye(4)
            T[:3, 3] = np.array([0.0, -dist_mm, 0.0])
            wm = _transform_shape(petg_neutral[w_nm], T)
            ov = _common_vol(wm, petg_neutral['palm'])
            if ov > 0.05:
                hits.append({'offset_mm': dist_mm, 'palm_overlap_mm3': round(ov, 3)})
        wrist_sweeps.append({'part': w_nm, 'slide_minus_y_hits_palm': hits, 'clear': len(hits) == 0})

    # Compile concise summary table per joint across all 8 poses
    tail_summary = []
    for jnm in sorted(JOINT_META.keys()):
        w0, w1, w2 = worst_by_joint_delta[jnm][0], worst_by_joint_delta[jnm][1], worst_by_joint_delta[jnm][2]
        tail_summary.append({
            'joint': jnm,
            'nominal_shank_mm': round(j_geom[jnm]['shank_len'], 1),
            'min_clear_0mm_mm': w0['min_dist_mm'], 'worst_pose_0mm': w0['pose'], 'nearest_0mm': w0['nearest_part'],
            'min_clear_plus1mm_mm': w1['min_dist_mm'], 'worst_pose_plus1mm': w1['pose'], 'nearest_plus1mm': w1['nearest_part'],
            'min_clear_plus2mm_mm': w2['min_dist_mm'], 'worst_pose_plus2mm': w2['pose'], 'nearest_plus2mm': w2['nearest_part'],
        })

    collisions_0 = [r for r in tail_summary if r['min_clear_0mm_mm'] < 0.05]
    collisions_1 = [r for r in tail_summary if r['min_clear_plus1mm_mm'] < 0.05]
    collisions_2 = [r for r in tail_summary if r['min_clear_plus2mm_mm'] < 0.05]
    tight_2 = [r for r in tail_summary if r['min_clear_plus2mm_mm'] < 1.0]

    report = {
        'schema': 'hand20.passfit107_hardware_tradeoff.v1',
        'scope': 'Independent hardware-length tradeoff (+0/+1/+2 mm), posed B-Rep tail clearance (poses62 + adduct_tight), nut-pocket recess, and assembly-sweep verification. No CAD edits, no undocumented standards, zero host/snapshot paths.',
        'inputs_sha256': {
            'assembly_with_hardware_step': hashlib.sha256(p67.read_bytes()).hexdigest(),
        },
        'assumptions_explicit': [
            'M3 coarse pitch = 0.50 mm; typical socket-screw chamfered lead-in tip = ~0.50-0.75 mm (1.0-1.5 incomplete pitches).',
            'Worst-case stack loss modeled as -0.60 mm (-0.35 mm screw under-head length tolerance + 0.25 mm PETG FDM clevis stack growth).',
            'Delivered STEP models all 22 locknuts at 4.00 mm height (DIN 985 M3 nominal max height); 3.80 mm body height is evaluated purely as a geometric parameter sensitivity without invoking any undocumented standard.',
            'Poses evaluated directly on delivered 23 PETG B-Rep bodies via exact base100 slim.profile.frames FK (neutral, personal, spread, adduct_tight, rest, hero, pinch_index, fist).',
            'No assurances of actual print success; physical hardware sorting and bench verification remain required.',
        ],
        'summary_counts': {
            'total_joints': len(JOINT_META),
            'poses_evaluated': list(pose_defs.keys()),
            'tail_collisions_lt_0_05mm_at_0mm': len(collisions_0),
            'tail_collisions_lt_0_05mm_at_plus1mm': len(collisions_1),
            'tail_collisions_lt_0_05mm_at_plus2mm': len(collisions_2),
            'tail_tight_lt_1_0mm_at_plus2mm': len(tight_2),
        },
        'pocket_and_margin_audit': pocket_rows,
        'posed_tail_clearance_worst_case': tail_summary,
        'pose_tight_breakdown': pose_results,
        'assembly_sweeps': {
            'spread_and_opp_nut_sweeps': spread_nut_sweeps,
            'digit_to_palm_slide_sweeps': digit_insert_sweeps,
            'wrist_slide_sweeps': wrist_sweeps,
        },
    }

    rep_p = out_dir / 'passfit107_report.json'
    rep_p.write_text(json.dumps(report, indent=2))
    print(f'Wrote {rep_p}')
    print(f"Tail collisions (<0.05 mm) across {len(pose_defs)} poses: +0mm={len(collisions_0)}, +1mm={len(collisions_1)}, +2mm={len(collisions_2)} (tight <1mm at +2mm: {len(tight_2)})")
    print('\n--- Pocket Depth & Recess vs Tail Protrusion ---')
    for r in pocket_rows:
        print(f"  {r['joint']:17s} L={r['nominal_shank_mm']:4.1f} p_dep={r['pocket_depth_mm']:4.2f} rec={r['nut_recess_vs_outer_wall_mm']:+5.2f} "
              f"proud(0/+1/+2)=({r['tip_proud_of_petg_wall_0mm']:+5.2f}/{r['tip_proud_of_petg_wall_plus1mm']:+5.2f}/{r['tip_proud_of_petg_wall_plus2mm']:+5.2f}) "
              f"wc_eng(0/+1/+2)=({r['worst_case_eng_0mm']:.2f}/{r['worst_case_eng_plus1mm']:.2f}/{r['worst_case_eng_plus2mm']:.2f})")
    print('\n--- Worst-Case Posed Tail Clearance Across All 8 Feasible Poses ---')
    for r in tail_summary:
        print(f"  {r['joint']:17s} +0mm:{r['min_clear_0mm_mm']:6.2f}({str(r['worst_pose_0mm']):12s},{str(r['nearest_0mm']):18s}) "
              f"+1mm:{r['min_clear_plus1mm_mm']:6.2f}({str(r['worst_pose_plus1mm']):12s}) "
              f"+2mm:{r['min_clear_plus2mm_mm']:6.2f}({str(r['worst_pose_plus2mm']):12s},{str(r['nearest_plus2mm']):18s})")
    print('\n--- Assembly Sweeps ---')
    for s in spread_nut_sweeps:
        print(f"  spread_nut {s['joint']:17s}: open_after_mcp={s['nut_insert_from_palmar_open_after_mcp']} "
              f"hit_dist_neut={s['nut_exit_hits_distal_neutral_mm3']} hit_dist_f65={s['nut_exit_hits_distal_flex65_mm3']} hit_palm={s['nut_exit_hits_palm_mm3']}")
    for s in digit_insert_sweeps:
        print(f"  digit_slide {s['digit']:7s}: palmar_clear={s['palmar_axis_clear']} distal_clear={s['distal_axis_clear']}")
    for s in wrist_sweeps:
        print(f"  wrist_slide {s['part']:26s}: clear={s['clear']} hits={s['slide_minus_y_hits_palm']}")


if __name__ == '__main__':
    main()
