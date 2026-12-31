"""Continuous-path & adverse-tolerance MCP/flexion tail-clearance risk audit (`passrisk110`).

Evaluates on the delivered 67-body passive STEP (`passbuild102/assembly_with_hardware.step`) + `base110`
(3762478c, 44 revised routes incl. `rest>fist` & `contact_index>fist`, `poses62`):
  1. Dense FCL screening across ALL 44 revised `base110` routes (21 samples/route = 924 waypoints) + exact
     OCCT B-Rep verification of the global worst pairs/gaps at 4 bolt-tail states:
       - `16_12_nom`     (+0.00 mm over 16/12; -1.80 mm recessed on flexion)
       - `18_14_nom`     (+2.00 mm = M3x18/14 nominal; +0.20 mm proud on flexion)
       - `18_14_plus035` (+2.35 mm = M3x18/14 + +0.35 mm long screw; +0.55 mm proud on flexion)
       - `18_14_adverse` (+2.80 mm = M3x18/14 + +0.35 screw + 0.25 thin ear + 0.20 distortion; +1.00 mm proud)
  2. Continuous relative-spread sweeps for `index<->middle`, `middle<->ring`, and `ring<->little` at
     natural limited flexion (0, 20, 45, 70 deg MCP), tracking BOTH visible PETG-to-PETG hand clearance
     and exact bolt-tail clearance -> exact onset where steel tail hits neighbor before PETG links touch.
  3. Conservative caliper-verifiable GO/NO-GO assembled protrusion criteria (bare unpowered vs knit sleeve).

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

# All 20 digit joints (wrist_a/b are static inside palm with 2.50 mm axial clearance at M3x18, 2.15 mm at +0.35)
DIGIT_JOINT_META = {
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
}

STATES = [
    ('16_12_nom', 0.00),       # M3x16 / M3x12 nominal (-1.80 mm recessed on flexion)
    ('18_14_nom', 2.00),       # M3x18 / M3x14 nominal (+0.20 mm proud on flexion)
    ('18_14_plus035', 2.35),   # M3x18 / M3x14 + 0.35 mm long screw (+0.55 mm proud)
    ('18_14_adverse', 2.80),   # +0.35 screw + 0.25 thin ear + 0.20 distortion (+1.00 mm proud)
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


def _extract_joint_geom(screw_sh, nut_sh) -> dict:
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
    nut_top = float(n_proj.max())

    shank_pts = sv[s_proj > head_bearing + 0.5]
    shank_c = shank_pts.mean(axis=0)
    axis_origin = shank_c - ((shank_c - s_mean) @ axis) * axis
    return {'axis': axis, 'axis_origin': axis_origin, 'p_max': p_max, 'nut_top': nut_top}


def _make_tail_solid(geom: dict, delta_len_mm: float):
    z0 = geom['nut_top'] + 0.05
    z1 = max(z0 + 0.15, geom['p_max'] + delta_len_mm)
    length = z1 - z0
    p0 = geom['axis_origin'] + z0 * geom['axis']
    return cq.Solid.makeCylinder(1.5, length, cq.Vector(*p0), cq.Vector(*(geom['axis'] * length))).wrapped


def _shape_to_fcl_bvh(sh, tol: float = 0.03) -> tuple[fcl.BVHModel, np.ndarray, float]:
    verts, tris = cq.Shape(sh).tessellate(tol, 0.15)
    v_arr = np.array([p.toTuple() for p in verts], dtype=np.float64)
    t_arr = np.array(tris, dtype=np.int32)
    m = fcl.BVHModel()
    m.beginModel(len(v_arr), len(t_arr))
    m.addSubModel(v_arr, t_arr)
    m.endModel()
    c = 0.5 * (v_arr.min(axis=0) + v_arr.max(axis=0))
    r = float(np.linalg.norm(v_arr - c, axis=1).max())
    return m, c, r


def _fcl_dist(bvh_a, mat_a: np.ndarray, bvh_b, mat_b: np.ndarray) -> float:
    oa = fcl.CollisionObject(bvh_a, fcl.Transform(mat_a[:3, :3], mat_a[:3, 3]))
    ob = fcl.CollisionObject(bvh_b, fcl.Transform(mat_b[:3, :3], mat_b[:3, 3]))
    req = fcl.DistanceRequest()
    res = fcl.DistanceResult()
    d = float(fcl.distance(oa, ob, req, res))
    return max(0.0, d)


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
    ap = argparse.ArgumentParser(description='Passrisk110 continuous-path & adverse-tolerance MCP tail risk audit.')
    ap.add_argument('--passbuild', required=True, type=Path)
    ap.add_argument('--base110', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    args = ap.parse_args()

    sys.path.insert(0, str(args.base110))
    from slim import profile as P  # noqa: E402
    from slim.reach import get_path, list_paths, load_table, sample as sample_path  # noqa: E402

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    p67 = args.passbuild / 'assembly_with_hardware.step'
    leaves = _read_xcaf_leaves(p67)
    petg_sh = {nm: leaves[nm] for nm in PART_TO_FRAME}
    petg_bvh = {}
    petg_sph = {}
    for nm, sh in petg_sh.items():
        b, c, r = _shape_to_fcl_bvh(sh, tol=0.04)
        petg_bvh[nm] = b
        petg_sph[nm] = (c, r)

    f0 = P.frames({})
    f0_inv = {k: np.linalg.inv(v) for k, v in f0.items()}

    # Build tail B-Rep solids & FCL BVHs for all 20 digit joints x 4 tolerance states
    tail_sh = {}
    tail_bvh = {}
    tail_sph = {}
    for jnm in sorted(DIGIT_JOINT_META.keys()):
        g = _extract_joint_geom(leaves[f'{jnm}_screw'], leaves[f'{jnm}_nut'])
        tail_sh[jnm] = {}
        tail_bvh[jnm] = {}
        tail_sph[jnm] = {}
        for st_nm, delta in STATES:
            sh = _make_tail_solid(g, delta)
            tail_sh[jnm][st_nm] = sh
            b, c, r = _shape_to_fcl_bvh(sh, tol=0.03)
            tail_bvh[jnm][st_nm] = b
            tail_sph[jnm][st_nm] = (c, r)

    # 1. Screen ALL 44 revised base110 routes (21 samples per route = 924 waypoints)
    tbl = load_table()
    by_id = {row['id']: row for row in tbl['paths'] if 'waypoints' in row}
    route_ids = sorted(by_id.keys())
    global_worst = {st_nm: {'fcl_mm': 999.0} for st_nm, _ in STATES}
    key_route_worst = {}  # track rest>fist, contact_index>fist, open>fist, personal>fist, etc.
    per_joint_worst = {jnm: {st_nm: {'fcl_mm': 999.0} for st_nm, _ in STATES} for jnm in DIGIT_JOINT_META}
    total_waypoints = 0

    for rid in route_ids:
        path = by_id[rid]
        wps = [sample_path(path, i / 20.0) for i in range(21)]
        total_waypoints += len(wps)
        r_worst = {st_nm: {'fcl_mm': 999.0} for st_nm, _ in STATES}
        for idx, q in enumerate(wps):
            fp = P.frames(q)
            dT = {k: fp[k] @ f0_inv[k] for k in fp}
            # Precompute world sphere centers for PETG parts
            p_world_c = {pnm: dT[p_fr][:3, :3] @ petg_sph[pnm][0] + dT[p_fr][:3, 3] for pnm, p_fr in PART_TO_FRAME.items()}
            for jnm, (fr_nm, excl) in DIGIT_JOINT_META.items():
                mat_j = dT[fr_nm]
                bvh_max = tail_bvh[jnm]['18_14_adverse']
                tc0, tr = tail_sph[jnm]['18_14_adverse']
                tc_w = mat_j[:3, :3] @ tc0 + mat_j[:3, 3]
                for pnm, p_fr in PART_TO_FRAME.items():
                    if pnm in excl:
                        continue
                    # Fast sphere pre-filter (exact lower bound on distance)
                    if float(np.linalg.norm(tc_w - p_world_c[pnm])) - tr - petg_sph[pnm][1] > 3.8:
                        continue
                    d_max = _fcl_dist(bvh_max, mat_j, petg_bvh[pnm], dT[p_fr])
                    if d_max > 3.5:
                        continue
                    # Evaluate all 4 states for this close pair
                    for st_nm, _ in STATES:
                        d_st = d_max if st_nm == '18_14_adverse' else _fcl_dist(tail_bvh[jnm][st_nm], mat_j, petg_bvh[pnm], dT[p_fr])
                        rec = {'fcl_mm': d_st, 'route': rid, 'wp_idx': idx, 'joint': jnm, 'neighbor': pnm, 'pose': dict(q)}
                        if d_st < r_worst[st_nm]['fcl_mm']:
                            r_worst[st_nm] = rec
                        if d_st < per_joint_worst[jnm][st_nm]['fcl_mm']:
                            per_joint_worst[jnm][st_nm] = rec
                        if d_st < global_worst[st_nm]['fcl_mm']:
                            global_worst[st_nm] = rec
        if rid in ('rest>fist', 'contact_index>fist', 'open>fist', 'personal>fist', 'personal>contact_index', 'personal>contact_middle'):
            key_route_worst[rid] = r_worst

    # Verify EVERY global_worst, key_route_worst, and top-6 tightest per_joint_worst in EXACT OCCT B-Rep!
    def _verify_brep(rec: dict, st_nm: str) -> dict:
        if rec['fcl_mm'] >= 900.0:
            return {'brep_mm': None}
        q = rec['pose']
        fp = P.frames(q)
        dT = {k: fp[k] @ f0_inv[k] for k in fp}
        jnm, pnm = rec['joint'], rec['neighbor']
        fr_j = DIGIT_JOINT_META[jnm][0]
        fr_p = PART_TO_FRAME[pnm]
        bd = _brep_dist(tail_sh[jnm][st_nm], dT[fr_j], petg_sh[pnm], dT[fr_p])
        # Also compute visible PETG-to-PETG gap between the joint's host knuckle/link and `pnm`!
        host_link = [x for x in DIGIT_JOINT_META[jnm][1] if x != 'palm'][0]
        if jnm.endswith('_mcp'):
            host_link = f"{jnm.split('_')[0]}_1_knuckle"
        elif jnm.endswith('_pip'):
            host_link = f"{jnm.split('_')[0]}_2_proximal"
        elif jnm.endswith('_dip'):
            host_link = f"{jnm.split('_')[0]}_3_middle"
        petg_gap = _brep_dist(petg_sh[host_link], dT[PART_TO_FRAME[host_link]], petg_sh[pnm], dT[fr_p])
        return {
            'route': rec['route'],
            'wp_idx': rec['wp_idx'],
            'joint': jnm,
            'host_link': host_link,
            'neighbor': pnm,
            'fcl_mm': round(rec['fcl_mm'], 4),
            'brep_tail_gap_mm': round(bd, 4),
            'brep_visible_petg_gap_mm': round(petg_gap, 4),
        }

    global_verified = {st_nm: _verify_brep(global_worst[st_nm], st_nm) for st_nm, _ in STATES}
    key_routes_verified = {
        rid: {st_nm: _verify_brep(key_route_worst[rid][st_nm], st_nm) for st_nm, _ in STATES}
        for rid in sorted(key_route_worst.keys())
    }
    # Verify worst per finger MCP/PIP/DIP at 18_14_nom, 18_14_plus035, 18_14_adverse
    tight_joints_verified = {}
    for jnm in ['index_mcp', 'little_mcp', 'middle_mcp', 'ring_mcp', 'index_dip', 'little_dip', 'middle_dip', 'ring_dip', 'index_pip', 'little_pip']:
        tight_joints_verified[jnm] = {
            st_nm: _verify_brep(per_joint_worst[jnm][st_nm], st_nm)
            for st_nm in ('16_12_nom', '18_14_nom', '18_14_plus035', '18_14_adverse')
        }

    # 2. Continuous relative-spread sweeps at natural limited flexion (0, 20, 45, 70 deg MCP)
    #    Specifically: index<->middle, middle<->ring, ring<->little (0.5 deg steps)
    spread_sweeps = []
    sweep_pairs = [
        # (pair_name, j_tail, host_link, neighbor_link, spread_a_joint, spread_b_joint, a_sign, b_sign, a_lim_in, b_lim_in)
        ('index_mcp_vs_middle', 'index_mcp', 'index_1_knuckle', 'middle_1_knuckle', 'index_spread', 'middle_spread', +1.0, -1.0, 2.0, -7.0),
        ('middle_mcp_vs_ring', 'middle_mcp', 'middle_1_knuckle', 'ring_1_knuckle', 'middle_spread', 'ring_spread', +1.0, -1.0, 7.0, -7.0),
        ('ring_mcp_vs_middle', 'ring_mcp', 'ring_1_knuckle', 'middle_1_knuckle', 'ring_spread', 'middle_spread', -1.0, +1.0, -7.0, 7.0),
        ('little_mcp_vs_ring', 'little_mcp', 'little_1_knuckle', 'ring_1_knuckle', 'little_spread', 'ring_spread', -1.0, +1.0, -3.0, 8.0),
    ]
    for pname, jnm, h_link, n_link, sp_a, sp_b, s_a, s_b, lim_a, lim_b in sweep_pairs:
        flex_rows = []
        for flex_deg in (0.0, 20.0, 45.0, 70.0):
            # Sweep relative inward squeeze delta_deg from 0.0 to 5.0 deg in 0.25 deg steps (split equally within limits)
            onset = {st_nm: None for st_nm, _ in STATES}
            onset_petg = None
            samples_at_zero = None
            for step_i in range(21):
                rel_deg = step_i * 0.25
                qa = np.clip(s_a * (rel_deg * 0.5), min(0.0, lim_a), max(0.0, lim_a))
                qb = np.clip(s_b * (rel_deg * 0.5), min(0.0, lim_b), max(0.0, lim_b))
                actual_rel = abs(qa) + abs(qb)
                q = {
                    sp_a: float(qa), sp_b: float(qb),
                    f"{sp_a.split('_')[0]}_mcp": flex_deg, f"{sp_a.split('_')[0]}_pip": flex_deg * 1.2, f"{sp_a.split('_')[0]}_dip": flex_deg * 0.7,
                    f"{sp_b.split('_')[0]}_mcp": flex_deg, f"{sp_b.split('_')[0]}_pip": flex_deg * 1.2, f"{sp_b.split('_')[0]}_dip": flex_deg * 0.7,
                }
                fp = P.frames(q)
                dT = {k: fp[k] @ f0_inv[k] for k in fp}
                fr_h, fr_n, fr_j = PART_TO_FRAME[h_link], PART_TO_FRAME[n_link], DIGIT_JOINT_META[jnm][0]
                if step_i == 0:
                    petg_g = _brep_dist(petg_sh[h_link], dT[fr_h], petg_sh[n_link], dT[fr_n])
                    gaps = {st_nm: _brep_dist(tail_sh[jnm][st_nm], dT[fr_j], petg_sh[n_link], dT[fr_n]) for st_nm, _ in STATES}
                    samples_at_zero = {'petg_gap_mm': round(petg_g, 3), **{k: round(v, 3) for k, v in gaps.items()}}
                else:
                    petg_g = _fcl_dist(petg_bvh[h_link], dT[fr_h], petg_bvh[n_link], dT[fr_n])
                    gaps = {st_nm: _fcl_dist(tail_bvh[jnm][st_nm], dT[fr_j], petg_bvh[n_link], dT[fr_n]) for st_nm, _ in STATES}
                if onset_petg is None and petg_g <= 0.05:
                    petg_exact = _brep_dist(petg_sh[h_link], dT[fr_h], petg_sh[n_link], dT[fr_n])
                    if petg_exact <= 0.06:
                        onset_petg = round(actual_rel, 2)
                for st_nm, _ in STATES:
                    if onset[st_nm] is None and gaps[st_nm] <= 0.05:
                        tail_exact = _brep_dist(tail_sh[jnm][st_nm], dT[fr_j], petg_sh[n_link], dT[fr_n])
                        if tail_exact <= 0.06:
                            petg_exact = _brep_dist(petg_sh[h_link], dT[fr_h], petg_sh[n_link], dT[fr_n])
                            onset[st_nm] = {
                                'rel_spread_deg': round(actual_rel, 2),
                                'brep_tail_gap_mm': round(tail_exact, 3),
                                'visible_petg_gap_at_tail_hit_mm': round(petg_exact, 3),
                            }
            flex_rows.append({
                'mcp_flex_deg': flex_deg,
                'at_0deg_rel_spread': samples_at_zero,
                'petg_knuckle_contact_rel_deg': onset_petg,
                'tail_contact_onset': onset,
            })
        spread_sweeps.append({'pair': pname, 'joint': jnm, 'host': h_link, 'neighbor': n_link, 'flex_sweeps': flex_rows})

    report = {
        'schema': 'hand20.passrisk110_mcp_tail_risk.v1',
        'scope': 'Dense continuous-path screening across all 44 revised base110 routes (924 waypoints) + continuous relative-spread sweeps at 0/20/45/70 deg flexion, verified in exact OCCT B-Rep under nominal, +0.35 mm screw, and +0.80 mm adverse stacked tolerances. Zero host/snapshot paths.',
        'inputs_sha256': {
            'assembly_with_hardware_step': hashlib.sha256(p67.read_bytes()).hexdigest(),
        },
        'route_coverage': {
            'routes_screened': len(route_ids),
            'waypoints_per_route': 21,
            'total_waypoints': total_waypoints,
            'tolerance_states_mm_over_16_12': {k: v for k, v in STATES},
        },
        'global_worst_across_44_routes_brep': global_verified,
        'key_routes_worst_brep': key_routes_verified,
        'tight_joints_worst_across_44_routes_brep': tight_joints_verified,
        'continuous_relative_spread_sweeps_brep': spread_sweeps,
        'caliper_go_no_go_rules': {
            'formula': 'P_proud_mm = L_underhead_meas - G_clevis_stack_meas - D_pocket_meas (nominal D_pocket = 6.00 mm flexion, 6.53-7.30 mm spread/opp)',
            'bare_unpowered_hand_flexion_go_max_proud_mm': 0.25,
            'bare_unpowered_hand_flexion_no_go_proud_mm': 0.50,
            'knit_sleeve_middle_finger_go_max_proud_mm': 0.00,
            'spread_and_wrist_m3x14_m3x18_status': 'UNCONDITIONAL_GO (recessed -0.33..-1.10 mm on all 5 spread/opp; +2.50 mm axial palm cavity clearance on both wrist bolts).',
        },
    }

    rep_p = out_dir / 'passrisk110_report.json'
    rep_p.write_text(json.dumps(report, indent=2))
    print(f'Wrote {rep_p}')
    print(f'Screened {len(route_ids)} revised base110 routes ({total_waypoints} waypoints).')
    print('\n=== GLOBAL WORST ACROSS ALL 44 REVISED ROUTES (EXACT OCCT B-REP) ===')
    for st_nm, _ in STATES:
        v = global_verified[st_nm]
        print(f"  {st_nm:15s}: tail_gap={v['brep_tail_gap_mm']:.3f} mm | petg_gap={v['brep_visible_petg_gap_mm']:.3f} mm | "
              f"{v['joint']} vs {v['neighbor']} on {v['route']} (wp {v['wp_idx']})")
    print('\n=== KEY ROUTES (rest>fist, contact_index>fist, etc.) AT 18_14_nom / +0.35 / adverse ===')
    for rid in sorted(key_routes_verified.keys()):
        v0 = key_routes_verified[rid]['18_14_nom']
        v1 = key_routes_verified[rid]['18_14_plus035']
        v2 = key_routes_verified[rid]['18_14_adverse']
        print(f"  {rid:24s}: nom={v0['brep_tail_gap_mm']:.3f}({v0['joint']} vs {v0['neighbor']}) | "
              f"+0.35={v1['brep_tail_gap_mm']:.3f} | adv={v2['brep_tail_gap_mm']:.3f} (petg={v2['brep_visible_petg_gap_mm']:.3f})")
    print('\n=== CONTINUOUS RELATIVE-SPREAD SWEEPS (MCP FLEX = 0 & 45 DEG) ===')
    for sw in spread_sweeps:
        for fr in sw['flex_sweeps']:
            if fr['mcp_flex_deg'] in (0.0, 45.0):
                print(f"  {sw['pair']:20s} flex={fr['mcp_flex_deg']:2.0f}d | @0d: petg={fr['at_0deg_rel_spread']['petg_gap_mm']:.2f}, "
                      f"nom={fr['at_0deg_rel_spread']['18_14_nom']:.2f}, +0.35={fr['at_0deg_rel_spread']['18_14_plus035']:.2f}, "
                      f"adv={fr['at_0deg_rel_spread']['18_14_adverse']:.2f} | onset_nom={fr['tail_contact_onset']['18_14_nom']} "
                      f"onset_adv={fr['tail_contact_onset']['18_14_adverse']}")


if __name__ == '__main__':
    main()
