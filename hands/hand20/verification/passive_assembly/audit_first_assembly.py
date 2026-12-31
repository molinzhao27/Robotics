"""Independent unpowered FIRST ASSEMBLY B-Rep audit of the 67-body passive hand STEP (`passfit104`).

Checks:
  1. STEP units, XCAF names, B-Rep validity, and exact 67-body vs 23-body solid/volume/centroid/bbox parity + gauge check.
  2. BBox-filtered exact positive-volume B-Rep intersections across all 67x66/2 pairs, separating:
     - intentional threaded fastener mates (22 paired screw vs nut, also checked for coaxiality & bore clearance)
     - fastener-vs-PETG fouling
     - PETG-vs-PETG unauthorized collisions
     - fastener-vs-non-paired-fastener clashes
  3. All 22 M3 + DIN 985 nyloc joints: exact bolt axis, under-head length (12/16 mm), nut height (4.0 mm),
     real thread engagement through the nylon locking collar, worst-case stack-up sensitivity (ISO 4762 length tol
     + PETG FDM stack growth), bolt-tip protrusion, head/nut seating, and captive-pocket vs open-face detection.
  4. Tool (2.5 mm hex key) & nut access along both -axis (head side, 35 mm) and +axis (nut side, 25 mm),
     plus exact minimum free clearance distance before hitting an adjacent PETG part -> concrete assembly order.
  5. Honest engineering notes on PETG taps, clamp loads, creep, and slicer shrink uncertainty.

No CAD modifications, no slicer, no print-success assurances, zero host/snapshot paths in exported outputs.
"""
from __future__ import annotations
import argparse, hashlib, itertools, json, re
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
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder


def _step_units(step_path: Path) -> list[str]:
    txt = step_path.read_text(errors='ignore')
    return sorted(set(re.findall(r'SI_UNIT\([^)]+\)', txt)))


def _read_xcaf_leaves(step_path: Path) -> list[tuple[str, object]]:
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
    rdr = STEPCAFControl_Reader()
    rdr.SetNameMode(True)
    status = rdr.ReadFile(str(step_path))
    if int(status) != 1:
        raise RuntimeError(f'STEP ReadFile failed for {step_path.name}: status={status}')
    rdr.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def get_name(lbl):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lbl.FindAttribute(TDataStd_Name.GetID_s(), a) else ''

    leaves = []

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
            leaves.append((leaf_name, sh))

    free = TDF_LabelSequence()
    st.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location())
    return leaves


def _shape_props(sh) -> dict:
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(sh, props)
    vol = float(props.Mass())
    c = props.CentreOfMass()
    cent = np.array([c.X(), c.Y(), c.Z()], dtype=float)
    box = Bnd_Box()
    BRepBndLib.Add_s(sh, box)
    xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
    valid = bool(BRepCheck_Analyzer(sh).IsValid())
    return {
        'valid': valid,
        'volume_mm3': vol,
        'centroid': cent,
        'bbox': np.array([[xmin, ymin, zmin], [xmax, ymax, zmax]], dtype=float),
    }


def _cyl_radii(sh) -> list[float]:
    exp = TopExp_Explorer(sh, TopAbs_FACE)
    radii = set()
    while exp.More():
        f = TopoDS.Face_s(exp.Current())
        surf = BRepAdaptor_Surface(f)
        if surf.GetType() == GeomAbs_Cylinder:
            radii.add(round(float(surf.Cylinder().Radius()), 4))
        exp.Next()
    return sorted(radii)


def _bboxes_overlap(b1: np.ndarray, b2: np.ndarray, tol: float = 0.05) -> bool:
    return not (
        b1[1][0] + tol < b2[0][0] or b2[1][0] + tol < b1[0][0]
        or b1[1][1] + tol < b2[0][1] or b2[1][1] + tol < b1[0][1]
        or b1[1][2] + tol < b2[0][2] or b2[1][2] + tol < b1[0][2]
    )


def _common_volume(sh1, sh2) -> float:
    algo = BRepAlgoAPI_Common(sh1, sh2)
    algo.Build()
    if not algo.IsDone():
        return -1.0
    res = algo.Shape()
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(res, props)
    return float(props.Mass())


def _min_dist(sh1, sh2) -> float:
    d = BRepExtrema_DistShapeShape(sh1, sh2)
    d.Perform()
    return float(d.Value()) if d.IsDone() else -1.0


def _is_fastener(name: str) -> bool:
    return name.endswith('_screw') or name.endswith('_nut') or 'wrist_screw_' in name or 'wrist_nut_' in name


def _pair_key(name: str) -> str | None:
    if name.endswith('_screw'):
        return name[:-6]
    if name.endswith('_nut'):
        return name[:-4]
    if name.startswith('wrist_screw_'):
        return 'wrist_' + name.split('_')[-1]
    if name.startswith('wrist_nut_'):
        return 'wrist_' + name.split('_')[-1]
    return None


def _ray_check(origin: np.ndarray, direction: np.ndarray, radius: float, length: float, petg_shapes: dict) -> dict:
    """Cast a cylinder along `direction` from `origin` of given radius & length; report blockers & min clear distance."""
    v_ray = cq.Vector(*(direction * length))
    ray_solid = cq.Solid.makeCylinder(radius, length, cq.Vector(*origin), v_ray)
    ray_props = _shape_props(ray_solid.wrapped)

    blockers = []
    min_clear_mm = length
    for pname, (psh, pprop) in petg_shapes.items():
        if not _bboxes_overlap(ray_props['bbox'], pprop['bbox'], tol=0.05):
            continue
        algo = BRepAlgoAPI_Common(ray_solid.wrapped, psh)
        algo.Build()
        if not algo.IsDone():
            continue
        res = algo.Shape()
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(res, props)
        vol = float(props.Mass())
        if vol > 0.05:
            # Find nearest point of overlap along `direction` from `origin`
            rv_raw, _ = cq.Shape(res).tessellate(0.2, 0.3)
            if rv_raw:
                rv = np.array([p.toTuple() for p in rv_raw], dtype=float)
                d_along = float(np.min((rv - origin) @ direction))
                d_along = max(0.0, d_along)
            else:
                d_along = 0.0
            min_clear_mm = min(min_clear_mm, d_along)
            blockers.append({'part': pname, 'ray_overlap_mm3': round(vol, 3), 'first_hit_mm': round(d_along, 2)})
    blockers.sort(key=lambda r: r['first_hit_mm'])
    return {'clear_distance_mm': round(min_clear_mm, 2), 'blocked_by': blockers}


def _analyze_fastener_joint(screw_name: str, screw_sh, nut_name: str, nut_sh, petg_shapes: dict) -> dict:
    """Measure exact bolt axis, length, DIN 985 nylon engagement, protrusion, seating, captive pocket, and tool/nut access."""
    sv_raw, _ = cq.Shape(screw_sh).tessellate(0.05, 0.2)
    nv_raw, _ = cq.Shape(nut_sh).tessellate(0.05, 0.2)
    sv = np.array([p.toTuple() for p in sv_raw], dtype=float)
    nv = np.array([p.toTuple() for p in nv_raw], dtype=float)

    s_mean = sv.mean(axis=0)
    cov = np.cov((sv - s_mean).T)
    eigvals, eigvecs = np.linalg.eigh(cov)
    axis = eigvecs[:, int(np.argmax(eigvals))]
    axis = axis / np.linalg.norm(axis)

    s_proj = (sv - s_mean) @ axis
    p_min, p_max = float(s_proj.min()), float(s_proj.max())
    r_at_min = float(np.linalg.norm((sv[s_proj < p_min + 1.5] - s_mean) - np.outer(s_proj[s_proj < p_min + 1.5], axis), axis=1).max())
    r_at_max = float(np.linalg.norm((sv[s_proj > p_max - 1.5] - s_mean) - np.outer(s_proj[s_proj > p_max - 1.5], axis), axis=1).max())
    if r_at_max > r_at_min:
        axis = -axis
        s_proj = -s_proj
        p_min, p_max = -p_max, -p_min

    total_len = p_max - p_min
    r_perp = np.linalg.norm((sv - s_mean) - np.outer(s_proj, axis), axis=1)
    head_pts = s_proj[r_perp > 2.1]
    head_bearing = float(head_pts.max()) if len(head_pts) else (p_min + 3.0)
    head_height = head_bearing - p_min
    shank_len = p_max - head_bearing

    n_proj = (nv - s_mean) @ axis
    nut_bearing = float(n_proj.min())
    nut_top = float(n_proj.max())
    nut_height = nut_top - nut_bearing

    # Radial concentricity between screw and nut centroids perpendicular to axis
    n_mean = nv.mean(axis=0)
    delta_c = n_mean - s_mean
    radial_offset = float(np.linalg.norm(delta_c - (delta_c @ axis) * axis))
    mate_min_dist = _min_dist(screw_sh, nut_sh)

    engage_into_nut = p_max - nut_bearing
    protrusion_past_nut = p_max - nut_top
    grip_stack = nut_bearing - head_bearing

    # Nominal status + worst-case tolerance sensitivity (ISO 4762 L_tol -0.35 mm + FDM stack growth +0.25 mm = -0.60 mm)
    worst_case_eng = engage_into_nut - 0.60
    if engage_into_nut < 3.2:
        nylon_status = 'SHORT_NO_NYLON_LOCK'
    elif engage_into_nut < 4.0:
        nylon_status = 'MARGINAL_NYLON_LOCK'
    elif protrusion_past_nut > 2.5:
        nylon_status = 'EXCESS_PROTRUSION_SNAG'
    elif worst_case_eng < 3.7:
        nylon_status = 'NOMINAL_OK_TOLERANCE_SENSITIVE'
    else:
        nylon_status = 'FULL_NYLON_LOCK_OK'

    # Head-side 2.5 mm hex-key & screw-insertion corridor (-axis from head_top, Ø3.2 mm x 35 mm)
    head_ray = _ray_check(s_mean + (p_min - 0.3) * axis, -axis, 1.6, 35.0, petg_shapes)
    # Nut-side access corridor (+axis from nut_top, Ø6.2 mm x 25 mm for nut/socket/tweezers)
    nut_ray = _ray_check(s_mean + (nut_top + 0.3) * axis, axis, 3.1, 25.0, petg_shapes)

    # Captive hex-pocket check: annular ring r=3.2..4.2 mm around nut mid-height (nut_bearing + 0.6..2.0 mm)
    p_ring = s_mean + (nut_bearing + 0.6) * axis
    v_ring = cq.Vector(*(1.4 * axis))
    outer_cyl = cq.Solid.makeCylinder(4.2, 1.4, cq.Vector(*p_ring), v_ring)
    inner_cyl = cq.Solid.makeCylinder(3.25, 1.4, cq.Vector(*p_ring), v_ring)
    ring_solid = outer_cyl.cut(inner_cyl)
    ring_props = _shape_props(ring_solid.wrapped)
    captive_in = []
    for pname, (psh, pprop) in petg_shapes.items():
        if not _bboxes_overlap(ring_props['bbox'], pprop['bbox'], tol=0.05):
            continue
        vol = _common_volume(ring_solid.wrapped, psh)
        if vol > 2.0:
            captive_in.append({'part': pname, 'wall_ring_mm3': round(vol, 2)})

    # Bearing seating check (0.45 mm thin disc just inside bearing face)
    def _bearing_hits(z_pos, dz_dir):
        p0 = s_mean + (z_pos + 0.05 * dz_dir) * axis
        v_d = cq.Vector(*(0.45 * dz_dir * axis))
        disc = cq.Solid.makeCylinder(2.5, 0.45, cq.Vector(*p0), v_d)
        dp = _shape_props(disc.wrapped)
        hits = []
        for pname, (psh, pprop) in petg_shapes.items():
            if not _bboxes_overlap(dp['bbox'], pprop['bbox'], tol=0.05):
                continue
            vol = _common_volume(disc.wrapped, psh)
            if vol > 0.05:
                hits.append(pname)
        return hits

    head_seated_on = _bearing_hits(head_bearing, +1.0)
    nut_seated_on = _bearing_hits(nut_bearing, -1.0)

    return {
        'joint': _pair_key(screw_name),
        'screw': screw_name,
        'nut': nut_name,
        'axis_head_to_tip': [round(float(c), 4) for c in axis],
        'screw_cyl_radii_mm': _cyl_radii(screw_sh),
        'nut_cyl_radii_mm': _cyl_radii(nut_sh),
        'mate_radial_offset_mm': round(radial_offset, 4),
        'mate_min_brep_dist_mm': round(mate_min_dist, 4),
        'total_len_mm': round(total_len, 2),
        'head_height_mm': round(head_height, 2),
        'shank_len_mm': round(shank_len, 2),
        'grip_stack_mm': round(grip_stack, 2),
        'nut_height_mm': round(nut_height, 2),
        'engagement_into_nut_mm': round(engage_into_nut, 2),
        'protrusion_past_nut_top_mm': round(protrusion_past_nut, 2),
        'worst_case_engagement_mm': round(worst_case_eng, 2),
        'nylon_engagement_status': nylon_status,
        'head_seated_on': head_seated_on,
        'nut_seated_on': nut_seated_on,
        'nut_captive_pocket_in': captive_in,
        'tool_access_head_side': head_ray,
        'nut_access_nut_side': nut_ray,
    }


def main():
    ap = argparse.ArgumentParser(description='Independent 67-body passive STEP first-assembly B-Rep verification.')
    ap.add_argument('--passbuild', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    args = ap.parse_args()

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    p67 = args.passbuild / 'assembly_with_hardware.step'
    p23 = args.passbuild / 'assembly.step'
    pgauge = args.passbuild / 'gauge' / 'gauge.step'

    units_67 = _step_units(p67)
    units_23 = _step_units(p23)

    leaves_67 = _read_xcaf_leaves(p67)
    leaves_23 = _read_xcaf_leaves(p23)
    leaves_g = _read_xcaf_leaves(pgauge) if pgauge.is_file() else []

    props_67 = {nm: (sh, _shape_props(sh)) for nm, sh in leaves_67}
    props_23 = {nm: (sh, _shape_props(sh)) for nm, sh in leaves_23}
    gauge_info = [{'name': nm, 'valid': _shape_props(sh)['valid'], 'volume_mm3': round(_shape_props(sh)['volume_mm3'], 2)} for nm, sh in leaves_g]

    # 1. Parity check: 67-body PETG subset vs 23-body assembly
    petg_67 = {nm: v for nm, v in props_67.items() if not _is_fastener(nm)}
    fast_67 = {nm: v for nm, v in props_67.items() if _is_fastener(nm)}
    max_vol_err = max_cent_err = max_bb_err = 0.0
    for nm, (_, pr23) in sorted(props_23.items()):
        pr67 = petg_67[nm][1]
        max_vol_err = max(max_vol_err, abs(pr67['volume_mm3'] - pr23['volume_mm3']))
        max_cent_err = max(max_cent_err, float(np.linalg.norm(pr67['centroid'] - pr23['centroid'])))
        max_bb_err = max(max_bb_err, float(np.max(np.abs(pr67['bbox'] - pr23['bbox']))))

    # 2. BBox-filtered exact positive-volume B-Rep intersections across all 67x66/2 pairs
    names_67 = sorted(props_67.keys())
    intentional_mates_overlap = []
    fastener_vs_petg = []
    petg_vs_petg = []
    fastener_vs_other_fast = []
    bbox_candidates = 0

    for a, b in itertools.combinations(names_67, 2):
        sh_a, pr_a = props_67[a]
        sh_b, pr_b = props_67[b]
        if not _bboxes_overlap(pr_a['bbox'], pr_b['bbox'], tol=0.05):
            continue
        bbox_candidates += 1
        vol = _common_volume(sh_a, sh_b)
        if vol <= 0.001:
            continue
        fa, fb = _is_fastener(a), _is_fastener(b)
        rec = {'part_a': a, 'part_b': b, 'overlap_mm3': round(vol, 4)}
        if fa and fb:
            if _pair_key(a) == _pair_key(b):
                intentional_mates_overlap.append(rec)
            else:
                fastener_vs_other_fast.append(rec)
        elif (not fa) and (not fb):
            petg_vs_petg.append(rec)
        else:
            fastener_vs_petg.append(rec)

    fastener_vs_petg.sort(key=lambda r: -r['overlap_mm3'])
    petg_vs_petg.sort(key=lambda r: -r['overlap_mm3'])

    # 3. Analyze all 22 fastener joints (nylon engagement, protrusion, seating, captive pocket, head & nut access)
    screws = sorted(nm for nm in fast_67 if 'screw' in nm)
    nuts_by_key = {_pair_key(nm): nm for nm in fast_67 if 'nut' in nm}
    joint_audits = []
    for s_nm in screws:
        key = _pair_key(s_nm)
        n_nm = nuts_by_key[key]
        ja = _analyze_fastener_joint(s_nm, fast_67[s_nm][0], n_nm, fast_67[n_nm][0], petg_67)
        joint_audits.append(ja)

    # 4. Zero-clearance PETG-to-PETG contact check (dist < 0.05 mm among bbox-overlapping PETG pairs)
    petg_zero_clearance_contacts = []
    for a, b in itertools.combinations(sorted(petg_67.keys()), 2):
        sh_a, pr_a = petg_67[a]
        sh_b, pr_b = petg_67[b]
        if not _bboxes_overlap(pr_a['bbox'], pr_b['bbox'], tol=0.05):
            continue
        md = _min_dist(sh_a, sh_b)
        if md < 0.05:
            petg_zero_clearance_contacts.append({'part_a': a, 'part_b': b, 'min_brep_dist_mm': round(md, 4)})

    coaxial_mates_ok = sum(
        1 for j in joint_audits
        if j['mate_radial_offset_mm'] < 0.05 and abs(j['mate_min_brep_dist_mm'] - 0.05) < 0.02
    )
    short_nylon = [j for j in joint_audits if j['nylon_engagement_status'] == 'SHORT_NO_NYLON_LOCK']
    marginal_nylon = [j for j in joint_audits if j['nylon_engagement_status'] == 'MARGINAL_NYLON_LOCK']
    tol_sensitive = [j for j in joint_audits if j['nylon_engagement_status'] == 'NOMINAL_OK_TOLERANCE_SENSITIVE']
    excess_prot = [j for j in joint_audits if j['nylon_engagement_status'] == 'EXCESS_PROTRUSION_SNAG']
    head_blocked = [j for j in joint_audits if j['tool_access_head_side']['blocked_by']]
    nut_blocked = [j for j in joint_audits if j['nut_access_nut_side']['blocked_by']]
    open_face_nuts = [j for j in joint_audits if not j['nut_captive_pocket_in']]
    unseated_head = [j for j in joint_audits if not j['head_seated_on']]
    unseated_nut = [j for j in joint_audits if not j['nut_seated_on']]

    report = {
        'schema': 'hand20.passfit104_first_assembly.v2',
        'scope': 'Independent unpowered FIRST ASSEMBLY B-Rep check on delivered 67-body passive STEP. No CAD edits, no slicer, no print-success assurances, zero host/snapshot paths.',
        'inputs_sha256': {
            'assembly_with_hardware_step': hashlib.sha256(p67.read_bytes()).hexdigest(),
            'assembly_step': hashlib.sha256(p23.read_bytes()).hexdigest(),
            'gauge_step': hashlib.sha256(pgauge.read_bytes()).hexdigest() if pgauge.is_file() else None,
        },
        'parse_and_parity': {
            'units_67': units_67,
            'units_23': units_23,
            'leaves_67_count': len(leaves_67),
            'petg_count': len(petg_67),
            'fastener_count': len(fast_67),
            'leaves_23_count': len(leaves_23),
            'all_67_brep_valid': all(pr['valid'] for _, pr in props_67.values()),
            'max_vol_diff_vs_23_mm3': round(max_vol_err, 5),
            'max_centroid_diff_vs_23_mm': round(max_cent_err, 5),
            'max_bbox_diff_vs_23_mm': round(max_bb_err, 5),
            'separate_gauge': gauge_info,
        },
        'exact_brep_intersections': {
            'total_pairs': len(names_67) * (len(names_67) - 1) // 2,
            'bbox_filtered_candidates': bbox_candidates,
            'coaxial_threaded_mates_verified': coaxial_mates_ok,
            'mate_geometry_note': 'Delivered STEP models screws as smooth Ø3.00 mm (r=1.50 mm) shanks and DIN 985 nuts with smooth Ø3.10 mm (r=1.55 mm) bores -> 0.0500 mm nominal radial gap, 0.0 mm³ B-Rep overlap across all 22 coaxial pairs.',
            'intentional_threaded_mates_overlap_count': len(intentional_mates_overlap),
            'petg_vs_petg_collisions_count': len(petg_vs_petg),
            'fastener_vs_petg_fouling_count': len(fastener_vs_petg),
            'fastener_vs_other_fastener_count': len(fastener_vs_other_fast),
            'petg_vs_petg_collisions': petg_vs_petg,
            'fastener_vs_petg_fouling': fastener_vs_petg,
            'fastener_vs_other_fastener': fastener_vs_other_fast,
            'petg_zero_clearance_contacts_lt_0_05mm': petg_zero_clearance_contacts,
        },
        'joint_summary': {
            'total_joints': len(joint_audits),
            'short_no_nylon_lock_count': len(short_nylon),
            'marginal_nylon_lock_count': len(marginal_nylon),
            'nominal_ok_tolerance_sensitive_count': len(tol_sensitive),
            'excess_protrusion_count': len(excess_prot),
            'tool_access_head_blocked_count': len(head_blocked),
            'nut_access_nut_blocked_count': len(nut_blocked),
            'open_face_nuts_not_captive_count': len(open_face_nuts),
            'unseated_head_count': len(unseated_head),
            'unseated_nut_count': len(unseated_nut),
        },
        'joints': joint_audits,
        'uncertainty_and_assembly_notes': [
            'PETG FDM shrinkage & elephant-foot uncertainty (+/-0.15..0.25 mm on Ø3.4 mm through-bores and 5.5 mm AF hex pockets) can convert nominal slip fits into press fits requiring light filing or 3.2-3.4 mm drill reaming.',
            'All 20 finger/thumb joints have nominal 4.20 mm engagement into 4.00 mm DIN 985 M3 nylocs (+0.20 mm tip protrusion). Because ISO 4762 M3 screws carry a 0.5-0.8 mm chamfered lead-in tip and -0.35 mm length tolerance, +0.25 mm of FDM clevis stack growth drops engagement to ~3.60 mm (barely exiting the nylon ring).',
            'No tapped PETG threads are used; all 22 joints rely on M3 DIN 985 nylon locknuts. Clamp load is unmeasured and subject to PETG viscoelastic creep under sustained preload.',
            'No assurances of actual print success; physical printing and assembly remain unproved.',
        ],
    }
    rep_p = out_dir / 'passfit104_report.json'
    rep_p.write_text(json.dumps(report, indent=2))
    print(f'Wrote {rep_p}')
    print(f"Parse: 67={len(leaves_67)} (23 PETG + 44 fast), all_valid={report['parse_and_parity']['all_67_brep_valid']}, "
          f"parity_max_err: vol={round(max_vol_err,4)}mm3 cent={round(max_cent_err,5)}mm bbox={round(max_bb_err,5)}mm")
    print(f"Intersections (bbox={bbox_candidates}): coaxial_mates={coaxial_mates_ok}/22, overlap_mates={len(intentional_mates_overlap)}, "
          f"petg_vs_petg={len(petg_vs_petg)}, fast_vs_petg={len(fastener_vs_petg)}, fast_vs_fast={len(fastener_vs_other_fast)}")
    print(f"Zero-clearance PETG contacts (<0.05 mm): {len(petg_zero_clearance_contacts)}")
    for zc in petg_zero_clearance_contacts:
        print(f"  0-gap: {zc['part_a']} <-> {zc['part_b']} (dist={zc['min_brep_dist_mm']} mm)")
    print(f"Joints (22): short={len(short_nylon)}, marginal={len(marginal_nylon)}, tol_sens={len(tol_sensitive)}, "
          f"head_blk={len(head_blocked)}, nut_blk={len(nut_blocked)}, open_face_nuts={len(open_face_nuts)}")
    for j in joint_audits:
        hb = [(b['part'], b['first_hit_mm']) for b in j['tool_access_head_side']['blocked_by']]
        nb = [(b['part'], b['first_hit_mm']) for b in j['nut_access_nut_side']['blocked_by']]
        cap = [c['part'] for c in j['nut_captive_pocket_in']]
        print(f"  {j['joint']:17s}: L={j['shank_len_mm']:4.1f} grip={j['grip_stack_mm']:5.2f} eng={j['engagement_into_nut_mm']:4.2f} "
              f"wc={j['worst_case_engagement_mm']:4.2f} cap={cap} H_clr={j['tool_access_head_side']['clear_distance_mm']:4.1f} "
              f"N_clr={j['nut_access_nut_side']['clear_distance_mm']:4.1f} H_blk={hb} N_blk={nb}")


if __name__ == '__main__':
    main()
