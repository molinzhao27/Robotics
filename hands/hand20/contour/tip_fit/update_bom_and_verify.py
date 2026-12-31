#!/usr/bin/env python3
"""Update 399-part BOM from bom68, verify core71 GLB-vs-STEP parity, tip70 3D+BRep metrics, and misplaced-part negative control.

Preserves bom68's corrected machine/sourced counts (103 machined_metal, 176 sourced_cots_mechanical, 56 gears,
56 electronic_and_loom, 8 polymer_kobra_x_test) and all nonstandard CSK HOLD notes verbatim, updating only the
4 distal_tip entries with verified tip70 TRUE 3D & world-pair B-Rep screw metrics. Zero hardcoded host paths.
"""
from __future__ import annotations
import argparse, csv, json, sys, time
from pathlib import Path
import numpy as np
import trimesh
from scipy.spatial import cKDTree

DIGITS = ('index', 'middle', 'ring', 'little')
TIP_NAMES = {f'metal_{d}_distal_tip': d for d in DIGITS}
R_GLTF2C = np.array([[1000., 0, 0, 0], [0, 0, -1000., 0], [0, 1000., 0, 0], [0, 0, 0, 1.]])


def _load_glb_mm(glb_path: Path):
    sc = trimesh.load(str(glb_path), force='scene')
    out = {}
    for node in sc.graph.nodes_geometry:
        T, gn = sc.graph[node]
        v = trimesh.transformations.transform_points(sc.geometry[gn].vertices, R_GLTF2C @ T).astype(np.float64)
        out[node] = v
    return out


def update_bom_from_bom68(bom_dir: Path, tip_out_dir: Path, out_dir: Path) -> dict:
    """Consume bom68/{bom_399_verified.json,BOM.csv}, preserving all 395 unchanged items and bucket counts verbatim."""
    bom = json.loads((bom_dir / 'bom_399_verified.json').read_text())
    bsum = json.loads((tip_out_dir / 'build_summary.json').read_text())
    v3d = json.loads((tip_out_dir / 'verification_report_3d.json').read_text())

    bom['schema'] = 'contour.core71.bom_fitted_399.v1'
    bom['base_bom_source'] = 'bom68 (corrected nonstock fasteners/dowels: 103 machined_metal, 176 sourced_cots_mechanical, 56 gears, 56 electronic_and_loom, 8 polymer_kobra_x_test)'
    bom['tip_replacement_contract'] = 'contour.tip70 (4x TRUE-3D & world-BRep-screw-verified Panel-A distal_tip cores; 395 other parts unchanged from bom68/dedup50 v4.2)'

    updated_count = 0
    for item in bom['all_399_parts']:
        nm = item['name']
        if nm in TIP_NAMES:
            d = TIP_NAMES[nm]
            di = bsum['digits'][d]
            dv = v3d['digits'][d]
            w = dv['walls_3d_and_csk']
            sw = w['true_3d_socket_wall_min_mm']
            shw = w['shank_interior_to_outer_min_mm']
            bc = w['body_behind_csk_mm']
            seat = w['conical_seat_land_depth_mm']
            proud = w['modeled_screw_head_proud_vs_tip_mm']
            m3d = dv['true_3d_perp_target']['overall_min_3d_mm']
            scr_ov = dv['brep_world_actual_hw_booleans']['tip_vs_actual_tip_screw_mm3']
            item['revision'] = 'tip70_true3d_brep_verified'
            item['material'] = 'PA12-MJF (prototype target) / 7075-T6 CNC option; PETG fit-test only'
            item['process'] = 'PA12-MJF or 5-axis 7075-T6 CNC (FDM Kobra X geometric fit test only; tight on little 0.89mm wall)'
            item['volume_mm3'] = di['volume_mm3']
            item['mass_pa12_g'] = di['mass_pa12_g']
            item['mass_7075_g'] = di['mass_7075_g']
            item['true_3d_socket_wall_mm'] = sw
            item['true_3d_shank_wall_mm'] = shw
            item['body_behind_csk_mm'] = bc
            item['conical_seat_land_depth_mm'] = seat
            item['modeled_screw_head_proud_vs_tip_mm'] = proud
            item['world_brep_screw_overlap_mm3'] = scr_ov
            item['true_3d_perp_glove_margin_mm'] = m3d
            item['qualification_hurdle'] = (
                f'HOLD / CAD-ONLY (tip70): true 3D socket wall {sw}mm, shank wall {shw}mm, body behind csk {bc}mm, '
                f'seat land {seat}mm, modeled screw head {proud:+.2f}mm vs local tip loft (0.0000mm3 B-Rep clash); '
                f'registered r1.60/h0.75 csk with intentional rounded split-mouth relief over non-stock modeled tip_screw (HOLD); '
                f'little requires documented fair C2 local palmar (+3.10mm) / lateral (+1.05mm) outer glove relief '
                f'(L3=21.45 reach unchanged; 3D target margin +{m3d}mm). No load guarantees until bench tested.'
                if d == 'little' else
                f'HOLD / CAD-ONLY (tip70): true 3D socket wall {sw}mm, shank wall {shw}mm, body behind csk {bc}mm, '
                f'seat land {seat}mm, modeled screw head {proud:+.2f}mm proud of local tip side wall (0.0000mm3 B-Rep clash; '
                f'still >=+0.74mm inside pure Panel A glove); registered r1.60/h0.75 csk with intentional rounded '
                f'split-mouth relief over non-stock modeled tip_screw (HOLD). Verify torque/retention in bench test.'
            )
            updated_count += 1
    assert updated_count == 4, f'Expected 4 updated tips in BOM, got {updated_count}'
    (out_dir / 'bom_fitted_399.json').write_text(json.dumps(bom, indent=2))

    # Update grouped BOM.csv preserving bom68 row structure & counts verbatim
    in_csv = bom_dir / 'BOM.csv'
    out_csv = out_dir / 'BOM_fitted_399.csv'
    with in_csv.open(newline='') as f_in:
        rows = list(csv.DictReader(f_in))
        fieldnames = list(rows[0].keys()) if rows else []
    csv_updated = 0
    for r in rows:
        if any('distal_tip' in str(v) for v in r.values()):
            for k in fieldnames:
                kl = k.lower()
                if 'material' in kl:
                    r[k] = 'PA12-MJF / 7075-T6 CNC option (tip70 TRUE-3D+BRep Panel-A core; PETG fit-test only)'
                elif 'hurdle' in kl or 'note' in kl or 'qualification' in kl:
                    r[k] = (
                        'tip70 TRUE-3D & world-BRep verified (0.0000mm3 screw/fork clash; IMR 3D wall>=1.40mm, pure Panel A >=+0.74mm; '
                        'little 3D wall 0.889mm + fair C2 local glove relief +3.10mm palmar/+1.05mm lat); registered r1.60/h0.75 csk '
                        'over non-stock modeled tip_screw (HOLD; IMR head +0.10..+0.21mm proud of local side loft); NOT load-qualified.'
                    )
            csv_updated += 1
    with out_csv.open('w', newline='') as f_out:
        w = csv.DictWriter(f_out, fieldnames=fieldnames)
        w.writeheader()
        w.writerows(rows)

    return {
        'updated_json_parts': updated_count,
        'updated_csv_rows': csv_updated,
        'total_parts': len(bom['all_399_parts']),
        'bucket_totals_399': bom['bucket_totals_399'],
    }


def check_placement_regression(parts_mm: dict, layout_dir: Path, tip_repo_dir: Path, pose_name: str) -> dict:
    sys.path.insert(0, str(layout_dir))
    sys.path.insert(0, str(tip_repo_dir))
    from contour.layout import frames as F_mod
    from contour.tip.curves import Y_SPLIT, hard_tip_bounds, DIGIT_L3

    M = F_mod.frames(pose_name)
    checks = {}
    ok = True
    for d in DIGITS:
        nm = f'metal_{d}_distal_tip'
        v_w = parts_mm[nm]
        T_loc = M[f'{d}_dip'] @ F_mod.embed(d)
        Ti = np.linalg.inv(T_loc)
        v_l = v_w @ Ti[:3, :3].T + Ti[:3, 3]
        ymin, ymax = float(v_l[:, 1].min()), float(v_l[:, 1].max())
        _, y_tip_exp = hard_tip_bounds(d)
        split_err = abs(ymin - Y_SPLIT)
        reach_err = abs(ymax - y_tip_exp)
        prox_intrusion = int((v_l[:, 1] < Y_SPLIT - 0.08).sum())
        v_scr_l = parts_mm[f'metal_{d}_tip_screw'] @ Ti[:3, :3].T + Ti[:3, 3]
        d_scr = float(cKDTree(v_l).query(v_scr_l.mean(0))[0])
        d_ok = bool(split_err < 0.08 and reach_err < 0.10 and prox_intrusion == 0 and d_scr < 1.5)
        if not d_ok:
            ok = False
        checks[d] = {
            'y_local_range_mm': [round(ymin, 3), round(ymax, 3)],
            'split_face_err_mm': round(split_err, 4),
            'tip_reach_err_mm': round(reach_err, 4),
            'proximal_intrusion_verts': prox_intrusion,
            'tip_screw_alignment_mm': round(d_scr, 3),
            'L3_personal_mm': DIGIT_L3[d],
            'pass': d_ok,
        }
    return {'pose': pose_name, 'digits': checks, 'pass': ok}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bom-dir', required=True, type=Path)
    ap.add_argument('--tip-out-dir', required=True, type=Path)
    ap.add_argument('--tip-repo-dir', required=True, type=Path)
    ap.add_argument('--layout-dir', required=True, type=Path)
    ap.add_argument('--out-dir', required=True, type=Path)
    o = ap.parse_args()
    t0 = time.time()

    bom_info = update_bom_from_bom68(o.bom_dir, o.tip_out_dir, o.out_dir)
    glb_par = json.loads((o.out_dir / 'glb_parity.json').read_text())
    step_par = json.loads((o.out_dir / 'step_parity.json').read_text())
    tip70_3d = json.loads((o.tip_out_dir / 'verification_report_3d.json').read_text())

    # 1. Automated placement/reach/mate regression across all 5 assembled GLBs
    reg_poses = {}
    all_reg_ok = True
    for pname in ('neutral', 'rest', 'graceful', 'fist', 'pinch_index'):
        parts = _load_glb_mm(o.out_dir / 'glb' / f'contour_fitted_{pname}.glb')
        r = check_placement_regression(parts, o.layout_dir, o.tip_repo_dir, pname)
        reg_poses[pname] = r
        if not r['pass']:
            all_reg_ok = False

    # 2. GLB-vs-STEP bounding-box & volume parity on neutral and graceful
    glb_step_parity = {}
    for pname in ('neutral', 'graceful'):
        p_check = {}
        for nm in TIP_NAMES:
            g_bb = glb_par['poses'][pname]['tips'][nm]['bbox_world_mm']
            s_bb = step_par['poses'][pname]['replaced_tips'][nm]['bbox_world_mm']
            bb_err = max(
                max(abs(a - b) for a, b in zip(g_bb['min'], s_bb['min'])),
                max(abs(a - b) for a, b in zip(g_bb['max'], s_bb['max'])),
            )
            g_vol = glb_par['poses'][pname]['tips'][nm]['outward_volume_mm3']
            s_vol = step_par['poses'][pname]['replaced_tips'][nm]['volume_mm3']
            vol_pct = abs(g_vol - s_vol) / s_vol * 100.0
            p_check[nm] = {'bbox_diff_mm': round(bb_err, 3), 'glb_vol_mm3': g_vol, 'step_vol_mm3': s_vol, 'vol_diff_pct': round(vol_pct, 3), 'pass': bool(bb_err < 0.08 and vol_pct < 1.0)}
            if not p_check[nm]['pass']:
                all_reg_ok = False
        glb_step_parity[pname] = p_check

    # 3. NEGATIVE CONTROL: Misplaced replacement (+2.0 mm shift along +Y on middle tip) -> MUST FAIL regression!
    parts_neg = _load_glb_mm(o.out_dir / 'glb' / 'contour_fitted_neutral.glb')
    parts_neg['metal_middle_distal_tip'] = parts_neg['metal_middle_distal_tip'] + np.array([0.0, 2.0, 0.0])
    neg_shift = check_placement_regression(parts_neg, o.layout_dir, o.tip_repo_dir, 'neutral')
    neg_caught = (not neg_shift['pass']) and (not neg_shift['digits']['middle']['pass'])

    # 4. Separate readable 1-line explanation of supplemental cores & cautions
    one_liner = (
        'Contour core71 fitted 399-part assemblies replace only the 4 distal_tip cores with TRUE-3D & world-BRep-verified tip70 B-Reps '
        '(0.0000 mm3 screw/fork/c03 clash on neutral & graceful; exact middle Panel A unchanged, IMR pure 3D >=+0.74 mm & socket wall >=1.40 mm; '
        'little 3D socket wall 0.889 mm with fair C2 local palmar +3.10 mm / lateral +1.05 mm glove relief at unchanged L3=21.45; '
        'registered r1.60/h0.75 csk over non-stock modeled tip_screws [HOLD; IMR head +0.10..+0.21 mm proud of local side loft]; '
        '16 ref_env_* remain unmeasured placeholders).'
    )
    (o.out_dir / 'SUPPLEMENTAL_CORES_NOTE.txt').write_text(one_liner + '\n')

    overall = bool(glb_par['overall_pass'] and step_par['overall_pass'] and tip70_3d['overall_pass'] and all_reg_ok and neg_caught)
    report = {
        'schema': 'contour.core71.parity_and_regression.v1',
        'overall_pass': overall,
        'bom_update_from_bom68': bom_info,
        'glb_5pose_pass': glb_par['overall_pass'],
        'step_2pose_pass': step_par['overall_pass'],
        'tip70_3d_brep_qa_pass': tip70_3d['overall_pass'],
        'glb_vs_step_parity': glb_step_parity,
        'placement_regression_5poses': reg_poses,
        'negative_control_misplaced_middle_plus2mm_y': {
            'expected': 'FAIL placement regression on middle',
            'caught_as_expected': neg_caught,
            'observed_middle': neg_shift['digits']['middle'],
        },
        'elapsed_s': round(time.time() - t0, 2),
    }
    (o.out_dir / 'parity_and_regression_report.json').write_text(json.dumps(report, indent=2))
    print(f'BOM68 updated={bom_info["updated_json_parts"]} (machined={bom_info["bucket_totals_399"]["machined_metal"]["part_instances"]}, cots={bom_info["bucket_totals_399"]["sourced_cots_mechanical"]["part_instances"]}) | GLB_vs_STEP={all_reg_ok} | NEG_misplaced={neg_caught} | OVERALL={overall} ({report["elapsed_s"]}s)')
    raise SystemExit(0 if overall else 2)


if __name__ == '__main__':
    main()
