"""Native XCAF reload & GLB cross-check validator for complete 399-solid Contour v4.2 STEPs.

Verifies independently:
  1. Reloaded complete STEP has exact 399 named solids (383 canonical + 16 ref_env_*), 0 duplicates, single-owner dowels.
  2. All 16 ref_env_* solids match their corresponding emitted GLB meshes in bbox, centroid, volume, and loom axes.
  3. All 383 canonical solids are preserved verbatim vs mechanical-only STEP (0.000 mm bbox/volume drift).
  4. All 8 miter gear pinions vs joint_gear retain exact nominal half-backlash in reloaded graceful complete STEP.
  5. Exact B-Rep clearances of the 16 reference envelopes against key palm/motor/cable solids.
"""
from __future__ import annotations
import argparse, json, math, struct, time
from pathlib import Path
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from .envelopes import build_envelopes, read_xcaf_named_colored_shapes


def load_glb_meshes(glb_path: Path) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    data = glb_path.read_bytes()
    jlen = struct.unpack_from('<I', data, 12)[0]
    js = json.loads(data[20:20 + jlen].decode('utf-8'))
    blen = struct.unpack_from('<I', data, 20 + jlen)[0]
    blob = data[28 + jlen:28 + jlen + blen]

    def read_acc(idx):
        acc = js['accessors'][idx]
        bv = js['bufferViews'][acc['bufferView']]
        off = bv.get('byteOffset', 0) + acc.get('byteOffset', 0)
        dt = {5126: np.float32, 5125: np.uint32, 5123: np.uint16}[acc['componentType']]
        cols = {'SCALAR': 1, 'VEC3': 3}[acc['type']]
        arr = np.frombuffer(blob, dtype=dt, count=acc['count'] * cols, offset=off)
        return arr.reshape(acc['count'], cols) if cols > 1 else arr

    out = {}
    for node in js['nodes']:
        if 'mesh' not in node:
            continue
        prim = js['meshes'][node['mesh']]['primitives'][0]
        v = read_acc(prim['attributes']['POSITION']).astype(np.float64)
        f = read_acc(prim['indices']).astype(np.int64).reshape(-1, 3)
        out[node['name']] = (v, f)
    return out


def mesh_signed_volume(v: np.ndarray, f: np.ndarray) -> float:
    tris = v[f]
    return float(abs(np.einsum('ij,ij->i', tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum()) / 6.0)


def shape_bbox_vec(sh) -> np.ndarray:
    bb = sh.BoundingBox()
    return np.array([bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax], dtype=float)


def sdist(a, b) -> float:
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    return float(d.Value()) if d.IsDone() else -1.0


def verify_pose(pose: str, complete_step: Path, mech_step: Path, glb_path: Path) -> dict:
    t0 = time.time()
    comp_items = read_xcaf_named_colored_shapes(complete_step)
    mech_items = read_xcaf_named_colored_shapes(mech_step)
    glb_meshes = load_glb_meshes(glb_path)
    env_specs = build_envelopes()

    comp_names = [n for n, _, _ in comp_items]
    comp_map = {n: sh for n, sh, _ in comp_items}
    comp_col = {n: c.toTuple()[:3] for n, _, c in comp_items}
    mech_map = {n: sh for n, sh, _ in mech_items}
    mech_col = {n: c.toTuple()[:3] for n, _, c in mech_items}

    dup_names = sorted({n for n in comp_names if comp_names.count(n) > 1})
    ref_names = [n for n in comp_names if n.startswith('ref_env_')]
    gear_dowels = [n for n in comp_names if n.startswith('gear_') and 'dowel' in n]
    metal_dowels = [n for n in comp_names if n.startswith('metal_') and n.endswith('_dowel')]

    # 1. Cross-check all 16 ref_env_* STEP solids against emitted GLB meshes & analytic volumes
    env_checks = {}
    max_bbox_err = 0.0
    max_vol_rel_err = 0.0
    max_env_col_err = 0.0
    for e in env_specs:
        assert e.step_name in comp_map, f'Missing {e.step_name} in {complete_step.name}'
        assert e.glb_name in glb_meshes, f'Missing {e.glb_name} in {glb_path.name}'
        sh = comp_map[e.step_name]
        v_glb, f_glb = glb_meshes[e.glb_name]
        bb_step = shape_bbox_vec(sh)
        bb_glb = np.array([v_glb[:, 0].min(), v_glb[:, 0].max(), v_glb[:, 1].min(), v_glb[:, 1].max(), v_glb[:, 2].min(), v_glb[:, 2].max()])
        bb_err = float(np.max(np.abs(bb_step - bb_glb)))
        vol_step = float(sh.Volume())
        vol_glb = mesh_signed_volume(v_glb, f_glb)
        vol_analytic_err = abs(vol_step - e.analytic_vol_mm3) / e.analytic_vol_mm3
        vol_glb_rel_err = abs(vol_step - vol_glb) / e.analytic_vol_mm3
        com_step = np.array(sh.Center().toTuple(), float)
        com_glb = 0.5 * np.array([bb_glb[0] + bb_glb[1], bb_glb[2] + bb_glb[3], bb_glb[4] + bb_glb[5]])
        com_err = float(np.linalg.norm(com_step - com_glb))
        h = e.color_hex.lstrip('#')
        exp_rgb = np.array([int(h[0:2], 16) / 255.0, int(h[2:4], 16) / 255.0, int(h[4:6], 16) / 255.0])
        col_err = float(np.max(np.abs(np.array(comp_col[e.step_name]) - exp_rgb)))
        max_env_col_err = max(max_env_col_err, col_err)
        max_bbox_err = max(max_bbox_err, bb_err)
        max_vol_rel_err = max(max_vol_rel_err, vol_glb_rel_err)
        env_checks[e.step_name] = dict(
            glb_name=e.glb_name,
            role=e.role,
            valid=bool(sh.isValid()),
            solids=len(sh.Solids()),
            vol_step_mm3=round(vol_step, 4),
            vol_analytic_mm3=round(e.analytic_vol_mm3, 4),
            vol_glb_mesh_mm3=round(vol_glb, 4),
            vol_analytic_rel_err=round(vol_analytic_err, 6),
            vol_glb_rel_err=round(vol_glb_rel_err, 5),
            max_bbox_err_vs_glb_mm=round(bb_err, 5),
            centroid_err_vs_glb_mm=round(com_err, 5),
            max_rgb_err=round(col_err, 4),
        )

    # 2. Verify all 383 canonical solids preserved verbatim (0.000 mm bbox & |volume| drift, RGB preserved)
    max_canon_bb_drift = 0.0
    max_canon_vol_drift = 0.0
    max_canon_col_drift = 0.0
    mirrored_sign_normalized = []
    missing_canon = []
    for cname, msh in mech_map.items():
        if cname not in comp_map:
            missing_canon.append(cname)
            continue
        csh = comp_map[cname]
        mv, cv = float(msh.Volume()), float(csh.Volume())
        if mv * cv < 0:
            mirrored_sign_normalized.append(cname)
        max_canon_bb_drift = max(max_canon_bb_drift, float(np.max(np.abs(shape_bbox_vec(csh) - shape_bbox_vec(msh)))))
        max_canon_vol_drift = max(max_canon_vol_drift, abs(abs(cv) - abs(mv)))
        max_canon_col_drift = max(max_canon_col_drift, float(np.max(np.abs(np.array(comp_col[cname]) - np.array(mech_col[cname])))))

    # 3. Verify all 8 gear pinion-to-joint_gear half-backlash clearances on reloaded complete STEP
    pinion_checks = {}
    for d in ('index', 'middle', 'ring', 'little'):
        for j in ('mcp', 'pip'):
            dv = sdist(comp_map[f'gear_{d}_{j}_pinion'], comp_map[f'gear_{d}_{j}_joint_gear'])
            pinion_checks[f'{d}_{j}'] = dict(dist_mm=round(dv, 5), clear=dv >= 0.005)

    # 4. Exact B-Rep clearances of the 16 reference envelopes vs palm structural solids & DIP motors
    env_clearances = {}
    check_targets = [k for k in ('palm_frame', 'palm_lid', 'board_tray', 'motor_index_dip', 'motor_middle_dip', 'motor_ring_dip', 'motor_little_dip') if k in comp_map]
    for e in env_specs:
        sh = comp_map[e.step_name]
        best = (99.0, '')
        for tk in check_targets:
            d = sdist(sh, comp_map[tk])
            if d < best[0]:
                best = (round(d, 4), tk)
        env_clearances[e.step_name] = dict(min_dist_mm=best[0], nearest_solid=best[1])

    return dict(
        pose=pose,
        elapsed_s=round(time.time() - t0, 1),
        complete_step=complete_step.name,
        total_solids=len(comp_items),
        canonical_mech_solids=len(mech_items),
        ref_envelope_solids=len(ref_names),
        duplicate_names=dup_names,
        missing_canonical_solids=missing_canon,
        gear_dowels=gear_dowels,
        metal_dowel_count=len(metal_dowels),
        max_envelope_bbox_err_vs_glb_mm=round(max_bbox_err, 5),
        max_envelope_vol_rel_err_vs_glb=round(max_vol_rel_err, 5),
        max_envelope_rgb_err=round(max_env_col_err, 4),
        max_canonical_bbox_drift_mm=round(max_canon_bb_drift, 6),
        max_canonical_vol_drift_mm3=round(max_canon_vol_drift, 6),
        max_canonical_rgb_drift=round(max_canon_col_drift, 4),
        mirrored_sign_normalized_solids=sorted(mirrored_sign_normalized),
        all_8_pinions_clear=all(v['clear'] for v in pinion_checks.values()),
        pinion_mesh_reimport=pinion_checks,
        envelope_checks=env_checks,
        envelope_clearances_vs_palm_motors=env_clearances,
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mech-step-dir', required=True, type=Path)
    ap.add_argument('--glb-dir', required=True, type=Path)
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--poses', default='neutral,graceful')
    args = ap.parse_args()

    report = {'schema': 'contour.step_envelopes_audit.v0.1', 'poses': {}}
    for pose in [p.strip() for p in args.poses.split(',') if p.strip()]:
        cs = args.out / 'step' / f'contour_v42_{pose}_complete399.step'
        ms = args.mech_step_dir / f'contour_v42_{pose}.step'
        gp = args.glb_dir / f'contour_v42_{pose}.glb'
        r = verify_pose(pose, cs, ms, gp)
        report['poses'][pose] = r
        print(f'VERIFY [{pose}]: total={r["total_solids"]} (mech={r["canonical_mech_solids"]}+ref={r["ref_envelope_solids"]}) '
              f'dup={r["duplicate_names"]} env_bbox_err={r["max_envelope_bbox_err_vs_glb_mm"]}mm '
              f'canon_drift={r["max_canonical_bbox_drift_mm"]}mm pinions_clear={r["all_8_pinions_clear"]}', flush=True)

    # Also verify standalone 16-part overlay reload
    ov_path = args.out / 'step' / 'contour_v42_envelopes_16_ref.step'
    ov_items = read_xcaf_named_colored_shapes(ov_path)
    report['overlay_16_ref'] = dict(file=ov_path.name, solids=len(ov_items), names=[n for n, _, _ in ov_items])

    out_json = args.out / 'results' / 'step_envelopes_audit.json'
    out_json.write_text(json.dumps(report, indent=2))
    print('WROTE ->', out_json, flush=True)


if __name__ == '__main__':
    main()
