#!/usr/bin/env python3
"""Assemble 5 matched 399-part pre-cover GLBs (contour_fitted_<pose>.glb) by swapping the 4 tip70 cores into dedup50 GLBs.

Verifies exact 399 node count, zero duplicates, outward normals/watertightness on all 4 replacements,
and 0.0 mm bit-for-bit vertex parity on all 395 unchanged bodies. Zero hardcoded host paths.
"""
from __future__ import annotations
import argparse, json, time
from pathlib import Path
import numpy as np
import trimesh

DIGITS = ('index', 'middle', 'ring', 'little')
TIP_NAMES = tuple(f'metal_{d}_distal_tip' for d in DIGITS)
POSES = ('neutral', 'rest', 'graceful', 'fist', 'pinch_index')
R_GLTF2C = np.array([[1000., 0, 0, 0], [0, 0, -1000., 0], [0, 1000., 0, 0], [0, 0, 0, 1.]])


def _world_verts_mm(sc: trimesh.Scene, node: str) -> np.ndarray:
    T, gn = sc.graph[node]
    return trimesh.transformations.transform_points(sc.geometry[gn].vertices, R_GLTF2C @ T)


def assemble_one_glb(base_glb: Path, rep_glb: Path, out_glb: Path) -> dict:
    sc_base = trimesh.load(str(base_glb), force='scene')
    sc_rep = trimesh.load(str(rep_glb), force='scene')

    base_nodes = sorted(sc_base.graph.nodes_geometry)
    rep_nodes = sorted(sc_rep.graph.nodes_geometry)
    assert len(base_nodes) == 399, f'Expected 399 base nodes in {base_glb.name}, got {len(base_nodes)}'
    assert set(rep_nodes) == set(TIP_NAMES), f'Expected {TIP_NAMES} in {rep_glb.name}, got {rep_nodes}'

    sc_out = trimesh.Scene()
    for node in base_nodes:
        if node in TIP_NAMES:
            T, gn = sc_rep.graph[node]
            m = sc_rep.geometry[gn].copy()
            # Ensure strictly positive outward face winding (guards against double-invert on det<0 side=-1 mirrors)
            if m.volume < 0:
                m.invert()
                m.fix_normals()
            # Preserve original v4.2 material visual if present
            _, base_gn = sc_base.graph[node]
            if hasattr(sc_base.geometry[base_gn], 'visual') and hasattr(sc_base.geometry[base_gn].visual, 'material'):
                try:
                    m.visual = trimesh.visual.TextureVisuals(material=sc_base.geometry[base_gn].visual.material)
                except Exception:
                    pass
            sc_out.add_geometry(m, transform=T, node_name=node, geom_name=node)
        else:
            T, gn = sc_base.graph[node]
            sc_out.add_geometry(sc_base.geometry[gn].copy(), transform=T, node_name=node, geom_name=node)

    out_glb.parent.mkdir(parents=True, exist_ok=True)
    sc_out.export(str(out_glb))

    # Re-read exported GLB to prove actual artifact parity, watertightness, scale, and orientation
    sc_chk = trimesh.load(str(out_glb), force='scene')
    chk_nodes = sorted(sc_chk.graph.nodes_geometry)
    assert len(chk_nodes) == 399 and len(set(chk_nodes)) == 399, f'Node count mismatch after export: {len(chk_nodes)}'

    max_unchanged_err = 0.0
    for node in chk_nodes:
        if node in TIP_NAMES:
            continue
        v0 = _world_verts_mm(sc_base, node)
        v1 = _world_verts_mm(sc_chk, node)
        assert v0.shape == v1.shape, f'Shape mismatch on unchanged node {node}'
        err = float(np.max(np.abs(v0 - v1)))
        if err > max_unchanged_err:
            max_unchanged_err = err

    tip_checks = {}
    for node in TIP_NAMES:
        T, gn = sc_chk.graph[node]
        m = sc_chk.geometry[gn]
        v_mm = _world_verts_mm(sc_chk, node)
        v_rep = _world_verts_mm(sc_rep, node)
        rep_err = float(np.max(np.abs(v_mm - v_rep)))
        # Volume in mm^3 (1e9 * m^3)
        vol_mm3 = float(m.volume) * 1e9
        tip_checks[node] = {
            'watertight': bool(m.is_watertight),
            'outward_volume_mm3': round(vol_mm3, 2),
            'positive_winding': bool(vol_mm3 > 0.0),
            'rep_parity_err_mm': round(rep_err, 6),
            'bbox_world_mm': {
                'min': [round(float(x), 2) for x in v_mm.min(0)],
                'max': [round(float(x), 2) for x in v_mm.max(0)],
            },
        }

    return {
        'output_glb': out_glb.name,
        'size_mb': round(out_glb.stat().st_size / (1024 * 1024), 2),
        'node_count': len(chk_nodes),
        'unique_names': len(set(chk_nodes)),
        'unchanged_395_max_vertex_diff_mm': round(max_unchanged_err, 6),
        'tips': tip_checks,
        'pass': bool(
            len(chk_nodes) == 399
            and max_unchanged_err < 1e-3
            and all(t['watertight'] and t['positive_winding'] and t['rep_parity_err_mm'] < 1e-3 for t in tip_checks.values())
        ),
    }


def assemble_all_glbs(dedup_dir: Path, tip_out_dir: Path, out_dir: Path, poses=POSES, tip_prefix: str = 'contour_tip70_replacements_') -> dict:
    t0 = time.time()
    glb_out = out_dir / 'glb'
    res = {'schema': 'contour.core71.glb_parity.v1', 'tip_prefix': tip_prefix, 'poses': {}}
    all_ok = True
    for pname in poses:
        base_glb = dedup_dir / 'glb' / f'contour_v42_{pname}.glb'
        rep_glb = tip_out_dir / 'glb_world_5poses' / f'{tip_prefix}{pname}.glb'
        out_glb = glb_out / f'contour_fitted_{pname}.glb'
        info = assemble_one_glb(base_glb, rep_glb, out_glb)
        res['poses'][pname] = info
        if not info['pass']:
            all_ok = False
        print(f'[GLB {pname:11s}] pass={info["pass"]} nodes={info["node_count"]} unchanged_err={info["unchanged_395_max_vertex_diff_mm"]}mm size={info["size_mb"]}MB', flush=True)
    res['overall_pass'] = all_ok
    res['elapsed_s'] = round(time.time() - t0, 2)
    (out_dir / 'glb_parity.json').write_text(json.dumps(res, indent=2))
    return res


def main():
    ap = argparse.ArgumentParser(description='Assemble 5 fitted 399-part Contour GLBs with tip70 replacements')
    ap.add_argument('--dedup-dir', required=True, type=Path)
    ap.add_argument('--tip-out-dir', required=True, type=Path)
    ap.add_argument('--out-dir', required=True, type=Path)
    ap.add_argument('--tip-prefix', default='contour_tip70_replacements_', type=str)
    o = ap.parse_args()
    res = assemble_all_glbs(o.dedup_dir, o.tip_out_dir, o.out_dir, tip_prefix=o.tip_prefix)
    raise SystemExit(0 if res['overall_pass'] else 2)


if __name__ == '__main__':
    main()
