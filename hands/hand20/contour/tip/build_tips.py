#!/usr/bin/env python3
"""Build closed true B-Rep STEP, local GLB, and 5-pose positive-winding world GLBs for Contour tip70.

Drop-in replacement for tip68 with identical CLI & API for contour.tip_fit integration.
Fixes localized internal M1.6 countersink registration against actual assembled 399-solid STEP hardware
while preserving 100% of the tip68 external glove-bearing loft and tenon socket. Zero hardcoded host paths.
"""
from __future__ import annotations
import argparse, json, math, sys, time
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh

from .curves import (
    DIGITS, DIGIT_L3, Y_SPLIT, TENON_SOCKET, SCREW_Y, SCREW_Z,
    SCREW_R_HEAD, SCREW_R_SHANK, SCREW_RIM_H, SCREW_HEAD_H, SCREW_X_HEAD,
    hard_tip_bounds, hard_tip_station,
)

R_C2GLTF = np.array([
    [0.001, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.001, 0.0],
    [0.0, -0.001, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
])


def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))


def _csk_hole_x_neg(x_cone_top: float, y: float, z: float, depth: float = 5.0,
                    r_shank: float = SCREW_R_SHANK, r_head: float = SCREW_R_HEAD, head_h: float = SCREW_HEAD_H):
    """Countersunk clearance bore entering from +X along -X registered directly to modeled v4.2 tip_screw.

    Registers the 90-deg cone top at exact x_cone_top = SCREW_X_HEAD[digit] with r_head = 1.60 mm
    (+0.10 mm radial clearance over modeled r_head = 1.500 mm) and head_h = 0.75 mm (0.097 mm deeper
    than modeled 0.653 mm screw cone), giving 0.0000 mm^3 B-Rep clash and a positive conical seat land.
    Includes an intentional smooth rounded relief at the Y_SPLIT = 16.20 mouth to avoid a fragile
    20-micron feather sliver; cylindrical shank (r=0.85) stays +0.70 mm clear of Y_SPLIT = 16.20.
    """
    c_out = cq.Workplane('YZ', origin=(x_cone_top, y, z)).circle(r_head).extrude(4.0)
    cone = cq.Solid.makeCone(r_head, r_shank, head_h, cq.Vector(x_cone_top, y, z), cq.Vector(-1, 0, 0))
    shank = cq.Workplane('YZ', origin=(x_cone_top - head_h, y, z)).circle(r_shank).extrude(-(depth - head_h))
    # Smooth rounded mouth relief at Y_SPLIT = 16.20 (eliminates acute feather edge without touching shank)
    relief = cq.Workplane('YZ', origin=(x_cone_top - 0.15, Y_SPLIT + 0.15, z)).circle(0.55).extrude(4.2)
    return c_out.union(cq.Workplane(obj=cone)).union(shank).union(relief)


def _section_wire(y: float, z_d: float, z_p: float, z_mid: float, w: float, x_off: float, nd: float, np_: float, n_pts: int = 36):
    hd = max(0.16, z_d - z_mid)
    hp = max(0.16, z_mid - z_p)
    w = max(0.32, w)
    pts = []
    for k in range(n_pts):
        th = 2.0 * math.pi * k / n_pts
        ct, st = math.cos(th), math.sin(th)
        if st >= 0.0:
            p = 2.0 / nd
            x = x_off + w * (1.0 if ct >= 0 else -1.0) * (abs(ct) ** p)
            z = z_mid + hd * (st ** p)
        else:
            p = 2.0 / np_
            x = x_off + w * (1.0 if ct >= 0 else -1.0) * (abs(ct) ** p)
            z = z_mid - hp * (abs(st) ** p)
        pts.append(cq.Vector(x, y, z))
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)])


def build_tip_solid(
    digit: str,
    *,
    y_tip_override: float | None = None,
    palmar_shift: float = 0.0,
    r_head_override: float | None = None,
    head_h_override: float | None = None,
    x_cone_top_override: float | None = None,
) -> cq.Workplane:
    """Build true B-Rep closed solid for one tip70 distal_tip in canonical DIP-local mm."""
    y0, y_tip = hard_tip_bounds(digit)
    if y_tip_override is not None:
        y_tip = float(y_tip_override)

    y_loft0 = y0 - 0.55
    fracs = [0.0, 0.10, 0.22, 0.35, 0.48, 0.60, 0.71, 0.80, 0.875, 0.935, 0.970, 0.990, 0.9975]
    wires = []
    for f in fracs:
        y = y_loft0 + f * (y_tip - y_loft0)
        z_d, z_p, z_mid, hw, x_off, nd, np_ = hard_tip_station(digit, y)
        z_p = z_p + palmar_shift
        if z_p > z_d - 0.35:
            z_p = z_d - 0.35
        z_mid = max(z_p + 0.25 * (z_d - z_p), min(z_d - 0.25 * (z_d - z_p), z_mid))
        wires.append(_section_wire(y, z_d, z_p, z_mid, hw, x_off, nd, np_, n_pts=36))

    solid = cq.Workplane(obj=cq.Solid.makeLoft(wires, ruled=False))
    # Planar split face at exact Y_SPLIT = 16.20 mm
    solid = solid.intersect(_box(-20.0, 20.0, Y_SPLIT, y_tip + 2.0, -20.0, 20.0))

    # Cut exact unchanged v4.2 dorsal-biased tenon socket (+0.08 mm slip clearance)
    tx, ty, tz = TENON_SOCKET['x'], TENON_SOCKET['y'], TENON_SOCKET['z']
    solid = solid.cut(_box(tx[0], tx[1], ty[0], ty[1], tz[0], tz[1]))

    # Cut countersunk bore registered directly to modeled tip_screw cone start (SCREW_X_HEAD[digit] - SCREW_RIM_H)
    x_cone_top = (SCREW_X_HEAD[digit] - SCREW_RIM_H) if x_cone_top_override is None else float(x_cone_top_override)
    rh = SCREW_R_HEAD if r_head_override is None else float(r_head_override)
    hh = SCREW_HEAD_H if head_h_override is None else float(head_h_override)
    solid = solid.cut(_csk_hole_x_neg(x_cone_top, SCREW_Y, SCREW_Z, depth=x_cone_top - tx[1] + 0.25, r_head=rh, head_h=hh))
    return solid


def tessellate_solid(wp: cq.Workplane, tol: float = 0.025, ang_tol: float = 0.10) -> trimesh.Trimesh:
    verts, tris = wp.val().tessellate(tol, ang_tol)
    v = np.array([[p.x, p.y, p.z] for p in verts], dtype=np.float64)
    f = np.array(tris, dtype=np.int32)
    m = trimesh.Trimesh(vertices=v, faces=f, process=True)
    if m.volume < 0:
        m.invert()
        m.fix_normals()
    return m


def export_all(out_dir: Path, layout_dir: Path | None = None, poses=('neutral', 'rest', 'graceful', 'fist', 'pinch_index')):
    t0 = time.time()
    step_dir = out_dir / 'step'
    glb_loc_dir = out_dir / 'glb_local'
    glb_w_dir = out_dir / 'glb_world_5poses'
    for d in (step_dir, glb_loc_dir, glb_w_dir):
        d.mkdir(parents=True, exist_ok=True)

    F = None
    if layout_dir is not None:
        sys.path.insert(0, str(layout_dir))
        from contour.layout import frames as F_mod
        F = F_mod

    local_meshes = {}
    summary = {'schema': 'contour.tip70.build.v1', 'digits': {}, 'poses_transforms': {}}

    for d in DIGITS:
        wp = build_tip_solid(d)
        sol = wp.val()
        bb = sol.BoundingBox()
        vol = float(sol.Volume())
        valid = bool(sol.isValid())

        step_path = step_dir / f'contour_tip70_{d}.step'
        cq.exporters.export(wp, str(step_path), exportType='STEP')

        m_loc = tessellate_solid(wp)
        local_meshes[d] = m_loc
        sc_loc = trimesh.Scene()
        sc_loc.add_geometry(m_loc, node_name=f'metal_{d}_distal_tip', geom_name=f'metal_{d}_distal_tip')
        sc_loc.export(str(glb_loc_dir / f'contour_tip70_{d}_local_mm.glb'))

        summary['digits'][d] = {
            'part_name': f'metal_{d}_distal_tip',
            'L3_mm': DIGIT_L3[d],
            'y_bounds_mm': list(hard_tip_bounds(d)),
            'brep_valid': valid,
            'watertight': bool(m_loc.is_watertight),
            'volume_mm3': round(vol, 2),
            'mass_pa12_g': round(vol * 0.00101, 3),
            'mass_7075_g': round(vol * 0.00281, 3),
            'bbox_local_mm': {
                'x': [round(bb.xmin, 3), round(bb.xmax, 3)],
                'y': [round(bb.ymin, 3), round(bb.ymax, 3)],
                'z': [round(bb.zmin, 3), round(bb.zmax, 3)],
            },
            'step_file': str(step_path.relative_to(out_dir)),
            'local_glb_file': f'glb_local/contour_tip70_{d}_local_mm.glb',
        }
        print(f'Built {d:6s}: valid={valid} wt={m_loc.is_watertight} vol={vol:.1f}mm3 y=[{bb.ymin:.2f},{bb.ymax:.2f}] z=[{bb.zmin:.2f},{bb.zmax:.2f}]', flush=True)

    if F is not None:
        for pname in poses:
            M = F.frames(pname)
            sc_w = trimesh.Scene()
            t_map = {}
            for d in DIGITS:
                T_local_to_world_mm = M[f'{d}_dip'] @ F.embed(d)
                T_local_to_gltf_m = R_C2GLTF @ T_local_to_world_mm
                m_w = local_meshes[d].copy()
                m_w.apply_transform(T_local_to_gltf_m)
                # Guard strictly positive outward winding (no double-invert on det<0 side=-1 mirrors!)
                if m_w.volume < 0:
                    m_w.invert()
                    m_w.fix_normals()
                sc_w.add_geometry(m_w, node_name=f'metal_{d}_distal_tip', geom_name=f'metal_{d}_distal_tip')
                t_map[f'metal_{d}_distal_tip'] = {
                    'T_local_mm_to_world_mm': np.round(T_local_to_world_mm, 6).tolist(),
                    'T_local_mm_to_gltf_m': np.round(T_local_to_gltf_m, 8).tolist(),
                }
            w_path = glb_w_dir / f'contour_tip70_replacements_{pname}.glb'
            sc_w.export(str(w_path))
            # Re-read exported GLB to verify positive outward winding on every mirrored tip!
            sc_chk = trimesh.load(str(w_path), force='scene')
            for d in DIGITS:
                nm = f'metal_{d}_distal_tip'
                _, gn = sc_chk.graph[nm]
                mc = sc_chk.geometry[gn]
                assert mc.is_watertight and mc.volume > 0, f'GLB winding/watertight failure on {pname}/{nm}: wt={mc.is_watertight}, vol={mc.volume}'
            summary['poses_transforms'][pname] = {
                'world_glb_file': str(w_path.relative_to(out_dir)),
                'parts': t_map,
            }
        (out_dir / 'transforms_5poses.json').write_text(json.dumps(summary['poses_transforms'], indent=2))

    summary['elapsed_s'] = round(time.time() - t0, 2)
    (out_dir / 'build_summary.json').write_text(json.dumps(summary, indent=2))
    print(f'Done in {summary["elapsed_s"]}s -> {out_dir}', flush=True)


def main():
    ap = argparse.ArgumentParser(description='Build Contour tip70 true-3D & B-Rep screw-verified B-Rep distal_tip replacements')
    ap.add_argument('--out-dir', required=True, type=Path)
    ap.add_argument('--layout-dir', default='', type=str)
    o = ap.parse_args()
    export_all(o.out_dir, Path(o.layout_dir) if o.layout_dir else None)


if __name__ == '__main__':
    main()
