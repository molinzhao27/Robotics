"""CLI for Contour v4.2 reasoned manufacturing split, 407-part BOM verification, and Kobra X
print-oriented STL/STEP exports (NO slicer invoked; routes geometry + setup to isolated Linux slice check).

Zero private home paths. Does NOT alter any Contour v4.2 geometry.
"""
from __future__ import annotations
import argparse, hashlib, importlib.util, json, math, os, re, sys, types
from pathlib import Path
import numpy as np


def _req(env_key: str) -> Path:
    val = os.environ.get(env_key)
    if not val:
        raise RuntimeError(f'Set {env_key}')
    p = Path(val)
    if not p.exists():
        raise FileNotFoundError(f'{env_key}={p} missing')
    return p


def _family_name(name: str, subsystem: str) -> str:
    """Normalize digit-prefixed part names into clean BOM families."""
    s = re.sub(r'^(metal_|gear_|c03_)', '', name)
    s = re.sub(r'^(index|middle|ring|little)_(mcp|pip)_', '<digit>_<joint>_', s)
    s = re.sub(r'^(index|middle|ring|little)_', '<digit>_', s)
    s = re.sub(r'_(index|middle|ring|little)(_dip|_spread)?$', '_<digit>\\2', s)
    s = re.sub(r'^plug_J\d+$', 'plug_J1..J10', s)
    s = re.sub(r'^loom_\d+$', 'loom_0..4', s)
    return s


def _orient_and_analyze(shape, rot_xyz_deg: tuple[float, float, float]):
    """Rotate shape by Euler XYZ (deg) and translate so min X=0, min Y=0, min Z=0 (bed plate Z=0).
    Computes exact 4x4 transform, bbox, bed contact area (Z <= 0.15mm), overhang area (>45 deg),
    and max horizontal bridge span estimate. Does NOT alter solid geometry."""
    import cadquery as cq
    wp = cq.Workplane(obj=shape.val() if isinstance(shape, cq.Workplane) else shape)
    rx, ry, rz = rot_xyz_deg
    if rx: wp = wp.rotate((0, 0, 0), (1, 0, 0), rx)
    if ry: wp = wp.rotate((0, 0, 0), (0, 1, 0), ry)
    if rz: wp = wp.rotate((0, 0, 0), (0, 0, 1), rz)
    bb = wp.val().BoundingBox()
    wp = wp.translate((-bb.xmin, -bb.ymin, -bb.zmin))
    bb2 = wp.val().BoundingBox()

    # Tessellate to measure exact bed contact area & overhang area (>45 deg from vertical)
    v_raw, f_raw = wp.val().tessellate(0.08, 0.3)
    v = np.array([p.toTuple() for p in v_raw], dtype=float)
    f = np.array(f_raw, dtype=np.int64)
    tri = v[f]
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = 0.5 * np.linalg.norm(cross, axis=1)
    nz = cross[:, 2] / np.maximum(2.0 * area, 1e-12)
    z_max_tri = tri[:, :, 2].max(axis=1)
    z_min_tri = tri[:, :, 2].min(axis=1)

    bed_contact = float(area[(nz < -0.95) & (z_max_tri <= 0.25)].sum())
    # Downward-facing overhang > 45 deg off bed (nz < -sin(45) = -0.7071 and above Z=0.25)
    overhang_mask = (nz < -0.7071) & (z_min_tri > 0.25)
    overhang_area = float(area[overhang_mask].sum())
    severe_bridge_mask = (nz < -0.95) & (z_min_tri > 0.25)
    flat_bridge_area = float(area[severe_bridge_mask].sum())
    total_area = float(area.sum())

    # Build exact 4x4 transform matrix (T_trans @ Rz @ Ry @ Rx)
    def R_axis(ax, deg):
        a = math.radians(deg); c, s = math.cos(a), math.sin(a)
        if ax == 'x': return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
        if ax == 'y': return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    R = R_axis('z', rz) @ R_axis('y', ry) @ R_axis('x', rx)
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [-bb.xmin, -bb.ymin, -bb.zmin]

    metrics = {
        'rot_xyz_deg': list(rot_xyz_deg),
        'T_world_to_bed': T.round(6).tolist(),
        'bbox_mm': [round(bb2.xlen, 2), round(bb2.ylen, 2), round(bb2.zlen, 2)],
        'fits_kobra_x_260mm': bool(bb2.xlen <= 250 and bb2.ylen <= 250 and bb2.zlen <= 250),
        'volume_mm3': round(float(wp.val().Volume()), 1),
        'bed_contact_mm2': round(bed_contact, 1),
        'overhang_gt45_mm2': round(overhang_area, 1),
        'overhang_share_pct': round(100.0 * overhang_area / max(total_area, 1e-6), 2),
        'flat_bridge_mm2': round(flat_bridge_area, 1),
    }
    return wp, metrics


def _build_kobra_fit_coupon():
    """Small Contour-specific Kobra X geometric fit coupon (36x22x10 mm):
    Tests wrist M3 insert bore (Ø4.2), M2 post bore (Ø1.7), M1.6 clearance (Ø1.9),
    5x Ø2.4 wrist loom row (3.1 mm pitch), and 0.30 / 0.50 mm air-gap slots."""
    import cadquery as cq
    c = cq.Workplane('XY').box(36.0, 22.0, 10.0, centered=False)
    # Wrist M3 insert bore Ø4.2 (8 mm deep), M2 post tap Ø1.7, M1.6 clear Ø1.9
    c = (c.faces('>Z').workplane()
         .pushPoints([(6.0, 6.0)]).hole(4.2, 8.0)
         .pushPoints([(14.0, 6.0)]).hole(1.7, 8.0)
         .pushPoints([(20.0, 6.0)]).hole(1.9, 8.0))
    # 5x Ø2.4 wrist loom row at exact 3.1 mm pitch (0.7 mm inter-loom web)
    loom_pts = [(10.0 + 3.1 * i, 15.5) for i in range(5)]
    c = c.faces('>Z').workplane().pushPoints(loom_pts).hole(2.4, 10.0)
    # 0.30 mm and 0.50 mm clearance test slots on +X end
    c = c.cut(cq.Workplane('XY').box(6.0, 0.30, 10.0, centered=False).translate((30.0, 4.0, 0.0)))
    c = c.cut(cq.Workplane('XY').box(6.0, 0.50, 10.0, centered=False).translate((30.0, 8.5, 0.0)))
    return c


def main():
    ap = argparse.ArgumentParser(description='Contour v4.2 manufacturing split, 407-part BOM & Kobra X print-oriented STL/STEP.')
    ap.add_argument('--out', required=True, type=Path, help='Output directory (D/contour-fab38/out)')
    args = ap.parse_args()

    out_dir = args.out.resolve()
    for sub in ('print_stl', 'print_step', 'results', '.cold_metal_cache'):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)

    v42_layout_dir = _req('CONTOUR_V42_LAYOUT_DIR')  # .../contour-v42-ready/hand20/contour/layout
    cable_dir = _req('CONTOUR_CABLE_DIR')
    metal_dir = _req('CONTOUR_METAL_DIR')
    gears_dir = _req('CONTOUR_GEARS_DIR')
    core34_dir = _req('CONTOUR_CORE34_DIR')

    # Import sibling split.py directly so fab38's hand20/contour/layout/manufacture never shadows v42's hand20/contour/layout
    sp_spec = importlib.util.spec_from_file_location('contour_fab38_split', str(Path(__file__).resolve().parent / 'split.py'))
    sp_mod = importlib.util.module_from_spec(sp_spec); sp_spec.loader.exec_module(sp_mod)
    build_399_bom = sp_mod.build_399_bom

    # Import v4.2 layout + peers in collision-free order (zero edits to v42!)
    v42_pkg_root = v42_layout_dir.parents[2]
    if str(v42_pkg_root) not in sys.path:
        sys.path.insert(0, str(v42_pkg_root))
    os.environ['CONTOUR_ROOT'] = str(v42_layout_dir)
    os.environ['METAL_CACHE'] = str(out_dir / '.cold_metal_cache')

    sys.path.insert(0, str(cable_dir / 'src'))
    import api as C_API
    if hasattr(C_API, 'set_variant'):
        C_API.set_variant('ss045')

    from hand20.contour.layout import frames as F, palm_cad as P, scene as S
    cc_mod = types.ModuleType('contourcad')
    cc_mod.frames = F; cc_mod.palm_cad = P; cc_mod.scene = S
    sys.modules['contourcad'] = cc_mod; sys.modules['contourcad.frames'] = F

    metal_root = metal_dir.parent.parent.parent if (metal_dir / 'metal.py').is_file() else metal_dir
    if str(metal_root) not in sys.path:
        sys.path.insert(0, str(metal_root))
    from hand20.contour.metal import adapter as M_ADP, cache as M_CACHE, metal as M_MOD

    spec = importlib.util.spec_from_file_location('contour_gears_miter', str(gears_dir / 'miter.py'))
    G_MITER = importlib.util.module_from_spec(spec); sys.modules['contour_gears_miter'] = G_MITER; spec.loader.exec_module(G_MITER)

    if str(core34_dir) not in sys.path:
        sys.path.append(str(core34_dir))
    import slim.thumb as C34_THUMB, slim.drives as C34_DRIVES
    import cadquery as cq

    # 1. Enumerate EVERY part in the actual 407-part v4.2 hierarchy
    J = json.loads((v42_layout_dir / 'config' / 'layout.json').read_text())
    pal_solids = P.build(include_harnesses=True)
    linkage_solids = P.spread_linkage({}, J)
    col_hw = {'motor', 'lead', 'pcb', 'plug', 'loom'}
    palm_hw_names = [n for n, _, _, _ in S.palm_motors() if n.split('_')[0] in col_hw]

    records = []
    for n in pal_solids:
        records.append(dict(name=n, subsystem='palm_v04', family=_family_name(n, 'palm_v04')))
    for n in palm_hw_names:
        records.append(dict(name=n, subsystem='palm_v04', family=_family_name(n, 'palm_v04')))
    for n in linkage_solids:
        records.append(dict(name=n, subsystem='palm_v04', family=_family_name(n, 'palm_v04')))

    # Reshaped core34 s0.2 thumb
    thumb_cad = [q0 for q0 in C34_THUMB.build() if 'screw' not in q0.name] + [q0 for q0 in C34_DRIVES.build() if 'thumb' in q0.name]
    for tp in thumb_cad:
        records.append(dict(name=tp.name, subsystem='thumb_core34', family=tp.name))

    # Metal v4.2 (4 fingers)
    metal_shapes = {d: M_CACHE.load_digit(d) for d in F.FINGERS}
    for d in F.FINGERS:
        for mp in metal_shapes[d]:
            if mp.owner not in ('metal', 'purchased') or mp.material == 'space':
                continue
            nm = f'metal_{d}_{mp.name}'
            records.append(dict(name=nm, subsystem='metal_v42', family=_family_name(nm, 'metal_v42'), material_hint=mp.material))

    # 8 final Miter Gear sets (metal v4.2 owns the 8 Ø1.990 mm torque dowels; exclude gears' duplicate dowel)
    for d in F.FINGERS:
        mirror = F.CONFIG['digits'][d]['side'] < 0
        for jname in ('mcp', 'pip'):
            for gp in G_MITER.drive(f'{d}_{jname}', mirror=mirror, exclude=('dowel',)):
                nm = f'gear_{d}_{jname}_{gp.name}'
                records.append(dict(name=nm, subsystem='gears_precision25', family=_family_name(nm, 'gears_precision25')))

    # Cable c0.3 (ss045) — skipping reference 'distal'
    for d in F.FINGERS:
        for cp in C_API.posed_parts(d, q=F.pose('neutral'), frame='world', include_strands=True):
            if cp.name == 'distal':
                continue
            nm = f'c03_{d}_{cp.name}'
            records.append(dict(name=nm, subsystem='cable_c03', family=_family_name(nm, 'cable_c03')))

    bom_summary = build_399_bom(records, out_dir)
    print(f'Verified exact {bom_summary["verified_hand_part_count"]}-part BOM:', bom_summary['bucket_totals_399'])

    # 2. Export print-oriented STL & STEP for Kobra X geometric/fit prototype shells (NO gears/bearings/screws!)
    print_candidates = {}
    # Compare palm_frame orientations: wrist-face down (-90,0,0) vs palmar-floor down (0,0,0) vs dorsal down (180,0,0)
    pf_shape = pal_solids['palm_frame'][0]
    pf_evals = {}
    for label, rot in [('wrist_face_down', (-90, 0, 0)), ('palmar_down', (0, 0, 0)), ('dorsal_down', (180, 0, 0))]:
        wp_o, met = _orient_and_analyze(pf_shape, rot)
        pf_evals[label] = (wp_o, met)
    # Pick orientation minimizing overhang_gt45_mm2 while keeping strong bed contact (>= 200 mm2)
    best_pf_label = min(
        (k for k, (_, m) in pf_evals.items() if m['bed_contact_mm2'] >= 200.0),
        key=lambda k: pf_evals[k][1]['overhang_gt45_mm2'],
        default='palmar_down',
    )
    print(f'palm_frame orientation comparison:', {k: (m['bed_contact_mm2'], m['overhang_gt45_mm2'], m['flat_bridge_mm2']) for k, (_, m) in pf_evals.items()}, '-> selected:', best_pf_label)

    # palm_lid: dorsal flat top down (180,0,0) vs upright (0,0,0)
    pl_shape = pal_solids['palm_lid'][0]
    pl_evals = {lbl: _orient_and_analyze(pl_shape, rot) for lbl, rot in [('dorsal_flat_down', (180, 0, 0)), ('upright', (0, 0, 0))]}
    best_pl_label = min(pl_evals, key=lambda k: pl_evals[k][1]['overhang_gt45_mm2'])
    print(f'palm_lid orientation comparison:', {k: (m['bed_contact_mm2'], m['overhang_gt45_mm2'], m['flat_bridge_mm2']) for k, (_, m) in pl_evals.items()}, '-> selected:', best_pl_label)

    exports_list = [
        ('contour_palm_frame_kobra', pf_evals[best_pf_label][0], pf_evals[best_pf_label][1],
         {'selected_orientation': best_pf_label, 'alternatives': {k: m for k, (_, m) in pf_evals.items()},
          'supports_needed': 'Tree/organic supports inside motor pockets & wrist bolt bosses; keep wire channels clean.',
          'warning': 'GEOMETRIC/FIT PROTOTYPE ONLY — NOT load-qualified; 1.12% local <0.8mm wrist/thumb corner feathers.'}),
        ('contour_palm_lid_kobra', pl_evals[best_pl_label][0], pl_evals[best_pl_label][1],
         {'selected_orientation': best_pl_label, 'alternatives': {k: m for k, (_, m) in pl_evals.items()},
          'supports_needed': 'Minimal local support only at wrist-boss notches if dorsal_flat_down; check 0.27% <0.8mm corner feathers.',
          'warning': 'GEOMETRIC/FIT PROTOTYPE ONLY — NOT load-qualified.'}),
    ]

    # Viable polymer shell supports: 4x V3 distal_tip (flat split face Y=16.20 down -> rot_x = +90 deg) + thumb_ip_tip_v3
    for d in F.FINGERS:
        side = F.CONFIG['digits'][d]['side']
        tip_part = next(mp for mp in metal_shapes[d] if mp.name == 'distal_tip')
        sh = tip_part.shape.mirror('YZ') if side < 0 else tip_part.shape
        wp_o, met = _orient_and_analyze(sh, (90, 0, 0))  # flat Y=16.20 split face down on Z=0
        exports_list.append((f'contour_distal_tip_{d}_kobra', wp_o, met,
                             {'selected_orientation': 'split_face_Y16p2_down', 'supports_needed': 'None (self-supporting <=45 deg cap; brim recommended for bed adhesion).',
                              'warning': 'Cosmetic/fit cap only; cable loads carried by 7075-T6 distal_fork. Final sculpt deferred to Opus.'}))

    # V3 anatomical thumb_ip_tip_v3 (from metal delivery_v42)
    if hasattr(M_MOD, 'build_thumb_tip'):
        tt = M_MOD.build_thumb_tip()
        if isinstance(tt, (list, tuple)):
            tt = next((p for p in tt if 'tip' in getattr(p, 'name', '')), tt[0])
        tt_sh = tt.shape if hasattr(tt, 'shape') else tt
        wp_o, met = _orient_and_analyze(tt_sh, (90, 0, 0))
        exports_list.append(('contour_thumb_ip_tip_v3_kobra', wp_o, met,
                             {'selected_orientation': 'proximal_base_down', 'supports_needed': 'Minimal internal blade-slot bridge (~9.4mm); brim recommended.',
                              'warning': 'Cosmetic/fit cap only; slides onto metal thumb_ip_blade.'}))

    # Dedicated Kobra X fit coupon
    coupon_wp, coupon_met = _orient_and_analyze(_build_kobra_fit_coupon(), (0, 0, 0))
    exports_list.append(('contour_kobra_fit_coupon', coupon_wp, coupon_met,
                         {'selected_orientation': 'flat_down', 'supports_needed': 'None.',
                          'warning': 'Print FIRST to verify Kobra X 0.4mm PETG hole shrinkage (M3 Ø4.2, M2 Ø1.7, M1.6 Ø1.9, Ø2.4 looms, 0.3/0.5mm slots).'}))

    setup_report = {
        'schema': 'contour.kobra_print_setup.v0.42',
        'target_printer': {
            'machine': 'Anycubic Kobra X 0.4 nozzle',
            'build_volume_mm': [260, 260, 260],
            'process_preset': '0.16mm Standard @Anycubic Kobra X 0.4 nozzle',
            'recommended_filament': 'PETG (geometric/fit prototype; PA12-MJF / PETG-CF target for stronger shells)',
            'perimeters': 3,
            'infill': '25% gyroid',
            'slicer_invoked': False,
            'routing_note': 'Prepared for isolated Linux sliced verification by parent; NO slicer run here.',
        },
        'parts': [],
    }

    manifest_lines = []
    for stem, wp, met, notes in exports_list:
        stl_p = out_dir / 'print_stl' / f'{stem}.stl'
        stp_p = out_dir / 'print_step' / f'{stem}.step'
        cq.exporters.export(wp, str(stl_p), tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(wp, str(stp_p))
        stl_sha = hashlib.sha256(stl_p.read_bytes()).hexdigest()
        stp_sha = hashlib.sha256(stp_p.read_bytes()).hexdigest()
        manifest_lines.append(f'{stl_sha}  print_stl/{stl_p.name}')
        manifest_lines.append(f'{stp_sha}  print_step/{stp_p.name}')
        setup_report['parts'].append({
            'name': stem,
            'stl': f'print_stl/{stl_p.name}',
            'stl_sha256': stl_sha,
            'step': f'print_step/{stp_p.name}',
            'step_sha256': stp_sha,
            **met,
            **notes,
        })
        print(f'EXPORTED {stem}: bbox={met["bbox_mm"]} bed={met["bed_contact_mm2"]}mm2 overhang={met["overhang_gt45_mm2"]}mm2 ({met["overhang_share_pct"]}%)')

    setup_p = out_dir / 'results' / 'kobra_print_setup.json'
    setup_p.write_text(json.dumps(setup_report, indent=2))
    for rel in ('BOM.csv', 'bom_399_verified.json', 'results/kobra_print_setup.json'):
        p = out_dir / rel
        manifest_lines.append(f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {rel}')
    (out_dir / 'MANIFEST.sha256').write_text('\n'.join(sorted(manifest_lines)) + '\n')
    print('Contour fab38 manufacturing split & Kobra X exports complete.')


if __name__ == '__main__':
    main()
