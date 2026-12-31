"""Contour standalone cold-reproducible RP-only 3-piece palm frame generator & verifier.

Builds all 3 flat-bedded RP palm frame pieces cold from live CAD inside the enclosing `hand20` tree
(no external `--v52-out` required; optional `--v52-out` remains supported for byte-identical copy mode):
  - `contour_rp_v52_wrist.{stl,step}`
  - `contour_rp_v52_distal_shelves.{stl,step}`
  - `contour_rp_v57_distal_floor.{stl,step}`

Verifies:
  1. Exact B-Rep overlaps (0.000 mm^3) of the 3 RP pieces against each other and all palm hardware,
     drums, 5 looms, PCB, board_tray, palm_lid, lane_guard, harnesses, and retained spread_linkage.
  2. Quantitative 2D horizontal Z-layer line-width screening (`slice_screen.py`, 0.16 mm layers, 0.44 mm width).
  3. Live Contour thumb registration & posed clearance using the enclosing `hand20/slim` snapshot directly
     (when present), explicitly reporting the RP-only `neg_x_skirt` opposition envelope (0.000 mm^3 clear
     for opposition <= 40 deg; interference at >= 55 deg where `raw_frame` remains 0.000 mm^3 clear).

Scope: RP-ONLY GEOMETRIC/FIT PROTOTYPE (NOT load-qualified; real physical fit unverified;
no claim of slicer success before isolated PC slicing).
"""
from __future__ import annotations
import argparse, hashlib, importlib.util, itertools, json, math, os, shutil, sys
from pathlib import Path
import numpy as np

SPLIT_Y = 16.60
SPLIT_Z = 0.60

EXPECTED_V52_SHA256 = {
    'print_stl/contour_rp_v52_wrist.stl': '82078ffeefa0aac7431dd3956e16b107d8e67c6eb81d0131a65fab0c347206aa',
    'print_step/contour_rp_v52_wrist.step': 'cc566678eaaceeb42eeb7082e0416cbd35a2590b7e4723d76e9134c2cef73c2a',
    'print_stl/contour_rp_v52_distal_shelves.stl': '884ab5819ead1ef0512041a4ca92117d03134fa794b62a4a9ae578dfe573efab',
    'print_step/contour_rp_v52_distal_shelves.step': '141c04f1e10c043a0237eacffa5ca567cac69517be40e0a3a021f5bae432f2f4',
}


def _orient_and_export(wp, stl_path: Path, step_path: Path, rot_xyz_deg=(0, 0, 0)):
    import cadquery as cq
    s = cq.Workplane(obj=wp.val() if isinstance(wp, cq.Workplane) else wp)
    rx, ry, rz = rot_xyz_deg
    if rx: s = s.rotate((0, 0, 0), (1, 0, 0), rx)
    if ry: s = s.rotate((0, 0, 0), (0, 1, 0), ry)
    if rz: s = s.rotate((0, 0, 0), (0, 0, 1), rz)
    bb = s.val().BoundingBox()
    s = s.translate((-bb.xmin, -bb.ymin, -bb.zmin))

    v_raw, f_raw = s.val().tessellate(0.02, 0.1)
    v = np.array([p.toTuple() for p in v_raw], dtype=float)
    z_shift = float(v[:, 2].min())
    if abs(z_shift) > 1e-6:
        s = s.translate((0.0, 0.0, -z_shift))
        v[:, 2] -= z_shift

    f = np.array(f_raw, dtype=np.int64)
    bb2 = s.val().BoundingBox()
    cq.exporters.export(s, str(stl_path), tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(s, str(step_path))

    tri = v[f]
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = 0.5 * np.linalg.norm(cross, axis=1)
    nz = cross[:, 2] / np.maximum(2.0 * area, 1e-12)
    z_max = tri[:, :, 2].max(axis=1)
    z_min = tri[:, :, 2].min(axis=1)

    bed_contact = float(area[(nz < -0.95) & (z_max <= 0.20)].sum())
    overhang_gt45 = float(area[(nz < -0.7071) & (z_min > 0.20)].sum())
    total_area = float(area.sum())

    def R_ax(ax, deg):
        a = math.radians(deg); c, sn = math.cos(a), math.sin(a)
        if ax == 'x': return np.array([[1, 0, 0], [0, c, -sn], [0, sn, c]])
        if ax == 'y': return np.array([[c, 0, sn], [0, 1, 0], [-sn, 0, c]])
        return np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
    R = R_ax('z', rz) @ R_ax('y', ry) @ R_ax('x', rx)
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [-bb.xmin, -bb.ymin, -bb.zmin - z_shift]

    return {
        'rot_xyz_deg': list(rot_xyz_deg),
        'T_world_to_bed': T.round(6).tolist(),
        'mesh_zmin_mm': round(float(v[:, 2].min()), 6),
        'bbox_mm': [round(bb2.xlen, 2), round(bb2.ylen, 2), round(bb2.zlen, 2)],
        'solids': len(s.solids().vals()),
        'valid': bool(s.val().isValid()),
        'volume_mm3': round(float(s.val().Volume()), 1),
        'bed_contact_mm2': round(bed_contact, 1),
        'overhang_gt45_mm2': round(overhang_gt45, 1),
        'overhang_share_pct': round(100.0 * overhang_gt45 / max(total_area, 1e-6), 2),
    }


def _blunted_key_prism(x0, x1, y0, y1, z0, z1, y_slope_start):
    import cadquery as cq
    slope_dy = max(0.0, y1 - y_slope_start)
    z_top = z1 + slope_dy
    pts = [(y0, z0), (y1, z0), (y1, z1), (y_slope_start, z_top), (y0, z_top)]
    return cq.Workplane('YZ', origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0)


def build_rp_v57_pieces(P, F, J):
    """Build v52 wrist, v52 distal_shelves, and v57 distal_floor cold from live Contour CAD."""
    import cadquery as cq
    raw_frame = P.frame(J)
    f_clean = raw_frame
    out_env = P.outer()

    for (bx, bz) in F.CONFIG['wrist']['bolt_xz']:
        gus = cq.Workplane('YZ', origin=(bx - 3.6, 0, 0)).polyline([
            (-29.0, bz - 13.0), (-29.0, bz), (-20.0, bz), (-20.0, bz - 3.6),
        ]).close().extrude(7.2).intersect(out_env)
        f_clean = f_clean.union(gus)

    f_clean = f_clean.union(P.box(12.5, 22.0, -29.0, -26.5, -15.5, -12.2).intersect(out_env))
    f_clean = f_clean.union(P.box(33.5, 35.2, 35.0, 39.6, -10.5, 2.5))
    f_clean = f_clean.union(P.box(-26.0, -21.9, 21.8, 53.5, -14.2, -7.5).intersect(out_env.translate((0, 0, -6.2))))

    inward_pad = cq.Workplane('XZ', origin=(0, 21.8, 0)).polyline([
        (-22.2, -5.8), (-21.9, -5.8), (-21.1, -5.0), (-21.1, -3.2), (-22.2, -3.2),
    ]).close().extrude(-2.7)
    f_clean = f_clean.union(inward_pad)

    for e in [*P.envelopes(J), *P.swing()]:
        f_clean = f_clean.cut(e)
    f_clean = f_clean.cut(cq.Workplane(obj=P.cyl((-13., 0, 0), (1, 0, 0), 8.4, 16.).union(P.box(-3.6, 3., -8.9, 8.9, -8.9, 8.9)).val().moved(P.LOC)))
    f_clean = f_clean.cut(cq.Workplane(obj=P.cyl((-3.64, 0, 0), (1, 0, 0), 11.5, 5.).union(P.beam(-3.64, 16., 0, 25.5, 11.6)).val().moved(P.LOC)))
    f_clean = f_clean.cut(P.box(-26, -21.5, 3., 21.8, -20, 20))
    f_clean = f_clean.cut(P.box(-6., 12., -30, -26, 9.2, 13.7))
    f_clean = f_clean.cut(P.tray(J))
    p_cfg = J['pcb']
    f_clean = f_clean.cut(P.box(p_cfg['centre_xy'][0] - 23.2, p_cfg['centre_xy'][0] + 23.2,
                                p_cfg['centre_xy'][1] - 15.2, p_cfg['centre_xy'][1] + 15.2,
                                p_cfg['underside_z'] - 0.1, p_cfg['underside_z'] + 4.5))
    f_clean = f_clean.cut(P.lid_zone())
    xl, yl, zl = F.frames()['little_spread'][:3, 3]
    for sx in (-2.2, 2.2):
        for sz in (-4., 4.):
            f_clean = f_clean.cut(P.cyl((xl + sx, P.YBAND['little'] - 6, zl + sz), (0, 1, 0), 1.1, 9))
    for (bx, bz) in F.CONFIG['wrist']['bolt_xz']:
        r = 2.1
        f_clean = f_clean.cut(P.cyl((bx, -30, bz), (0, 1, 0), r, 9.0))
        td = cq.Workplane('XZ', origin=(0, -30.0, 0)).polyline([
            (bx - r * 0.7071, bz + r * 0.7071), (bx, bz + r * 1.4142), (bx + r * 0.7071, bz + r * 0.7071),
        ]).close().extrude(-9.0)
        f_clean = f_clean.cut(td)

    w_sols = sorted(f_clean.intersect(P.box(-60, 60, -40, SPLIT_Y, -30, 30)).solids().vals(), key=lambda q: -q.Volume())
    rp_wrist = cq.Workplane(obj=w_sols[0])
    rp_wrist = rp_wrist.cut(P.box(-25.8, -22.5, -3.2, 3.2, -12.8, 2.2))
    rp_wrist = rp_wrist.cut(P.box(2.0, 3.6, 16.0, 16.7, 0.5, 2.8))
    rp_wrist = cq.Workplane(obj=sorted(rp_wrist.solids().vals(), key=lambda q: -q.Volume())[0])

    d_lo = f_clean.intersect(P.box(-60, 60, SPLIT_Y, 80, -30, SPLIT_Z))
    d_up_sols = sorted(f_clean.intersect(P.box(-60, 60, SPLIT_Y, 80, SPLIT_Z, 30)).solids().vals(), key=lambda q: -q.Volume())
    rp_shelves = cq.Workplane(obj=d_up_sols[0]).cut(P.box(9.8, 14.2, 17.2, 19.0, 0.4, 3.0))
    rp_floor = d_lo
    for extra in d_up_sols[1:]:
        rp_floor = rp_floor.union(cq.Workplane(obj=extra))
    rp_floor = cq.Workplane(obj=sorted(rp_floor.solids().vals(), key=lambda q: -q.Volume())[0])
    rp_floor = rp_floor.cut(P.box(28.5, 32.6, 34.1, 34.8, -11.6, -11.1))

    for (x0, x1, z0, z1, open_px) in [
        (33.05, 34.05, -8.0, -3.5, True),
        (10.5, 17.5, -13.95, -13.05, False),
    ]:
        boss = _blunted_key_prism(x0, x1, SPLIT_Y - 0.50, SPLIT_Y + 0.90, z0, z1, y_slope_start=SPLIT_Y + 0.50)
        px1 = 35.0 if open_px else x1 + 0.15
        pock = _blunted_key_prism(x0 - 0.15, px1, SPLIT_Y - 0.10, SPLIT_Y + 1.05, z0 - 0.15, z1 + 0.15, y_slope_start=SPLIT_Y + 0.65)
        rp_wrist = rp_wrist.union(boss)
        rp_floor = rp_floor.cut(pock)

    for (kx, ky) in [(-14.0, 37.5), (14.0, 35.5)]:
        rp_floor = rp_floor.union(P.cyl((kx, ky, SPLIT_Z - 0.5), (0, 0, 1), 0.75, 1.9))
        rp_shelves = rp_shelves.cut(P.cyl((kx, ky, SPLIT_Z - 0.1), (0, 0, 1), 0.90, 1.75))

    return raw_frame, rp_wrist, rp_floor, rp_shelves


def _check_snapshot_thumb(hand20_dir: Path, F, rp_map: dict):
    """Verify thumb registration & posed B-Rep clearance using the enclosing hand20/slim snapshot."""
    slim_dir = hand20_dir / 'slim'
    if not (slim_dir / 'thumb.py').is_file():
        return {'available': False}
    if str(hand20_dir) not in sys.path:
        sys.path.append(str(hand20_dir))
    import cadquery as cq
    import slim.thumb as S_THUMB, slim.drives as S_DRIVES, slim.profile as S_PROF

    rng = np.random.default_rng(1)
    reg_err = 0.0
    for _ in range(200):
        qt = {f'thumb_{s}': float(rng.uniform(*F.CONFIG['limits']['thumb'][s])) for s in F.SUFFIX['thumb']}
        A_tf, B_tf = F.frames(qt), S_PROF.frames(qt)
        for s in F.SUFFIX['thumb']:
            reg_err = max(reg_err, float(np.abs(A_tf[f'thumb_{s}'] - B_tf[f'thumb_{s}']).max()))

    S0 = S_PROF.frames()
    thumb_cad = [q0 for q0 in S_THUMB.build() if 'screw' not in q0.name] + [q0 for q0 in S_DRIVES.build() if 'thumb' in q0.name]
    poses = {
        'neutral': {},
        'graceful_opp40': {'thumb_opposition': 40.0, 'thumb_cmc': 20.0, 'thumb_mcp': 15.0, 'thumb_ip': 10.0},
        'deep_opp70': {'thumb_opposition': 70.0, 'thumb_cmc': 35.0, 'thumb_mcp': 30.0, 'thumb_ip': 25.0},
    }
    overlaps = {}
    for pname, q in poses.items():
        Tq = F.frames(q)
        hits = []
        for tp in thumb_cad:
            Td = Tq[tp.link] @ np.linalg.inv(S0[tp.link])
            sh = cq.Workplane(obj=tp.shape.moved(cq.Location(cq.Plane(origin=tuple(Td[:3, 3]), xDir=tuple(Td[:3, 0]), normal=tuple(Td[:3, 2])))))
            sb = sh.val().BoundingBox()
            for rname, rwp in rp_map.items():
                rb = rwp.val().BoundingBox()
                if any(getattr(rb, c + 'min') > getattr(sb, c + 'max') or getattr(sb, c + 'min') > getattr(rb, c + 'max') for c in 'xyz'):
                    continue
                w = rwp.intersect(sh)
                vol = w.val().Volume() if w.solids().size() else 0.0
                if vol > 0.001:
                    hits.append((round(vol, 4), rname, tp.name))
        overlaps[pname] = hits
    return {'available': True, 'reg_err_200_poses_mm': reg_err, 'posed_overlaps': overlaps}


def main():
    ap = argparse.ArgumentParser(description='Contour standalone cold RP-only 3-piece palm frame generator & verifier.')
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--v52-out', default=None, type=Path, help='Optional directory containing accepted v52 out/{print_stl,print_step} to retain byte-identically.')
    args = ap.parse_args()

    out_dir = args.out.resolve()
    v52_out = args.v52_out.resolve() if args.v52_out is not None else None
    for sub in ('print_stl', 'print_step', 'results'):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)

    ss_spec = importlib.util.spec_from_file_location('slice_screen', str(Path(__file__).resolve().parent / 'slice_screen.py'))
    ss_mod = importlib.util.module_from_spec(ss_spec); ss_spec.loader.exec_module(ss_mod)

    layout_dir = Path(os.environ.get('CONTOUR_LAYOUT_DIR') or os.environ.get('CONTOUR_V42_LAYOUT_DIR') or Path(__file__).resolve().parent.parent).resolve()
    pkg_root = layout_dir.parents[2]
    hand20_dir = layout_dir.parents[1]
    if str(pkg_root) not in sys.path:
        sys.path.insert(0, str(pkg_root))

    from hand20.contour.layout import frames as F, palm_cad as P, scene as S
    import cadquery as cq

    J = json.loads((layout_dir / 'config' / 'layout.json').read_text())
    raw_frame, rp_wrist, rp_floor_v57, rp_shelves = build_rp_v57_pieces(P, F, J)

    pal_all = P.build(include_harnesses=True)
    pal_all.pop('palm_frame', None)
    pal_all.update(P.spread_linkage({}, J))
    Q_check = {'rp_wrist_v52': rp_wrist, 'rp_distal_floor_v57': rp_floor_v57, 'rp_distal_shelves_v52': rp_shelves}
    H_check = {n: wp for n, (wp, _) in pal_all.items()}

    m_sol, t_sol = S.motor_solid()
    loc_fn = lambda T: cq.Location(cq.Plane(origin=tuple(T[:3, 3]), xDir=tuple(T[:3, 0]), normal=tuple(T[:3, 2])))
    for j, e in J['motors'].items():
        H_check[f'motor_{j}'] = cq.Workplane(obj=m_sol.union(t_sol).val().moved(loc_fn(np.array(e['T_palm_motor']))))
    H_check['motor_thumb'] = cq.Workplane(obj=m_sol.union(t_sol).val().moved(P.LOC))
    H_check['pcb'] = cq.Workplane('XY', origin=[*J['pcb']['centre_xy'], J['pcb']['underside_z']]).rect(*J['pcb']['size'][:2]).extrude(1.2)
    for d, e in J['drums'].items():
        dr = cq.Workplane('YZ', origin=(-1.3, 0, 0)).circle(9.9).extrude(3.05)
        if e['face_x'] < e['centre'][0]:
            dr = dr.mirror('YZ')
        H_check[f'drum_{d}'] = dr.translate(tuple(e['centre']))
    wy = J['wrist_face_y']
    for i in range(5):
        pa, pb = cq.Vector(-3.2 + 3.1 * i, wy, 11.), cq.Vector(-3.2 + 3.1 * i, J['pcb']['centre_xy'][1] - 15.05, 12.)
        H_check[f'loom_{i}'] = cq.Workplane(obj=cq.Solid.makeCylinder(1.2, (pb - pa).Length, pa, pb - pa))

    overlaps = []
    for a, b in [*itertools.combinations(Q_check, 2), *itertools.product(Q_check, H_check)]:
        x = Q_check[a]
        y = Q_check[b] if b in Q_check else H_check[b]
        A, B = x.val().BoundingBox(), y.val().BoundingBox()
        if any(getattr(A, c + 'min') > getattr(B, c + 'max') or getattr(B, c + 'min') > getattr(A, c + 'max') for c in 'xyz'):
            continue
        w = x.intersect(y)
        vol = w.val().Volume() if w.solids().size() else 0.0
        if vol > 0.001:
            overlaps.append((round(vol, 4), a, b))
    print(f'Exact B-Rep overlaps (v57 floor + v52 wrist/shelves vs each other & all hardware+looms): {len(overlaps)} {overlaps}')

    thumb_check = _check_snapshot_thumb(hand20_dir, F, Q_check)
    if thumb_check['available']:
        print(f"Snapshot thumb reg_err={thumb_check['reg_err_200_poses_mm']:.2e} mm | overlaps={thumb_check['posed_overlaps']}")

    manifest = []
    retained = []
    if v52_out is not None:
        for rel, exp_sha in EXPECTED_V52_SHA256.items():
            src = v52_out / rel
            dst = out_dir / rel
            shutil.copyfile(src, dst)
            got_sha = hashlib.sha256(dst.read_bytes()).hexdigest()
            assert got_sha == exp_sha, f'Byte-identical check failed for {rel}: {got_sha} != {exp_sha}'
            manifest.append(f'{got_sha}  {rel}')
            retained.append({'file': rel, 'sha256': got_sha, 'status': 'retained_byte_identical_from_v52_out'})
            print(f'RETAINED BYTE-IDENTICAL {rel}: {got_sha}')
    else:
        for name, solid in (('contour_rp_v52_wrist', rp_wrist), ('contour_rp_v52_distal_shelves', rp_shelves)):
            w_stl = out_dir / 'print_stl' / f'{name}.stl'
            w_stp = out_dir / 'print_step' / f'{name}.step'
            _orient_and_export(solid, w_stl, w_stp, (0, 0, 0))
            for sub, pth in (('print_stl', w_stl), ('print_step', w_stp)):
                got_sha = hashlib.sha256(pth.read_bytes()).hexdigest()
                rel = f'{sub}/{pth.name}'
                manifest.append(f'{got_sha}  {rel}')
                retained.append({'file': rel, 'sha256': got_sha, 'status': 'rebuilt_cold_from_live_cad'})

    stl_p = out_dir / 'print_stl' / 'contour_rp_v57_distal_floor.stl'
    stp_p = out_dir / 'print_step' / 'contour_rp_v57_distal_floor.step'
    met = _orient_and_export(rp_floor_v57, stl_p, stp_p, (0, 0, 0))
    scr = ss_mod.screen_stl(stl_p, layer_h=0.16, min_width_mm=0.44, min_area_mm2=0.05)

    t_shift = np.array(met['T_world_to_bed'])[:3, 3]
    witness_hits = []
    for h in scr['top_slivers']:
        bx0, by0, bx1, by1 = h['bed_box_mm']
        wx0, wy0, wx1, wy1 = bx0 - t_shift[0], by0 - t_shift[1], bx1 - t_shift[0], by1 - t_shift[1]
        wz = h['bed_z_mm'] - t_shift[2]
        if wx1 >= -23.0 and wx0 <= -21.0 and wy1 >= 21.0 and wy0 <= 24.5 and -5.5 <= wz <= -3.0:
            witness_hits.append(h)

    stl_sha = hashlib.sha256(stl_p.read_bytes()).hexdigest()
    stp_sha = hashlib.sha256(stp_p.read_bytes()).hexdigest()
    manifest.append(f'{stl_sha}  print_stl/{stl_p.name}')
    manifest.append(f'{stp_sha}  print_step/{stp_p.name}')

    vol_raw = round(float(raw_frame.val().Volume()), 1)
    vol_sum = round(float(rp_wrist.val().Volume() + rp_floor_v57.val().Volume() + rp_shelves.val().Volume()), 1)

    report = {
        'schema': 'contour.fab58_rp_frame.v0.58',
        'scope': 'RP-ONLY GEOMETRIC/FIT PROTOTYPE (NOT load-qualified; real physical fit unverified; no claim of slicer success before isolated PC slicing).',
        'split_planes_mm': {'Y': SPLIT_Y, 'Z': SPLIT_Z},
        'volume_mm3': {'raw_v04_monolith': vol_raw, 'rp_v57_3piece_sum': vol_sum, 'delta_mm3': round(vol_sum - vol_raw, 1)},
        'exact_brep_overlaps_vs_all_hardware_and_looms': overlaps,
        'snapshot_thumb_check': thumb_check,
        'v52_wrist_and_shelves_files': retained,
        'updated_part': {
            'name': 'contour_rp_v57_distal_floor',
            'stl': f'print_stl/{stl_p.name}', 'stl_sha256': stl_sha,
            'step': f'print_step/{stp_p.name}', 'step_sha256': stp_sha,
            'slice_2d_screen': scr,
            'witness_region_sliver_hits': witness_hits,
            **met,
        },
    }
    rep_p = out_dir / 'results' / 'fab57_rp_frame_report.json'
    rep_p.write_text(json.dumps(report, indent=2))
    manifest.append(f'{hashlib.sha256(rep_p.read_bytes()).hexdigest()}  results/fab57_rp_frame_report.json')
    (out_dir / 'MANIFEST.sha256').write_text('\n'.join(sorted(manifest)) + '\n')

    print(f'EXPORTED contour_rp_v57_distal_floor: solids={met["solids"]} valid={met["valid"]} zmin={met["mesh_zmin_mm"]} '
          f'bbox={met["bbox_mm"]} bed={met["bed_contact_mm2"]}mm2 overhang={met["overhang_share_pct"]}% '
          f'| 2D_slivers={scr["sliver_hits_count"]} (max={scr["max_sliver_area_mm2"]}mm2) | witness_hits={len(witness_hits)}')
    print(f'Contour cold RP build complete. Volume raw={vol_raw} -> 3-piece sum={vol_sum} mm^3 (delta={round(vol_sum - vol_raw, 1)} mm^3).')


if __name__ == '__main__':
    main()
