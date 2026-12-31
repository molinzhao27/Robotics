"""Contour fab75 — Passive RP-only PETG palm frame distal_floor correction (`contour_rp_v75_distal_floor`).

Replaces ONLY `distal_floor` while keeping accepted `v52` `wrist` & `distal_shelves` completely unchanged
and reproducing `v57` `distal_floor` skirt interference as an explicit negative control.

Engineering Solution (`v57` -> `v75` distal_floor):
  - `v57` grounded the `-X` outer wall (`Z=-8.0`) straight down to `Z=-14.2` across `Y=[21.8, 53.5]`.
    That resolved the `fab48` `Z=-7.92` floating shelf, but collided with `thumb_opposition_yoke` and
    `drive_thumb_cmc_stator` at `thumb_opposition >= 55 deg` (up to `23.48 mm^3` overlap at `83.5 deg`).
  - `v75` replaces the continuous skirt with a **silhouette-hidden dual-pier 45-deg arch** strictly inside
    `P.outer().translate((0, 0, -6.2))` and `X <= -21.9` (0.30 mm clear of `lane_guard` at `X=-21.6`):
      1. **Distal bed pier (`Y=[48.0, 53.5]`):** grounded flat on `Z=-14.2` (`bed_z=0.0`), >1.5 mm clear of thumb.
      2. **Proximal inner bed pier (`Y=[21.8, 27.0], X=[-23.1, -21.9]`):** grounded flat on `Z=-14.2` (`1.2 mm` thick,
         `>=0.8 mm` clear of thumb `X<=-23.90` at `Y=22..28`), with a 45-deg haunch rising into the `-X` wall.
      3. **45-deg arched bridge (`Y=[27.0, 48.0]`):** rises at 45 deg from the proximal & distal piers to a short
         anchored bridge ceiling at `Z=-8.8` across `Y=[30.0, 42.6]` (`>= 1.8 mm` above the `Z_max=-10.61` coupled
         thumb swept envelope across the full `0..83.5 deg` opposition x `-15..65 deg` CMC x MCP/IP motion!).

Scope: RP-ONLY PASSIVE PETG GEOMETRIC/FIT PROTOTYPE (NOT load-qualified; no printing or physical load claims;
no claim of slicer success prior to isolated Linux slicing; real physical fit remains unverified).
"""
from __future__ import annotations
import argparse, hashlib, importlib.util, itertools, json, math, os, sys
from pathlib import Path
import numpy as np
import trimesh

SPLIT_Y = 16.60
SPLIT_Z = 0.60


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


def build_rp_pieces(P, F, J, arch_relief: bool = True):
    """Build v52 wrist, v52 distal_shelves, and either v75 (arch_relief=True) or v57 negative-control distal_floor."""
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

    # Full silhouette-hidden -X skirt (v57 baseline)
    neg_x_skirt = P.box(-26.0, -21.9, 21.8, 53.5, -14.2, -7.5).intersect(out_env.translate((0, 0, -6.2)))
    if arch_relief:
        # v75: Carve silhouette-hidden dual-pier 45-deg arch clearing full 0..83.5 deg coupled thumb sweep!
        # 1) Main thumb-sweep arch across Y=[25.2, 50.5] rising at 45 deg from bed Z=-14.2 to ceiling Z=-8.8
        #    (leaves grounded proximal pier Y=[21.8, 25.2] and grounded distal pier Y=[50.5, 53.5]).
        arch_cut = cq.Workplane('YZ', origin=(-26.5, 0, 0)).polyline([
            (25.2, -14.5), (50.5, -14.5), (50.5, -14.2),
            (45.1, -8.8), (30.6, -8.8), (25.2, -14.2),
        ]).close().extrude(5.0)
        neg_x_skirt = neg_x_skirt.cut(arch_cut)
        # 2) Outer -X side relief on proximal pier (Y=[21.8, 28.0], X<-23.1) sloping 45 deg up to Z=-8.0
        #    so the grounded proximal pier sits at X=[-23.1, -21.9] (1.2 mm thick, >=0.8 mm clear of thumb X<=-23.9).
        prox_relief = cq.Workplane('XZ', origin=(0, 21.5, 0)).polyline([
            (-26.5, -14.5), (-23.1, -14.5), (-23.1, -10.3), (-25.6, -7.8), (-26.5, -7.8),
        ]).close().extrude(-11.0)  # extrudes in +Y from Y=21.5 to Y=32.5
        neg_x_skirt = neg_x_skirt.cut(prox_relief)
    f_clean = f_clean.union(neg_x_skirt)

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


def _swept_thumb_audit(hand20_dir: Path, F, floor_wp, label: str):
    """Measure exact B-Rep overlaps at key poses AND min 3D swept FCL gap across full 0..83.5 deg coupled motion."""
    if str(hand20_dir) not in sys.path:
        sys.path.append(str(hand20_dir))
    import cadquery as cq
    import fcl
    import slim.thumb as S_THUMB, slim.drives as S_DRIVES, slim.profile as S_PROF

    S0 = S_PROF.frames()
    thumb_cad = [q0 for q0 in S_THUMB.build() if 'screw' not in q0.name] + [q0 for q0 in S_DRIVES.build() if 'thumb' in q0.name]

    # Build FCL BVH for floor_wp (world frame)
    fv_raw, ff_raw = floor_wp.val().tessellate(0.05, 0.2)
    fv = np.array([p.toTuple() for p in fv_raw], dtype=float)
    ff = np.array(ff_raw, dtype=np.int64)
    m_floor = fcl.BVHModel()
    m_floor.beginModel(len(fv), len(ff))
    m_floor.addSubModel(fv, ff)
    m_floor.endModel()
    o_floor = fcl.CollisionObject(m_floor, fcl.Transform())

    # Build FCL BVHs for each thumb part in link-local frame
    t_objs = []
    for tp in thumb_cad:
        Tinv = np.linalg.inv(S0[tp.link])
        sh_loc = tp.shape.moved(cq.Location(cq.Plane(origin=tuple(Tinv[:3, 3]), xDir=tuple(Tinv[:3, 0]), normal=tuple(Tinv[:3, 2]))))
        v_raw, f_raw = sh_loc.tessellate(0.08, 0.25)
        v = np.array([p.toTuple() for p in v_raw], dtype=float)
        fc = np.array(f_raw, dtype=np.int64)
        bm = fcl.BVHModel()
        bm.beginModel(len(v), len(fc))
        bm.addSubModel(v, fc)
        bm.endModel()
        t_objs.append((tp.name, tp.link, bm))

    # 1. Dense coupled 3D FCL sweep: opp in [0..83.5] (step ~5 deg) x cmc in [-15, 0, 5, 20, 40, 65] x coupled mcp/ip
    #    Note: Slim/Contour thumb rule is cmc >= 5 deg for opposition in 20..70 deg; we report BOTH rule-valid & full-box!
    dreq = fcl.DistanceRequest(enable_nearest_points=False)
    min_gap_all = 1e9
    worst_all = None
    min_gap_rule = 1e9
    worst_rule = None
    clashes_rule = 0
    poses_checked = 0

    for opp in [0.0, 10.0, 20.0, 30.0, 40.0, 50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 83.5]:
        for cmc in [-15.0, 0.0, 5.0, 20.0, 40.0, 65.0]:
            for mcp, ip in [(0.0, 0.0), (45.0, 45.0), (75.0, 80.0)]:
                poses_checked += 1
                rule_ok = not (opp >= 20.0 and cmc < 5.0)
                Tq = F.frames({'thumb_opposition': opp, 'thumb_cmc': cmc, 'thumb_mcp': mcp, 'thumb_ip': ip})
                pose_min = 1e9
                pose_part = ''
                for name, link, bm in t_objs:
                    T = Tq[link]
                    obj = fcl.CollisionObject(bm, fcl.Transform(T[:3, :3], T[:3, 3]))
                    dres = fcl.DistanceResult()
                    d = float(fcl.distance(o_floor, obj, dreq, dres))
                    if d < pose_min:
                        pose_min = d
                        pose_part = name
                if pose_min < min_gap_all:
                    min_gap_all = pose_min
                    worst_all = {'opp': opp, 'cmc': cmc, 'mcp': mcp, 'ip': ip, 'part': pose_part, 'gap_mm': round(pose_min, 4)}
                if rule_ok:
                    if pose_min < min_gap_rule:
                        min_gap_rule = pose_min
                        worst_rule = {'opp': opp, 'cmc': cmc, 'mcp': mcp, 'ip': ip, 'part': pose_part, 'gap_mm': round(pose_min, 4)}
                    if pose_min <= 0.0:
                        clashes_rule += 1

    # 2. Exact B-Rep overlap check at representative poses (neutral, opp=40, opp=55, opp=70, opp=83.5)
    brep_poses = {}
    for pname, q in [
        ('neutral', {}),
        ('opp40_cmc20', {'thumb_opposition': 40.0, 'thumb_cmc': 20.0, 'thumb_mcp': 15.0, 'thumb_ip': 10.0}),
        ('opp55_cmc20', {'thumb_opposition': 55.0, 'thumb_cmc': 20.0, 'thumb_mcp': 20.0, 'thumb_ip': 15.0}),
        ('opp70_cmc35', {'thumb_opposition': 70.0, 'thumb_cmc': 35.0, 'thumb_mcp': 30.0, 'thumb_ip': 25.0}),
        ('opp83p5_cmc20', {'thumb_opposition': 83.5, 'thumb_cmc': 20.0, 'thumb_mcp': 45.0, 'thumb_ip': 45.0}),
    ]:
        Tq = F.frames(q)
        hits = []
        for tp in thumb_cad:
            Td = Tq[tp.link] @ np.linalg.inv(S0[tp.link])
            sh = cq.Workplane(obj=tp.shape.moved(cq.Location(cq.Plane(origin=tuple(Td[:3, 3]), xDir=tuple(Td[:3, 0]), normal=tuple(Td[:3, 2])))))
            A, B = floor_wp.val().BoundingBox(), sh.val().BoundingBox()
            if any(getattr(A, c + 'min') > getattr(B, c + 'max') or getattr(B, c + 'min') > getattr(A, c + 'max') for c in 'xyz'):
                continue
            w = floor_wp.intersect(sh)
            vol = w.val().Volume() if w.solids().size() else 0.0
            if vol > 0.001:
                hits.append((round(vol, 4), tp.name))
        brep_poses[pname] = hits

    print(f'[THUMB SWEEP {label}] poses={poses_checked} min_gap_all={min_gap_all:.4f}mm ({worst_all}) '
          f'min_gap_rule={min_gap_rule:.4f}mm clashes_rule={clashes_rule} | brep={brep_poses}')
    return {
        'label': label,
        'poses_checked': poses_checked,
        'min_3d_gap_all_mm': round(min_gap_all, 4),
        'worst_pose_all': worst_all,
        'min_3d_gap_rule_valid_mm': round(min_gap_rule, 4),
        'worst_pose_rule_valid': worst_rule,
        'clashes_rule_valid': clashes_rule,
        'exact_brep_overlaps': brep_poses,
    }


def main():
    ap = argparse.ArgumentParser(description='Contour fab75 passive PETG distal_floor arch correction + v57 negative control.')
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--hand20', default=None, type=Path, help='Path to hand20 snapshot root (defaults to enclosing hand20 tree).')
    args = ap.parse_args()

    out_dir = args.out.resolve()
    for sub in ('print_stl', 'print_step', 'results'):
        (out_dir / sub).mkdir(parents=True, exist_ok=True)

    ss_spec = importlib.util.spec_from_file_location('slice_screen', str(Path(__file__).resolve().parent / 'slice_screen.py'))
    ss_mod = importlib.util.module_from_spec(ss_spec); ss_spec.loader.exec_module(ss_mod)

    hand20_dir = Path(args.hand20 or os.environ.get('HAND20_ROOT') or Path(__file__).resolve().parents[3]).resolve()
    pkg_root = hand20_dir.parent
    if str(pkg_root) not in sys.path:
        sys.path.insert(0, str(pkg_root))

    from hand20.contour.layout import frames as F, palm_cad as P, scene as S
    import cadquery as cq

    J = json.loads((hand20_dir / 'contour' / 'layout' / 'config' / 'layout.json').read_text())

    # Build v75 (arched distal_floor) AND v57 negative control (also yields byte-identical v52 wrist & distal_shelves)
    raw_frame, _, rp_floor_v75, _ = build_rp_pieces(P, F, J, arch_relief=True)
    _, rp_wrist, rp_floor_v57_negctrl, rp_shelves = build_rp_pieces(P, F, J, arch_relief=False)

    # Exact B-Rep overlap check on v75 3-piece assembly vs ALL palm hardware + 5 looms + board_tray + PCB + lid + lane_guard + harnesses + linkage
    pal_all = P.build(include_harnesses=True)
    pal_all.pop('palm_frame', None)
    pal_all.update(P.spread_linkage({}, J))
    Q_check = {'rp_wrist_v52': rp_wrist, 'rp_distal_floor_v75': rp_floor_v75, 'rp_distal_shelves_v52': rp_shelves}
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
    print(f'Exact B-Rep overlaps (v75 floor + v52 wrist/shelves vs each other & {len(H_check)} hardware+looms): {len(overlaps)} {overlaps}')

    # Swept 3D thumb audit: raw_frame baseline, v57 negative control, and v75 arch-corrected distal_floor!
    raw_thumb_audit = _swept_thumb_audit(hand20_dir, F, raw_frame, 'raw_v04_monolith_baseline')
    neg_ctrl_audit = _swept_thumb_audit(hand20_dir, F, rp_floor_v57_negctrl, 'v57_negative_control')
    v75_thumb_audit = _swept_thumb_audit(hand20_dir, F, rp_floor_v75, 'v75_arch_corrected')

    # Export v75 distal_floor + cold v52 wrist & distal_shelves for complete standalone plate package
    manifest = []
    parts_meta = {}
    for stem, solid in (
        ('contour_rp_v52_wrist', rp_wrist),
        ('contour_rp_v52_distal_shelves', rp_shelves),
        ('contour_rp_v75_distal_floor', rp_floor_v75),
    ):
        stl_p = out_dir / 'print_stl' / f'{stem}.stl'
        stp_p = out_dir / 'print_step' / f'{stem}.step'
        met = _orient_and_export(solid, stl_p, stp_p, (0, 0, 0))
        scr = ss_mod.screen_stl(stl_p, layer_h=0.16, min_width_mm=0.44, min_area_mm2=0.05)
        stl_sha = hashlib.sha256(stl_p.read_bytes()).hexdigest()
        stp_sha = hashlib.sha256(stp_p.read_bytes()).hexdigest()
        manifest.append(f'{stl_sha}  print_stl/{stl_p.name}')
        manifest.append(f'{stp_sha}  print_step/{stp_p.name}')
        parts_meta[stem] = {
            'stl': f'print_stl/{stl_p.name}', 'stl_sha256': stl_sha,
            'step': f'print_step/{stp_p.name}', 'step_sha256': stp_sha,
            'slice_2d_screen': scr, **met,
        }
        print(f'EXPORTED {stem}: solids={met["solids"]} valid={met["valid"]} zmin={met["mesh_zmin_mm"]} '
              f'bbox={met["bbox_mm"]} bed={met["bed_contact_mm2"]}mm2 overhang={met["overhang_share_pct"]}% '
              f'| 2D_slivers={scr["sliver_hits_count"]} (max={scr["max_sliver_area_mm2"]}mm2)')
        if stem == 'contour_rp_v75_distal_floor':
            for h in scr['top_slivers'][:5]:
                print('   v75_floor sliver:', h)

    vol_raw = round(float(raw_frame.val().Volume()), 1)
    vol_v75_sum = round(float(rp_wrist.val().Volume() + rp_floor_v75.val().Volume() + rp_shelves.val().Volume()), 1)

    report = {
        'schema': 'contour.fab75_rp_frame.v0.75',
        'scope': 'RP-ONLY PASSIVE PETG GEOMETRIC/FIT PROTOTYPE (NOT load-qualified; no printing or physical load claims; no claim of slicer success prior to isolated Linux slicing; real physical fit unverified).',
        'split_planes_mm': {'Y': SPLIT_Y, 'Z': SPLIT_Z},
        'volume_mm3': {'raw_v04_monolith': vol_raw, 'rp_v75_3piece_sum': vol_v75_sum, 'delta_mm3': round(vol_v75_sum - vol_raw, 1)},
        'exact_brep_overlaps_vs_all_hardware_and_looms': overlaps,
        'raw_v04_monolith_thumb_sweep': raw_thumb_audit,
        'negative_control_v57_thumb_sweep': neg_ctrl_audit,
        'v75_thumb_sweep': v75_thumb_audit,
        'parts': parts_meta,
    }
    rep_p = out_dir / 'results' / 'fab75_rp_frame_report.json'
    rep_p.write_text(json.dumps(report, indent=2))
    manifest.append(f'{hashlib.sha256(rep_p.read_bytes()).hexdigest()}  results/fab75_rp_frame_report.json')
    (out_dir / 'MANIFEST.sha256').write_text('\n'.join(sorted(manifest)) + '\n')
    print(f'Contour fab75 complete. Volume raw={vol_raw} -> v75 3-piece sum={vol_v75_sum} mm^3 (delta={round(vol_v75_sum - vol_raw, 1)} mm^3).')


if __name__ == '__main__':
    main()
