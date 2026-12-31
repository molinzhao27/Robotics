"""Portable fast verification suite for HAND20 Contour metal & V3 anatomical half-pointy hard tips.

No hardcoded machine/user paths. Resolves Contour root via $CONTOUR_ROOT or ancestor search.
Optional peer verification paths:
  - $GLOVE_LIMITS_JSON : path to glove v3 hard_tip_profile_limits.json
  - $CABLE_C02_DIR     : path to contour/cable c0.2 package (with src/parts.py)
  - $GEARS_DIR         : path to contour/gears package (with miter.py)
"""
from __future__ import annotations
import itertools, json, os, sys, time, types
from pathlib import Path
import cadquery as cq
import fcl
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from .base import CONTOUR, FINGERS, HERE, LAYOUT, PROFILE, box, cyl
from .metal import (BORE, EAR_REAR, LATERAL_LEAN_LOCAL, SEAT, Y_SPLIT, corners,
                    digit, foot_screws, rod_pin, tip_station)
from .cache import load_digit, load_thumb_tip
from .adapter import hand_bodies

DENSITY = {
    '7075-T6': 2.81e-3,
    '17-4PH H900': 7.75e-3,
    'PA12-MJF': 1.01e-3,
    'PA12': 1.01e-3,
    'bronze-PTFE': 8.40e-3,
    'hardened steel': 7.85e-3,
}


def sdist(a: cq.Shape, b: cq.Shape) -> float:
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    return float(d.Value()) if d.IsDone() else -1.0


def _bvh(v, f):
    m = fcl.BVHModel()
    m.beginModel(len(v), len(f))
    m.addSubModel(np.asarray(v, float), np.asarray(f, np.int32))
    m.endModel()
    return m


def _fcl_dist(m1, T1, m2, T2):
    o1 = fcl.CollisionObject(m1, fcl.Transform(T1[:3, :3], T1[:3, 3]))
    o2 = fcl.CollisionObject(m2, fcl.Transform(T2[:3, :3], T2[:3, 3]))
    if fcl.collide(o1, o2, fcl.CollisionRequest(), fcl.CollisionResult()) > 0:
        return 0.0
    return max(0.0, float(fcl.distance(o1, o2, fcl.DistanceRequest(), fcl.DistanceResult())))


def _rot_x(deg, dy=0.0):
    a = np.radians(-deg)
    c, s = np.cos(a), np.sin(a)
    T = np.eye(4)
    T[1, 1], T[1, 2], T[2, 1], T[2, 2] = c, -s, s, c
    T[1, 3] = dy
    return T


def check_machining_and_static(digits=FINGERS):
    INTENDED = {frozenset((f'{t}_pinion', f'{t}_gear_shaft')) for t in ('mcp', 'pip')}
    machining, static = {}, {}
    for n in digits:
        P = load_digit(n)
        D = digit(n)
        L1, L2, _ = D.L
        dy = dict(carrier=0.0, proximal=0.0, middle=L1, distal=L1 + L2)
        series, bad, total_metal_g = [], [], 0.0
        for p in P:
            ok = p.shape.isValid() and (len(p.shape.Solids()) == 1 or p.name.startswith('wire') or p.name.endswith('lip_space'))
            if not ok:
                bad.append(p.name)
            if p.owner == 'metal' and p.process in ('machine', 'print', 'custom-length'):
                vol = float(p.shape.Volume())
                mass = vol * DENSITY.get(p.material, 7.85e-3)
                if p.process != 'print':
                    total_metal_g += mass
                b = p.shape.BoundingBox()
                series.append(dict(
                    name=p.name, link=p.link, material=p.material, process=p.process,
                    solids=len(p.shape.Solids()), valid=p.shape.isValid(),
                    vol_mm3=round(vol, 1), mass_g=round(mass, 2),
                    bbox=[round(b.xmin, 2), round(b.xmax, 2), round(b.ymin, 2), round(b.ymax, 2), round(b.zmin, 2), round(b.zmax, 2)],
                ))
        machining[n] = dict(part_count=len(P), invalid_or_split=bad, total_metal_g=round(total_metal_g, 2), series=series)

        S = {p.name: p.shape.moved(cq.Location(cq.Vector(0, dy[p.link], 0))) for p in P}
        B = {k: v.BoundingBox() for k, v in S.items()}
        ov = {}
        for a, b in itertools.combinations(P, 2):
            if 'wire_' in a.name + b.name and {'cable'} >= {a.owner, b.owner}:
                continue
            if a.owner == 'cable' and b.owner == 'cable':
                continue
            xa, xb = B[a.name], B[b.name]
            if any(getattr(xa, k + 'min') > getattr(xb, k + 'max') or getattr(xb, k + 'min') > getattr(xa, k + 'max') for k in 'xyz'):
                continue
            v = S[a.name].intersect(S[b.name]).Volume()
            if v > 1e-3 and frozenset((a.name, b.name)) not in INTENDED:
                ov[f'{a.name}|{b.name}'] = round(float(v), 4)
        static[n] = ov

    # Thumb V3 tip validity
    tp = load_thumb_tip()[0]
    tb = tp.shape.BoundingBox()
    machining['thumb_tip'] = dict(
        name=tp.name, valid=tp.shape.isValid(), solids=len(tp.shape.Solids()),
        vol_mm3=round(float(tp.shape.Volume()), 1),
        mass_g=round(float(tp.shape.Volume()) * DENSITY['PA12-MJF'], 2),
        bbox=[round(tb.xmin, 2), round(tb.xmax, 2), round(tb.ymin, 2), round(tb.ymax, 2), round(tb.zmin, 2), round(tb.zmax, 2)],
    )
    return machining, static


def check_v3_tip_limits():
    """Verify V3 hard tips (4 fingers + thumb) against released glove v3 hard_tip_profile_limits.json."""
    lim_env = os.environ.get('GLOVE_LIMITS_JSON')
    candidates = [Path(lim_env)] if lim_env else [
        CONTOUR.parent / 'contour-glove' / 'delivery' / 'outputs' / 'v3' / 'hard_tip_profile_limits.json',
        CONTOUR.parent / 'contour-glove' / 'out_v3' / 'hard_tip_profile_limits.json',
    ]
    lim_path = next((p for p in candidates if p.exists()), None)
    if lim_path is None:
        return {'status': 'hard_tip_profile_limits.json not found'}
    lim = json.loads(lim_path.read_text())
    report = {}
    for name in ('index', 'little', 'thumb'):
        if name not in lim:
            continue
        L3 = PROFILE['digits'][name]['lengths'][2]
        kind = 'thumb' if name == 'thumb' else ('little' if name == 'little' else 'finger')
        lean = LATERAL_LEAN_LOCAL[name]
        stations = []
        min_p, min_d, min_w = 99.0, 99.0, 99.0
        for st in lim[name]:
            y = st['y_dip']
            if y < (12.9 if name == 'thumb' else 5.8) or y > L3 - 0.66:
                continue
            zd, zp, zm, w, xo, _ = tip_station(L3, kind, y, lean)
            mp = round(zp - st['hard_vp_min'], 3)
            md = round(st['hard_vd_max'] - zd, 3)
            mw = round((st['glove_hw'] - 0.65) - (w + abs(xo)), 3)
            min_p, min_d, min_w = min(min_p, mp), min(min_d, md), min(min_w, mw)
            stations.append(dict(y_dip=y, z_d=round(zd, 2), z_p=round(zp, 2), w=round(w, 2),
                                 margin_palmar_mm=mp, margin_dorsal_mm=md, margin_width_mm=mw,
                                 palmar_block_mm=round(max(0.0, -mp), 3)))
        report[name] = dict(
            L3=L3, y_tip=round(L3 - 0.65, 2),
            min_palmar_margin_mm=round(min_p, 3),
            min_dorsal_margin_mm=round(min_d, 3),
            min_width_margin_mm=round(min_w, 3),
            max_palmar_block_mm=round(max(0.0, -min_p), 3),
            stations=stations,
        )
    return report


def check_c02_cable_and_access():
    """Verify metal v3 package against peer contour/cable c0.2 (lip, keeper, eyelet, side plate, screw)."""
    cdir = Path(os.environ['CABLE_C02_DIR']) if os.environ.get('CABLE_C02_DIR') else (
        CONTOUR.parent / 'snapshots' / 'contour20' / 'hand20' / 'contour' / 'cable')
    if not (cdir / 'src' / 'parts.py').exists():
        return {'status': 'cable c0.2 not found'}
    sys.modules['onecore'] = types.ModuleType('onecore')
    if str(cdir / 'src') not in sys.path:
        sys.path.append(str(cdir / 'src'))
    import parts as CP

    out = {}
    for fname in ('index', 'little'):
        D = digit(fname); L1 = D.L[0]
        P = {p.name: p.shape for p in load_digit(fname)}
        lip_mcp, lip_hole, _ = CP.lip(fname)
        lip_mcp = lip_mcp.val()
        kp_pip = CP.keeper_pin(fname).val().moved(cq.Location(cq.Vector(0, L1, 0)))
        ey_d = cq.Compound.makeCompound([s.val() for s in CP.eyelet('D')])
        ey_p = cq.Compound.makeCompound([s.val() for s in CP.eyelet('P')])
        sp = CP.to_bay(CP.side_plate()).val()
        sl = CP.to_bay(CP.slider()).val()
        ts = CP.to_bay(CP.tension_screw()).val()

        pairs = [
            ('lip_mcp|mcp_cap', lip_mcp, P['mcp_cap']),
            ('lip_mcp|proximal_body', lip_mcp, P['proximal_body']),
            ('keeper_pip|pip_cap', kp_pip, P['pip_cap']),
            ('keeper_pip|middle_body', kp_pip, P['middle_body']),
            ('eyelet_D|carrier_body', ey_d, P['carrier_body']),
            ('eyelet_P|carrier_body', ey_p, P['carrier_body']),
            ('c02_side_plate|distal_fork', sp, P['distal_fork']),
            ('c02_side_plate|distal_tip', sp, P['distal_tip']),
            ('c02_slider|distal_fork', sl, P['distal_fork']),
            ('c02_tension_screw|distal_fork', ts, P['distal_fork']),
        ]
        res = {}
        for lbl, a, b in pairs:
            v = a.intersect(b).Volume()
            res[lbl] = dict(overlap_mm3=round(float(v), 4), gap_mm=0.0 if v > 1e-4 else round(sdist(a, b), 3))
        # Verify +X hex driver access corridor (full r=1.80 mm per c0.3 cable_spec.json)
        ts_bb = ts.BoundingBox()
        yc, zc = 0.5 * (ts_bb.ymin + ts_bb.ymax), 0.5 * (ts_bb.zmin + ts_bb.zmax)
        drv_c02 = cyl('X', 1.80, 6.96, 18.0, (0, yc, zc)).val()
        drv_tip = cyl('X', 1.55, 6.80, 18.0, (0, Y_SPLIT + 1.55, 1.2)).val()
        res['c02_hex_driver_access_mm3'] = round(float(P['distal_fork'].intersect(drv_c02).Volume() + P['distal_tip'].intersect(drv_c02).Volume()), 5)
        res['tip_screw_driver_access_mm3'] = round(float(P['distal_fork'].intersect(drv_tip).Volume() + P['distal_tip'].intersect(drv_tip).Volume()), 5)
        out[fname] = res
    return out


def check_dynamic_sweeps(digits=FINGERS):
    res, I = {}, np.eye(4)
    for n in digits:
        D = digit(n); L1, L2, _ = D.L
        P = {p.name: _bvh(*p.mesh) for p in load_digit(n)}

        def sweep(fixed_names, moving_names, lo, hi, dy=0.0, steps=19):
            worst = {}
            for a in np.linspace(lo, hi, steps):
                Tm = _rot_x(a, dy)
                for fn in fixed_names:
                    for mn in moving_names:
                        d = _fcl_dist(P[fn], I, P[mn], Tm)
                        k = f'{fn}|{mn}'
                        if k not in worst or d < worst[k][0]:
                            worst[k] = (round(d, 3), round(float(a), 1))
            return worst

        res[n] = dict(
            mcp=sweep(['carrier_body', 'mcp_cap', 'bridge_dorsal', 'bridge_palmar'], ['proximal_body'], *D.mcp.lim, dy=0.0),
            pip=sweep(['proximal_body', 'pip_cap'], ['middle_body'], *D.pip.lim, dy=L1, steps=21),
            dip=sweep(['middle_body'], ['distal_fork', 'distal_tip'], *D.dip, dy=L2, steps=15),
        )
    return res


def check_hand_poses():
    from contourcad import frames as F, scene as S
    metal_bodies = [S.Body(*b) for b in hand_bodies(include_owners=('metal', 'purchased'), include_thumb_tip=True)]
    poses_json = json.loads((CONTOUR / 'config' / 'poses.json').read_text())['poses']
    pose_min = {}
    for pname in ('neutral', 'rest', 'open', 'spread', 'curl', 'graceful', 'fist', 'pinch_index', 'pinch_little'):
        if pname not in poses_json:
            continue
        M = F.frames(pname)
        best = (99.0, '', '')
        for a, b in itertools.combinations(metal_bodies, 2):
            if a.link.split('_')[0] == b.link.split('_')[0]:
                continue
            g = S.near(a, M[a.link], b, M[b.link], best[0])
            if g is not None and g < best[0]:
                best = (round(g, 3), a.name, b.name)
        pose_min[pname] = dict(min_inter_digit_gap_mm=best[0], pair=f'{best[1]}|{best[2]}')
    return pose_min


def main():
    t0 = time.time()
    out_path = Path(sys.argv[1]) if len(sys.argv) > 1 else (HERE / 'verification_v3_summary.json')
    out_path.parent.mkdir(parents=True, exist_ok=True)

    print('[1/5] Machining series & static exact B-Rep overlaps (4 fingers + thumb V3)...', flush=True)
    machining, static = check_machining_and_static()
    for n in FINGERS:
        print(f'  {n:7}: {machining[n]["part_count"]} parts, invalid={machining[n]["invalid_or_split"]}, metal={machining[n]["total_metal_g"]}g, overlaps={static[n]}', flush=True)
    print(f'  thumb  : {machining["thumb_tip"]}', flush=True)

    print('[2/5] V3 hard-tip profile limits vs released glove-v3...', flush=True)
    tip_lim = check_v3_tip_limits()
    for k, v in tip_lim.items():
        if isinstance(v, dict) and 'min_palmar_margin_mm' in v:
            print(f'  {k:7}: palmar_margin={v["min_palmar_margin_mm"]:+.2f}mm (block={v["max_palmar_block_mm"]}), dorsal={v["min_dorsal_margin_mm"]:+.2f}mm, width={v["min_width_margin_mm"]:+.2f}mm', flush=True)

    print('[3/5] Peer cable c0.2 interface & fastener access...', flush=True)
    c02 = check_c02_cable_and_access()
    for k, v in c02.items():
        if isinstance(v, dict):
            ov = {p: d['overlap_mm3'] for p, d in v.items() if isinstance(d, dict) and d.get('overlap_mm3', 0) > 1e-3}
            print(f'  {k:7}: c02_overlaps={ov}, drv_c02={v.get("c02_hex_driver_access_mm3")}, drv_tip={v.get("tip_screw_driver_access_mm3")}', flush=True)

    print('[4/5] Dynamic flexion sweeps (moving vs fixed)...', flush=True)
    sweeps = check_dynamic_sweeps()
    for n in FINGERS:
        print(f'  {n:7}: MCP={min(v[0] for v in sweeps[n]["mcp"].values()):.3f}mm  PIP={min(v[0] for v in sweeps[n]["pip"].values()):.3f}mm  DIP={min(v[0] for v in sweeps[n]["dip"].values()):.3f}mm', flush=True)

    print('[5/5] Whole-hand poses incl. curl & graceful...', flush=True)
    poses = check_hand_poses()
    print('  poses:', {k: v['min_inter_digit_gap_mm'] for k, v in poses.items()}, flush=True)

    summary = dict(
        elapsed_s=round(time.time() - t0, 1),
        machining=machining,
        static_overlaps_mm3=static,
        v3_tip_limits=tip_lim,
        cable_c02=c02,
        dynamic_sweeps_mm=sweeps,
        hand_poses=poses,
    )
    out_path.write_text(json.dumps(summary, indent=2))
    print(f'DONE in {summary["elapsed_s"]}s -> {out_path}', flush=True)


if __name__ == '__main__':
    main()
