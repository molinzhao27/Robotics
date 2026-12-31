"""Qualify the five full-length tips on the 23 printed R120 L8 hand parts.

Check the Option C envelope, axis-to-tip reach, all distal hinges and stops,
M3 × 18 clearance, named endpoints, sample approaches and a manual near-fist.
The 2 mm sizing controls exist only in the dimensional parity test. They are
never installed on this hand or written as print files. The full 82-solid
assembly and 3MF comparison live in tools.passive_kit.verify.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import itertools
import json
import sys
import tempfile
from pathlib import Path

import manifold3d as mf
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'

for p in (str(MOCKUP), str(HAND20)):
    if p not in sys.path:
        sys.path.insert(0, p)

from qualification.passive_tips import cad as PC, export as PE
import cad as MC
import check as MQ
import export as ME
import fist as MF
import frames as MK
from slim import profile as P
from tools.passive_kit.build import MOCKUP_BODY_PARTS, _use_live_mockup_frames
from tools.passive_kit.target import registration
from qualification.true_cuff import true_cuff_cad as TC

EPS = 1e-3
NEAR = 3.0


def _mockup_body_live() -> dict[str, tuple[str, mf.Manifold]]:
    """Use exactly the 16 hand parts and two wrist halves in the active kit."""
    out = {}
    for name in MOCKUP_BODY_PARTS:
        p = MC.piece(name)
        mesh = ME.mesh(p.shape)
        out[name] = (p.link, _solid(mesh.vertices, mesh.faces))
    for end, make in [('proximal', TC.build_wrist_proximal), ('distal', TC.build_wrist_distal)]:
        mesh = PE.mesh(make())
        out['true_cuff_wrist_' + end] = ('palm', _solid(mesh.vertices, mesh.faces))
    return out


def hybrid_kit() -> dict[str, tuple[str, mf.Manifold]]:
    """Exact live passive hand with the split wrist and five full-length tips."""
    base = _mockup_body_live()
    for d, r in PE.kit().items():
        base[r['name']] = (r['link'], _solid(r['v'], r['f']))
    return base


def _solid(v, f) -> mf.Manifold:
    m = mf.Manifold(mf.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))
    if m.status() != mf.Error.NoError:
        raise ValueError(str(m.status()))
    return m


def _moved(m: mf.Manifold, T: np.ndarray) -> mf.Manifold:
    return m.transform(np.asarray(T, float)[:3])


def _world(pose, parts):
    F = P.frames(pose)
    return {n: (l, _moved(m, F[l])) for n, (l, m) in parts.items()}


def _hits(W):
    out = {}
    for a, b in itertools.combinations(W, 2):
        if W[a][0] == W[b][0]:
            continue
        v = MQ.overlap(W[a][1], W[b][1])
        if v > EPS:
            out[f'{a} x {b}'] = round(float(v), 3)
    return out


def _closest(W):
    skip = {frozenset((j.parent, j.name)) for j in P.joints()}
    near = {}
    for a, b in itertools.combinations(W, 2):
        if W[a][0] == W[b][0] or frozenset((W[a][0], W[b][0])) in skip or MQ.boxgap(W[a][1], W[b][1]) > NEAR:
            continue
        near[f'{a} x {b}'] = round(float(W[a][1].min_gap(W[b][1], NEAR)), 3)
    return dict(sorted(near.items(), key=lambda x: x[1])[:4])


def check_option_c_parity() -> dict:
    """Verify exact geometric parity vs live slim/mockup/cad.py (full & short) and independent option_c reference."""
    from verification.fingertips.option_c import load_option_c_reference

    k = PE.kit()
    parity = {}
    for d in ('index', 'middle', 'ring', 'little'):
        joint = PC.DISTAL_JOINTS[d]
        ref = load_option_c_reference(d, verify_digests=True)
        # 1. Full role: compare passive_tips vs slim/mockup/cad.py:tip(d, joint, 0.0)
        mc_full_shp, _ = MC.tip(d, joint, 0.0)
        pt_full_vol = float(k[d]['volume'])
        mc_full_vol = float(mc_full_shp.Volume())
        mc_bb = mc_full_shp.BoundingBox()
        pt_v = k[d]['v']
        vol_rel_full = abs(pt_full_vol - mc_full_vol) / max(1.0, mc_full_vol)
        end_y_diff = abs(float(pt_v[:, 1].max()) - float(mc_bb.ymax))

        # 2. Short role (-2.0 mm): compare passive_tips vs slim/mockup/cad.py:tip(d, joint, 2.0)
        pt_short = PC.build_finger_tip(d, short=2.0)
        mc_short_shp, _ = MC.tip(d, joint, 2.0)
        vol_rel_short = abs(float(pt_short.shape.Volume()) - float(mc_short_shp.Volume())) / max(1.0, float(mc_short_shp.Volume()))
        short_end_y = float(pt_short.shape.BoundingBox().ymax)
        short_expected_y = float(P.lengths(d)[2]) - 2.0

        # 3. Sagittal silhouette vs independent option_c reference (Y in [11.5, L3 - 0.3])
        m = PE.as_mesh(k[d])
        sec = m.section(plane_origin=[0.0, 0.0, 0.0], plane_normal=[1.0, 0.0, 0.0])
        segs = []
        for e in sec.entities:
            pts = e.discrete(sec.vertices)
            for a, b in zip(pts[:-1], pts[1:]):
                segs.append((a[1], a[2], b[1], b[2]))
        ys = np.linspace(11.5, float(ref.L3_mm) - 0.3, 40)
        zd_ref, zp_ref = ref.eval_envelope_z(ys)
        nz_ref, _ = ref.eval_nail(ys)
        zd_top = np.where(np.isfinite(nz_ref), np.maximum(zd_ref, nz_ref), zd_ref)
        zd_err, zp_err = [], []
        for y, zd, zp in zip(ys, zd_top, zp_ref):
            if not (np.isfinite(zd) and np.isfinite(zp)):
                continue
            zs = []
            for y0, z0, y1, z1 in segs:
                if (y0 <= y <= y1 or y1 <= y <= y0) and abs(y1 - y0) > 1e-9:
                    t = (y - y0) / (y1 - y0)
                    zs.append(z0 + t * (z1 - z0))
            if len(zs) >= 2:
                zd_err.append(float(max(zs) - zd))
                zp_err.append(float(min(zs) - zp))

        parity[d] = dict(
            option_c_L3_mm=round(float(ref.L3_mm), 3),
            mockup_full_vol_rel_diff=round(vol_rel_full, 6),
            mockup_full_end_y_diff_mm=round(end_y_diff, 4),
            mockup_short_vol_rel_diff=round(vol_rel_short, 6),
            short_end_y_mm=round(short_end_y, 3),
            short_expected_y_mm=round(short_expected_y, 3),
            short_delta_mm=round(short_end_y - short_expected_y, 4),
            vs_option_c_dorsal_max_abs_mm=round(float(np.abs(zd_err).max()), 3) if zd_err else None,
            vs_option_c_palmar_max_abs_mm=round(float(np.abs(zp_err).max()), 3) if zp_err else None,
            vs_option_c_palmar_rms_mm=round(float(np.sqrt(np.mean(np.square(zp_err)))), 3) if zp_err else None,
            exact_mockup_parity=bool(vol_rel_full < 5e-4 and vol_rel_short < 5e-4 and end_y_diff < 0.02),
        )
    # Thumb short role reach check (sculpted thumb tip, L3=28.396 unchanged)
    th_short = PC.build_thumb_tip(short=2.0)
    parity['thumb'] = dict(
        L3_mm=round(float(P.lengths('thumb')[2]), 3),
        short_end_y_mm=round(float(th_short.shape.BoundingBox().ymax), 3),
        short_expected_y_mm=round(float(P.lengths('thumb')[2]) - 2.0, 3),
        short_delta_mm=round(float(th_short.shape.BoundingBox().ymax) - (float(P.lengths('thumb')[2]) - 2.0), 4),
        note='Full sculpted R120 L8 tip with 0.14 mm nail relief. Short dimension is a test control only.',
    )
    return parity


def check_black_curve() -> dict:
    """Compare passive_middle_tip against Option C reference (live) or Panel A middle.csv (historic s0.2)."""
    if PC._is_option_c():
        p = check_option_c_parity()
        m = p['middle']
        return dict(
            reference='verification/fingertips/data/option_c_reference.json',
            mode='option_c',
            swept_tip=dict(
                dorsal_max_abs_mm=m['vs_option_c_dorsal_max_abs_mm'],
                palmar_max_abs_mm=m['vs_option_c_palmar_max_abs_mm'],
                palmar_rms_mm=m['vs_option_c_palmar_rms_mm'],
            ),
            all_digits_parity=p,
        )
    ref_path = HAND20 / 'verification' / 'fingertips' / 'data' / 'middle.csv'
    rows = list(csv.DictReader(ref_path.open()))
    ys = np.array([float(r['y_mm']) for r in rows])
    zd_ref = np.array([float(r['z_dorsal_mm']) for r in rows])
    zp_ref = np.array([float(r['z_palmar_mm']) for r in rows])
    mask = (ys >= 12.35) & (ys <= 26.0)

    def sample_slice(m: trimesh.Trimesh):
        sec = m.section(plane_origin=[0.0, 0.0, 0.0], plane_normal=[1.0, 0.0, 0.0])
        segs = []
        for e in sec.entities:
            pts = e.discrete(sec.vertices)
            for a, b in zip(pts[:-1], pts[1:]):
                segs.append((a[1], a[2], b[1], b[2]))
        zd_err, zp_err = [], []
        for y, zd, zp in zip(ys[mask], zd_ref[mask], zp_ref[mask]):
            zs = []
            for y0, z0, y1, z1 in segs:
                if (y0 <= y <= y1 or y1 <= y <= y0) and abs(y1 - y0) > 1e-9:
                    t = (y - y0) / (y1 - y0)
                    zs.append(z0 + t * (z1 - z0))
            if len(zs) < 2:
                continue
            zd_err.append(float(max(zs) - zd))
            zp_err.append(float(min(zs) - zp))
        return np.array(zd_err), np.array(zp_err)

    new_m = PE.as_mesh(PE.kit()['middle'])
    old_m = ME.as_mesh(ME.kit()['middle_4_tip'])
    nd, np_ = sample_slice(new_m)
    od, op = sample_slice(old_m)
    return dict(
        reference='verification/fingertips/data/middle.csv',
        y_range_mm=[round(float(ys[mask][0]), 2), round(float(ys[mask][-1]), 2)],
        samples=int(len(nd)),
        swept_tip=dict(
            dorsal_max_abs_mm=round(float(np.abs(nd).max()), 3),
            dorsal_mean_mm=round(float(nd.mean()), 3),
            palmar_max_abs_mm=round(float(np.abs(np_).max()), 3),
            palmar_rms_mm=round(float(np.sqrt(np.mean(np_ ** 2))), 3),
        ),
        old_mockup_tip=dict(
            dorsal_max_abs_mm=round(float(np.abs(od).max()), 3),
            palmar_max_abs_mm=round(float(np.abs(op).max()), 3),
            palmar_rms_mm=round(float(np.sqrt(np.mean(op ** 2))), 3),
        ),
    )


def check_reach() -> dict:
    """Mounted wrist-to-tip reach in neutral and personal poses vs slim/mockup."""
    k = PE.kit()
    out = {}
    for d in PC.DIGITS:
        L = P.lengths(d)[2]
        v = k[d]['v']
        end_y = float(v[:, 1].max())
        row = dict(local_end_y_mm=round(end_y, 3), slim_L3_mm=L, delta_mm=round(end_y - L, 4))
        for pose_name in ('neutral', 'personal'):
            F = P.frames(pose_name)
            T = F[k[d]['link']]
            pts_w = v @ T[:3, :3].T + T[:3, 3]
            tip_ref = (T @ np.array([0.0, L, 0.0, 1.0]))[:3]
            row[f'{pose_name}_max_y_mm'] = round(float(pts_w[:, 1].max()), 2)
            row[f'{pose_name}_ref_y_mm'] = round(float(tip_ref[1]), 2)
        out[d] = row
    return out


def check_hinges_and_screws(parts) -> tuple[dict, dict]:
    """Sweep all 5 distal joints 0..80 deg + stop engagement at -3 and 83 deg, plus M3x18 and 0.50 mm head washer check."""
    hinges, screws = {}, {}
    screw_by_joint = {s.joint: s for s in MC.screws() if s.joint}
    for d in PC.DIGITS:
        j = PC.DISTAL_JOINTS[d]
        parent = P._BY_NAME[j].parent
        lo, hi = P._BY_NAME[j].limits
        pair = {n: v for n, v in parts.items() if v[0] in (j, parent) and n != 'wrist'}
        bad = {}
        for q in np.unique(np.r_[np.arange(lo, hi, 2.5), hi]):
            h = _hits(_world({j: float(q)}, pair))
            if h:
                bad[f'{q:g}'] = h
        past = {lbl: round(sum(_hits(_world({j: float(q)}, pair)).values()), 2)
                for lbl, q in (('low', lo - 3.0), ('high', hi + 3.0))}
        hinges[j] = dict(range=[lo, hi], hits=bad, stop_overlap_3deg_past_mm3=past)

        # Screw clash against our new tip solid in neutral.
        s = screw_by_joint[j]
        F = P.frames('neutral')
        bolt, nut = (_solid(m.vertices, m.faces) for m in map(ME.mesh, MC.screw_solids(s)))
        bolt, nut = _moved(bolt, F[s.link]), _moved(nut, F[s.link])
        tip_name = PC.PART_NAMES[d]
        tip_m = _moved(parts[tip_name][1], F[j])
        clash = round(float(MQ.overlap(tip_m, bolt) + MQ.overlap(tip_m, nut)), 3)
        screws[j] = dict(screw=s.name, length_mm=s.length, head_washer_mm=s.washer, clash_mm3=clash)
    return hinges, screws


def check_poses(parts) -> dict:
    """All 12 named poses + sample approach routes on exact passive hand + 5 swept tips."""
    out = {}
    for name, q in P.POSES.items():
        W = _world(q, parts)
        h = _hits(W)
        c = _closest(W)
        # Measure target tip-to-tip gap on pinches.
        pinch_gap = None
        if name == 'pinch' or name.startswith('pinch_'):
            d = 'index' if name == 'pinch' else name.split('_')[1]
            pinch_gap = round(float(W[PC.PART_NAMES[d]][1].min_gap(W[PC.PART_NAMES['thumb']][1], 15.0)), 3)

        thumb = {k: v for k, v in q.items() if k.startswith('thumb')}
        fingers = {k: v for k, v in q.items() if k not in thumb}
        grow = lambda p: [{k: v * t for k, v in p.items()} for t in np.linspace(0.0, 1.0, 21)]
        routes = {'fingers first': grow(fingers) + [{**fingers, **p} for p in grow(thumb)],
                  'thumb first': grow(thumb) + [{**thumb, **p} for p in grow(fingers)]}
        r_out = {}
        for order, steps in routes.items():
            bad = {i: hit for i, p in enumerate(steps) if (hit := _hits(_world(p, parts)))}
            first = min(bad, default=None)
            r_out[order] = 'clear' if first is None else dict(
                contact_from_percent=[first * 5, 0] if first < 21 else [100, (first - 21) * 5],
                first=bad[first],
            )
        out[name] = dict(hits=h, closest_mm=c, pinch_tip_gap_mm=pinch_gap, routes=r_out)
    return out


def check_manual_near_fist(parts) -> dict:
    """Follow the frozen fist, thumb first. Record the archive motion as a negative control."""
    thumb = {n: v for n, v in parts.items() if 'thumb' in n}
    rest = {n: v for n, v in parts.items() if 'thumb' not in n}
    goal = P.POSES['fist']
    first = {j: goal.get(j, 0.) for j in MF.THUMB}
    W_final = _world(goal, parts)
    archive_contact = _hits(_world(MF.STEPS[-1][1], parts))

    # Thumb moves first, while the fingers are straight. Bound each point's
    # motion by the remaining link lengths and 14 mm of transverse allowance.
    W_rest = _world({}, rest)
    L = P.lengths('thumb')
    far = [sum(L) + 26., sum(L), L[1] + L[2], L[2]]
    speed = sum(np.radians(abs(first[j])) * (r + 14.) for j, r in zip(MF.THUMB, far))
    t, least, where, count, own = 0., 9., '', 0, {}
    while True:
        T = _world(MF.lerp({}, first, t), thumb)
        g, pair = MF.gap(T, W_rest)
        own.update(_hits(T))
        count += 1
        if g < least:
            least, where = g, pair
        if t >= 1. or g < .05:
            break
        t = min(1., t + .9 * g / speed)
    advance = dict(step='Set thumb first', samples=count, reached_percent=round(100 * t, 5),
                   least_gap_mm=round(least, 3), between=where, own_thumb_hits=own)

    # Then curl the fingers. Check 1% intervals, including both ends.
    curl = next((dict(percent=i, hits=h) for i in range(101)
                 if (h := _hits(_world(MF.lerp(first, goal, i / 100.), parts)))), 'clear')
    rng, touching = np.random.default_rng(7), 0
    trials = 100
    stages = [{}, first, goal]
    for _ in range(trials):
        i, t = rng.integers(2), rng.uniform()
        q = MF.lerp(stages[i], stages[i + 1], t)
        for j in sorted(P._BY_NAME):
            lo, hi = P._BY_NAME[j].limits
            q[j] = float(np.clip(q.get(j, 0.) + rng.uniform(-5., 5.), lo, hi))
        touching += bool(_hits(_world(q, parts)))
    return dict(
        endpoint='fist', order='thumb first', final_hits=_hits(W_final), closest_mm=_closest(W_final),
        curl=dict(together=curl, samples=101), thumb=[advance],
        sloppy=dict(seed=7, error_deg=5., trials=trials, touching=touching),
        archive_near_fist_contact_mm3=archive_contact,
    )


def check_printability() -> dict:
    """Screen the actual 0.20 mm first layer and 0.16 mm body layers."""
    return dict(MQ.print_mesh_check(r['name'], PE.print_mesh(r), layer=.16, first_layer=.20)
                for r in PE.kit().values())


def run_all(out_json: Path) -> dict:
    old = PE.WORK
    with _use_live_mockup_frames(HAND20, MK) as live, tempfile.TemporaryDirectory() as tmp:
        try:
            PE.WORK = Path(tmp)
            return _verify(out_json, registration(live, MK))
        finally:
            PE.WORK = old


def _verify(out_json: Path, target: dict) -> dict:
    parts = hybrid_kit()
    if len(parts) != 23:
        raise ValueError('expected all 23 print parts')
    curve = check_black_curve()
    reach = check_reach()
    hinges, screws = check_hinges_and_screws(parts)
    poses = check_poses(parts)
    near_fist = check_manual_near_fist(parts)
    printing = check_printability()

    profile_bytes = (HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()
    opt_c_path = HAND20 / 'verification' / 'fingertips' / 'data' / 'option_c_reference.json'
    parity_ok = True
    if PC._is_option_c():
        adp = curve.get('all_digits_parity', {})
        parity_ok = all(adp[d]['exact_mockup_parity'] for d in ('index', 'middle', 'ring', 'little'))
    summary = dict(
        profile_mode='option_c' if PC._is_option_c() else 'historic_s0p2',
        black_curve_ok=bool(curve['swept_tip']['palmar_rms_mm'] < 0.25 and curve['swept_tip']['dorsal_max_abs_mm'] < 0.35),
        mockup_parity_ok=bool(parity_ok),
        reach_ok=all(abs(v['delta_mm']) < 0.05 for v in reach.values()),
        hinges_ok=all(not v['hits'] and min(v['stop_overlap_3deg_past_mm3'].values()) >= 0.5 for v in hinges.values()),
        screws_ok=all(v['clash_mm3'] <= EPS and v['length_mm'] == 18. and v['head_washer_mm'] == .50
                      for v in screws.values()),
        near_fist_nominal_ok=bool(not near_fist['final_hits'] and near_fist['curl']['together'] == 'clear'
                                  and all(s['reached_percent'] == 100 and not s['own_thumb_hits'] for s in near_fist['thumb'])),
        near_fist_ok=bool(not near_fist['final_hits'] and near_fist['curl']['together'] == 'clear'
                          and all(s['reached_percent'] == 100 and not s['own_thumb_hits'] for s in near_fist['thumb'])
                          and near_fist['sloppy']['touching'] == 0),
        print_ok=all(not v['islands'] and v['longest_reach_mm'] <= 1.2 and v['bed_area_mm2'] >= 45.0 for v in printing.values()),
        poses_clear=[n for n, v in poses.items() if not v['hits'] and 'clear' in v['routes'].values()],
        poses_with_hits={n: v['hits'] for n, v in poses.items() if v['hits']},
        non_tip_pinch_hits={
            n: {k: v for k, v in poses[n]['hits'].items()
                if k != f"{PC.PART_NAMES['index' if n == 'pinch' else n.split('_')[1]]} x {PC.PART_NAMES['thumb']}"}
            for n in ('pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little', 'pinch')
        },
    )
    data = dict(
        schema='hand20.passive_tips.verify.v2',
        target=target,
        assembled=sorted(parts),
        mockup_source_sha256=ME.source_hash(),
        print_layers_mm=dict(first=.20, body=.16),
        profile_mode=summary['profile_mode'],
        source_sha256=PC.source_hash(),
        profile_sha256=hashlib.sha256(profile_bytes).hexdigest(),
        skeleton_sha256=hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest(),
        option_c_reference_sha256=hashlib.sha256(opt_c_path.read_bytes()).hexdigest() if (PC._is_option_c() and opt_c_path.is_file()) else None,
        summary=summary,
        black_curve=curve,
        reach=reach,
        hinges=hinges,
        screws=screws,
        poses=poses,
        near_fist=near_fist,
        printability=printing,
    )
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(data, indent=1) + '\n')
    print(json.dumps(summary, indent=1))
    return data


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=HERE / 'data' / 'results.json')
    run_all(ap.parse_args().out.resolve())
