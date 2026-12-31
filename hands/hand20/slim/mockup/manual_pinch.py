"""Passive-only manual pinch solver and OCCT B-Rep stand-off verifier for slim/mockup.

Rigid PETG fingertips cannot physically interpenetrate (e.g. 35-60 mm3 overlap in
powered-skin proxy poses). Starting from the mockup's named pinch seed poses, this
module solves separate passive-only hand-set joint angles that bracket first physical
contact as a positive tip-to-tip stand-off within [0.10, 0.40] mm (0.000 mm3 overlap
on every pair), checks both approach routes, and independently verifies the solved
stand-off on exact OCCT B-Rep solids via BRepExtrema_DistShapeShape.

Strictly passive teaching mockup only: never modifies motor profile.json or firmware.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

import cad as C
import check as CHK
import frames as K

TARGET_GAP_LO = 0.10
TARGET_GAP_HI = 0.40
TARGET_GAP_MID = 0.25


def _clamp(joint: str, val: float) -> float:
    lo, hi = K.JOINTS[joint]['limits']
    return float(min(hi, max(lo, val)))


def _eval_state(q: dict[str, float], digit: str, kind: str) -> dict:
    parts = CHK.with_tips(kind)
    W = CHK.world(q, parts)
    t_name = f'{digit}_4_{"tip" if kind == "full" else "short"}'
    th_name = f'thumb_4_{"tip" if kind == "full" else "short"}'
    tip_pair = f'{t_name} x {th_name}'
    all_hits = CHK.hits(W)
    tip_overlap = float(all_hits.get(tip_pair, 0.0))
    non_tip_hits = {k: v for k, v in all_hits.items() if k != tip_pair}
    tip_gap = 0.0 if tip_overlap > 0.0 else float(W[t_name][1].min_gap(W[th_name][1], 30.0))

    # Closest non-tip gap among non-neighbour pairs
    skip = CHK.neighbours()
    min_nt_gap = 30.0
    min_nt_pair = ''
    names = list(W)
    for i in range(len(names)):
        a = names[i]
        la, ma = W[a]
        for j in range(i + 1, len(names)):
            b = names[j]
            lb, mb = W[b]
            if la == lb or frozenset((la, lb)) in skip:
                continue
            if (a == t_name and b == th_name) or (a == th_name and b == t_name):
                continue
            if CHK.boxgap(ma, mb) >= min_nt_gap:
                continue
            g = 0.0 if CHK.overlap(ma, mb) > CHK.EPS else float(ma.min_gap(mb, min_nt_gap))
            if g < min_nt_gap:
                min_nt_gap = g
                min_nt_pair = f'{a} x {b}'

    return {
        'tip_overlap_mm3': round(tip_overlap, 3),
        'tip_gap_mm': round(tip_gap, 4),
        'non_tip_hits': non_tip_hits,
        'min_non_tip_gap_mm': round(min_nt_gap, 3),
        'min_non_tip_pair': min_nt_pair,
    }


def _check_routes(q: dict[str, float], kind: str) -> dict:
    thumb = {k: v for k, v in q.items() if k.startswith('thumb')}
    fingers = {k: v for k, v in q.items() if k not in thumb}
    grow = lambda p: [{k: v * t for k, v in p.items()} for t in np.linspace(0, 1, 21)]
    routes = {
        'fingers first': grow(fingers) + [{**fingers, **p} for p in grow(thumb)],
        'thumb first': grow(thumb) + [{**thumb, **p} for p in grow(fingers)],
    }
    parts = CHK.with_tips(kind)
    out = {}
    for order, steps in routes.items():
        bad = {i: h for i, p in enumerate(steps) if (h := CHK.test(p, parts))}
        first = min(bad, default=None)
        if first is None:
            out[order] = 'clear'
        else:
            out[order] = {
                'contact_from_percent': [first * 5, 0] if first < 21 else [100, (first - 21) * 5],
                'first': bad[first],
            }
    return out


def _occt_tip_distance(q: dict[str, float], digit: str, kind: str, brep_cache: dict) -> float:
    t_name = f'{digit}_4_{"tip" if kind == "full" else "short"}'
    th_name = f'thumb_4_{"tip" if kind == "full" else "short"}'
    for nm in (t_name, th_name):
        if nm not in brep_cache:
            brep_cache[nm] = C.piece(nm)
    F = K.frames(q)
    s1 = C.place(brep_cache[t_name].shape, F[brep_cache[t_name].link])
    s2 = C.place(brep_cache[th_name].shape, F[brep_cache[th_name].link])
    ext = BRepExtrema_DistShapeShape(s1.wrapped, s2.wrapped)
    ext.Perform()
    if not ext.IsDone():
        raise RuntimeError(f'OCCT distance failed for {t_name} x {th_name}')
    return round(float(ext.Value()), 4)


def solve_one(digit: str, kind: str, brep_cache: dict) -> dict:
    seed_name = f'pinch_{digit}'
    q0 = {k: float(v) for k, v in K.POSES[seed_name].items()}
    st0 = _eval_state(q0, digit, kind)

    best_q = dict(q0)
    best_st = dict(st0)

    def feasible_in_band(st: dict) -> bool:
        return (st['tip_overlap_mm3'] == 0.0 and not st['non_tip_hits']
                and TARGET_GAP_LO <= st['tip_gap_mm'] <= TARGET_GAP_HI)

    def better(st_new: dict, st_cur: dict) -> bool:
        ok_new = st_new['tip_overlap_mm3'] == 0.0 and not st_new['non_tip_hits']
        ok_cur = st_cur['tip_overlap_mm3'] == 0.0 and not st_cur['non_tip_hits']
        if ok_new != ok_cur:
            return ok_new
        if ok_new:
            return abs(st_new['tip_gap_mm'] - TARGET_GAP_MID) < abs(st_cur['tip_gap_mm'] - TARGET_GAP_MID)
        return (len(st_new['non_tip_hits']), st_new['tip_overlap_mm3']) < (
            len(st_cur['non_tip_hits']), st_cur['tip_overlap_mm3']
        )

    # 1. If overlapping or closer than TARGET_GAP_LO at seed, back off along thumb_ip + digit_dip
    if st0['tip_overlap_mm3'] > 0.0 or st0['non_tip_hits'] or st0['tip_gap_mm'] < TARGET_GAP_LO + 0.02:
        # Bisect a uniform backoff on (thumb_ip, {digit}_dip, {digit}_pip) in [0, 35 deg]
        dofs = [('thumb_ip', -1.0), (f'{digit}_dip', -1.0), (f'{digit}_pip', -0.4)]
        lo, hi = 0.0, 35.0
        for _ in range(18):
            mid = 0.5 * (lo + hi)
            qc = dict(q0)
            for jn, w in dofs:
                qc[jn] = _clamp(jn, q0.get(jn, 0.0) + w * mid)
            sc = _eval_state(qc, digit, kind)
            if better(sc, best_st):
                best_q, best_st = qc, sc
            if sc['tip_overlap_mm3'] > 0.0 or sc['non_tip_hits'] or sc['tip_gap_mm'] < TARGET_GAP_MID:
                lo = mid
            else:
                hi = mid
    # 2. If separated (> TARGET_GAP_HI), gently close along natural manual DOFs within joint limits
    elif st0['tip_gap_mm'] > TARGET_GAP_HI:
        # Coordinate descent over natural manual closure joints within exact K.JOINTS limits
        dofs = ['thumb_ip', f'{digit}_dip', 'thumb_mcp', f'{digit}_pip', 'thumb_cmc', 'thumb_opposition', f'{digit}_mcp']
        qc = dict(best_q)
        sc = dict(best_st)
        for step in (6.0, 3.0, 1.5, 0.6, 0.25, 0.1):
            for _ in range(4):
                improved = False
                for jn in dofs:
                    cur_v = qc.get(jn, 0.0)
                    for delta in (step, -step):
                        nv = _clamp(jn, cur_v + delta)
                        if abs(nv - cur_v) < 1e-6:
                            continue
                        qt = dict(qc)
                        qt[jn] = nv
                        st = _eval_state(qt, digit, kind)
                        if st['tip_overlap_mm3'] == 0.0 and not st['non_tip_hits']:
                            if abs(st['tip_gap_mm'] - TARGET_GAP_MID) < abs(sc['tip_gap_mm'] - TARGET_GAP_MID) - 1e-4:
                                qc, sc = qt, st
                                improved = True
                                break
                if not improved or feasible_in_band(sc):
                    break
            if feasible_in_band(sc):
                break
        if better(sc, best_st):
            best_q, best_st = qc, sc

    # Round solved angles cleanly to 0.01 deg and re-evaluate + verify on exact OCCT B-Rep
    q_final = {k: round(float(v), 2) for k, v in sorted(best_q.items()) if abs(v) >= 1e-4}
    st_final = _eval_state(q_final, digit, kind)
    occt_gap = _occt_tip_distance(q_final, digit, kind, brep_cache)
    routes = _check_routes(q_final, kind)

    ok = (
        st_final['tip_overlap_mm3'] == 0.0
        and not st_final['non_tip_hits']
        and TARGET_GAP_LO <= occt_gap <= TARGET_GAP_HI
    )
    status = 'EXACT_MANUAL_PINCH' if ok else 'NO_EXACT_PINCH'
    return {
        'digit': digit,
        'kind': kind,
        'status': status,
        'seed_pose': seed_name,
        'seed_tip_overlap_mm3': st0['tip_overlap_mm3'],
        'seed_tip_gap_mm': st0['tip_gap_mm'],
        'solved_q_deg': q_final,
        'mesh_tip_gap_mm': st_final['tip_gap_mm'],
        'occt_brep_tip_gap_mm': occt_gap,
        'tip_overlap_mm3': st_final['tip_overlap_mm3'],
        'non_tip_hits': st_final['non_tip_hits'],
        'min_non_tip_gap_mm': st_final['min_non_tip_gap_mm'],
        'min_non_tip_pair': st_final['min_non_tip_pair'],
        'routes': routes,
    }


def solve_all() -> dict:
    brep_cache: dict = {}
    cases = {}
    for digit in K.FINGERS:
        cases[digit] = {
            kind: solve_one(digit, kind, brep_cache)
            for kind in ('full', 'short')
        }
    all_exact = all(cases[d][k]['status'] == 'EXACT_MANUAL_PINCH' for d in K.FINGERS for k in ('full', 'short'))
    return {
        'schema': 'hand20.mockup.manual_pinch.v1',
        'scope': 'Passive teaching mockup manual hand-set poses ONLY (distinct from powered motor profile.json)',
        'target_standoff_mm': [TARGET_GAP_LO, TARGET_GAP_HI],
        'profile_sha256': K.DATA['source']['sha256'],
        'skeleton_sha256': K.DATA['source']['skeleton_sha256'],
        'all_exact_manual_pinch': all_exact,
        'cases': cases,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, help='Optional JSON output path')
    a = ap.parse_args()
    res = solve_all()
    txt = json.dumps(res, indent=2) + '\n'
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(txt, encoding='utf-8')
    for d in K.FINGERS:
        for k in ('full', 'short'):
            c = res['cases'][d][k]
            print(
                f"{c['status']:18s} {d:6s} {k:5s} seed_ov={c['seed_tip_overlap_mm3']:6.2f}mm3 "
                f"seed_gap={c['seed_tip_gap_mm']:5.2f}mm -> occt_gap={c['occt_brep_tip_gap_mm']:.4f}mm "
                f"min_nt={c['min_non_tip_gap_mm']:.3f}mm ({c['min_non_tip_pair']}) "
                f"routes={ {rk: ('clear' if rv == 'clear' else rv['contact_from_percent']) for rk, rv in c['routes'].items()} }"
            )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
