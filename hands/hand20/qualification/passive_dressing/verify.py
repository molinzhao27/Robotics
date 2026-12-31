"""Exact hardware, cuff-fit, printability, and motion verification for passive_dressing."""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import sys
from pathlib import Path

import cadquery as cq
import manifold3d as mf
import numpy as np
import shapely
import shapely.geometry as sg

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'
for p in (str(MOCKUP), str(HAND20)):
    if p not in sys.path:
        sys.path.insert(0, p)

import cad as MC
import check as MQ
import export as ME
import fist as MF
from qualification.passive_dressing import build as DB, cuff as DC
from qualification.passive_tips import export as PE
from slim import profile as P

EPS = 1e-3
LAYER, BEAD = 0.2, 0.42


def _solid(v, f) -> mf.Manifold:
    m = mf.Manifold(mf.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))
    if m.status() != mf.Error.NoError:
        raise ValueError(str(m.status()))
    return m


def _shape_solid(s: cq.Shape) -> mf.Manifold:
    m = PE.mesh(s)
    return _solid(m.vertices, m.faces)


def _moved(m: mf.Manifold, T: np.ndarray) -> mf.Manifold:
    return m.transform(np.asarray(T, float)[:3])


def _evenodd(polys):
    area = sg.Polygon()
    for p in sorted((sg.Polygon(p).buffer(0) for p in polys), key=lambda p: -p.area):
        area = area.symmetric_difference(p)
    return area


def check_cuff_printability(cuff_s: cq.Shape) -> dict:
    m = PE.mesh(cuff_s).apply_transform(DC.FLAT_DOWN)
    m.apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]])
    s = _solid(m.vertices, m.faces)
    z = np.arange(LAYER / 2.0, m.bounds[1, 2], LAYER)
    prev, first, islands, reach, thin = None, 0.0, [], [], []
    for h in z:
        polys = s.slice(float(h)).to_polygons()
        now = shapely.make_valid(sg.Polygon()) if not polys else _evenodd(polys)
        if prev is None:
            first = float(now.area)
        else:
            lip = now.difference(prev.buffer(LAYER * 1.2))  # 50 deg
            for g in shapely.get_parts(lip):
                if g.area < 0.05:
                    continue
                pts = shapely.get_coordinates(shapely.segmentize(g, 0.4))
                dist = float(shapely.distance(shapely.points(pts), prev).max())
                whole = next(p for p in shapely.get_parts(now) if p.distance(g.representative_point()) < 1e-6)
                if not whole.intersects(prev):
                    islands.append(round(float(h), 2))
                elif dist > 0.8:
                    reach.append((round(dist, 2), round(float(h), 2), round(float(g.area), 2)))
        lost = now.difference(now.buffer(-BEAD + 0.02, join_style='mitre').buffer(BEAD + 0.03, join_style='mitre'))
        for g in shapely.get_parts(lost):
            if g.area > 0.35:
                thin.append((round(float(h), 2), round(float(g.area), 2)))
        prev = now
    reach.sort(reverse=True)
    return dict(
        size_mm=np.round(np.ptp(m.bounds, axis=0), 2).tolist(),
        bed_area_mm2=round(first, 1),
        islands=islands,
        longest_reach_mm=reach[0][0] if reach else 0.0,
        reach=reach[:4],
        thin_layers=len({t[0] for t in thin}),
    )


def integrated_parts() -> dict[str, tuple[str, mf.Manifold]]:
    """All 22 passive hand parts (with 5 swept tips) + removable passive_cuff_shoe."""
    parts = {n: v for n, v in MQ.with_tips('full').items() if not n.endswith('_4_tip')}
    for d, r in PE.kit().items():
        parts[r['name']] = (r['link'], _solid(r['v'], r['f']))
    parts['passive_cuff_shoe'] = ('palm', _shape_solid(DC.build_cuff_shoe()))
    return parts


def check_cuff_and_hardware(parts: dict[str, tuple[str, mf.Manifold]]) -> dict:
    cuff_m = parts['passive_cuff_shoe'][1]
    wrist_m = parts['wrist'][1]
    palm_m = parts['palm'][1]
    stand_m = _solid(ME.kit()['stand']['v'], ME.kit()['stand']['f']).translate((0.0, DC.SHOE_Y0 - DC.SHOE_Y1, 0.0))

    # 1. Cuff shoe vs wrist & palm
    cuff_vs_wrist = round(float(MQ.overlap(cuff_m, wrist_m)), 4)
    cuff_vs_palm = round(float(MQ.overlap(cuff_m, palm_m)), 4)

    # 2. Real Slim cuff_tongue() shifted to shoe bead groove (dry-fit check)
    tongue_m = _shape_solid(DC.shifted_cuff_tongue())
    tongue_vs_shoe = round(float(MQ.overlap(tongue_m, cuff_m)), 4)
    tongue_vs_wrist = round(float(MQ.overlap(tongue_m, wrist_m)), 4)
    tongue_gap_mm = round(float(tongue_m.min_gap(cuff_m, 3.0)), 3)

    # 3. Standalone M3x16 and stand-stacked M3x25 cuff screws
    cuff_hw = {}
    for mode, with_stand in (('standalone_M3x16', False), ('with_stand_M3x25', True)):
        rows = []
        for sc in DC.cuff_screws(with_stand=with_stand):
            bolt_s, nut_s = DB._cuff_screw_solids(sc)
            bm, nm = _shape_solid(bolt_s), _shape_solid(nut_s)
            clash = round(float(MQ.overlap(bm, cuff_m) + MQ.overlap(bm, wrist_m) + MQ.overlap(nm, wrist_m)), 4)
            if with_stand:
                clash = round(float(clash + MQ.overlap(bm, stand_m)), 4)
            rows.append({**sc, 'clash_mm3': clash})
        cuff_hw[mode] = rows

    # 4. Wrist-to-palm screw hex-key pass-through clearance through passive_cuff_shoe
    key_clear = {}
    for sx, lbl in ((-14.0, 'wrist_screw_a'), (14.0, 'wrist_screw_b')):
        key_cyl = _shape_solid(cq.Solid.makeCylinder(2.9, 60.0, cq.Vector(sx, -65.0, 0.0), cq.Vector(0, 1, 0)))
        key_clear[lbl] = round(float(MQ.overlap(key_cyl, cuff_m)), 4)

    # 5. All 22 hand screws (17x M3x16 + 5x M3x12) clash check against integrated 23-part assembly in neutral
    F = P.frames('neutral')
    W = {n: _moved(m, F[l]) for n, (l, m) in parts.items()}
    hand_screws = {}
    for s in MC.screws():
        if s.name.startswith('stand'):
            continue
        bolt, nut = (_shape_solid(sh) for sh in MC.screw_solids(s))
        bm, nm = _moved(bolt, F[s.link]), _moved(nut, F[s.link])
        clashes = {n: round(float(v), 3) for n, pm in W.items()
                   if (v := MQ.overlap(pm, bm) + MQ.overlap(pm, nm)) > EPS}
        hand_screws[s.name] = dict(length_mm=s.length, thread_past_nut_mm=round(s.length - s.nut - 4.0, 2),
                                   clashes=clashes)

    return dict(
        cuff_vs_wrist_mm3=cuff_vs_wrist,
        cuff_vs_palm_mm3=cuff_vs_palm,
        cuff_tongue_dryfit=dict(
            shift_y_mm=DC.CUFF_SHIFT_Y,
            powered_station_y_mm=[-3.8, 3.2],
            passive_station_y_mm=[round(-3.8 + DC.CUFF_SHIFT_Y, 2), round(3.2 + DC.CUFF_SHIFT_Y, 2)],
            clash_vs_shoe_mm3=tongue_vs_shoe,
            clash_vs_wrist_mm3=tongue_vs_wrist,
            min_gap_mm=tongue_gap_mm,
        ),
        cuff_screws=cuff_hw,
        wrist_key_passthrough_clash_mm3=key_clear,
        hand_screws=hand_screws,
    )


def check_integrated_motion(parts: dict[str, tuple[str, mf.Manifold]]) -> dict:
    """Check neutral, hero, and all 3 staged near-fist waypoints on the full 23-part assembly."""
    poses = {
        'neutral': 'neutral',
        'hero': 'hero',
        'near_fist_step1': MF.STEPS[0][1],
        'near_fist_step2': MF.STEPS[1][1],
        'near_fist_step3': MF.STEPS[2][1],
    }
    out = {}
    for name, q in poses.items():
        F = P.frames(q)
        W = {n: (l, _moved(m, F[l])) for n, (l, m) in parts.items()}
        hits = {}
        for a, b in itertools.combinations(W, 2):
            if W[a][0] == W[b][0]:
                continue
            v = MQ.overlap(W[a][1], W[b][1])
            if v > EPS:
                hits[f'{a} x {b}'] = round(float(v), 3)
        cuff_gap = min(
            float(W['passive_cuff_shoe'][1].min_gap(W[n][1], 50.0))
            for n in W if W[n][0] != 'palm'
        )
        out[name] = dict(hits=hits, min_cuff_to_moving_digits_mm=round(cuff_gap, 2))
    return out


def run_all(out_json: Path) -> dict:
    cuff_s = DC.build_cuff_shoe()
    parts = integrated_parts()
    printing = check_cuff_printability(cuff_s)
    hardware = check_cuff_and_hardware(parts)
    motion = check_integrated_motion(parts)

    profile_bytes = (HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()
    cuff_sc_ok = all(
        r['clash_mm3'] <= EPS and r['thread_past_nut_mm'] >= 1.0 and r['bore_end_margin_mm'] >= 1.0
        for rows in hardware['cuff_screws'].values() for r in rows
    )
    hand_sc_ok = all(not v['clashes'] and v['thread_past_nut_mm'] >= 0.0 for v in hardware['hand_screws'].values())
    summary = dict(
        cuff_solid_ok=bool(cuff_s.isValid()),
        cuff_print_ok=bool(not printing['islands'] and printing['longest_reach_mm'] <= 3.6 and printing['bed_area_mm2'] >= 800.0),
        cuff_dryfit_ok=bool(hardware['cuff_vs_wrist_mm3'] <= EPS and hardware['cuff_vs_palm_mm3'] <= EPS
                            and hardware['cuff_tongue_dryfit']['clash_vs_shoe_mm3'] <= EPS
                            and hardware['cuff_tongue_dryfit']['clash_vs_wrist_mm3'] <= EPS),
        cuff_screws_ok=cuff_sc_ok,
        wrist_key_access_ok=all(v <= EPS for v in hardware['wrist_key_passthrough_clash_mm3'].values()),
        hand_screws_ok=hand_sc_ok,
        motion_ok=all(not v['hits'] for v in motion.values()),
    )
    data = dict(
        schema='hand20.passive_dressing.verify.v1',
        cuff_source_sha256=DC.source_hash(),
        profile_sha256=hashlib.sha256(profile_bytes).hexdigest(),
        skeleton_sha256=hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest(),
        summary=summary,
        cuff_printability=printing,
        hardware=hardware,
        motion=motion,
    )
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(data, indent=1) + '\n')
    print(json.dumps(summary, indent=1))
    return data


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, default=HERE / 'data' / 'results.json')
    run_all(ap.parse_args().out.resolve())
