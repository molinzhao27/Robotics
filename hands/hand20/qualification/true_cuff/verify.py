"""OCCT readback, clearance, threading, fastener/access, motion, printability & bad-mutation proofs."""
from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import sys
import tempfile
from pathlib import Path

import cadquery as cq
import manifold3d as mf
import numpy as np
import shapely
import shapely.geometry as sg
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

HERE = Path(__file__).resolve().parent
_CANDIDATE = HERE.parents[1]
if (_CANDIDATE / 'slim' / 'palm.py').exists() and str(_CANDIDATE) not in sys.path:
    sys.path.insert(0, str(_CANDIDATE))

from slim import palm as SP
from slim import profile as P

HAND20 = Path(SP.__file__).resolve().parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'
for _p in (str(MOCKUP), str(HAND20)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import cad as MC
import check as MQ
import export as ME
import fist as MF
from qualification.passive_tips import export as PE
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import true_cuff_cad as TC

EPS = 1e-3
LAYER, BEAD = 0.20, 0.42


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


def _occt_dist(a: cq.Shape, b: cq.Shape) -> float:
    ex = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    ex.Perform()
    if not ex.IsDone():
        raise RuntimeError('BRepExtrema_DistShapeShape failed')
    return float(ex.Value())


def _evenodd(polys):
    area = sg.Polygon()
    for p in sorted((sg.Polygon(p).buffer(0) for p in polys), key=lambda p: -p.area):
        area = area.symmetric_difference(p)
    return area


def check_printability(shape: cq.Shape, down: np.ndarray) -> dict:
    m = PE.mesh(shape).apply_transform(down)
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
            lip = now.difference(prev.buffer(LAYER * 1.2))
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


def check_occt_step_readback() -> dict:
    """Export each print part to STEP via OCCT, re-import fresh, verify volume/CoM/solids."""
    out = {}
    with tempfile.TemporaryDirectory(prefix='true-cuff-rb-') as td:
        for name, (shape, _, _) in TC.print_parts().items():
            p = Path(td) / f'{name}.step'
            cq.exporters.export(shape, str(p))
            reimp = cq.importers.importStep(str(p))
            solids = reimp.solids().vals()
            s2 = solids[0] if len(solids) == 1 else None
            vol_err = abs(shape.Volume() - s2.Volume()) if s2 else 999.0
            c1, c2 = shape.Center(), (s2.Center() if s2 else cq.Vector(0, 0, 0))
            com_err = (c1 - c2).Length if s2 else 999.0
            out[name] = dict(
                solids=len(solids),
                valid=bool(s2 and s2.isValid()),
                volume_mm3=round(shape.Volume(), 3),
                volume_delta_mm3=round(vol_err, 6),
                com_delta_mm=round(com_err, 6),
            )
    return out


def integrated_parts() -> dict[str, tuple[str, mf.Manifold]]:
    """21 unchanged sliced parts (palm + 15 digit links + 5 swept tips) + 2 split wrist halves."""
    parts = {n: v for n, v in MQ.with_tips('full').items() if not n.endswith('_4_tip') and n != 'wrist'}
    for d, r in PE.kit().items():
        parts[r['name']] = (r['link'], _solid(r['v'], r['f']))
    parts['true_cuff_wrist_proximal'] = ('palm', _shape_solid(TC.build_wrist_proximal()))
    parts['true_cuff_wrist_distal'] = ('palm', _shape_solid(TC.build_wrist_distal()))
    return parts


def check_geometry_and_hardware(
    prox_s: cq.Shape,
    dist_s: cq.Shape,
    parts: dict[str, tuple[str, mf.Manifold]],
    *,
    screw_x_shift: float = 0.0,
) -> dict:
    prox_m = _shape_solid(prox_s)
    dist_m = _shape_solid(dist_s)
    palm_s = MC.palm()
    palm_m = parts['palm'][1]
    stock_wrist_s = MC.wrist()
    stand_s = MC.stand()
    stand_m = _solid(ME.kit()['stand']['v'], ME.kit()['stand']['f'])
    tongue_s = TC.real_cuff_tongue()
    tongue_m = _shape_solid(tongue_s)

    # 1. Exact stock wrist vs swapped placement envelope comparison
    bb_stock = stock_wrist_s.BoundingBox()
    bb_prox, bb_dist = prox_s.BoundingBox(), dist_s.BoundingBox()
    swapped_vs_stock = dict(
        stock_y_mm=[round(bb_stock.ymin, 3), round(bb_stock.ymax, 3)],
        swapped_y_mm=[round(min(bb_prox.ymin, bb_dist.ymin), 3), round(max(bb_prox.ymax, bb_dist.ymax), 3)],
        stock_x_mm=[round(bb_stock.xmin, 3), round(bb_stock.xmax, 3)],
        swapped_x_mm=[round(min(bb_prox.xmin, bb_dist.xmin), 3), round(max(bb_prox.xmax, bb_dist.xmax), 3)],
        stock_z_mm=[round(bb_stock.zmin, 3), round(bb_stock.zmax, 3)],
        swapped_z_mm=[round(min(bb_prox.zmin, bb_dist.zmin), 3), round(max(bb_prox.zmax, bb_dist.zmax), 3)],
        cuff_station_shift_y_mm=TC.CUFF_SHIFT_Y,
        prior_passive_dressing_shift_y_mm=-30.70,
        split_plane_y_mm=TC.SPLIT_Y,
    )

    # 2. Proximal <-> Distal contact & clearance + Palm/Stand mating
    prox_vs_dist_clash = round(float(MQ.overlap(prox_m, dist_m)), 4)
    prox_vs_palm_clash = round(float(MQ.overlap(prox_m, palm_m)), 4)
    dist_vs_palm_clash = round(float(MQ.overlap(dist_m, palm_m)), 4)
    prox_vs_stand_clash = round(float(MQ.overlap(prox_m, stand_m)), 4)
    occt_prox_dist = round(_occt_dist(prox_s, dist_s), 5)  # 0.0 at flush Y=-2.60 axial datum

    # 3. Real unshifted slim/palm.py::cuff_tongue() dry-fit (OCCT exact distance + manifold clash)
    tongue_vs_prox_clash = round(float(MQ.overlap(tongue_m, prox_m)), 4)
    tongue_vs_dist_clash = round(float(MQ.overlap(tongue_m, dist_m)), 4)
    tongue_vs_palm_clash = round(float(MQ.overlap(tongue_m, palm_m)), 4)
    occt_tongue_prox = round(_occt_dist(tongue_s, prox_s), 4)
    occt_tongue_dist = round(_occt_dist(tongue_s, dist_s), 4)
    occt_tongue_palm = round(_occt_dist(tongue_s, palm_s), 4)

    # 4. Rigid cuff_tongue() threading & glove-removal sweep (no stretch needed!)
    #    - Proximal withdrawal: move proximal along -Y out of cuff_tongue()
    #    - Distal separation: once proximal is removed, move cuff_tongue() along -Y off distal
    #      (equivalently, pull distal +Y out of cuff_tongue()'s upper rim without crossing the bead)
    distal_sweep_max = max(
        float(MQ.overlap(tongue_m.translate((0.0, -dy, 0.0)), dist_m))
        for dy in (0.0, 0.5, 1.0, 2.0, 4.0, 6.0, 8.0)
    )
    proximal_sweep_max = max(
        float(MQ.overlap(tongue_m, prox_m.translate((0.0, -dy, 0.0))))
        for dy in (0.0, 0.5, 1.0, 2.0, 4.0, 6.0, 8.0)
    )

    # 5. Clearance coupon dry-fit check (plug seated into all 3 sockets: +0.15, +0.20, +0.25 mm)
    c_base_s, c_plug_s = TC.build_coupon_base(), TC.build_coupon_plug()
    c_base_m = _shape_solid(c_base_s)
    coupon_checks = {}
    for x, clr in zip((-22.0, 0.0, 22.0), TC.COUPON_OFFSETS_MM):
        # Flip plug upside down so its 2.0 mm boss (z=4..6) enters socket (z=3.5..6.0) from top
        plug_seated = c_plug_s.mirror('XY').translate(cq.Vector(x, -2.0, 10.0))
        clash = round(float(MQ.overlap(_shape_solid(plug_seated), c_base_m)), 4)
        coupon_checks[f'offset_{clr:.2f}mm'] = dict(clash_mm3=clash, radial_clear_mm=clr)

    # 6. All 26 M3 fasteners (20 hinge + 2 wrist_screw_a/b + 4 stand_screw_*) + hex-key access
    F = P.frames('neutral')
    W = {n: _moved(m, F[l]) for n, (l, m) in parts.items()}
    W['stand'] = stand_m
    W['cuff_tongue'] = tongue_m
    fasteners = {}
    for s in MC.screws():
        bolt, nut = (_shape_solid(sh) for sh in MC.screw_solids(s))
        if screw_x_shift and s.name.startswith('wrist_screw'):
            bolt = bolt.translate((screw_x_shift, 0.0, 0.0))
        bm, nm = _moved(bolt, F[s.link]), _moved(nut, F[s.link])
        clashes = {n: round(float(v), 3) for n, pm in W.items()
                   if (v := MQ.overlap(pm, bm) + MQ.overlap(pm, nm)) > EPS}
        fasteners[s.name] = dict(
            length_mm=s.length,
            thread_past_nut_mm=round(s.length - s.nut - 4.0, 2),
            clashes=clashes,
        )

    # Hex-key access check: 2.5 mm hex driver shaft (Ø5.6 mm envelope) from Y=-65 up to screw head
    hex_access = {}
    for sx, lbl in ((-14.0, 'wrist_screw_a'), (14.0, 'wrist_screw_b')):
        cyl = _shape_solid(cq.Solid.makeCylinder(2.8, 60.5, cq.Vector(sx, -65.0, 0.0), cq.Vector(0, 1, 0)))
        hex_access[lbl] = round(float(MQ.overlap(cyl, prox_m) + MQ.overlap(cyl, stand_m)), 4)
    for i, (sx, sz) in enumerate(((-18, -8), (-18, 8), (18, -8), (18, 8)), 1):
        cyl = _shape_solid(cq.Solid.makeCylinder(2.8, 37.0, cq.Vector(sx, -65.0, sz), cq.Vector(0, 1, 0)))
        hex_access[f'stand_screw_{i}'] = round(float(MQ.overlap(cyl, stand_m)), 4)

    return dict(
        swapped_vs_stock=swapped_vs_stock,
        wrist_mating=dict(
            prox_vs_dist_clash_mm3=prox_vs_dist_clash,
            prox_vs_palm_clash_mm3=prox_vs_palm_clash,
            dist_vs_palm_clash_mm3=dist_vs_palm_clash,
            prox_vs_stand_clash_mm3=prox_vs_stand_clash,
            occt_prox_dist_contact_mm=occt_prox_dist,
            spigot_radial_clear_mm=TC.SPIGOT_RADIAL_CLEAR_MM,
            spigot_axial_clear_mm=TC.SPIGOT_AXIAL_CLEAR_MM,
        ),
        cuff_tongue_dryfit=dict(
            shift_y_mm=TC.CUFF_SHIFT_Y,
            clash_vs_proximal_mm3=tongue_vs_prox_clash,
            clash_vs_distal_mm3=tongue_vs_dist_clash,
            clash_vs_palm_mm3=tongue_vs_palm_clash,
            occt_min_gap_proximal_mm=occt_tongue_prox,
            occt_min_gap_distal_mm=occt_tongue_dist,
            occt_min_gap_palm_mm=occt_tongue_palm,
        ),
        threading_and_removal=dict(
            rigid_cuff_withdraw_minus_y_off_distal_clash_mm3=round(distal_sweep_max, 4),
            proximal_withdraw_minus_y_out_of_cuff_clash_mm3=round(proximal_sweep_max, 4),
        ),
        coupon_checks=coupon_checks,
        fasteners=fasteners,
        hex_key_access_clash_mm3=hex_access,
    )


def check_motion(parts: dict[str, tuple[str, mf.Manifold]]) -> dict:
    """Check neutral, personal, hero, rest, open, spread, and 3 near-fist waypoints."""
    tongue_m = _shape_solid(TC.real_cuff_tongue())
    all_parts = {**parts, 'cuff_tongue_dryfit': ('palm', tongue_m)}
    poses = {
        'neutral': 'neutral',
        'personal': 'personal',
        'hero': 'hero',
        'rest': 'rest',
        'open': 'open',
        'spread': 'spread',
        'near_fist_step1': MF.STEPS[0][1],
        'near_fist_step2': MF.STEPS[1][1],
        'near_fist_step3': MF.STEPS[2][1],
    }
    out = {}
    for name, q in poses.items():
        F = P.frames(q)
        W = {n: (l, _moved(m, F[l])) for n, (l, m) in all_parts.items()}
        hits = {}
        for a, b in itertools.combinations(W, 2):
            if W[a][0] == W[b][0]:
                continue
            v = MQ.overlap(W[a][1], W[b][1])
            if v > EPS:
                hits[f'{a} x {b}'] = round(float(v), 3)
        cuff_gap = min(
            float(W['cuff_tongue_dryfit'][1].min_gap(W[n][1], 50.0))
            for n in W if W[n][0] != 'palm'
        )
        out[name] = dict(hits=hits, min_cuff_to_moving_digits_mm=round(cuff_gap, 2))
    return out


def check_bad_mutations(parts: dict[str, tuple[str, mf.Manifold]]) -> dict:
    """Deliberate bad mutations: prove verifier catches cuff clash, spigot clash, fastener clash."""
    # Mutation 1: Negative cuff clearance (-0.25 mm) -> cuff_tongue must clash with distal
    bad_dist_1 = TC.build_wrist_distal(neck_clear=-0.25, bead_clear=-0.25)
    m1 = check_geometry_and_hardware(TC.build_wrist_proximal(), bad_dist_1, parts)
    caught_cuff = m1['cuff_tongue_dryfit']['clash_vs_distal_mm3'] > 1.0

    # Mutation 2: Oversized spigot (+1.2 mm) -> proximal must clash with distal
    bad_prox_2 = TC.build_wrist_proximal(spigot_w=TC.SPIGOT_W + 1.2)
    m2 = check_geometry_and_hardware(bad_prox_2, TC.build_wrist_distal(), parts)
    caught_spigot = m2['wrist_mating']['prox_vs_dist_clash_mm3'] > 1.0

    # Mutation 3: Misaligned wrist_screw (+2.0 mm in X) -> fastener must clash with wrist/palm
    m3 = check_geometry_and_hardware(TC.build_wrist_proximal(), TC.build_wrist_distal(), parts, screw_x_shift=2.0)
    caught_screw = bool(m3['fasteners']['wrist_screw_a']['clashes'])

    return dict(
        cuff_interference_caught=caught_cuff,
        cuff_interference_mm3=m1['cuff_tongue_dryfit']['clash_vs_distal_mm3'],
        spigot_interference_caught=caught_spigot,
        spigot_interference_mm3=m2['wrist_mating']['prox_vs_dist_clash_mm3'],
        fastener_misalignment_caught=caught_screw,
        fastener_misalignment_clashes=m3['fasteners']['wrist_screw_a']['clashes'],
        all_caught=bool(caught_cuff and caught_spigot and caught_screw),
    )


def run_all(out_json: Path) -> dict:
    prox_s = TC.build_wrist_proximal()
    dist_s = TC.build_wrist_distal()
    parts = integrated_parts()

    occt_rb = check_occt_step_readback()
    printing = {name: check_printability(sh, down) for name, (sh, down, _) in TC.print_parts().items()}
    hardware = check_geometry_and_hardware(prox_s, dist_s, parts)
    motion = check_motion(parts)
    mutations = check_bad_mutations(parts)

    rb_ok = all(r['solids'] == 1 and r['valid'] and r['volume_delta_mm3'] < 1e-2 and r['com_delta_mm'] < 1e-4 for r in occt_rb.values())
    print_ok = all(not p['islands'] and p['longest_reach_mm'] <= 3.6 and p['bed_area_mm2'] >= 150.0 for p in printing.values())
    wm = hardware['wrist_mating']
    ct = hardware['cuff_tongue_dryfit']
    th = hardware['threading_and_removal']
    cuff_ok = (
        ct['shift_y_mm'] == 0.0
        and ct['clash_vs_proximal_mm3'] <= EPS
        and ct['clash_vs_distal_mm3'] <= EPS
        and ct['clash_vs_palm_mm3'] <= EPS
        and ct['occt_min_gap_proximal_mm'] >= 0.30
        and ct['occt_min_gap_distal_mm'] >= 0.30
        and ct['occt_min_gap_palm_mm'] >= 0.0
    )
    mating_ok = (
        wm['prox_vs_dist_clash_mm3'] <= EPS
        and wm['prox_vs_palm_clash_mm3'] <= EPS
        and wm['dist_vs_palm_clash_mm3'] <= EPS
        and wm['prox_vs_stand_clash_mm3'] <= EPS
        and wm['occt_prox_dist_contact_mm'] <= 1e-4
    )
    threading_ok = (
        th['rigid_cuff_withdraw_minus_y_off_distal_clash_mm3'] <= EPS
        and th['proximal_withdraw_minus_y_out_of_cuff_clash_mm3'] <= EPS
    )
    coupon_ok = all(v['clash_mm3'] <= EPS for v in hardware['coupon_checks'].values())
    fasteners_ok = all(not v['clashes'] and v['thread_past_nut_mm'] >= 0.0 for v in hardware['fasteners'].values())
    hex_ok = all(v <= EPS for v in hardware['hex_key_access_clash_mm3'].values())
    motion_ok = all(not v['hits'] for v in motion.values())

    profile_bytes = (HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()
    summary = dict(
        cold_unpowered_standin=True,
        occt_step_readback_ok=rb_ok,
        printability_ok=print_ok,
        wrist_mating_ok=mating_ok,
        cuff_true_station_dryfit_ok=cuff_ok,
        threading_and_removal_ok=threading_ok,
        coupon_ok=coupon_ok,
        fasteners_ok=fasteners_ok,
        hex_key_access_ok=hex_ok,
        motion_ok=motion_ok,
        bad_mutations_caught_ok=mutations['all_caught'],
        all_passed=all([rb_ok, print_ok, mating_ok, cuff_ok, threading_ok, coupon_ok, fasteners_ok, hex_ok, motion_ok, mutations['all_caught']]),
    )
    data = dict(
        schema='hand20.true_cuff.verify.v1',
        source_sha256=TC.source_hash(),
        profile_sha256=hashlib.sha256(profile_bytes).hexdigest(),
        skeleton_sha256=hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest(),
        summary=summary,
        occt_step_readback=occt_rb,
        printability=printing,
        hardware=hardware,
        motion=motion,
        bad_mutations=mutations,
    )
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(data, indent=1) + '\n')
    print(json.dumps(summary, indent=1))
    if not summary['all_passed']:
        raise SystemExit(1)
    return data


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    run_all(ap.parse_args().out.resolve())
