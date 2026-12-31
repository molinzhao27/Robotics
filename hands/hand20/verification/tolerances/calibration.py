"""Kinematic calibration, robust pose subsets, and real BRep FK sensitivity (mm, deg).

    python calibration.py --hand PATH_TO_HAND20            # analytic regimes & candidates (~1 s)
    python calibration.py --hand PATH_TO_HAND20 --cad      # plus real 3D BRep FK samples (~1-2 min)

Deterministic worst-case bounds only — no synthetic probabilities, no hardware
powering advice, and never edits CAD or profile.json.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import time
from math import radians
from pathlib import Path

import numpy as np

import tolerances as t

HERE = Path(__file__).resolve().parent
_ENV_OVERLAY = Path(os.environ['HAND20_PROFILE_OVERLAY']) if os.environ.get('HAND20_PROFILE_OVERLAY') else None

# Bench calibration residual (post-zeroing): 0.05 mm feeler over 27 mm zero bar (~0.10 deg),
# plus 0.05 mm dial-indicator repeatability at the palm datum.
CAL_ZERO_DEG = 0.10
CAL_LATERAL_MM = 0.05
ROCK_SAMPLES_DEG = (0.0, 0.05, 0.10, 0.15)


def load_profile(hand: Path, profile_path: Path | None = None):
    """Load slim.profile and optionally overlay poses (e.g. revised pinches) in memory only."""
    profile = t.use(hand)
    overlay = None
    cands = [profile_path] if profile_path is not None else (
        [] if 'hero' in profile.CONFIG['poses'] else ([_ENV_OVERLAY] if _ENV_OVERLAY else [])
    )
    for cand in cands:
        if cand is not None and Path(cand).exists():
            data = json.loads(Path(cand).read_text())
            profile.CONFIG['poses'].update(data['poses'])
            profile.POSES.update({
                name: dict(zip(profile.JOINTS, (float(v) for d in profile.DIGITS for v in row[d]), strict=True))
                for name, row in data['poses'].items()
            })
            overlay = str(Path(cand).resolve())
            break
    return profile, overlay


def _with_spread(profile, base_name: str, spreads: tuple[float | None, ...]) -> dict[str, float]:
    q = dict(profile.pose(base_name))
    for f, v in zip(profile.FINGERS, spreads, strict=True):
        if v is not None:
            q[f'{f}_spread'] = float(v)
    return q


def robust_candidates(profile) -> dict[str, dict[str, float]]:
    """Safer alternative spread conventions that preserve reach / active pinch kinematics."""
    cands = {
        # Preserve default personal straight reach (mcp=pip=dip=0) and thumb, add gentle open fan.
        'personal_fanned': _with_spread(profile, 'personal', (-8.0, -2.0, 2.2, 6.9)),
        # Preserve rest flex angles, add gentle open fan.
        'rest_fanned': _with_spread(profile, 'rest', (-8.0, -2.0, 2.2, 6.9)),
        # Preserve fist flex angles, add spread fan within joint limits to widen curled neighbour gaps.
        'fist_fanned': _with_spread(profile, 'fist', (-8.0, -2.5, 4.0, 10.0)),
    }
    if 'pinch_index' in profile.CONFIG['poses']:
        # Preserve active finger & thumb kinematics verbatim; fan ONLY idle parked fingers.
        # On poses62 (index=+1.21, ring limit +8.0), middle=+5.6 splits index-middle & middle-ring evenly.
        cands['pinch_index_parked'] = _with_spread(profile, 'pinch_index', (None, 5.6, 8.0, 14.0))
    if 'pinch_middle' in profile.CONFIG['poses']:
        cands['pinch_middle_parked'] = _with_spread(profile, 'pinch_middle', (-6.0, None, 6.0, 10.5))
    if 'pinch_ring' in profile.CONFIG['poses']:
        cands['pinch_ring_parked'] = _with_spread(profile, 'pinch_ring', (-9.0, -3.5, None, 6.5))
    if 'pinch_little' in profile.CONFIG['poses']:
        # On poses62 (little=-0.53 lateral opposition, middle limit -7.0), ring=-4.5 splits middle-ring & ring-little.
        cands['pinch_little_parked'] = _with_spread(profile, 'pinch_little', (-14.0, -7.0, -4.5, None))
    return cands


def calibrated_bands() -> t.Bands:
    """Post-calibration residual bands: static link/palm biases absorbed, bench zero & lateral residual left."""
    return t.Bands(
        'held', zero=True,
        palm_lateral=CAL_LATERAL_MM,
        spread_zero_deg=CAL_ZERO_DEG,
        bend_zero_deg=CAL_ZERO_DEG,
    )


def spread_only_loss_per_deg(profile, q) -> dict[str, float]:
    """Neighbour gap loss (mm) per 1 deg of inward spread-zero error on both neighbours."""
    z = t.Bands('held', zero=True, spread_zero_deg=0., bend_zero_deg=0.)
    s1 = t.Bands('held', zero=True, spread_zero_deg=1., bend_zero_deg=0.)
    g0, _ = t.neighbours(profile, q, z)
    g1, _ = t.neighbours(profile, q, s1)
    return {k: round(g0[k]['worst'] - g1[k]['worst'], 3) for k in g0}


def evaluate_pose(profile, q, b_held: t.Bands, b_cal: t.Bands) -> dict:
    """Compare correlated uncalibrated HELD, post-calibration static, press-and-rock, and bench screen."""
    warnings = list(profile.motion_warnings(q))
    g_held, _ = t.neighbours(profile, q, b_held)
    g_cal0, _ = t.neighbours(profile, q, b_cal, tilt=0.)
    g_cal1, _ = t.neighbours(profile, q, b_cal, tilt=1.)
    loss_per_deg = {k: round(g_cal0[k]['worst'] - g_cal1[k]['worst'], 3) for k in g_cal0}
    sp_loss = spread_only_loss_per_deg(profile, q)

    rock_sweep = {}
    for deg in ROCK_SAMPLES_DEG:
        gd, _ = t.neighbours(profile, q, b_cal, tilt=deg)
        rock_sweep[f'{deg:.2f}_deg'] = min(v['worst'] for v in gd.values())

    tight_pair, tight_nom = min(((k, v['nominal']) for k, v in g_held.items()), key=lambda kv: kv[1])
    min_held = min(v['worst'] for v in g_held.values())
    min_cal0 = min(v['worst'] for v in g_cal0.values())

    # Coupled press-and-rock bound (deg/joint) after static calibration.
    max_rock_contact = min(
        (g_cal0[k]['worst'] / loss_per_deg[k] if loss_per_deg[k] > 0 else 99.) for k in g_cal0
    )
    max_rock_020 = min(
        ((g_cal0[k]['worst'] - 0.20) / loss_per_deg[k] if loss_per_deg[k] > 0 else 99.) for k in g_cal0
    )
    max_spread_only = min(
        (g_held[k]['nominal'] / sp_loss[k] if sp_loss[k] > 0 else 99.) for k in g_held
    )

    return {
        'motion_warnings': warnings,
        'tightest_pair': tight_pair,
        'nominal_min_mm': round(tight_nom, 3),
        'uncalibrated_held_min_mm': round(min_held, 3),
        'calibrated_static_min_mm': round(min_cal0, 3),
        'pairs_held': g_held,
        'pairs_calibrated_static': g_cal0,
        'loss_mm_per_deg_all_joints': loss_per_deg,
        'spread_only_loss_mm_per_deg': sp_loss,
        'press_and_rock_min_mm': {k: round(v, 3) for k, v in rock_sweep.items()},
        'coupled_bounds': {
            'max_rock_deg_before_contact': round(max(0., max_rock_contact), 2),
            'max_rock_deg_to_020_reserve': round(max(0., max_rock_020), 2),
            'max_spread_only_deg_before_contact': round(max(0., max_spread_only), 2),
            'max_per_finger_bench_sideways_mm': round(tight_nom / 2., 2),
            'max_per_finger_bench_with_020_reserve_mm': round(max(0., (tight_nom - 0.20) / 2.), 2),
        },
        'verdict': {
            'uncalibrated_held': 'holds' if min_held > 0. else 'closes',
            'calibrated_static': 'holds' if min_cal0 > 0. else 'closes',
            'calibrated_plus_010_rock': 'holds' if rock_sweep['0.10_deg'] > 0. else 'closes',
        },
    }


def pinch_bounds(profile, q, finger: str) -> dict:
    """Coupled angle residual bounds for thumb-to-finger pinch landing accuracy."""
    lm = profile.landmarks(q)
    t_rows, f_rows = lm['thumb'], lm[finger]
    t_deg = float(np.linalg.norm(t_rows[:-1] - t_rows[-1], axis=1).sum()) * radians(1.)
    f_deg = float(np.linalg.norm(f_rows[:-1] - f_rows[-1], axis=1).sum()) * radians(1.)
    comb = t_deg + f_deg
    return {
        'nominal_skin_tip_dist_mm': round(float(np.linalg.norm(t_rows[-1] - f_rows[-1])), 2),
        'combined_mm_per_deg': round(comb, 2),
        'cal_static_residual_mm': round(comb * CAL_ZERO_DEG, 2),
        'max_deg_per_joint_for_1mm': round(1.0 / comb, 2),
        'max_deg_per_joint_for_2mm_soft_tip': round(2.0 / comb, 2),
        'max_deg_per_joint_for_3mm': round(3.0 / comb, 2),
    }


def study(profile, hand: Path, overlay: str | None = None) -> dict:
    b_held, b_cal = t.Bands('held'), calibrated_bands()
    cands = robust_candidates(profile)
    base_names = [n for n in ('personal', 'rest', 'fist', 'hero', 'open', 'spread',
                              'pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little')
                  if n in profile.CONFIG['poses']]
    poses = {n: evaluate_pose(profile, profile.pose(n), b_held, b_cal) for n in base_names}
    candidates = {n: evaluate_pose(profile, q, b_held, b_cal) for n, q in cands.items()}

    pinch_coupled = {}
    for n in ('pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little'):
        if n in profile.CONFIG['poses']:
            pinch_coupled[n] = pinch_bounds(profile, profile.pose(n), n.split('_')[1])

    # Spread-offset relief sweep on straight personal and curled fist.
    relief_sweep = {}
    for family, base in (('personal', 'personal'), ('fist', 'fist')):
        rows = []
        for scale in (0.0, 0.25, 0.5, 0.75, 1.0):
            sp = tuple(round(v * scale, 2) for v in (-8.0, -2.0, 2.2, 6.9))
            q = _with_spread(profile, base, sp)
            ev = evaluate_pose(profile, q, b_held, b_cal)
            rows.append({
                'fan_scale': scale,
                'spread_deg': list(sp),
                'nominal_min_mm': ev['nominal_min_mm'],
                'uncalibrated_held_min_mm': ev['uncalibrated_held_min_mm'],
                'calibrated_static_min_mm': ev['calibrated_static_min_mm'],
                'max_rock_deg_before_contact': ev['coupled_bounds']['max_rock_deg_before_contact'],
            })
        relief_sweep[family] = rows

    return {
        'contract': profile.CONFIG['schema'],
        'physical_test': False,
        'profile_overlay': overlay,
        'calibration_assumptions': {
            'cal_zero_deg': CAL_ZERO_DEG,
            'cal_lateral_mm': CAL_LATERAL_MM,
            'note': 'Deterministic worst-case bounds only. No synthetic probabilities, no hardware powering advice.',
            'false_precision_note': 'Report bench targets at 0.05 mm / 0.05 deg; sub-0.01 mm CAD deltas are masked by 0.05 feeler and unmeasured J1506 bearing play.',
            'boundary_note': 'Distinguishes mechanical tolerance, bearing play, and runout from hard physical stops and closed-loop actuator control.',
        },
        'nominal_poses': poses,
        'robust_candidates': candidates,
        'robust_spread_conventions_deg': {
            n: {f: q[f'{f}_spread'] for f in profile.FINGERS} for n, q in cands.items()
        },
        'pinch_coupled_bounds': pinch_coupled,
        'spread_relief_sweep': relief_sweep,
    }


# ---- real 3D BRep FK comparison --------------------------------------------

def brep_fk(profile, hand: Path, seconds: float = 300.) -> dict:
    """Measure exact 3D BRep neighbour gaps on high-priority worst poses & perturbed controls."""
    from OCP.BOPAlgo import BOPAlgo_Options
    from OCP.OSD import OSD_ThreadPool
    BOPAlgo_Options.SetParallelMode_s(False)
    OSD_ThreadPool.DefaultPool_s(1).Init(1)
    import cadquery as cq
    from handcad.core import place
    from slim import drives, fingers

    start = time.time()
    # Group real 3D BRep parts by finger: metal links, printed cheeks/tips, and moving distal drive stators.
    by_finger: dict[str, list] = {f: [] for f in profile.FINGERS}
    for p in (*fingers.build(), *drives.build()):
        if p.link == 'palm':
            continue
        dig = p.link.split('_')[0]
        if dig in by_finger and p.process in ('machine', 'print', 'cast'):
            by_finger[dig].append(p)
        elif dig in by_finger and p.name.endswith('_stator') and not p.name.endswith('_spread_stator'):
            by_finger[dig].append(p)

    def measure_pose(q: dict[str, float]) -> dict:
        D = profile.delta(q)
        solids = {
            f: cq.Compound.makeCompound([place(p.shape, D[p.link]) for p in plist])
            for f, plist in by_finger.items()
        }
        out_outline = profile.finger_gaps(q)
        pairs = {}
        for a, b in zip(profile.FINGERS, profile.FINGERS[1:]):
            d_brep = float(solids[a].distance(solids[b]))
            d_out = float(out_outline[(a, b)])
            pairs[f'{a}-{b}'] = {
                'brep_mm': round(d_brep, 3),
                'outline_mm': round(d_out, 3),
                'brep_minus_outline_mm': round(d_brep - d_out, 3),
            }
        return pairs

    cands = robust_candidates(profile)
    samples: list[tuple[str, dict[str, float]]] = [
        ('personal', profile.pose('personal')),
        ('rest', profile.pose('rest')),
        ('fist', profile.pose('fist')),
        ('pinch_index', profile.pose('pinch_index')),
        ('pinch_middle', profile.pose('pinch_middle')),
        ('pinch_ring', profile.pose('pinch_ring')),
        ('pinch_little', profile.pose('pinch_little')),
        ('personal_fanned', cands['personal_fanned']),
        ('fist_fanned', cands['fist_fanned']),
        ('pinch_index_parked', cands['pinch_index_parked']),
        ('pinch_ring_parked', cands['pinch_ring_parked']),
        ('pinch_little_parked', cands['pinch_little_parked']),
    ]
    if 'hero' in profile.CONFIG['poses']:
        samples.append(('hero', profile.pose('hero')))

    # Perturbed BRep FK samples: inward spread errors closing ring-little & index-middle.
    def pinch_inward(q_base: dict[str, float], delta_deg: float) -> dict[str, float]:
        q = dict(q_base)
        q['index_spread'] += delta_deg
        q['middle_spread'] -= delta_deg
        q['ring_spread'] += delta_deg
        q['little_spread'] -= delta_deg
        return q

    samples += [
        ('personal_inward_0.20deg', pinch_inward(profile.pose('personal'), 0.20)),
        ('personal_inward_0.50deg', pinch_inward(profile.pose('personal'), 0.50)),
        ('personal_inward_3.80deg_uncal_fault', pinch_inward(profile.pose('personal'), 3.80)),
        ('personal_fanned_inward_0.50deg', pinch_inward(cands['personal_fanned'], 0.50)),
    ]

    results = {}
    for name, q in samples:
        pairs = measure_pose(q)
        results[name] = pairs
        line = '  '.join(f"{k} brep={v['brep_mm']:.2f} (out={v['outline_mm']:.2f})" for k, v in pairs.items())
        print(f'  {name:36s} {line}', flush=True)
        if time.time() - start > seconds:
            raise TimeoutError(f'BRep FK check passed {seconds} s after {len(results)} poses')
    return results


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument('--hand', type=Path, default=HERE.parents[1], help='hand20 folder to read')
    p.add_argument('--profile', type=Path, default=None, help='optional profile.json overlay (read-only)')
    p.add_argument('--cad', action='store_true', help='also run real 3D BRep FK on priority worst samples')
    p.add_argument('--seconds', type=float, default=300., help='CAD time limit')
    p.add_argument('--out', type=Path, default=HERE / 'calibration.json')
    a = p.parse_args()

    profile, overlay = load_profile(a.hand, a.profile)
    data = study(profile, a.hand, overlay)
    data['sha256'] = {s: hashlib.sha256((a.hand / s).read_bytes()).hexdigest() for s in t.SOURCES}
    if overlay:
        data['sha256']['profile_overlay'] = hashlib.sha256(Path(overlay).read_bytes()).hexdigest()

    print('NOMINAL POSES (min neighbour gap mm: nominal | uncal HELD | cal static | cal+0.10 rock | max rock deg)')
    for name, r in data['nominal_poses'].items():
        print(f"  {name:15s} nom={r['nominal_min_mm']:5.2f}  held={r['uncalibrated_held_min_mm']:6.2f}"
              f"  cal={r['calibrated_static_min_mm']:5.2f}  rock.10={r['press_and_rock_min_mm']['0.10_deg']:5.2f}"
              f"  max_rock={r['coupled_bounds']['max_rock_deg_before_contact']:4.2f} deg")
    print('\nROBUST CANDIDATES (safer alternative spread conventions, no profile.json edits)')
    for name, r in data['robust_candidates'].items():
        print(f"  {name:20s} nom={r['nominal_min_mm']:5.2f}  held={r['uncalibrated_held_min_mm']:6.2f}"
              f"  cal={r['calibrated_static_min_mm']:5.2f}  rock.10={r['press_and_rock_min_mm']['0.10_deg']:5.2f}"
              f"  max_rock={r['coupled_bounds']['max_rock_deg_before_contact']:4.2f} deg")

    if a.cad:
        print('\nREAL 3D BREP FK COMPARISON')
        data['brep_fk'] = brep_fk(profile, a.hand, a.seconds)
    elif a.out.exists():
        old = json.loads(a.out.read_text())
        if 'brep_fk' in old and old.get('sha256') == data['sha256']:
            data['brep_fk'] = old['brep_fk']

    a.out.write_text(json.dumps(data, indent=1) + '\n')


if __name__ == '__main__':
    main()
