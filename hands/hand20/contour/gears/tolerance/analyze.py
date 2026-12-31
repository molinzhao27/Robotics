"""3D geometric tolerance, jam-onset, and deterministic stackup analyzer for Contour m0.5/z20 miter drives.

Builds directly on existing verified gear evidence in `../results/{mesh_summary,errors,brep,loads}.json`
without repeating prior calculations, adding:
  1. Exact explanation of the ~0.010 mm B-rep tooth gap (toe taper: 0.015 * 4.639 / 7.071 = 0.00984 mm).
  2. 8-joint phase & mounting sweep (all 4 mirrored + 4 native joints across active flexion limits).
  3. Exact 3D jam-onset thresholds (Manifold3D bisection + exact OCCT B-Rep spot checks near onset)
     on representative mirrored (`index_mcp`) and native (`little_mcp`, `little_pip`) pairs.
  4. Deterministic (no blind Gaussian/RSS) backlash & runout budget consuming the 0.020 mm toe / 0.030 mm heel gap:
     MR106 MC3 axial float, external motor rotor endplay, DIN 988 vs selective ±0.005 mm shims,
     shaft axis offset/angle (DATUMS.md 0.02 mm), and CT-GR01 pitch/runout (f_pt=0.006, F_p=0.018, F_r=0.012).
  5. Metrology & bench-cassette measurement sensitivity (0.001 mm DTI at 45 mm test arm).

No geometry is modified. No blind probability assumptions. No safe-load or manufacture claims.
"""
from __future__ import annotations
import json
import sys
import time
from math import cos, degrees, pi, radians, sin, sqrt
from pathlib import Path
import numpy as np

TOL_DIR = Path(__file__).resolve().parent
GEARS_DIR = TOL_DIR.parent
if str(GEARS_DIR) not in sys.path:
    sys.path.insert(0, str(GEARS_DIR))

import onecpu
onecpu.limit_one_thread()

import cadquery as cq
import manifold3d as mf
import miter as G

JOINTS_8 = ('index_mcp', 'index_pip', 'middle_mcp', 'middle_pip', 'ring_mcp', 'ring_pip', 'little_mcp', 'little_pip')
REP_JOINTS = ('index_mcp', 'little_mcp', 'little_pip')  # mirrored standard, native long-hub, native 2.5mm short-pinion
VOL_HIT = 2e-7


def to_manifold(shape: cq.Shape, tol: float = 0.001, ang: float = 0.25) -> mf.Manifold:
    v, f = shape.tessellate(tol, ang)
    v = np.array([p.toTuple() for p in v], dtype=np.float64)
    f = np.array(f, dtype=np.int64)
    _, i, k = np.unique(np.round(v, 7), axis=0, return_index=True, return_inverse=True)
    v = v[i]
    f = k.reshape(-1)[f]
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    m = mf.Manifold(mf.Mesh64(vert_properties=v, tri_verts=f.astype(np.uint64)))
    assert m.status() == mf.Error.NoError, m.status()
    return m


def trimmed_pair_mf(joint: str):
    """Build nominal pinion & joint_gear manifolds with proper mirror handling, trimmed to toothed zone."""
    mirror = G.JOINTS[joint]['side'] < 0
    parts = {p.name: p.shape for p in G.drive(joint, mirror=mirror, exclude=('dowel',))}
    pm = to_manifold(parts['pinion']).trim_by_plane((0., 1., 0.), -5.6)
    gm = to_manifold(parts['joint_gear']).trim_by_plane((-1., 0., 0.) if mirror else (1., 0., 0.), 3.2)
    return pm, gm, mirror, parts['pinion'], parts['joint_gear']


def pose_pair(pm: mf.Manifold, gm: mf.Manifold, joint: str, q: float, mirror: bool,
              ds_p: float = 0.0, ds_g: float = 0.0, dz: float = 0.0, tilt_deg: float = 0.0):
    """Place pinion & gear at flexion q with mounting errors:
    ds_p > 0 pushes pinion toward apex (+Y); ds_g > 0 pushes gear toward apex (-X native / +X mirrored);
    dz offsets pinion axis along Z; tilt_deg tilts pinion axis about Z (closing shaft angle if >0 native).
    """
    ang_p = G.pinion_angle(joint, q, mirror=mirror)
    sgn_x = 1.0 if mirror else -1.0  # toward apex along X
    sgn_tilt = -1.0 if mirror else 1.0
    P = pm.rotate((0.0, ang_p, 0.0)).rotate((0.0, 0.0, sgn_tilt * tilt_deg)).translate((0.0, ds_p, dz))
    Q = gm.rotate((-q, 0.0, 0.0)).translate((sgn_x * ds_g, 0.0, 0.0))
    return P, Q


def bisect_onset(pm, gm, joint, q, mirror, axis_fn, lo=0.0, hi=0.12, tol=2e-4):
    """Find smallest error magnitude where a nominal *centred* pair (zero gear rock) first makes single-flank contact.

    NOTE: Neutral-centred first-flank contact does NOT by itself prove inability to rotate (double-flank jam).
    For symmetric axial closing (ds_p = ds_g), both flanks close together so centred touch coincides with complete
    loss of backlash at the toe. For asymmetric errors (single-gear shift, hypoid dz), the gear can still rock
    into remaining backlash (see ../results/errors.json: dz=0.020 mm retains 0.0215-0.0227 mm play).
    """
    def hits(val):
        P, Q = pose_pair(pm, gm, joint, q, mirror, **axis_fn(val))
        return (P ^ Q).volume() > VOL_HIT

    assert not hits(lo), f'Already touching at {lo}'
    while not hits(hi) and hi < 2.0:
        hi *= 2.0
    assert hits(hi), f'Never jammed up to {hi}'
    a, b = lo, hi
    while b - a > tol:
        m = 0.5 * (a + b)
        if hits(m):
            b = m
        else:
            a = m
    return round(0.5 * (a + b), 4)


def brep_spot_check(p_shape: cq.Shape, g_shape: cq.Shape, joint: str, q: float, mirror: bool,
                    ds_p: float = 0.0, ds_g: float = 0.0, dz: float = 0.0, tilt_deg: float = 0.0) -> dict:
    """Exact OCCT B-Rep distance and intersection volume (no triangles) near jam onset."""
    O = cq.Vector()
    ang_p = G.pinion_angle(joint, q, mirror=mirror)
    sgn_x = 1.0 if mirror else -1.0
    sgn_tilt = -1.0 if mirror else 1.0
    cut = cq.Workplane().box(20, 5.6, 20, centered=(True, False, True)).translate((0, -5.6, 0)).val()
    P = p_shape.intersect(cut).rotate(O, cq.Vector(0, 1, 0), ang_p)
    if tilt_deg:
        P = P.rotate(O, cq.Vector(0, 0, 1), sgn_tilt * tilt_deg)
    if ds_p or dz:
        P = P.translate(cq.Vector(0.0, ds_p, dz))
    Q = g_shape.rotate(O, cq.Vector(1, 0, 0), -q)
    if ds_g:
        Q = Q.translate(cq.Vector(sgn_x * ds_g, 0.0, 0.0))
    dist = float(P.distance(Q))
    ov = abs(float(P.intersect(Q).Volume())) if dist < 1e-4 else 0.0
    return {'brep_min_dist_mm': round(dist, 5), 'brep_overlap_mm3': round(ov, 5)}


def toe_heel_geometry() -> dict:
    r_toe = G.TOE * sqrt(2)
    r_heel = G.RE
    ratio = r_toe / r_heel
    jn_heel = G.JN
    jn_toe = jn_heel * ratio
    return {
        'outer_cone_dist_R_heel_mm': round(r_heel, 4),
        'toe_cone_dist_R_toe_mm': round(r_toe, 4),
        'toe_to_heel_scale': round(ratio, 4),
        'normal_backlash_heel_mm': round(jn_heel, 4),
        'normal_backlash_toe_mm': round(jn_toe, 4),
        'centred_flank_gap_heel_mm': round(jn_heel / 2, 5),
        'centred_flank_gap_toe_mm': round(jn_toe / 2, 5),
        'why_brep_reads_0p010mm': (
            f'Nominal heel normal backlash is {jn_heel:.3f} mm (+/-{jn_heel/2:.3f} mm centred per flank), '
            f'which tapers linearly with cone distance to {jn_toe:.4f} mm (+/-{jn_toe/2:.5f} mm centred) at the toe '
            f'(R_toe/R_heel = {ratio:.4f}). Exact B-Rep minimum distance therefore reads ~0.00984-0.01003 mm at the toe.'
        ),
    }


def dimensional_definitions() -> dict:
    """Explicit sign and datum definitions for future builders and metrology scripts."""
    return {
        'frame': 'Joint-local frame (mm, deg): origin = common gear apex, +X = joint axis toward gear-side cheek (native side=+1; X-mirrored for side=-1), motor on -Y.',
        'ds_p_mm': 'Pinion axial displacement along its axis: >0 pushes pinion TOWARD apex (closes mesh); <0 pulls pinion AWAY from apex (opens mesh; direction of bevel thrust F_a).',
        'ds_g_mm': 'Joint-gear axial displacement along X: >0 pushes gear TOWARD apex (closes mesh); <0 pulls gear AWAY from apex (opens mesh; direction of bevel thrust F_a).',
        'dz_mm': 'Hypoid shaft-axis offset perpendicular to both axes (Z): shifts contact toward heel/toe and creates one-flank phase shift before double-flank binding.',
        'tilt_deg': 'Shaft-angle error ΔΣ about Z: >0 closes shaft angle below 90 deg (reduces backlash); <0 opens shaft angle above 90 deg.',
        'neutral_first_contact_vs_full_jam': (
            'Neutral-centred first-flank contact is measured with the gear held at nominal angle q (zero rock). '
            'Complete loss of backlash (double-flank bind/jam) requires free play to reach 0.0 mm across BOTH flanks '
            '(e.g. symmetric axial closing >= ~0.022-0.030 mm per gear toward apex, per errors.json).'
        ),
    }


def deterministic_budget() -> dict:
    """Deterministic worst-case backlash sensitivity table (no blind Gaussian/RSS assumptions, no certainty claims)."""
    slope_1 = 2 * sin(G.ALPHA) * sin(pi / 4)  # 0.48369 mm normal heel backlash per mm axial shift of ONE gear
    jn_heel = G.JN                            # 0.030 mm nominal heel normal backlash
    jn_toe = jn_heel * (G.TOE * sqrt(2) / G.RE)  # 0.01969 mm nominal toe normal backlash
    single_gear_zero_heel_mm = round(jn_heel / slope_1, 4)  # 0.0620 mm closing shift on one gear to consume 0.030 mm heel

    contributors = {
        'unshimmed_housing_motor_stack_0p11mm': {
            'source': 'gears/results/loads.json (why_shims: apex-to-motor 0.05 + hub/pinion 0.02 + axis height 0.02 + gear mount 0.02)',
            'status': 'estimated_tolerance_bound (to be measured per build)',
            'input_error': 'up to 0.110 mm combined axial if all tolerances stack in the closing direction',
            'heel_backlash_consumed_if_all_closing_mm': round(slope_1 * 0.110, 4),
            'toe_backlash_consumed_if_all_closing_mm': round(slope_1 * 0.110 * (jn_toe / jn_heel), 4),
            'can_exhaust_0p030_heel_if_closing': True,
            'note': 'Directional worst-case bound only: opening or cancelling tolerances will not bind, but closing stackup can exhaust 0.030 mm without shimming.',
        },
        'mr106_mc3_unpreloaded_axial_endplay': {
            'source': 'docs/evidence/research/gearing.md (NSK E126h Table 7.6: MC3 5-10 um radial -> ~0.05-0.10 mm estimated axial play)',
            'status': 'handbook_estimate (actual bearing axial play unmeasured)',
            'input_error': '0.050 to 0.100 mm bidirectional pinion axial float',
            'heel_backlash_shift_if_closing_mm': [round(slope_1 * 0.05, 4), round(slope_1 * 0.10, 4)],
            'toe_backlash_shift_if_closing_mm': [round(slope_1 * 0.05 * (jn_toe / jn_heel), 4), round(slope_1 * 0.10 * (jn_toe / jn_heel), 4)],
            'single_gear_closing_shift_to_consume_0p030_heel_mm': single_gear_zero_heel_mm,
            'exceeds_0p030_heel_at_lower_bound_0p05mm': False,
            'exceeds_0p030_heel_at_upper_bound_0p10mm': True,
            'direction_note': (
                'Under bevel thrust F_a the pinion is pushed AWAY from the apex (opening backlash). '
                'Backlash loss occurs only if endplay shifts the pinion TOWARD the apex (+ds_p); '
                'lower bound (0.05 mm -> 0.0242 mm) is below 0.030 mm heel, while upper bound (>0.062 mm) can exhaust 0.030 mm.'
            ),
            'mitigation': 'Axially locate/retain MR106 outer ring (e.g. rear lip or retaining compound) and measure actual axial endplay on bench; no guarantee without hardware test.',
        },
        'external_motor_rotor_endplay_0p02_to_0p05mm': {
            'source': 'Mosrac J1506 unpublished axial play (assumed sensitivity range 0.02-0.05 mm; UNMEASURED)',
            'status': 'unmeasured_assumption',
            'input_error': '0.020 to 0.050 mm rotor axial float (if MR106 outer ring slides)',
            'heel_backlash_shift_if_closing_mm': [round(slope_1 * 0.02, 4), round(slope_1 * 0.05, 4)],
            'mitigation': 'Measure actual J1506 axial play on bench before shimming; do not rely on a floating MR106 outer ring.',
        },
        'din988_standard_shim_tolerance': {
            'source': 'HANDOFF.md / loads.json (DIN 988 3x6x0.20 thickness -0.04/0 mm)',
            'status': 'catalog_tolerance',
            'input_error': '0.040 mm single shim (up to 0.080 mm both)',
            'heel_backlash_shift_if_closing_mm': round(slope_1 * 0.04, 4),
            'note': 'One shim thickness swing alone consumes ~64% of 0.030 mm heel budget; use selective precision shims (+/-0.005 mm) sorted by micrometer.',
        },
        'selective_precision_shims_pm0p005mm_both': {
            'source': 'CT-GR01.pdf Note 3 (precision-ground shims +/-0.005 mm on both gears)',
            'status': 'specified_target (unquoted)',
            'input_error': '0.005 mm per gear (0.010 mm both)',
            'heel_backlash_shift_if_closing_mm': round(slope_1 * 0.010, 4),
        },
        'shaft_axis_offset_0p02mm': {
            'source': 'DATUMS.md (seat axis concentric/level with joint axis within 0.02 mm) & errors.json',
            'status': 'specified_target (to be CMM/gauge-pin verified)',
            'input_error': '0.020 mm hypoid offset (dz)',
            'heel_backlash_consumed_mm': round(0.0303 - 0.0215, 4),  # from audited errors.json: 0.0088 mm (leaves 0.0215 mm play)
        },
        'shaft_angle_error_0p10deg': {
            'source': 'DATUMS.md (0.02 mm over ~11 mm bearing/cheek span ~ 0.10 deg) & errors.json (0.2 deg -> 0.0167 mm)',
            'status': 'derived_from_datum_spec',
            'input_error': '0.10 deg closing shaft angle',
            'heel_backlash_consumed_mm': round((0.0303 - 0.0136) / 2, 4),  # 0.0084 mm
        },
        'ct_gr01_gear_runout_and_pitch_pair': {
            'source': 'CT-GR01.pdf (single pitch 0.006, total pitch 0.018, radial runout 0.012 to Ø6/Ø5.6 datum)',
            'status': 'requested_drawing_spec (unquoted)',
            'input_error': '2x radial runout*tan(20)*sin(45) + 2x single pitch -> ~0.018 mm worst-case pair',
            'heel_backlash_consumed_mm': round(2 * 0.012 * 0.2574 + 0.012, 4),
            'note': 'Matched-pair roll check in CT-GR01 requests <= 0.010 mm rolled free-play variation over the used arc.',
        },
    }

    # Deterministic post-shimming operating budget (conditional on bench-verified bearing location, selective ±0.005 shims,
    # DATUMS.md 0.02 mm axis alignment, and CT-GR01 rolled-pair <= 0.010 mm variation):
    post_shim_static_variation = (
        contributors['selective_precision_shims_pm0p005mm_both']['heel_backlash_shift_if_closing_mm']   # 0.0048
        + 0.0100                                                                                        # CT-GR01 matched-pair rolled variation cap
        + 0.0040                                                                                        # assumed residual thermal/elastic/retained-bearing play (to be measured)
    )
    unrolled_controlled_worst = (
        contributors['selective_precision_shims_pm0p005mm_both']['heel_backlash_shift_if_closing_mm']
        + contributors['shaft_axis_offset_0p02mm']['heel_backlash_consumed_mm']
        + contributors['shaft_angle_error_0p10deg']['heel_backlash_consumed_mm']
        + contributors['ct_gr01_gear_runout_and_pitch_pair']['heel_backlash_consumed_mm']
    )

    deg_per_0p01_jn = degrees(0.01 / (G.RP * cos(G.ALPHA)))  # 0.122 deg
    arm_45_mm_per_0p01_jn = radians(deg_per_0p01_jn) * 45.0   # 0.0958 mm
    return {
        'dimensional_definitions': dimensional_definitions(),
        'backlash_slope_mm_per_mm_one_gear': round(slope_1, 5),
        'contributors': contributors,
        'summary_deterministic_no_rss': {
            'nominal_heel_backlash_mm': jn_heel,
            'nominal_toe_backlash_mm': round(jn_toe, 4),
            'with_matched_pair_shimming_and_located_mr106_consumed_mm': round(post_shim_static_variation, 4),
            'remaining_margin_vs_0p030_heel_mm': round(jn_heel - post_shim_static_variation, 4),
            'remaining_margin_vs_0p020_min_band_mm': round(0.020 - post_shim_static_variation, 4),
            'without_matched_pair_shimming_worst_case_consumed_mm': round(unrolled_controlled_worst, 4),
            'bounded_conditions': (
                'WITHOUT modifying CAD geometry, maintaining positive backlash (avoiding double-flank bind at the toe) '
                'requires keeping total closing normal-backlash loss below 0.030 mm heel (~0.020 mm toe). '
                'That is conditional on: (a) bench-verified axial location of MR106 (limiting +ds_p closing float well below '
                'the 0.062 mm single-gear heel-exhaustion bound; no guarantee on adhesive/seat without test), '
                '(b) selective equal-step shimming (+/-0.005 mm) while rolling through the full arc, and '
                '(c) vendor-verified CT-GR01 <=0.010 mm rolled play variation. If tolerances stack in the closing direction '
                'without (a)+(b), closing consumption can reach 0.040-0.053+ mm and exhaust the 0.030 mm backlash.'
            ),
            'if_looser_backlash_needed_without_cad_change': (
                'Assembled normal heel backlash can be opened from 0.030 to 0.040 mm (+0.010 mm) purely by adding +0.010 mm '
                'thicker shims on BOTH gears (zero CAD edit; shifts bench-arm play from 0.37 deg to 0.49 deg, '
                'index fingertip play from 0.61 to 0.82 mm).'
            ),
        },
        'metrology_bench_cassette_45mm_arm': {
            'tangential_play_per_0p010mm_heel_backlash_mm': round(arm_45_mm_per_0p01_jn, 4),
            'nominal_0p030mm_play_at_45mm_arm_mm': round(3 * arm_45_mm_per_0p01_jn, 4),
            'accept_band_0p020_to_0p040mm_at_45mm_arm_mm': [round(2 * arm_45_mm_per_0p01_jn, 4), round(4 * arm_45_mm_per_0p01_jn, 4)],
            'dti_resolution_required_mm': 0.001,
            'optical_metrology_note': '0.001 mm mechanical lever DTI on 45 mm arm resolves 0.0001 mm normal backlash (100x finer than 0.010 mm margin); optical/video CMM only needed for housing Ø10 H6 vs Ø4.5 H7 axis intersection (<=0.02 mm).',
        },
    }


def fea_cap_deflection_assessment() -> dict:
    """Directional decomposition of independent FEA middle_mcp_cap deflection (contour-strength62/results.json).

    Does NOT blindly subtract scalar max_disp_mm from 0.030 mm backlash or claim confirmed binding;
    keeps unmeasured nodal-vector ambiguity explicitly visible.
    """
    return {
        'source_record': 'snapshots/contour-strength62/hand20/contour/strength/results.json (middle_mcp_cap, 17-4PH H900, h=0.13mm, bonded_legs)',
        'reported_scalar_max_disp_mm': {
            'gear_035Nm_17_4PH': 0.0187,
            'tip_press_5N_with_gear_0517Nm_17_4PH': 0.0277,
            'gear_090Nm_stall_17_4PH': 0.0482,
            'gear_035Nm_7075_T651_comparison': 0.0502,
            'tip_press_5N_with_gear_7075_T651_comparison': 0.0743,
        },
        'record_limitation_explicit_ambiguity': (
            'results.json stores only global scalar peak displacement magnitude (max_disp_mm) on mcp_cap, '
            'NOT the 3-component nodal displacement vectors (u_x, u_y, u_z) at the MR106 bearing bore vs the Ø4.5 cheek bores. '
            'Therefore, the exact split between common-mode cap motion, opening separation, and mesh-closing relative error is UNMEASURED in the current FEA record.'
        ),
        'directional_physics_decomposition': {
            'harmless_or_opening_directions': (
                '1. Common-mode cap translation relative to bonded_legs (moves pinion nose and cheek bores together -> zero relative mesh error). '
                '2. Bevel separating forces F_r and F_a push pinion (-Y/-X) and gear (+X/+Y) AWAY from the apex -> OPENS backlash (does not bind, though shifts contact toward heel).'
            ),
            'mesh_tightening_or_edge_loading_directions': (
                '1. Tangential force F_t (84.5 N @ 0.35 Nm; 132.9 N @ 0.55 Nm) drives opposite +/-Z deflections at the nose vs cheek bores -> relative hypoid offset Δz. '
                'From 3D audit, Δz = 0.0115 mm touches the centred flank and Δz = 0.020 mm consumes 0.0088 mm heel play while concentrating contact at the heel (R = 6.41-7.08 mm). '
                '2. Induced closing shaft-angle tilt ΔΣ between nose and cheek axes consumes ~0.084 mm/deg (0.366 deg centred onset).'
            ),
        },
        'conclusion_no_blind_subtraction': (
            'Do NOT blindly subtract scalar 0.019-0.028 mm from 0.030 mm heel backlash or claim confirmed binding: '
            'much of the peak scalar displacement is common-mode or separating/opening. However, if even 40-70% of 0.019-0.028 mm '
            'appears as differential Δz or closing tilt under load, it will consume a major fraction of the 0.010 mm centred toe gap '
            'and drive heel edge-loading. Action: extract relative nodal (u_x, u_y, u_z) & axis-tilt between MR106 bore and Ø4.5 cheek bores '
            'in the FEA postprocessor AND verify loaded backlash on the 45 mm bench cassette (keep 17-4PH H900; 7075-T651 at 2.68x deflection is rejected).'
        ),
    }


def run_analysis(out_path: Path | None = None) -> dict:
    t0 = time.time()

    # 1. All 8 joints: active-limit phase & nominal gap sweep (both mirrored & native)
    eight_joint_sweep = {}
    for jid in JOINTS_8:
        pm, gm, mirror, _, _ = trimmed_pair_mf(jid)
        lo, hi = G.JOINTS[jid]['lim']
        qs = [float(lo), 0.0, round(0.5 * hi, 1), float(hi)]
        gaps, max_ov = [], 0.0
        for q in qs:
            P, Q = pose_pair(pm, gm, jid, q, mirror)
            ov = float((P ^ Q).volume())
            g = float(P.min_gap(Q, 0.05))
            max_ov = max(max_ov, ov)
            gaps.append(round(g, 4))
        eight_joint_sweep[jid] = {
            'mirror': mirror,
            'active_limits_deg': [lo, hi],
            'sampled_q_deg': qs,
            'centred_min_gap_mm': gaps,
            'max_overlap_mm3': round(max_ov, 6),
            'clear_all_limits': max_ov < VOL_HIT and min(gaps) >= 0.009,
        }
        print(f'8-JOINT {jid:10s} (mirror={str(mirror):5s}) lim={[lo, hi]} gaps={gaps} max_ov={max_ov:.6f}')

    # 2. Exact 3D jam-onset thresholds + OCCT B-Rep spot checks on representative mirrored & native joints
    onset_results = {}
    for jid in REP_JOINTS:
        pm, gm, mirror, p_sh, g_sh = trimmed_pair_mf(jid)
        q_mid = 45.0
        on_p = bisect_onset(pm, gm, jid, q_mid, mirror, lambda v: {'ds_p': v})
        on_g = bisect_onset(pm, gm, jid, q_mid, mirror, lambda v: {'ds_g': v})
        on_both = bisect_onset(pm, gm, jid, q_mid, mirror, lambda v: {'ds_p': v, 'ds_g': v})
        on_dz = bisect_onset(pm, gm, jid, q_mid, mirror, lambda v: {'dz': v}, hi=0.15)
        on_tilt = bisect_onset(pm, gm, jid, q_mid, mirror, lambda v: {'tilt_deg': v}, hi=0.6, tol=2e-3)

        # Exact B-Rep spot checks: nominal (0), 80% of symmetric onset (clear), and 125% of symmetric onset (clash/negative control)
        s_clear = round(on_both * 0.75, 4)
        s_clash = round(on_both * 1.30, 4)
        brep_nom = brep_spot_check(p_sh, g_sh, jid, q_mid, mirror)
        brep_near = brep_spot_check(p_sh, g_sh, jid, q_mid, mirror, ds_p=s_clear, ds_g=s_clear)
        brep_jam = brep_spot_check(p_sh, g_sh, jid, q_mid, mirror, ds_p=s_clash, ds_g=s_clash)

        onset_results[jid] = {
            'mirror': mirror,
            'q_deg': q_mid,
            'jam_onset_mm_or_deg': {
                'pinion_toward_apex_ds_p_mm': on_p,
                'gear_toward_apex_ds_g_mm': on_g,
                'both_toward_apex_each_mm': on_both,
                'axis_offset_dz_mm': on_dz,
                'shaft_angle_closing_deg': on_tilt,
            },
            'brep_spot_checks': {
                'nominal': brep_nom,
                f'both_toward_apex_{s_clear}mm_near_onset': brep_near,
                f'both_toward_apex_{s_clash}mm_past_onset_neg_ctrl': brep_jam,
            },
        }
        print(
            f'ONSET {jid:10s}: ds_p={on_p} ds_g={on_g} both={on_both} dz={on_dz} tilt={on_tilt}deg | '
            f'B-rep nom={brep_nom["brep_min_dist_mm"]} near={brep_near["brep_min_dist_mm"]} jam_ov={brep_jam["brep_overlap_mm3"]}'
        )

    result = {
        'schema': 'contour.gears.tolerance.v1',
        'claim_boundary': (
            '3D nominal CAD geometry + deterministic worst-case sensitivity only. '
            'No geometry modified. No blind probability/RSS assumptions. No safe-load, fatigue, or manufacture claims.'
        ),
        'prior_evidence_referenced_not_repeated': [
            '../results/mesh_summary.json (full-range backlash 0.0302-0.0304 mm & TE <0.10 arcmin)',
            '../results/errors.json (single-pitch assembly error sweep)',
            '../results/brep.json (nominal exact B-rep distances)',
            '../results/loads.json (why_shims 0.053 mm stack & DIN 988 0.0193 mm shift)',
        ],
        'toe_heel_gap_geometry': toe_heel_geometry(),
        'eight_joint_active_limit_sweep': eight_joint_sweep,
        'representative_jam_onset_and_brep': onset_results,
        'deterministic_budget_and_metrology': deterministic_budget(),
        'fea_mcp_cap_deflection_assessment': fea_cap_deflection_assessment(),
        'seconds': round(time.time() - t0, 1),
    }

    dst = out_path or (TOL_DIR / 'tolerance_evidence.json')
    dst.write_text(json.dumps(result, indent=2))
    print('Wrote', dst, f'({result["seconds"]} s)')
    return result


if __name__ == '__main__':
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else None
    run_analysis(out)
