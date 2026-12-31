"""Assemble the R120 L8 neutral CMC study and separately sourced finger references.

python -m engineering.fea.report --runs OUT [--here DIR]
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from slim.architecture import stack
from engineering.fea import fem, geometry as G, loads as L, study, r120

STRENGTH = ('land_fillet', 'arm_fillet', 'screw_recess', 'neck_front')
KNOCKDOWN = .5      # assumed sizing factor on smooth-bar fatigue, NOT a tested value
SIG = lambda v: float(f'{v:.4g}')


class PubRun:
    """Loaded 6-unit-wrench solution on an actual published slim.links solid."""

    def __init__(self, file: Path):
        self.tag = file.stem
        self.info = json.loads(file.with_suffix('.json').read_text())
        self.joint = self.info['joint']
        self.strip = tuple(self.info['arm_strip_z'])
        with np.load(file) as z:
            self.xyz, self.sig, self.scatter = z['xyz'], z['sig'], z['scatter']
            self.u, self.motion, self.c, self.tri = z['u'], z['motion'], z['c'], z['tri']
        reg = study.regions(self.xyz, G.BASE)
        self.reg = {k: np.flatnonzero(r) for k, r in reg.items() if r.any()}
        # On runout36 (D), the rolled R0.5/R1.0 palmar sweep + R1.35 exit has NO strip-end artefact;
        # include the entire arm fillet + rolled palmar sweep as genuine physical surface.
        arm = reg['arm_fillet']
        palmar_runout = ((self.xyz[:, 0] > 9.35) & (self.xyz[:, 0] < 10.02)
                         & (self.xyz[:, 1] > 7.95) & (self.xyz[:, 1] < self.info.get('fillet_check', {}).get('runout_y_max', 8.5) + 0.5)
                         & (self.xyz[:, 2] < self.strip[0] + 0.3))
        if self.info.get('fillet_check', {}).get('native_arm_yz_r_mm', 0.0) > 0:
            self.arm_interior = np.flatnonzero(arm | palmar_runout)
        else:
            self.arm_interior = np.flatnonzero(arm & (self.xyz[:, 2] > self.strip[0] + 1.) & (self.xyz[:, 2] < self.strip[1] - 1.))

    def wrench_vec(self, point, force_vec, moment_about_origin=(0., 0., 0.)):
        f = np.asarray(force_vec, float)
        m_c = np.asarray(moment_about_origin, float) + np.cross(np.asarray(point, float) - self.c, f)
        return np.concatenate([f, m_c/100.])

    def evaluate(self, label: str, pose='neutral', tip_force_local=(0., 0., 0.),
                 gravity: bool = False, down=None):
        """Evaluate any straight, bent, combined, or gravity load case by exact superposition."""
        p_spec = L.resolve_pose(pose)
        digit = self.joint.split('_')[0]
        from slim import profile as P
        # The FE mesh follows the output link. P.drive_frame follows the stator.
        moving = P.delta(p_spec)[self.joint] @ P.drive_frame(self.joint)
        T_inv = np.linalg.inv(moving)
        p = T_inv[:3, :3] @ P.tips(p_spec)[digit] + T_inv[:3, 3]
        f_tip = T_inv[:3, :3] @ P.frames(p_spec)[f'{digit}_dip'][:3, :3] @ np.asarray(tip_force_local, float)
        w = self.wrench_vec(p, f_tip)
        g_info = None
        if gravity:
            if down is None:
                # Adverse gravity along the dominant tip force direction (or drive +X if zero).
                d_dir = f_tip if np.linalg.norm(f_tip) > 1e-9 else np.array([1., 0., 0.])
                d_w = moving[:3, :3] @ (d_dir/np.linalg.norm(d_dir))
            else:
                d_w = np.asarray(down, float)
            fg, mg, mass_g = L.gravity_wrench(self.joint, p_spec, d_w)
            R = T_inv[:3, :3] @ P.drive_frame(self.joint, p_spec)[:3, :3]
            fg, mg = R @ fg, R @ mg
            # Shift gravity wrench (fg, mg about drive origin) to reference point self.c.
            w = w + np.concatenate([fg, (mg + np.cross(-self.c, fg))/100.])
            g_info = {'distal_mass_g': round(mass_g, 1),
                      'gravity_force_N': np.round(fg, 3).tolist(),
                      'gravity_moment_origin_Nmm': np.round(mg, 2).tolist()}
        s = np.tensordot(w, self.sig, (0, 0))
        vm = fem.von_mises(s)
        peak = {k: SIG(vm[r].max()) for k, r in self.reg.items()}
        if len(self.arm_interior):
            peak['arm_fillet_interior'] = SIG(vm[self.arm_interior].max())
        # Governing physical peak: land_fillet, arm_fillet_interior, screw_recess, neck_front.
        phys_idx = np.unique(np.concatenate([
            self.reg['land_fillet'], self.arm_interior, self.reg['screw_recess'], self.reg['neck_front']
        ]))
        i = phys_idx[vm[phys_idx].argmax()]
        t, th = self.motion[:, :3].T @ w, self.motion[:, 3:].T @ w
        tip_disp = float(np.linalg.norm(t + np.cross(th, p - self.c)))
        # Nominal beam estimate at land edge (Y = ROOT_R + 0.3, 1.25 x 14) for tip force (+ gravity if any).
        f_tot = w[:3]
        m_c = 100.*w[3:]
        y_cut = stack.ROOT_R + 0.3
        r_cut = np.array([stack.FRONT - 1.25/2, y_cut, 0.])
        m_cut = m_c + np.cross(self.c - r_cut, f_tot)
        out_b = 6*abs(m_cut[2])/(14.*1.25**2)
        in_b = 6*abs(m_cut[0])/(1.25*14.**2)
        q = 1.25/14.
        tau = abs(m_cut[1])*3*(1 + .6095*q + .8865*q**2 - 1.8023*q**3 + .91*q**4)/(14.*1.25**2)
        ax = abs(f_tot[1])/(14.*1.25)
        nom = float(np.hypot(out_b + in_b + ax, (3**.5)*tau))
        # Output face demand at X = 9.55.
        m_face = m_c + np.cross(self.c - np.array([9.55, 0., 0.]), f_tot)
        mat = study.MATERIALS['materials'][self.info['part_material']]
        peak_val = float(vm[i])
        return {
            'label': label, 'joint': self.joint, 'pose': pose if isinstance(pose, str) else str(pose),
            'tip_force_distal_N': [float(v) for v in tip_force_local],
            'tip_force_mag_N': SIG(np.linalg.norm(tip_force_local)),
            'gravity': gravity, 'gravity_detail': g_info,
            'motor_torque_Nmm': SIG(m_face[0]),
            'face_moment_Nmm': SIG(np.hypot(m_face[1], m_face[2])),
            'neck_M_thin_Nmm': SIG(m_cut[2]), 'neck_T_torsion_Nmm': SIG(m_cut[1]),
            'beam_nominal_MPa': SIG(nom),
            'peak_vm_MPa': SIG(peak_val),
            'peak_over_nominal': SIG(peak_val/nom) if nom > 1e-6 else None,
            'peak_at_xyz': self.xyz[i].round(2).tolist(),
            'regions_vm_MPa': peak,
            'tip_defl_mm': SIG(tip_disp),
            '17-4PH H900': screen_val(peak_val, nom, mat),
        }


def screen_val(peak_vm: float, nom: float, mat: dict) -> dict:
    a = peak_vm/2.
    use = a/(KNOCKDOWN*mat['fatigue_smooth_MPa']) + a/mat['ultimate_MPa']
    return {
        'yield_over_peak': SIG(mat['yield_MPa']/peak_vm),
        'yield_over_beam_nominal': SIG(mat['yield_MPa']/nom) if nom > 1e-6 else None,
        'assumed_fatigue_utilisation': SIG(use),
    }


def richardson(rows: list[dict], key: str = 'land_fillet') -> dict:
    if len(rows) < 3:
        return {'order': None, 'extrapolated_MPa': None, 'finest_below_limit_pct': None}
    rows = sorted(rows, key=lambda q: -q['h_mm'])
    h1, h2, h3 = rows[0]['h_mm'], rows[1]['h_mm'], rows[2]['h_mm']
    a, b, c = rows[0][key], rows[1][key], rows[2][key]
    if (a - b)*(b - c) <= 0:
        return {'order': None, 'extrapolated_MPa': None, 'finest_below_limit_pct': None}
    from scipy.optimize import brentq
    g = lambda p: (a - b)/(b - c) - (h1**p - h2**p)/(h2**p - h3**p)
    try:
        p = brentq(g, .2, 6.)
        lim = c + (c - b)/((h2/h3)**p - 1.)
        return {'order': SIG(p), 'extrapolated_MPa': SIG(lim), 'finest_below_limit_pct': SIG(100*(lim/c - 1.))}
    except ValueError:
        return {'order': None, 'extrapolated_MPa': None, 'finest_below_limit_pct': None}


def build(runs: Path):
    r120.require_selected()
    read = lambda n: json.loads((runs/n).read_text())
    M = study.MATERIALS['materials']
    src = Path(stack.__file__)
    root_dir = src.parents[2]
    thumb_sha = hashlib.sha256((src.parents[1]/'thumb.py').read_bytes()).hexdigest()

    mcp_pub = PubRun(runs/'pub_link_middle_mcp_080.npz')
    spread_pub = PubRun(runs/'pub_link_middle_spread_080.npz')

    # 1. Calibrated straight middle finger cases: 2, 5, 7 N (+ 7.06 N motor peak, 10 N external bump).
    straight_cases = []
    for F in (2., 5., 7., 7.06, 10.):
        straight_cases.append(spread_pub.evaluate(f'middle_spread straight press {F:g}N', 'neutral', (0., 0., F)))
        straight_cases.append(mcp_pub.evaluate(f'middle_mcp straight side {F:g}N', 'neutral', (F, 0., 0.)))
    straight_cases.append(mcp_pub.evaluate('middle_mcp straight press 5N', 'neutral', (0., 0., 5.)))
    straight_cases.append(spread_pub.evaluate('middle_spread straight press 5N + gravity', 'neutral', (0., 0., 5.), gravity=True))
    straight_cases.append(mcp_pub.evaluate('middle_mcp straight side 5N + gravity', 'neutral', (5., 0., 0.), gravity=True))

    # 2. Realistic bent, combined, and reach+gravity load cases on actual published steel solids.
    bent_combined_cases = [
        spread_pub.evaluate('middle_spread reach(mcp=40) press 5N + gravity', 'reach', (0., 0., 5.), gravity=True),
        spread_pub.evaluate('middle_spread reach(mcp=40) press 7N + gravity', 'reach', (0., 0., 7.), gravity=True),
        spread_pub.evaluate('middle_spread reach(mcp=40) combined 5N press + 2N side + gravity', 'reach', (2., 0., 5.), gravity=True),
        mcp_pub.evaluate('middle_mcp reach(mcp=40) side 5N + gravity (bending+torsion)', 'reach', (5., 0., 0.), gravity=True),
        mcp_pub.evaluate('middle_mcp reach(mcp=40) combined 5N press + 2N side + gravity', 'reach', (2., 0., 5.), gravity=True),
        mcp_pub.evaluate('middle_mcp rest combined 5N press + 2N side + gravity', 'rest', (2., 0., 5.), gravity=True),
        mcp_pub.evaluate('middle_mcp hook combined 5N press + 2N side + gravity', 'hook', (2., 0., 5.), gravity=True),
    ]

    # 3. Mesh refinement ladders (published H900 links at 10 N + sharp drawn negative control).
    pub_links = [read(f.name) for f in sorted(runs.glob('pub_link_*.json'))]
    mesh_lad = {}
    for joint, way in (('middle_spread', 'press'), ('middle_mcp', 'side')):
        rows = []
        for q in pub_links:
            if q['joint'] == joint and q.get('bed_factor', 1.0) == 1.0:
                rows.append({
                    'h_mm': q['h_fillet_mm'], 'dofs': q['dofs'],
                    'land_fillet': SIG(q[way]['peak_vm_MPa']['land_fillet']),
                    'arm_fillet_interior': SIG(q[way]['arm_away_from_strip_ends_vm_MPa']),
                    'arm_strip_end_artefact': SIG(q[way]['peak_vm_MPa']['arm_fillet']),
                    'neck_front': SIG(q[way]['peak_vm_MPa']['neck_front']),
                    'tip_mm': SIG(q[way]['tip_mm']),
                })
        rows.sort(key=lambda r: -r['h_mm'])
        mesh_lad[joint] = {'rows': rows, 'richardson_land_fillet': richardson(rows, 'land_fillet')}

    # Include sharp drawn negative control from exact-hash-matching stack.py runs if present.
    drawn_ctrl = []
    for f in sorted(runs.glob('drawn_*_s_1.npz')):
        info = json.loads(f.with_suffix('.json').read_text())
        with np.load(f) as z:
            xyz, sig, c = z['xyz'], z['sig'], z['c']
        p, n = L.tip_in_drive('middle_spread', 'press', 'neutral')
        w = np.concatenate([10.*n, np.cross(p - c, 10.*n)/100.])
        vm = fem.von_mises(np.tensordot(w, sig, (0, 0)))
        reg = study.regions(xyz, G.DRAWN)
        drawn_ctrl.append({
            'h_mm': info['h_fillet_mm'], 'dofs': info['dofs'],
            'land_fillet': SIG(vm[reg['land_fillet']].max()),
            'arm_fillet': SIG(vm[reg['arm_fillet']].max()),
        })
    drawn_ctrl.sort(key=lambda r: -r['h_mm'])

    # 4. Bearing / flange stiffness sensitivity on published links (h=0.15, 10 N).
    bed_sens = {}
    for joint, way in (('middle_spread', 'press'), ('middle_mcp', 'side')):
        bed_sens[joint] = {}
        for q in pub_links:
            if q['joint'] == joint and abs(q['h_fillet_mm'] - 0.15) < 1e-6:
                bf = q.get('bed_factor', 1.0)
                lbl = f'{bf:g}x flange'
                bed_sens[joint][lbl] = {
                    'land_fillet_10N_MPa': SIG(q[way]['peak_vm_MPa']['land_fillet']),
                    'land_fillet_7N_MPa': SIG(0.7*q[way]['peak_vm_MPa']['land_fillet']),
                    'tip_10N_mm': SIG(q[way]['tip_mm']),
                }

    # 5. Preloaded contact / slip / screw sensitivity on published links.
    contacts = [read(f.name) for f in sorted(runs.glob('pub_contact_*.json'))]

    # 6. Independent CalculiX 2.24 solver cross-check on published steel24 middle_mcp.
    ccx_pub = read('crosscheck_solver_middle_mcp.json')

    # The opposition yoke has the same metal but a different tip lever.
    thumb_yokes = [read(f'thumb_opposition_{size}.json') for size in (600, 500)]
    sections = read('thumb_sections.json')
    cmc = [read(p.name) for p in sorted(runs.glob('cmc_[0-9][0-9][0-9].json'), reverse=True)]
    if len(cmc) < 2 or any(v['thumb_py_sha256'] != thumb_sha for v in thumb_yokes):
        raise ValueError('Missing refinement or stale thumb lever')
    for record in [sections, *(c['mesh'] for c in cmc)]:
        if any(record[key] != value for key, value in r120.fingerprint().items()):
            raise ValueError('CMC mesh or section fingerprint mismatch')
    for result in cmc:
        r120.validate(result['mesh'])
    if len({c['mesh']['h_mm'] for c in cmc}) != len(cmc):
        raise ValueError('CMC refinement needs distinct meshes')
    if any(c['release'] or list(c['cases']) != ['neutral'] for c in cmc):
        raise ValueError('Expected only unqualified neutral fields')
    thumb_yokes.extend(c['mesh'] for c in cmc)
    reference = read('finger_reference.json')
    for name, sha in reference['files_sha256'].items():
        if r120.digest(runs/name) != sha:
            raise ValueError(f'Changed finger reference {name}')
    for name, sha in reference['unchanged_sources_sha256'].items():
        if r120.digest(root_dir/name) != sha:
            raise ValueError(f'Changed reference source {name}')
    little_dip_runs = [read(f.name) for f in sorted(runs.glob('little_dip_*.json'))]

    # 8. Nominal candidate vs tested property distinction (materials.json summary).
    mat_status = {
        k: {
            'E_MPa': v['E_MPa'], 'nu': v['nu'], 'density_g_cm3': v['density_g_cm3'],
            'yield_MPa': v['yield_MPa'], 'ultimate_MPa': v['ultimate_MPa'],
            'fatigue_smooth_MPa': v['fatigue_smooth_MPa'],
            'basis_status': 'Literature/producer nominal or minimum candidate data — NOT lot-tested on HAND20 hardware',
            'yield_basis': v['yield_basis'], 'fatigue_basis': v['fatigue_basis'],
        } for k, v in M.items()
    }

    # Current named endpoints at imposed loads. No contact or path claim.
    from slim import profile as P
    skeleton_sha = hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    pinch_3d_cases = [
        mcp_pub.evaluate('middle_mcp pinch_middle press 7N + gravity', 'pinch_middle', (0., 0., 7.), gravity=True),
        mcp_pub.evaluate('middle_mcp pinch_middle side 5N + gravity', 'pinch_middle', (5., 0., 0.), gravity=True),
        mcp_pub.evaluate('middle_mcp pinch_middle combined 5N press + 2N side + gravity', 'pinch_middle', (2., 0., 5.), gravity=True),
        spread_pub.evaluate('middle_spread pinch_middle press 7N + gravity', 'pinch_middle', (0., 0., 7.), gravity=True),
        spread_pub.evaluate('middle_spread pinch_middle side 5N + gravity', 'pinch_middle', (5., 0., 0.), gravity=True),
    ]
    pinch_beam_all4 = []
    for pose_name, digit in (
        ('pinch_index', 'index'),
        ('pinch_middle', 'middle'),
        ('pinch_ring', 'ring'),
        ('pinch_little', 'little'),
    ):
        joint = f'{digit}_mcp'
        for direction, Fmag in (('press', 7.0), ('side', 5.0)):
            pt, n = L.tip_in_drive(joint, direction, pose_name)
            moving = P.delta(pose_name)[joint] @ P.drive_frame(joint)
            R = moving[:3, :3].T @ P.drive_frame(joint, pose_name)[:3, :3]
            pt, n = R @ pt, R @ n
            sp = L.split(pt, Fmag * n)
            sec = L.section(pt, Fmag * n, 8.5, 1.25, 14.0)
            pinch_beam_all4.append({
                'pose': pose_name,
                'joint': joint,
                'direction': direction,
                'force_N': Fmag,
                'face_moment_Nmm': SIG(sp['face_moment_Nmm']),
                'motor_torque_Nmm': SIG(sp['motor_torque_Nmm']),
                'thin_bending_MPa': SIG(sec['thin_bending_MPa']),
                'in_plane_bending_MPa': SIG(sec['in_plane_bending_MPa']),
                'torsion_shear_MPa': SIG(sec['torsion_shear_MPa']),
            })

    out = {
        'schema': 'hand20.engineering.fea.v3',
        'date': '2026-12-31',
        'release': False,
        'status': 'R120 L8 neutral CMC sizing study. Fabrication, service, powered use and load ratings remain on hold.',
        'geometry_source': {
            'snapshot': 'base258 28e2180e, frozen R120 L8. The CMC study uses the bare moving thumb.',
            'contract': 's0.2 r1, CMC carrier cant 8 deg, MCP roll -120 deg, rear setback 0.65 mm',
            'assembly_part_count_reference': 'Individual metal links. Only the moving thumb contributes to CMC gravity.',
            'fabrication_status': 'Engineering screen only. No lot tests or fabrication approval.',
            'land_diameter_mm': round(2*stack.ROOT_R, 4),
            'covers_in_root_mesh': False,
            'wire_bank_dependency': False,
            'pinch_poses_status': 'static_load_comparisons_unqualified',
        },
        'inputs_sha256': {
            **r120.fingerprint()['inputs_sha256'],
            **{k: r120.digest(root_dir/k) for k in
               ('engineering/fea/r120.py', 'engineering/fea/r120_screen.py', 'engineering/fea/thumb.py',
                'engineering/fea/loads.py', 'slim/loads/ledger.py', 'slim/loads/statics.py')},
            **{f'slim/{n}': hashlib.sha256((src.parents[1]/n).read_bytes()).hexdigest() for n in
               ('links.py', 'tipshape.py', 'fingers.py', 'thumb.py', 'profile.py', 'palm.py',
                'architecture/stack.py', 'architecture/profile.json')},
            'handcad/thumb.py': hashlib.sha256((root_dir/'handcad'/'thumb.py').read_bytes()).hexdigest(),
        },
        'skeleton_config_sha256': skeleton_sha,
        'finger_reference': reference,
        'units': {'length': 'mm', 'force': 'N', 'stress': 'MPa', 'moment': 'N mm'},
        'materials_nominal_vs_tested': mat_status,
        'mcp_material_mass': read('mcp_mass.json'),
        'published_links_10N': pub_links,
        'mesh_refinement_published_10N': mesh_lad,
        'negative_control_sharp_drawn_10N': drawn_ctrl,
        'calibrated_straight_cases': straight_cases,
        'bent_combined_gravity_cases': bent_combined_cases,
        'provisional_pinch_poses_vs_5N_side_reach': {
            'status': 'PROVISIONAL_R120_L8_STATIC_ONLY_NOT_QUALIFIED',
            'summary': 'Imposed finger loads only. Contact equilibrium, paths and cable behaviour remain open.',
            'middle_3d_fea_cases': pinch_3d_cases,
            'all_four_pinch_beam_screen': pinch_beam_all4,
        },
        'flange_bearing_stiffness_sensitivity': bed_sens,
        'published_contact_models': contacts,
        'crosscheck_solver_published': ccx_pub,
        'little_dip_screening': little_dip_runs,
        'thumb': {
            'sections_2N': sections,
            'yoke_fea': thumb_yokes,
            'cmc_neutral': cmc[-1]['cases']['neutral'],
            'cmc_refinement': [{'h_mm': c['mesh']['h_mm'],
                                'worst_5N': {k: c['cases']['neutral']['cases']['worst_5N'][k]
                                             for k in ('peak_vm_MPa', 'root_peak_MPa', 'web_peak_MPa',
                                                       'lip_peak_MPa', 'tip_displacement_mm')}}
                               for c in cmc],
        },
    }
    return out, mcp_pub, spread_pub


BLUES = ['#eef5fe', '#cce3fd', '#9dc8f7', '#6aabf1', '#338ced', '#2370cd', '#1757ac', '#0e3d7e', '#08264f']
INK, SOFT, HOT = '#191919', '#666666', '#f47230'
SERIES = ('#257de0', '#f47230', '#00b894')


def figures(out: dict, mcp_pub: PubRun, spread_pub: PubRun, here: Path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import LinearSegmentedColormap, Normalize
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9.5, 'text.color': INK,
                         'axes.labelcolor': SOFT, 'xtick.color': SOFT, 'ytick.color': SOFT,
                         'axes.edgecolor': '#cfcfcf', 'axes.spines.top': False, 'axes.spines.right': False})

    # Figure 1: Actual published analysis24 middle_mcp 17-4PH H900 solid under 7 N sideways load (spread motor peak).
    cmap = LinearSegmentedColormap.from_list('stress', BLUES)
    r = mcp_pub
    p, n = L.tip_in_drive('middle_mcp', 'side', 'neutral')
    w = r.wrench_vec(p, 7.*n)
    vm = fem.von_mises(np.tensordot(w, r.sig, (0, 0)))
    u = np.tensordot(w, r.u, (0, 0))
    mag = np.linalg.norm(u, axis=1)
    scale = 20
    view = lambda q: q[..., [2, 1, 0]]*np.array([1, 1, -1])
    phys_idx = np.unique(np.concatenate([r.reg['land_fillet'], r.arm_interior, r.reg['screw_recess'], r.reg['neck_front']]))
    peak = phys_idx[vm[phys_idx].argmax()]
    # Crop main view to root+neck+mid-arm (y < 24) so the land/arm fillets are clearly legible.
    near_root = r.xyz[r.tri].mean(1)[:, 1] < 24.
    fig = plt.figure(figsize=(13.4, 6.4), dpi=150)
    fig.text(.025, .945, f'Published middle MCP (runout36 D: H900, rolled R0.5/R1.0/R1.35), 7 N side: peak {vm[peak]:.0f} MPa', fontsize=13.0, weight='bold')
    fig.text(.025, .908, 'Actual runout36 solid (no added/doubled fillets, zero V-notch). Rotor side view; spread motor peaks at 7.06 N while MCP feels 0 torque.', color=SOFT)
    stress_norm, disp_norm = Normalize(0, 500), Normalize(0, np.ceil(mag[r.xyz[:, 1] < 24.].max()*100)*10)
    panels = ((.005, vm, 0, None, 'Von Mises stress, MPa (root to Y 24)', stress_norm, 1.0),
              (.335, vm, 0, 2.5, 'Close-up at native R0.3 land fillet peak', stress_norm, .95),
              (.665, mag*1000, scale, None, f'Displacement, µm (exaggerated {scale}x)', disp_norm, 1.0))
    for x0, val, s, near, label, norm, zoom in panels:
        ax = fig.add_axes([x0, .2, .33, .69], projection='3d', computed_zorder=False)
        faces = r.tri[near_root] if near is None else r.tri
        if near is not None:
            on = (np.linalg.norm(r.xyz[faces].mean(1) - r.xyz[peak], axis=1) < near)
            faces = faces[on]
        tri = view(r.xyz + s*u)[faces]
        nn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        nn /= np.linalg.norm(nn, axis=1)[:, None]
        el, az = 48, -62
        e, g = np.radians((el, az))
        eye = np.array([np.cos(e)*np.cos(g), np.cos(e)*np.sin(g), np.sin(e)])
        front = nn @ eye > 0
        col = cmap(norm(val[faces[front]].mean(1)))
        col[:, :3] *= (.80 + .20*np.clip((nn @ eye)[front], 0, 1))[:, None]
        ax.add_collection3d(Poly3DCollection(tri[front], facecolors=col, edgecolors=col, linewidths=.15))
        lo, hi = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0)
        ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(lo[2], hi[2]))
        ax.set_box_aspect(hi - lo, zoom=zoom)
        ax.view_init(el, az)
        ax.set_axis_off()
        if s == 0:
            q = view(r.xyz[peak]) + eye*.6
            ax.plot(*[[k] for k in q], 'o', mfc='none', mec=HOT, mew=2, ms=26 if near else 13, zorder=10)
        fig.text(x0 + .04, .165, label, color=INK)
        if near is None:
            bar = fig.add_axes([x0 + .04, .135, .25, .017])
            fig.colorbar(plt.cm.ScalarMappable(norm, cmap), cax=bar, orientation='horizontal').outline.set_visible(False)
    i = r.info
    fig.text(.025, .022, f'Orange ring: peak. Published slim/links.py ({i["links_py_sha256"][:8]}), 17-4PH H900 (E 197 GPa), {i["dofs"]:,} DOFs, h = {i["h_fillet_mm"]} mm at fillets.\n'
             'Linear static, bonded Ø13.14 land to elastic rotor bed, load via rigid next-motor ears. Sizing study, not a strength release. 2026-12-30.', color=SOFT, fontsize=8)
    fig.savefig(here/'stress.png', facecolor='white')
    plt.close(fig)

    # Figure 2: Left = Mesh refinement of published steel24 links vs sharp negative control; Right = Calibrated straight & bent/combined cases.
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(12.2, 4.9), dpi=170, gridspec_kw={'width_ratios': [1, 1.25], 'wspace': .68})
    fig.subplots_adjust(left=.065, right=.965, top=.78, bottom=.19)
    fig.text(.03, .93, 'Published runout36 (D) links converge cleanly; 17-4PH H900 keeps straight and bent loads well below yield', fontsize=12.5, weight='bold')
    fig.text(.03, .875, 'Left: 10 N mesh refinement vs sharp negative control. Right: calibrated straight & bent+gravity cases (published h = 0.08 mm)', color=SOFT)

    if out['negative_control_sharp_drawn_10N']:
        h, v = zip(*[(1/q['h_mm'], q['land_fillet']) for q in out['negative_control_sharp_drawn_10N']])
        ax.plot(h, v, '-o', color=SERIES[1], lw=2, ms=6.5, mec='white', mew=1.5)
        ax.annotate(f'Sharp negative\ncontrol: {v[-1]:.0f}', (h[-1], v[-1]), xytext=(8, 0), textcoords='offset points', va='center', fontsize=8.5, color=INK)
    for joint, lbl, col, dy in (('middle_spread', 'Published spread\n(H900, R0.3/R0.5)', SERIES[0], 10),
                                ('middle_mcp', 'Published MCP (D)\n(H900, rolled R0.5)', SERIES[2], -12)):
        rows = out['mesh_refinement_published_10N'][joint]['rows']
        h, v = zip(*[(1/q['h_mm'], q['land_fillet']) for q in rows])
        ax.plot(h, v, '-o', color=col, lw=2, ms=6.5, mec='white', mew=1.5)
        ax.annotate(f'{lbl}\n{v[-1]:.0f} MPa', (h[-1], v[-1]), xytext=(8, dy), textcoords='offset points', va='center', fontsize=8.5, color=INK)
    ax.set(xlabel='Elements per mm at land fillet', ylabel='Peak von Mises (MPa)', ylim=(0, 1300), xlim=(5.5, 20.5))
    ax.grid(axis='y', color='#eeeeee')
    ax.set_axisbelow(True)

    pick_labels = [
        ('middle_spread straight press 2N', 'Spread press 2 N (straight)'),
        ('middle_spread straight press 5N', 'Spread press 5 N (straight)'),
        ('middle_spread straight press 7N', 'Spread press 7 N (straight)'),
        ('middle_spread reach(mcp=40) press 7N + gravity', 'Spread reach 7 N + gravity'),
        ('middle_mcp straight side 5N', 'MCP side 5 N (straight)'),
        ('middle_mcp straight side 7N', 'MCP side 7 N (straight)'),
        ('middle_mcp reach(mcp=40) side 5N + gravity (bending+torsion)', 'MCP reach 5 N side + grav'),
        ('middle_mcp rest combined 5N press + 2N side + gravity', 'MCP rest 5p+2s + grav'),
    ]
    all_cases = {c['label']: c for c in out['calibrated_straight_cases'] + out['bent_combined_gravity_cases']}
    bars = [(nice, all_cases[k]['peak_vm_MPa']) for k, nice in pick_labels if k in all_cases][::-1]
    bx.barh([b[0] for b in bars], [b[1] for b in bars], color=SERIES[0], height=.58)
    for k, (_, val) in enumerate(bars):
        bx.text(val + 12, k, f'{val:.0f}', va='center', fontsize=8.5, color=INK)
    M = study.MATERIALS['materials']
    for m, name in (('7075-T651', '7075 reference\nyield 372'), ('17-4PH H900', 'H900 reference\nyield 1103')):
        y = M[m]['yield_MPa']
        bx.axvline(y, color=INK, lw=1, ls=(0, (4, 3)))
        bx.text(y, len(bars) - .3, name, ha='center', va='bottom', fontsize=8, color=INK)
    bx.set(xlim=(0, 1250), ylim=(-.6, len(bars) - .35), xlabel='Peak von Mises (MPa)')
    bx.tick_params(axis='y', length=0, labelcolor=INK, labelsize=8.5)
    bx.spines['left'].set_visible(False)
    fig.text(.03, .03, 'Yield lines are candidate literature/producer values (materials.json), not lot-tested hardware strengths. Motor bearing & screw limits apply separately.', color=SOFT, fontsize=8)
    fig.savefig(here/'checks.png', facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--runs', type=Path, required=True)
    cli.add_argument('--here', type=Path, default=Path(__file__).parent)
    cli.add_argument('--no-figures', action='store_true', help='Only update the machine-readable report')
    a = cli.parse_args()
    out, mcp_pub, spread_pub = build(a.runs)
    (a.here/'results.json').write_text(json.dumps(out, indent=1) + '\n')
    if not a.no_figures:
        figures(out, mcp_pub, spread_pub, a.here)
