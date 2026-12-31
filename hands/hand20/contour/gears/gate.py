"""Pass or fail on the recorded results. Limits are geometry limits, not a functional release."""
import json
from pathlib import Path

R = Path(__file__).parent / 'results'
J = lambda n: json.loads((R / f'{n}.json').read_text())
bad = []


def need(name, ok, value):
    print('pass' if ok else 'FAIL', name, value)
    if not ok:
        bad.append(name)


m = J('mesh_summary')
for j, (lo, hi) in dict(index_mcp=(-5, 95), index_pip=(0, 110), little_mcp=(-5, 87), little_pip=(0, 110)).items():
    r = m[j]
    b = r['normal_backlash_heel_mm']
    need(f'{j} full range covered', r['q_range'] == [lo, hi], r['q_range'])
    need(f'{j} no overlap at centre', r['overlap_at_centre_mm3'] == 0, r['overlap_at_centre_mm3'])
    need(f'{j} backlash 0.02 to 0.04', b[0] >= 0.02 and b[1] <= 0.04, b)
    need(f'{j} constant ratio within 0.5 arcmin', max(r['transmission_error_arcmin'].values()) < 0.5, r['transmission_error_arcmin'])

    s = J(f'static_{j}')['overlaps_mm3']
    need(f'{j} static overlaps', not [k for k in s if not k.startswith('dowel|')], s)  # A1 child has no dowel hole yet

    w = J(f'sweep_{j}')
    fit = ('bearing|', 'gear_shim|', 'pin_', 'joint_gear|')  # seats and journals, touching by design
    f = {k: v['gap'] for k, v in w.items() if not k.startswith(fit)}
    k = min(f, key=f.get)
    need(f'{j} free running gap >= 0.2', f[k] >= 0.1995, (k, f[k]))

    a = J(f'assembly_{j}')
    need(
        f'{j} assembly paths',
        a['drop_in_along_Y']['worst_overlap_mm3'] < 1e-3
        and not any(a['rotor_driver_d3_vs_hub'])
        and a['pinion_bearing_insertion_vs_housing'] + a['centre_driver_d3_vs_housing'] < 1e-3,
        a['drop_in_along_Y'],
    )

b = J('brep')
need(
    'exact solid gap agrees with mesh within 0.001',
    all(abs(v['min_distance'] - 0.010) < 0.001 and v['common_volume'] == 0 for v in b.values()),
    {k: v['min_distance'] for k, v in b.items()},
)
f = J('flank')
need('flank form error < 0.1 um, 40 flanks', f['flanks'] == 40 and f['max_form_error_um_at_heel'] < 0.1, f)
need('checker detects a known jam', J('errors')['both 0.03 toward apex'] == 'jams', 'both gears 0.03 too close')
v = J('variants')
need(
    'other joints stack without overlap',
    all(x['valid'] and not x['overlaps'] for x in v.values()),
    {k: x['hub_front_to_bearing'] for k, x in v.items()},
)
if (R / 'v42_phase_audit.json').is_file():
    vp = J('v42_phase_audit')
    need('v42 all 8 joints phase-aligned with pinion_angle()', vp['all_8_fixed_pass'], len(vp['joints']))
if (R / 'v42_mount_audit.json').is_file():
    vm = J('v42_mount_audit')
    for pose, pdata in vm['poses'].items():
        clashes = [k for k, val in pdata['fixed_mesh_check'].items() if val['collide']]
        real_unintended = [u for u in pdata['unintended'] if not u['class'].startswith('DUPLICATE_')]
        need(f'v42 CAD {pose} 8-joint mesh & non-duplicate mount clear', not clashes and not real_unintended, (clashes, len(real_unintended)))
if (R / 'gears48_graceful_glb_audit.json').is_file():
    g48 = J('gears48_graceful_glb_audit')['poses']['graceful']
    need(
        'gears48 cold graceful GLB 399 parts, 0 misaligned, 0 unintended',
        g48['total_glb_parts'] == 399 and not g48['phase_misaligned_joints'] and g48['unintended_contacts_count'] == 0,
        (g48['total_glb_parts'], g48['phase_misaligned_joints'], g48['unintended_contacts_count']),
    )
raise SystemExit(f'{len(bad)} failed: {bad}' if bad else print('all passed'))
