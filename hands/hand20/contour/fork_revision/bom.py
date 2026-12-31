"""Parts list, STEP name map and hashes for an existing fork_revision export. Geometry is only read.

    python -m contour.fork_revision.bom write --base BOM.json --geometry DIR --out OUT
    python -m contour.fork_revision.bom check --geometry DIR --out OUT                 # hashes, records, names
    python -m contour.fork_revision.bom step neutral --geometry DIR --out OUT          # the 12 solids inside the 399-part STEP

`--base` is the fitted 399-part list the revision started from. `--geometry` holds brep/, step/, mesh/ and glb/ as
written by `contour.fork_revision.build`. A replaced part keeps only its identity from the base list. Everything
measured is read from its own solid, so no measurement of an earlier tip can be carried over.
"""
from __future__ import annotations
import argparse, csv, hashlib, json, struct, sys
from pathlib import Path
import cadquery as cq
from .form import FINGERS

PARTS = ('distal_fork', 'distal_tip', 'tip_screw')
SWAP = {f'metal_{d}_{n}': (d, n) for d in FINGERS for n in PARTS}
POSES = ('neutral', 'rest', 'graceful', 'fist', 'pinch_index')
STEP_POSES = ('neutral', 'graceful')
REVISION = 'fork_revision'
STATUS = 'HOLD: experimental CAD. Not machined, printed, fitted or load tested.'
IDENTITY = ('name', 'subsystem', 'family', 'bucket', 'material_hint')
MEASURED = ('volume_mm3', 'surface_area_mm2', 'bbox_dip_mm', 'centre_of_volume_dip_mm')
MASS = {'distal_fork': ('mass_7075_g', 2.81), 'distal_tip': ('mass_pa12_g', 1.01)}       # assumed densities, g/cm3
FIELDS = {*IDENTITY, 'process', 'material', 'qualification_hurdle', 'revision', 'status', 'geometry', *MEASURED, 'volume_note'}
NOTE = {
    'distal_fork': ('7075-T6 aluminum (assumed)', '3+2-axis CNC',
                    'HOLD: experimental. Dorsal slot, 1.1 mm nose and blind M1.6 tap replace the long tenon. Not machined or load tested.'),
    'distal_tip': ('PA12-MJF (assumed); PETG for fit check', 'MJF print, or FDM fit check only',
                   'HOLD: experimental dorsal tang cap on a flat screw seat. Seat bearing and creep under the screw head are untested.'),
    'tip_screw': ('Stainless socket cap M1.6x3 (ISO 4762; head dk 2.86-3.00, k 1.46-1.60)', 'Sourced socket head cap screw, 1.5 hex, one size for all four fingers',
                  'HOLD: check x3 stock and measure length before use. Tightening torque in PA12 not established.')}
SCREW_NOTE = 'Simplified model: largest standard head, plain shank. Not a purchased-screw volume or mass.'
ENVELOPES = {'pcb': 'pcb_keepout', **{f'plug_J{i}': 'plug_keepout' for i in range(1, 11)}, **{f'loom_{i}': 'loom_keepout' for i in range(5)}}
ENVELOPE_NOTE = 'HOLD: unmeasured space reservation, not a real component. Do not buy, make or measure from it.'


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def step_name(n): return f'ref_env_{n}' if n in ENVELOPES else n
def load(p): return json.loads(Path(p).read_text())
def dump(p, x): Path(p).write_text(json.dumps(x, indent=1) + '\n')


def measure(shape):
    assert shape.isValid() and len(shape.Solids()) == 1
    b, c = shape.BoundingBox(), cq.Shape.centerOfMass(shape)
    return dict(volume_mm3=round(shape.Volume(), 2), surface_area_mm2=round(shape.Area(), 2),
                bbox_dip_mm=[round(v, 3) for v in (b.xmin, b.xmax, b.ymin, b.ymax, b.zmin, b.zmax)], centre_of_volume_dip_mm=[round(v, 3) for v in c.toTuple()])


def files(name): return {k: f'{k}/{name}.{e}' for k, e in (('brep', 'brep'), ('step', 'step'), ('mesh', 'stl'))}


def record(old, solid):
    """New entry for one replaced part: identity from the base list, measurements from the solid."""
    part = SWAP[old['name']][1]; m, p, q = NOTE[part]; r = {k: old[k] for k in IDENTITY if k in old}
    r.update(process=p, material=m, qualification_hurdle=q, revision=REVISION, status=STATUS, geometry=files(old['name']), **solid)
    if part in MASS: k, rho = MASS[part]; r[k] = round(solid['volume_mm3'] * rho / 1000, 3)
    else: r['volume_note'] = SCREW_NOTE
    return r


def totals(records):
    out = {}
    for part in PARTS:
        rows = [r for r in records if r['name'] in SWAP and SWAP[r['name']][1] == part]; t = dict(qty=len(rows), volume_mm3=round(sum(r['volume_mm3'] for r in rows), 2))
        if part in MASS: k, rho = MASS[part]; t[k] = round(sum(r['volume_mm3'] for r in rows) * rho / 1000, 3); t['assumed_density_g_cm3'] = rho
        out[part] = t
    out['all'] = dict(qty=sum(t['qty'] for t in out.values()), volume_mm3=round(sum(t['volume_mm3'] for t in out.values()), 2))
    return out


def revise(base, solids, source='bom_fitted_399.json', source_sha256=None):
    """Corrected list from the base list and the 12 measured solids. Neither input is changed."""
    b = json.loads(json.dumps(base)); b['all_399_parts'] = [record(r, solids[r['name']]) if r['name'] in SWAP else r for r in b['all_399_parts']]
    groups = [g for g in b['grouped_bom'] if not set(g['sample_part_names']) & set(SWAP)]
    for part, (m, p, q) in NOTE.items():
        names = [f'metal_{d}_{part}' for d in FINGERS]; old = next(r for r in b['all_399_parts'] if r['name'] == names[0])
        groups.append(dict(subsystem=old['subsystem'], bucket=old['bucket'], family=f'<digit>_{part}', qty=4, material=m, process=p, qualification_hurdle=q, sample_part_names=names))
    b.update(schema='contour.fork_revision.bom.v2', grouped_bom=groups, base_bom_source=source, base_bom_sha256=source_sha256, status=STATUS,
             tip_replacement_contract='contour.fork_revision: 12 parts replaced, 387 unchanged', revised_parts_totals=totals(b['all_399_parts']),
             step_names_that_differ={n: step_name(n) for n in ENVELOPES},
             step_names_note='The 399-part STEP files add ref_env_ to these 16 names. GLB files and this list do not. The other 383 names are the same everywhere.')
    for k, v in b['bucket_totals_399'].items(): v['unique_groups'] = sum(g['bucket'] == k for g in groups)
    problems = check_list(b, solids)
    if problems: raise ValueError(problems)
    return b


def check_list(b, solids):
    """Every way this list has been wrong before, and a few it has not. Empty means it is sound."""
    rows = b['all_399_parts']; names = [r['name'] for r in rows]; bad = []
    if len(names) != 399 or len(set(names)) != 399: bad.append(f'{len(names)} parts, {len(set(names))} names')
    if sum(g['qty'] for g in b['grouped_bom']) != 399: bad.append('grouped quantities do not add up to 399')
    for k, v in b['bucket_totals_399'].items():
        if v['part_instances'] != sum(r['bucket'] == k for r in rows): bad.append(f'bucket {k}: wrong count')
    mine = [r for r in rows if r['name'] in SWAP]
    if {r['name'] for r in mine} != set(SWAP): bad.append('not all 12 revised parts are listed')
    for r in mine:
        part = SWAP[r['name']][1]; extra = set(r) - FIELDS - ({MASS[part][0]} if part in MASS else set())
        if extra: bad.append(f"{r['name']}: fields that do not belong to this revision: {sorted(extra)}")
        if r.get('revision') != REVISION: bad.append(f"{r['name']}: revision {r.get('revision')!r}")
        if not str(r.get('status', '')).startswith('HOLD'): bad.append(f"{r['name']}: no hold")
        if any(r.get(k) != solids[r['name']][k] for k in MEASURED): bad.append(f"{r['name']}: measurements differ from the solid")
        if part in MASS and abs(r.get(MASS[part][0], 0) - solids[r['name']]['volume_mm3'] * MASS[part][1] / 1000) > 6e-4: bad.append(f"{r['name']}: mass does not match its volume")
    if not bad and b['revised_parts_totals'] != totals(rows): bad.append('revised totals do not add up')
    if b['step_names_that_differ'] != {n: step_name(n) for n in ENVELOPES} or not set(ENVELOPES) <= set(names): bad.append('STEP name map is not the 16 envelopes')
    return bad


# ---- existing geometry ------------------------------------------------------------------------------

def solids_from(geometry, kind='brep'):
    read = dict(brep=lambda p: cq.Shape.importBrep(str(p)), step=lambda p: cq.importers.importStep(str(p)).val())[kind]
    return {n: measure(read(geometry / files(n)[kind])) for n in SWAP}


def glb_names(path):
    with open(path, 'rb') as f:
        f.read(12); n, _ = struct.unpack('<II', f.read(8)); return [x['name'] for x in json.loads(f.read(n))['nodes'] if 'mesh' in x]


def step_products(path):
    import re
    return [n for n in re.findall(r"PRODUCT\('([^']*)'", Path(path).read_text(errors='replace')) if n != Path(path).stem.removesuffix('_complete399')]


def geometry_files():
    return sorted([f for n in SWAP for f in files(n).values()] + [f'glb/contour_fork_revision_{p}.glb' for p in POSES] +
                  [f'step/contour_fork_revision_{p}_complete399.step' for p in STEP_POSES])


def check_names(geometry, names):
    bad = []
    for p in POSES:
        if sorted(glb_names(geometry / f'glb/contour_fork_revision_{p}.glb')) != sorted(names): bad.append(f'{p}.glb: names differ from the list')
    for p in STEP_POSES:
        if sorted(step_products(geometry / f'step/contour_fork_revision_{p}_complete399.step')) != sorted(map(step_name, names)): bad.append(f'{p} STEP: names differ from the mapped list')
    return bad


def write(base, geometry, out):
    if out.resolve() == geometry.resolve(): raise SystemExit('choose an --out other than the geometry folder')
    b = revise(load(base), solids_from(geometry), base.name, sha(base)); names = [r['name'] for r in b['all_399_parts']]
    bad = check_names(geometry, names)
    if bad: raise SystemExit(bad)
    from contour.layout.step_envelopes.envelopes import build_envelopes
    env = [dict(glb_name=e.glb_name, step_name=e.step_name, role=e.role, kind=e.kind, analytic_vol_mm3=round(e.analytic_vol_mm3, 3), note=e.note, status=ENVELOPE_NOTE) for e in build_envelopes()]
    assert {e['glb_name']: (e['step_name'], e['kind']) for e in env} == {n: (step_name(n), k) for n, k in ENVELOPES.items()}
    out.mkdir(parents=True, exist_ok=True); dump(out / 'bom_fork_revision_399.json', b)
    dump(out / 'step_name_map.json', dict(schema='contour.fork_revision.step_name_map.v1', same_name_everywhere=383, renamed_in_step=16,
         rule='Remove the ref_env_ prefix from a STEP name to get its GLB and parts-list name.', role_policy=ENVELOPE_NOTE, envelopes=env))
    cols = ('bucket', 'subsystem', 'family', 'qty', 'material', 'process', 'qualification_hurdle', 'sample_part_names')
    table(out / 'BOM_fork_revision_399.csv', cols, [['; '.join(g[c]) if c == 'sample_part_names' else g[c] for c in cols] for g in b['grouped_bom']])
    rows = [r for r in b['all_399_parts'] if r['name'] in SWAP]
    table(out / 'fork_revision_12_parts.csv', ('name', 'volume_mm3', 'surface_area_mm2', 'assumed_mass_g', 'material', 'revision', 'status', 'step_file', 'step_sha256'),
          [[r['name'], r['volume_mm3'], r['surface_area_mm2'], r.get('mass_7075_g', r.get('mass_pa12_g', '')), r['material'], r['revision'], r['status'], r['geometry']['step'], sha(geometry / r['geometry']['step'])] for r in rows])
    table(out / 'step_name_map.csv', ('step_name', 'glb_and_bom_name', 'kind', 'status'), [[e['step_name'], e['glb_name'], e['kind'], e['status']] for e in env])
    from .walls import screen_finger
    ends = {d: next(r for r in rows if r['name'] == f'metal_{d}_distal_tip')['bbox_dip_mm'][3] for d in FINGERS}
    dump(out / 'load_screen.json', dict(schema='contour.fork_revision.load_screen.v1', replaces='hand_calc_10N in earlier parts_<digit>.json, which used y = 19.3 mm for every finger',
         digits={d: screen_finger(d, y) for d, y in ends.items()}))
    # `cd GEOMETRY && sha256sum -c OUT/geometry.sha256`
    (out / 'geometry.sha256').write_text(''.join(f'{sha(geometry / f)}  {f}\n' for f in geometry_files()))
    made = ('bom_fork_revision_399.json', 'BOM_fork_revision_399.csv', 'fork_revision_12_parts.csv', 'step_name_map.json', 'step_name_map.csv', 'load_screen.json', 'geometry.sha256')
    (out / 'SHA256SUMS').write_text(''.join(f'{sha(out / f)}  {f}\n' for f in made)); print('399 parts, 12 corrected, 16 STEP names mapped,', len(b['grouped_bom']), 'rows')


def table(path, cols, rows):
    with open(path, 'w', newline='') as f: w = csv.writer(f); w.writerow(cols); w.writerows(rows)


def close(a, b, tol=.011):
    """Two readings of one solid. STEP rounds coordinates, so the last printed digit may differ."""
    return all(abs(x - y) <= tol for k in MEASURED for x, y in zip(*(v[k] if isinstance(v[k], list) else [v[k]] for v in (a, b))))


def check(geometry, out):
    bad = []
    for root, listing in ((geometry, 'geometry.sha256'), (out, 'SHA256SUMS')):
        for line in (out / listing).read_text().splitlines():
            want, f = line.split('  ')
            if sha(root / f) != want: bad.append(f'{f}: hash differs')
    b = load(out / 'bom_fork_revision_399.json'); solids = solids_from(geometry); bad += check_list(b, solids) + check_names(geometry, [r['name'] for r in b['all_399_parts']])
    steps = solids_from(geometry, 'step'); bad += [f'{n}: STEP and BREP differ' for n in SWAP if not close(solids[n], steps[n])]
    return bad


def check_step(pose, geometry, out):
    """The 12 solids as placed in the whole-hand STEP. Position differs, so compare volume and area."""
    from contour.tip_fit.assemble_step import read_xcaf_named_colored_shapes as read
    rows = {r['name']: r for r in load(out / 'bom_fork_revision_399.json')['all_399_parts']}; items = read(geometry / f'step/contour_fork_revision_{pose}_complete399.step')
    bad = [] if sorted(n for n, *_ in items) == sorted(map(step_name, rows)) else ['names']; n12 = 0
    for n, s, _ in items:
        if n in SWAP: n12 += 1; bad += [f'{n}: {k}' for k, v in (('volume_mm3', s.Volume()), ('surface_area_mm2', s.Area())) if abs(v - rows[n][k]) > .011]
    return bad if n12 == 12 else bad + ['not 12 revised solids']


def main():
    a = argparse.ArgumentParser(); a.add_argument('job', choices=('write', 'check', 'step')); a.add_argument('pose', nargs='?', default='neutral'); a.add_argument('--base', type=Path); a.add_argument('--geometry', type=Path, required=True); a.add_argument('--out', type=Path, required=True); o = a.parse_args()
    if o.job == 'write':
        if not o.base: a.error('write needs --base')
        return write(o.base, o.geometry, o.out)
    bad = check(o.geometry, o.out) if o.job == 'check' else check_step(o.pose, o.geometry, o.out)
    print(o.job, o.pose if o.job == 'step' else '', 'PASS' if not bad else f'FAIL {bad}'); sys.exit(bool(bad))


if __name__ == '__main__': main()
