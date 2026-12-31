"""Extract compact R120 L8 witnesses from the sealed wiring campaign, without solving wires again."""
from pathlib import Path

from tools.working_program.common import digest, read, require, verify
from tools.working_program.active import PROFILE, SKELETON, STAMP
from tools.working_program.production_files import BARE, WORKING
from .binding import ROOT
from . import check as C
from . import tolerance as T

FILES = {
    'nominal.json': '9633c4be92bc0102c84d015e8490a97a153f45926827610ac1af3bb23a9a4a9b',
    'neighbours.json': '80e0e5684ffaea39f28cf618b4fea73d4e282708e0cbf57295ddd853351d22fa',
    'terminals.json': 'c3eac6709af279cff5f13dd4200ffbc2cabdaa17fba37d7848d9f22a585cef92',
    'tolerance.json': '5c00cafcbf29ae29a29349487c0f3eda450c6208828486a40fbcb24e8bf1b8c4',
    'sections.json': 'f8354f0c7641b4eb1bad7e92a8e903917b30abda7c67bec8ce268b4d9c855ed5',
}


REAR = {
    'summary.json': '2802ec52819281541bafbdf3803564da7e9ca407883b7dc74d1c55449ed7b32c',
    'contact-thumb_opposition.json': '02e1056e4af2c76dbcab96a778d2105689add7657665782838be18d928040757',
}


def rear_receipts(folder: Path):
    verify(folder, REAR)
    summary, palm = [read(folder / k) for k in REAR]
    verify(ROOT, summary['source']['input_sha256'])
    require(summary['manifest_sha256'] == palm['manifest_sha256'] == WORKING['manifest.json']
            and summary['source'] == palm['source'] and summary['verified_STL_count'] == 416
            and summary['source']['stamp'] == STAMP and summary['source']['skeleton_sha256'] == SKELETON
            and set(summary['spans']) == set(C.SIX) - {'thumb_cmc'}, 'wrong rear evidence')
    taps, jackets = {}, {}
    for name, row in summary['spans'].items():
        jackets[name] = dict(gap_mm=row['CAD_jackets_mm'], angle_deg=row['CAD_jackets_deg'])
        for key, contact in row['taps'].items():
            taps['tap_' + key] = dict(span=name, **contact)
    require(len(taps) == 10 and all(t['gap_mm'] < 0. and t['volume_mm3'] > 0. for t in taps.values())
            and all(t['gap_mm'] < 0. for t in jackets.values()), 'lost nominal intersections')
    bank, held = [r for r in palm['tests'] if r['label'] == 'isolated']
    require(bank['mode'] == 'bank' and held['mode'] == 'held' and bank['q'] == held['q'] == 85.
            and bank['mesh_signed_mm'] > 0. and held['mesh_signed_mm'] < 0.
            and held['intersection']['volume_mm3'] > 0., 'lost palm control')
    return dict(source_sha256=REAR, manifest_sha256=summary['manifest_sha256'],
                cad_tap_intersections=taps, cad_jacket_gaps_mm=jackets,
                sampled_external_rigid=summary['least_external_rigid'],
                sampled_external_loom=summary['least_external_other_loom'],
                palm_at_85_deg=dict(stl_sha256=palm['registered_STL_sha256'],
                                    production_mm=bank['mesh_signed_mm'],
                                    rejected_guide_mm=held['mesh_signed_mm']))


def extract(folder: Path, rear: Path):
    verify(folder, FILES)
    nominal, neighbors, terminals, tolerances, sections = [read(folder / k) for k in FILES]
    require(nominal['stamp'] == neighbors['production_stamp'] == terminals['stamp'] ==
            tolerances['wire_stamp'] == sections['stamp'] == STAMP
            and nominal['motion_guard_sha256'] == digest(C.G.__file__)
            and nominal['working_envelope_method_sha256'] == C.code()
            and nominal['source']['profile_sha256'] == PROFILE
            and nominal['source']['skeleton_sha256'] == SKELETON
            and nominal['OD_mm'] == neighbors['OD_mm'] == C.routes.OD == .63
            and terminals['manifest_sha256'] == BARE['manifest.json']
            and tolerances['tolerance_sha256'] == digest(T.__file__)
            and tolerances['moving_key'] == T.moving_key(), 'wire receipt binding')
    limits = nominal['strict_vs_swept']
    require(set(limits) == set(C.SIX) and len(neighbors['spans']) == 15, 'incomplete wire receipt')
    strict, pockets = {}, {}
    for k, r in limits.items():
        x = r['strict_excess_mm']
        strict[k] = dict(over=round(x, 6), at_deg=r['angle_deg'], passed=x <= 1.e-4)
        pockets[k] = round(r['nominal_pocket_margin_mm'], 6)
    touching = {}
    for k, row in neighbors['spans'].items():
        low = row['lowest_rechecked']
        if low['jacket_gap_mm'] < 0.:
            touching[k] = dict(lanes=low['lanes'], angle_deg=low['angle_deg'],
                               gap_mm=round(low['jacket_gap_mm'], 9))
    contacts = {}
    for name in ('thumb_opposition_T17', 'thumb_opposition_T18'):
        row = terminals['results'][name]
        hit = row['minimum_on_STL']
        contacts[name] = dict(part='tap_' + row['drive'], stl_sha256=row['sha256'],
                              gap_mm=round(hit['gap_mm'], 9), angle_deg=hit['angle_deg'], lane=hit['lane'])
    rows = tolerances['results']
    require(set(rows) == set(T.CASES) and
            all(r['in_cut_window'] == T.in_window(k) for k, r in rows.items()), 'CMC case mismatch')
    window = [r for r in rows.values() if r['in_cut_window']]
    trial = dict(window_mm=list(T.WINDOW), total_cases=len(rows), cases=len(window),
                 converged=sum(r['converged'] for r in window),
                 bend_pass=sum(r['bend_pass'] for r in window),
                 within_12_30=sum(r['inside_12_30_mm'] for r in window),
                 fixed_cap_fits=sum(r['fixed_cap_fits'] for r in window),
                 jacket_separated=sum(r['jacket_separation'] for r in window),
                 pocket_failures=sum(r['doubled_growth_pocket_clearance_mm'] < 0. for r in window),
                 cut_authorized=False)
    return dict(source_sha256=FILES, wire_stamp=STAMP, method_sha256=C.code(), rear=rear_receipts(rear),
                strict_10_85=strict, nominal_doubled_growth_pocket_margin_mm=pockets,
                intra_bundle_negative_gaps=touching, opposition_foil_contacts=contacts,
                cmc_cut_window_study=trial, cmc_lift_020=sections['T18_lane4_at_lift_020'])
