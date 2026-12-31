"""Make the HAND20 Seam glove sewing kit from an exported glove STL.

    python -m qualification.seam_pattern.cli --glove-stl balanced_glove.stl --nail-dir DIR --out OUT

Any glove skin can be given. Its SHA-256 is recorded in every file, which is not an approval of it.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .pattern import EASE_AXIAL, EASE_CIRC, OUTPUT_TAG, SEAM_MM, build_full_seam_pattern, seam_plan
from .render import _require_reportlab, render_dxf, render_master_svg, render_pdf, render_proofs
from .surface import sha256_file

STATUS = ('HOLD: not released for cutting a full glove. Scrap tests only, then unpowered fitting trials after an independent check. '
          'Geometry checked by computer in the neutral pose only. No fabric, seam, glue or wear test has been done.')
KEYS = ('kit_type', 'release', 'revision', 'source_plan', 'hand', 'source_stl_name', 'source_stl_sha256', 'profile_sha256', 'ease_circumferential', 'ease_axial',
        'seam_allowance_mm', 'seam_checks', 'area', 'stretch', 'dots', 'nail_to_stitch_mm', 'wrist', 'entry', 'ease', 'skirt', 'thumb_end_mark')


def _data(kit) -> dict:
    r = lambda p, n=4: np.round(np.asarray(p, float), n).tolist()
    pieces = {n: dict(title=p.title, stitch=r(p.outline, 5), cut=r(p.cut), edges=p.edges, laps=p.laps,
                      lap_runs=[[n, round(a, 4), round(b, 4)] for n, a, b in p.lap_runs], relief=[[k, r(q)] for k, q in p.relief],
                      points=[[k, kind, r(q), r(x)] for k, kind, q, x in p.points], holes=[[k, r(q)] for k, q in p.holes],
                      marks=[[k, r(q), None if x is None else r(x)] for k, q, _, x in p.marks],
                      cord=[r(q) for k, q, _ in p.lines if k == 'cord'],
                      nails={t: r(q) for k, q, t in p.lines if k == 'nail'},
                      dots=[[*r(q), round(rad, 3), keep] for q, rad, keep in p.dots]) for n, p in kit['pieces'].items()}
    return dict({k: kit[k] for k in KEYS}, status=STATUS, pieces=pieces, seam_graph=seam_plan(kit))


def _net(kit, path) -> None:
    """The panels on the hand and flat, so anyone can look up which bit of cloth covers which bit of skin."""
    P = kit['panels']
    np.savez_compressed(path, names=np.array([p.name for p in P]), hand=kit['vertices'], faces=kit['faces'].astype(np.int32), panel=kit['label'].astype(np.int8),
                        flat=np.vstack([p.U for p in P]), flat_start=np.r_[0, np.cumsum([len(p.U) for p in P])])


def kit_number(data) -> str:
    """Short number of everything that is cut or sewn along. It is printed on every sheet, and changes when any of that does."""
    text = json.dumps([[n, p['cut'], p['holes'], p['relief'], p['stitch'], p['cord']] for n, p in data['pieces'].items()])
    return hashlib.sha256(text.encode()).hexdigest()[:10]


def generate_full_seam_kit(glove_stl, out_dir, *, nail_dir=None, papers=('a4', 'letter'), ease_circ=EASE_CIRC, ease_axial=EASE_AXIAL,
                           seam_mm=SEAM_MM, release_tag=OUTPUT_TAG, proofs=False) -> dict:
    """Write the SVG, PDFs, JSON, net and manifest. Returns the manifest and the built kit."""
    papers = [p.strip().lower() for p in papers if p.strip() and p.strip().lower() != 'none']
    if papers:
        _require_reportlab()
    kit = build_full_seam_pattern(glove_stl, nail_dir, ease_circ=ease_circ, ease_axial=ease_axial, seam_mm=seam_mm)
    kit['release'] = release_tag
    data = _data(kit)
    data['kit_id'] = kit['kit_id'] = kit_number(data)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    stem = f'hand20_seam_full_{release_tag}'
    files = []

    def add(name, role):
        files.append(dict(path=name, role=role, sha256=sha256_file(out / name)))

    render_master_svg(kit, out / f'{stem}_1to1.svg')
    add(f'{stem}_1to1.svg', 'all_pieces_1to1_svg')
    pdf = {}
    for p in papers:
        pdf[p] = render_pdf(kit, out / f'{stem}_{p}_1to1.pdf', p)
        add(f'{stem}_{p}_1to1.pdf', f'whole_piece_pages_1to1_{p}')
    if papers:
        render_dxf(kit, out / f'{stem}_1to1.dxf')
        add(f'{stem}_1to1.dxf', 'all_pieces_1to1_dxf')
    (out / f'{stem}_data.json').write_text(json.dumps(data) + '\n')
    add(f'{stem}_data.json', 'pattern_data')
    (out / f'{stem}_seam_plan.json').write_text(json.dumps(data['seam_graph']) + '\n')
    add(f'{stem}_seam_plan.json', 'sewing_graph')
    _net(kit, out / f'{stem}_net.npz')
    add(f'{stem}_net.npz', 'skin_to_cloth_net')
    manifest = dict(schema='hand20.seam_pattern.manifest.v2', kit_id=kit['kit_id'], release=release_tag, revision=kit['revision'], source_plan=kit['source_plan'], status=STATUS,
                    source_stl_name=kit['source_stl_name'], source_stl_sha256=kit['source_stl_sha256'], profile_sha256=kit['profile_sha256'],
                    pieces=len(kit['pieces']), joins=len(kit['joins']) - len(kit['openings']), openings=len(kit['openings']), pages=pdf, files=files)
    (out / 'pattern_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    shown = [n for p in papers for n in render_proofs(out / f'{stem}_{p}_1to1.pdf', out / 'proofs', f'{stem}_{p}')] if proofs else []
    return dict(manifest=manifest, kit=kit, proofs=shown)


def main(argv=None) -> int:
    a = argparse.ArgumentParser(description='Full-size sewing pattern for the right-hand HAND20 Seam glove.')
    a.add_argument('--glove-stl', required=True, help='exported balanced_glove.stl, neutral pose')
    a.add_argument('--nail-dir', help='folder with balanced_<digit>_nail.stl and the grip dot files (default: beside the glove)')
    a.add_argument('--out', required=True)
    a.add_argument('--papers', default='a4,letter', help='a4, letter, both with a comma, or none')
    a.add_argument('--tag', default=OUTPUT_TAG)
    a.add_argument('--ease-circ', type=float, default=EASE_CIRC, help='cloth size round the digit against the skin')
    a.add_argument('--ease-axial', type=float, default=EASE_AXIAL, help='cloth size along the digit against the skin')
    a.add_argument('--seam-mm', type=float, default=SEAM_MM, help='width of the lower edge of each lapped seam')
    a.add_argument('--proofs', action='store_true', help='also write PNG pictures of the pages')
    a = a.parse_args(argv)
    r = generate_full_seam_kit(a.glove_stl, a.out, nail_dir=a.nail_dir, papers=a.papers.split(','), ease_circ=a.ease_circ, ease_axial=a.ease_axial,
                               seam_mm=a.seam_mm, release_tag=a.tag, proofs=a.proofs)
    m, k = r['manifest'], r['kit']
    print(f'{m["release"]} rev {m["revision"]} kit {m["kit_id"]}: {m["pieces"]} pieces, {m["joins"]} sewn seams, {m["openings"]} openings, worst seam mismatch {max(c["differ_pct"] for c in k["seam_checks"]):.1f} %, '
          f'most stretch {max(s["max_pct"] for s in k["stretch"].values()):.0f} %, {len(m["files"])} files, skin {m["source_stl_sha256"][:12]}')
    print(STATUS)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
