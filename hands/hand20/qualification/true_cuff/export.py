"""Export assembled/exploded STEP & GLB + oriented single-body PETG STLs for true_cuff."""
from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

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
import export as ME
from qualification.passive_tips import cad as PT, export as PE
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import true_cuff_cad as TC

PETG_DENSITY_G_CC = 1.27
PALETTE = {
    'palm': (0.36, 0.39, 0.43, 1.0),
    'proximal': (0.16, 0.52, 0.72, 1.0),
    'distal': (0.20, 0.68, 0.62, 1.0),
    'cuff_tongue': (0.85, 0.42, 0.22, 0.85),
    'stand': (0.28, 0.30, 0.34, 1.0),
    'link': (0.76, 0.78, 0.80, 1.0),
    'tip': (0.88, 0.85, 0.80, 1.0),
    'hardware': (0.18, 0.19, 0.21, 1.0),
}


def _place(s: cq.Shape, T: np.ndarray) -> cq.Shape:
    return TC._place(s, T)


def _oriented_mesh(shape: cq.Shape, down: np.ndarray) -> trimesh.Trimesh:
    m = PE.mesh(shape).apply_transform(down)
    m.apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]])
    return m


def _write_binary_stl(path: Path, mesh: trimesh.Trimesh) -> str:
    path.parent.mkdir(parents=True, exist_ok=True)
    header = b'HAND20 true_cuff cold unpowered PETG stand-in (mm)'.ljust(80, b' ')[:80]
    tris = mesh.triangles.astype(np.float32)
    norms = mesh.face_normals.astype(np.float32)
    buf = bytearray(header)
    buf += struct.pack('<I', len(tris))
    for n, t in zip(norms, tris):
        buf += struct.pack('<12fH', *n, *t[0], *t[1], *t[2], 0)
    path.write_bytes(bytes(buf))
    return hashlib.sha256(bytes(buf)).hexdigest()


def _assembly_items(pose_name: str = 'neutral', explode: bool = False) -> list[tuple[str, cq.Shape, tuple]]:
    """Build named (name, world_shape, rgba) list for the full swappable-wrist hand."""
    F = P.frames(pose_name)
    items: list[tuple[str, cq.Shape, tuple]] = []

    # 1. Stock palm + 15 digit links (excluding stock wrist & stock tips)
    for name, (link, maker, _, note) in MC.makers().items():
        if name in ('wrist', 'stand', 'gauge') or name.endswith('_4_tip') or name.endswith('_4_short'):
            continue
        made = maker()
        sh = made[0] if isinstance(made, tuple) else made
        T = F[link]
        col = PALETTE['palm'] if name == 'palm' else PALETTE['link']
        items.append((name, _place(sh, T), col))

    # 2. 5 swept passive tips
    tips = PT.build_all()
    for d in ('index', 'middle', 'ring', 'little', 'thumb'):
        tp = tips[d]
        items.append((tp.name, _place(tp.shape, F[tp.link]), PALETTE['tip']))

    # 3. Swappable split wrist + real cuff_tongue() + stand (exploded along -Y when explode=True)
    dy_dist = -12.0 if explode else 0.0
    dy_cuff = -28.0 if explode else 0.0
    dy_prox = -48.0 if explode else 0.0
    dy_stand = -72.0 if explode else 0.0

    items.append(('true_cuff_wrist_distal', TC.build_wrist_distal().translate(cq.Vector(0, dy_dist, 0)), PALETTE['distal']))
    items.append(('slim_cuff_tongue_dryfit', TC.real_cuff_tongue().translate(cq.Vector(0, dy_cuff, 0)), PALETTE['cuff_tongue']))
    items.append(('true_cuff_wrist_proximal', TC.build_wrist_proximal().translate(cq.Vector(0, dy_prox, 0)), PALETTE['proximal']))
    items.append(('stand', MC.stand().translate(cq.Vector(0, dy_stand, 0)), PALETTE['stand']))

    # 4. Real M3 screws & locknuts
    for s in MC.screws():
        bolt, nut = MC.screw_solids(s)
        T = F[s.link]
        if explode and s.name.startswith('wrist_screw'):
            bolt = bolt.translate(cq.Vector(0, dy_prox - 10.0, 0))
            items.append((f'{s.name}_bolt', _place(bolt, T), PALETTE['hardware']))
            items.append((f'{s.name}_nut', _place(nut, T), PALETTE['hardware']))
        elif explode and s.name.startswith('stand_screw'):
            bolt = bolt.translate(cq.Vector(0, dy_stand - 10.0, 0))
            nut = nut.translate(cq.Vector(0, dy_prox, 0))
            items.append((f'{s.name}_bolt', _place(bolt, T), PALETTE['hardware']))
            items.append((f'{s.name}_nut', _place(nut, T), PALETTE['hardware']))
        else:
            items.append((f'{s.name}_bolt', _place(bolt, T), PALETTE['hardware']))
            items.append((f'{s.name}_nut', _place(nut, T), PALETTE['hardware']))
    return items


def _export_step_and_glb(out_dir: Path, stem: str, items: list[tuple[str, cq.Shape, tuple]]) -> dict:
    assy = cq.Assembly(name=stem)
    scene = trimesh.Scene()
    for name, sh, rgba in items:
        assy.add(sh, name=name, color=cq.Color(*rgba))
        m = PE.mesh(sh)
        m.apply_scale(0.001)  # glTF standard metres
        c255 = [int(round(v * 255)) for v in rgba]
        m.visual = trimesh.visual.ColorVisuals(mesh=m, face_colors=np.tile(c255, (len(m.faces), 1)))
        scene.add_geometry(m, node_name=name, geom_name=name)

    step_path = out_dir / f'{stem}.step'
    glb_path = out_dir / f'{stem}.glb'
    assy.save(str(step_path))
    glb_bytes = scene.export(file_type='glb')
    glb_path.write_bytes(glb_bytes)
    return dict(
        step=step_path.name,
        step_sha256=hashlib.sha256(step_path.read_bytes()).hexdigest(),
        glb=glb_path.name,
        glb_sha256=hashlib.sha256(glb_bytes).hexdigest(),
        nodes=len(items),
    )


def export_all(out_dir: Path) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    stl_dir = out_dir / 'stl'
    stl_dir.mkdir(parents=True, exist_ok=True)

    # 1. Oriented single-body PETG STLs + per-part STEP
    print_manifest = {}
    for name, (sh, down, note) in TC.print_parts().items():
        m = _oriented_mesh(sh, down)
        stl_path = stl_dir / f'{name}.stl'
        stl_sha = _write_binary_stl(stl_path, m)
        vol_cc = float(sh.Volume()) / 1000.0
        print_manifest[name] = dict(
            stl=f'stl/{name}.stl',
            stl_sha256=stl_sha,
            oriented_size_mm=np.round(np.ptp(m.bounds, axis=0), 2).tolist(),
            bed_zmin_mm=round(float(m.bounds[0, 2]), 4),
            volume_cc=round(vol_cc, 2),
            est_petg_mass_g=round(vol_cc * PETG_DENSITY_G_CC, 1),
            watertight=bool(m.is_watertight),
            bodies=len(m.split(only_watertight=False)),
            note=note,
        )

    # 2. Assembled neutral, assembled hero, and exploded assembly (STEP + GLB)
    assemblies = {
        'assembled_neutral': _export_step_and_glb(out_dir, 'assembled_neutral', _assembly_items('neutral', False)),
        'assembled_hero': _export_step_and_glb(out_dir, 'assembled_hero', _assembly_items('hero', False)),
        'exploded_assembly': _export_step_and_glb(out_dir, 'exploded_assembly', _assembly_items('neutral', True)),
    }

    manifest = dict(
        schema='hand20.true_cuff.manifest.v1',
        status='COLD UNPOWERED STAND-IN — CAD VERIFIED, NOT SLICED OR PRINTED',
        cuff_station_shift_y_mm=TC.CUFF_SHIFT_Y,
        split_plane_y_mm=TC.SPLIT_Y,
        explicit_fdm_clearances_mm=dict(
            neck_radial=TC.FDM_NECK_CLEAR_MM,
            bead_radial=TC.FDM_BEAD_CLEAR_MM,
            bead_axial_per_side=TC.FDM_AXIAL_GROOVE_CLEAR_MM,
            keyway_per_side=TC.FDM_KEY_CLEAR_MM,
            spigot_radial=TC.SPIGOT_RADIAL_CLEAR_MM,
            spigot_axial_bottom=TC.SPIGOT_AXIAL_CLEAR_MM,
            coupon_offsets=list(TC.COUPON_OFFSETS_MM),
        ),
        print_parts=print_manifest,
        assemblies=assemblies,
    )
    (out_dir / 'manifest_true_cuff.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps(manifest, indent=2))
    return manifest


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    export_all(ap.parse_args().out.resolve())
