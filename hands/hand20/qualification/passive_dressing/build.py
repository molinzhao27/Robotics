"""Build and stage the integrated 22-piece passive dressing mockup into --out.

Exports:
  - passive_cuff_shoe.{stl,step} + plate_passive_cuff.3mf + manifest_cuff.json
  - assembled_{neutral,hero,near_fist}.step (22 passive hand parts with 5 swept
    tips + removable passive_cuff_shoe + real M3x16/M3x12 screws and locknuts)
  - assembled_{neutral,hero,near_fist}.glb  (named, multicolor PBR scene with
    real hinge hardware for home/browser inspection)
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
MOCKUP = HAND20 / 'slim' / 'mockup'
for p in (str(MOCKUP), str(HAND20)):
    if p not in sys.path:
        sys.path.insert(0, p)

import cad as MC
import export as ME
import fist as MF
from qualification.passive_dressing import cuff as DC
from qualification.passive_tips import cad as PC, export as PE
from slim import profile as P

COLORS_RGBA = {
    'shell': [236, 231, 220, 255],
    'link': [240, 163, 74, 255],
    'thumb': [127, 178, 201, 255],
    'tip_finger': [224, 122, 62, 255],
    'tip_thumb': [78, 140, 168, 255],
    'cuff': [96, 114, 128, 255],
    'steel': [90, 96, 104, 255],
    'nut': [201, 162, 39, 255],
}


def _color_for(name: str) -> list[int]:
    if name == 'passive_cuff_shoe':
        return COLORS_RGBA['cuff']
    if name.startswith('passive_thumb'):
        return COLORS_RGBA['tip_thumb']
    if name.startswith('passive_'):
        return COLORS_RGBA['tip_finger']
    if name in ('palm', 'wrist', 'stand'):
        return COLORS_RGBA['shell']
    if name.startswith('thumb'):
        return COLORS_RGBA['thumb'] if name[6] in '24' else COLORS_RGBA['shell']
    return COLORS_RGBA['link'] if name.split('_')[1] in '13' else COLORS_RGBA['shell']


def _cuff_screw_solids(sc: dict) -> tuple[cq.Shape, cq.Shape]:
    """M3x16 socket screw + M3 locknut along +Y in palm frame."""
    y_axis = cq.Vector(0, 1, 0)
    bolt = (
        cq.Solid.makeCylinder(2.75, 3.0, cq.Vector(sc['x'], sc['head_y'] - 3.0, sc['z']), y_axis)
        .fuse(cq.Solid.makeCylinder(1.5, sc['length_mm'], cq.Vector(sc['x'], sc['head_y'], sc['z']), y_axis))
    )
    nut_z = MC.hexagon(5.5, 0.0, 4.0, turn=30.0).cut(MC.cz(1.55, -1.0, 5.0))
    # Map local +Z -> +Y
    T = np.array([[1, 0, 0, sc['x']], [0, 0, 1, sc['nut_seat_y']], [0, -1, 0, sc['z']], [0, 0, 0, 1.]])
    return bolt, MC.place(nut_z, T)


def export_cuff_plate(out_dir: Path) -> dict:
    s = DC.build_cuff_shoe()
    m = PE.mesh(s)
    pm = m.copy().apply_transform(DC.FLAT_DOWN)
    pm.apply_translation(-np.r_[pm.bounds.mean(0)[:2], pm.bounds[0, 2]])

    (out_dir / 'stl').mkdir(parents=True, exist_ok=True)
    (out_dir / 'step').mkdir(parents=True, exist_ok=True)
    stl_p = out_dir / 'stl' / 'passive_cuff_shoe.stl'
    step_p = out_dir / 'step' / 'passive_cuff_shoe.step'
    plate_p = out_dir / 'plate_passive_cuff.3mf'

    pm.export(stl_p)
    back_stl = trimesh.load(stl_p)
    cq.exporters.export(cq.Workplane(obj=s), str(step_p))
    back_step = cq.importers.importStep(str(step_p)).val()
    step_ok = bool(back_step.isValid() and len(back_step.Solids()) == 1
                   and abs(back_step.Volume() / s.Volume() - 1.0) < 1e-4)

    PE.write_3mf(plate_p, [('passive_cuff_shoe', pm, (130.0, 130.0))])
    back_plate = PE.read_3mf(plate_p)
    plate_ok = 'passive_cuff_shoe' in back_plate and PE.agree(back_plate['passive_cuff_shoe'], pm)

    shell = min(m.volume, m.area * 4 * 0.42 * 0.85)
    est_g = round(float((shell + (m.volume - shell) * 0.15) * 1.27 / 1000.0), 1)
    manifest = dict(
        schema='hand20.passive_dressing.cuff_manifest.v1',
        source_sha256=DC.source_hash(),
        part='passive_cuff_shoe',
        volume_cc=round(float(s.Volume() / 1000.0), 3),
        estimate_g=est_g,
        print_size_mm=np.round(np.ptp(pm.bounds, 0), 2).tolist(),
        stl_sha256=hashlib.sha256(stl_p.read_bytes()).hexdigest(),
        step_sha256=hashlib.sha256(step_p.read_bytes()).hexdigest(),
        plate_sha256=hashlib.sha256(plate_p.read_bytes()).hexdigest(),
        stl_ok=PE.agree(back_stl, pm),
        step_ok=step_ok,
        plate_ok=plate_ok,
        printer='Anycubic Kobra X (0.4 mm PETG, 0.20 mm layers, 4 walls, 15% infill, no supports, no brim needed)',
        slicer_status='NOT SLICED (separate Linux slicer owner)',
    )
    (out_dir / 'manifest_cuff.json').write_text(json.dumps(manifest, indent=1) + '\n')
    print(f"cuff exported: est {est_g} g, stl_ok={manifest['stl_ok']} step_ok={step_ok} plate_ok={plate_ok}")
    return manifest


def export_pose_assemblies(out_dir: Path) -> dict:
    """Export assembled STEP + named multicolor GLB for neutral, hero, and staged near-fist."""
    mk, tk = ME.kit(), PE.kit()
    cuff_s = DC.build_cuff_shoe()
    cuff_m = PE.mesh(cuff_s)
    cuff_sc = DC.cuff_screws(with_stand=False)

    poses = {
        'neutral': 'neutral',
        'hero': 'hero',
        'near_fist': MF.STEPS[-1][1],
    }
    report = {}
    for tag, pose in poses.items():
        F = P.frames(pose)
        asm = cq.Assembly(name=f'hand20_passive_dressing_{tag}')
        scene = trimesh.Scene()
        solids = 0

        # 1. Existing 17 passive hand body parts (palm, wrist, knuckles, proximals, middles)
        for n, r in mk.items():
            if n.endswith('short') or n in ('stand', 'gauge') or n.endswith('_4_tip'):
                continue
            T = F[r['link']]
            col = _color_for(n)
            asm.add(MC.place(ME.shape(n), T), name=n, color=cq.Color(*(c / 255.0 for c in col[:3])))
            m = ME.as_mesh(r, T)
            m.visual = trimesh.visual.ColorVisuals(mesh=m, face_colors=col)
            scene.add_geometry(m, node_name=n, geom_name=n)
            solids += 1

        # 2. Revised 5 swept companion tips
        for d, r in tk.items():
            n, T = r['name'], F[r['link']]
            col = _color_for(n)
            asm.add(MC.place(PE.shape(d), T), name=n, color=cq.Color(*(c / 255.0 for c in col[:3])))
            m = PE.as_mesh(r, T)
            m.visual = trimesh.visual.ColorVisuals(mesh=m, face_colors=col)
            scene.add_geometry(m, node_name=n, geom_name=n)
            solids += 1

        # 3. Removable passive_cuff_shoe on palm/wrist frame
        col = _color_for('passive_cuff_shoe')
        asm.add(cuff_s, name='passive_cuff_shoe', color=cq.Color(*(c / 255.0 for c in col[:3])))
        cm = cuff_m.copy()
        cm.visual = trimesh.visual.ColorVisuals(mesh=cm, face_colors=col)
        scene.add_geometry(cm, node_name='passive_cuff_shoe', geom_name='passive_cuff_shoe')
        solids += 1

        # 4. Real M3 hinge & wrist screws + locknuts (22 hand + 4 cuff = 26 screws, 26 nuts)
        for s in MC.screws():
            if s.name.startswith('stand'):
                continue
            T = F[s.link]
            bolt, nut = MC.screw_solids(s)
            asm.add(MC.place(bolt, T), name=s.name, color=cq.Color(*(c / 255.0 for c in COLORS_RGBA['steel'][:3])))
            asm.add(MC.place(nut, T), name=s.name.replace('screw', 'nut'),
                    color=cq.Color(*(c / 255.0 for c in COLORS_RGBA['nut'][:3])))
            for sub_n, sh, col_hw in ((s.name, bolt, COLORS_RGBA['steel']),
                                      (s.name.replace('screw', 'nut'), nut, COLORS_RGBA['nut'])):
                hm = ME.mesh(sh).apply_transform(T)
                hm.visual = trimesh.visual.ColorVisuals(mesh=hm, face_colors=col_hw)
                scene.add_geometry(hm, node_name=sub_n, geom_name=sub_n)
            solids += 2

        for sc in cuff_sc:
            bolt, nut = _cuff_screw_solids(sc)
            asm.add(bolt, name=sc['name'], color=cq.Color(*(c / 255.0 for c in COLORS_RGBA['steel'][:3])))
            asm.add(nut, name=sc['name'].replace('screw', 'nut'),
                    color=cq.Color(*(c / 255.0 for c in COLORS_RGBA['nut'][:3])))
            for sub_n, sh, col_hw in ((sc['name'], bolt, COLORS_RGBA['steel']),
                                      (sc['name'].replace('screw', 'nut'), nut, COLORS_RGBA['nut'])):
                hm = ME.mesh(sh)
                hm.visual = trimesh.visual.ColorVisuals(mesh=hm, face_colors=col_hw)
                scene.add_geometry(hm, node_name=sub_n, geom_name=sub_n)
            solids += 2

        step_path = out_dir / f'assembled_{tag}.step'
        glb_path = out_dir / f'assembled_{tag}.glb'
        asm.export(str(step_path))
        scene.export(str(glb_path))
        back_step = cq.importers.importStep(str(step_path))
        back_glb = trimesh.load(str(glb_path))
        report[tag] = dict(
            step=step_path.name,
            step_sha256=hashlib.sha256(step_path.read_bytes()).hexdigest(),
            step_solids=solids,
            step_readback=back_step.solids().size(),
            glb=glb_path.name,
            glb_sha256=hashlib.sha256(glb_path.read_bytes()).hexdigest(),
            glb_bytes=glb_path.stat().st_size,
            glb_geoms=len(back_glb.geometry) if isinstance(back_glb, trimesh.Scene) else 1,
        )
        print(f"{tag:10s}: STEP {report[tag]['step_readback']}/{solids} solids, "
              f"GLB {report[tag]['glb_geoms']} geoms ({report[tag]['glb_bytes']//1024} KB)")
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    out = ap.parse_args().out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    cuff_m = export_cuff_plate(out)
    asm_m = export_pose_assemblies(out)
    summary = dict(schema='hand20.passive_dressing.build.v1', cuff=cuff_m, assemblies=asm_m)
    (out / 'build_manifest.json').write_text(json.dumps(summary, indent=1) + '\n')


if __name__ == '__main__':
    main()
