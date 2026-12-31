"""Print files, exact solids, wrist assembly, skirt opening reference and manifest.

    python -m qualification.cuff_release.export --cache DIR --out OUT      # DIR as for check.py
"""
from __future__ import annotations
import argparse, hashlib, json, re
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh
from slim import palm as SP
from . import check as K, collar as C, flex as F, pattern, proof

COLOR = dict(palm_frame='#59636B', palm_guard='#8A949B', glove_collar='#E07A3E', skirt_cord='#2F7FB5', brass='#B8935A', screw='#2A2E31')
STAND = np.array([[1., 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])         # arm side on the bed
FLAT = np.eye(4)


def rgb(h): return [int(h[i:i + 2], 16) for i in (1, 3, 5)]
def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def write_step(path, items):
    a = cq.Assembly(name=path.stem + '_file')
    for n, s, c in items: a.add(s, name=n, color=cq.Color(*(v / 255 for v in rgb(c))))
    a.export(str(path)); t = path.read_text(); path.write_text(re.sub(r"(FILE_NAME\('[^']*',')[^']*'", r"\g<1>2000-01-01T00:00:00'", t))     # same bytes every run


def write_glb(path, items):
    s = trimesh.Scene()
    for n, m, c in items:
        m = trimesh.Trimesh(np.asarray(m.vertices) / 1000, m.faces, process=False); m.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(name=n, baseColorFactor=[*rgb(c), 255], metallicFactor=0., roughnessFactor=.6)); s.add_geometry(m, node_name=n, geom_name=n)
    path.write_bytes(s.export(file_type='glb'))


def main():
    a = argparse.ArgumentParser(); a.add_argument('--cache', type=Path, required=True); a.add_argument('--out', type=Path, required=True); o = a.parse_args(); out = o.out
    for d in ('print', 'cad', 'pictures', 'pattern'): (out / d).mkdir(parents=True, exist_ok=True)
    collar, cord = C.collar(), C.cord(); made = {'glove_collar': (collar, STAND, 'White PETG, 0.16 mm layers, arm side down, no support, 3 walls. Same part for Seam and Pearl'),
             'wrist_stub': (C.stub(), STAND, 'PETG, stands on its arm side as exported, no support. Takes the same two M2 inserts. For the pull test only'), 'groove_gauge': (C.gauge(), FLAT, 'PETG, stands as exported, no support. Roof 1.40, 1.55 and 1.70 mm above the groove floor, lowest nearest Y 0')}
    parts = {}
    for n, (s, T, note) in made.items():
        m = F.mesh(s, .02).apply_transform(T); m.apply_translation(-np.r_[m.bounds.mean(0)[:2], m.bounds[0, 2]]); assert m.is_watertight and m.is_winding_consistent, n
        m.export(out / f'print/{n}.stl'); back = trimesh.load(out / f'print/{n}.stl'); assert back.is_watertight and abs(back.volume - s.Volume()) < .01 * s.Volume(), n
        write_step(out / f'cad/{n}.step', [(n, s, COLOR['glove_collar'])]); r = cq.importers.importStep(str(out / f'cad/{n}.step')).val(); assert r.isValid() and abs(r.Volume() - s.Volume()) < .01, n
        parts[n] = dict(volume_mm3=round(s.Volume(), 1), petg_g=round(s.Volume() * 1.27e-3, 2), size_on_bed_mm=m.extents.round(1).tolist(), note=note)
    palm = {p.name: p.shape for p in SP.build()}; items = [('palm_frame', palm['palm_frame'], COLOR['palm_frame']), ('palm_guard', palm['palm_guard'], COLOR['palm_guard']), ('glove_collar', collar, COLOR['glove_collar']), ('skirt_cord', cord, COLOR['skirt_cord'])]
    items += [(n, palm[n], COLOR['brass' if 'insert' in n else 'screw']) for n in sorted(palm) if 'cuff' in n]
    write_step(out / 'cad/wrist_assembly.step', items); write_step(out / 'cad/pearl_lip.step', [(f'pearl_lip_{i}', s, '#EFECE7') for i, s in enumerate(C.pearl_lip().Solids(), 1)])
    meshes = [(n, F.mesh(s, .05, .2), c) for n, s, c in items]; write_glb(out / 'cad/wrist_assembly.glb', meshes)
    m, u, P, S = F.model(); Q, th, _ = F.bend(u, P, S, ((0, .45), (0, -.45))); wide = F.carry(m, P, Q, th); wide.vertices = wide.vertices + (40, 0, 0)
    write_glb(out / 'cad/collar_opened.glb', [x for x in meshes if x[0].startswith('palm_') and 'screw' not in x[0]] + [('glove_collar_opened', wide, COLOR['glove_collar'])])
    near = {n: F.mesh(s, .03, .15) for n, s in (('palm_frame', palm['palm_frame']), ('palm_guard', palm['palm_guard']), ('balanced_glove', K.cover('seam', o.cache)), ('organic_skin', K.pearl_with_lip(o.cache)))}
    proof.sections(near, m, F.mesh(cord, .03), out / 'pictures/sections.png'); proof.going_on(near, out / 'pictures/going_on.png')
    (out / 'pattern/skirt_openings_reference.svg').write_text(pattern.svg())
    (out / 'GUIDE.md').write_text((C.HERE / 'README.md').read_text())
    files = sorted(p for p in out.rglob('*') if p.is_file() and p.name != 'manifest.json')
    (out / 'manifest.json').write_text(json.dumps(dict(schema='cuff_release.export.v1', status='HOLD: experimental. Not printed, worn or pulled.', units='mm, glb in metres', frame='palm world, +Y to the fingers, +Z back of the hand. STL files are turned for the bed',
        parts=parts, skirt=pattern.strip(), sources=K.digest([*K.SOURCES, *sorted(str(p.relative_to(K.ROOT)) for p in C.HERE.rglob('*') if p.suffix in ('.py', '.json') and 'test' not in p.name)]), files={str(p.relative_to(out)): sha(p) for p in files}), indent=1) + '\n'); print(len(files), 'files', parts)


if __name__ == '__main__': main()
