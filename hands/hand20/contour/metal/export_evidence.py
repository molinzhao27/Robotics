"""Portable STEP & GLB evidence exporter for HAND20 Contour metal & V3 anatomical half-pointy tips.

Output directory defaults to $METAL_BULK or package-local ./out (no hardcoded machine paths).
"""
from __future__ import annotations
import json, os, struct, time
from pathlib import Path
import cadquery as cq
import numpy as np
from contourcad import scene as S
from .base import FINGERS, HERE
from .metal import digit
from .cache import load_digit, load_thumb_tip
from .adapter import part_color, hand_parts_world


def _out_root() -> Path:
    return Path(os.environ['METAL_BULK']) if os.environ.get('METAL_BULK') else (HERE / 'out')


def write_glb(path: Path, items):
    js = dict(
        asset={'version': '2.0', 'generator': 'hand20.contour.metal.v3'},
        scene=0, scenes=[{'nodes': [0]}],
        nodes=[dict(name='contour_metal_v3', children=[], rotation=[-.70710678, 0, 0, .70710678], scale=[.001] * 3)],
        meshes=[], materials=[], accessors=[], bufferViews=[],
    )
    mats = {}
    blob = b''

    def view(a, target):
        nonlocal blob
        js['bufferViews'].append(dict(buffer=0, byteOffset=len(blob), byteLength=a.nbytes, target=target))
        blob += a.tobytes()
        blob += b'\0' * (-len(blob) % 4)
        return len(js['bufferViews']) - 1

    for n, l, c, v, f in items:
        if len(v) == 0 or len(f) == 0:
            continue
        if c not in mats:
            mats[c] = len(mats)
            rgb = [(int(c[i:i + 2], 16) / 255) ** 2.2 for i in (1, 3, 5)]
            js['materials'].append(dict(name=c, doubleSided=True, pbrMetallicRoughness=dict(baseColorFactor=[*rgb, 1.], metallicFactor=.35, roughnessFactor=.45)))
        u, ix = np.unique(np.round(v, 4), axis=0, return_inverse=True)
        V = u.astype(np.float32)
        I = ix.reshape(-1)[f].astype(np.uint32).ravel()
        i = len(js['accessors'])
        js['accessors'] += [
            dict(bufferView=view(V, 34962), componentType=5126, count=len(V), type='VEC3', min=V.min(0).tolist(), max=V.max(0).tolist()),
            dict(bufferView=view(I, 34963), componentType=5125, count=len(I), type='SCALAR'),
        ]
        js['meshes'].append(dict(name=n, primitives=[dict(attributes=dict(POSITION=i), indices=i + 1, material=mats[c])]))
        js['nodes'][0]['children'].append(len(js['nodes']))
        js['nodes'].append(dict(name=n, mesh=len(js['meshes']) - 1, extras=dict(link=l)))
    js['buffers'] = [dict(byteLength=len(blob))]
    j = json.dumps(js).encode()
    j += b' ' * (-len(j) % 4)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(
        struct.pack('<III', 0x46546C67, 2, 28 + len(j) + len(blob))
        + struct.pack('<II', len(j), 0x4E4F534A) + j
        + struct.pack('<II', len(blob), 0x004E4942) + blob
    )


def export_digit_step(name: str, out_dir: Path):
    D = digit(name); L1, L2, _ = D.L
    dy = dict(carrier=0.0, proximal=0.0, middle=L1, distal=L1 + L2)
    asm = cq.Assembly(name=f'contour_metal_v3_{name}')
    rgb = lambda c: cq.Color(*[int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)])
    for p in load_digit(name):
        if p.material == 'space':
            continue
        asm.add(p.shape, name=p.name, loc=cq.Location(cq.Vector(0, dy[p.link], 0)), color=rgb(part_color(p)))
    out = out_dir / f'metal_v3_{name}.step'
    out.parent.mkdir(parents=True, exist_ok=True)
    asm.export(str(out))
    return out


def export_tip_only_step(name: str, out_dir: Path):
    """Export just the V3 distal assembly (distal_fork + distal_tip + c0.2 bay hardware + dip_axle + tip_screw)."""
    asm = cq.Assembly(name=f'contour_tip_v3_{name}')
    rgb = lambda c: cq.Color(*[int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)])
    for p in load_digit(name):
        if p.link == 'distal':
            asm.add(p.shape, name=p.name, color=rgb(part_color(p)))
    out = out_dir / f'tip_v3_{name}.step'
    out.parent.mkdir(parents=True, exist_ok=True)
    asm.export(str(out))
    return out


def export_thumb_tip_step(out_dir: Path):
    p = load_thumb_tip()[0]
    out = out_dir / 'tip_v3_thumb.step'
    out.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(p.shape, str(out))
    return out


def export_hand_glbs(out_dir: Path, poses=('neutral', 'graceful', 'curl', 'fist', 'pinch_index')):
    col = dict(motor='#C9CBCA', lead='#3A3F43', drum='#B5483A', pcb='#1D5F63', plug='#F2F1EC', pwire='#B5483A', rod='#C79A4B', crank='#C79A4B', loom='#3A3F43')
    palm_static = [(n, l, col[n.split('_')[0]], v, f) for n, l, v, f in S.palm_motors() if n.split('_')[0] in col]
    exported = []
    for pname in poses:
        items = hand_parts_world(pname) + palm_static
        for n, l, v, f in S.rods(pname):
            k = n.split('_')[0]
            if k in col:
                items.append((n, l, col[k], v, f))
        out = out_dir / f'contour_metal_v3_hand_{pname}.glb'
        write_glb(out, items)
        exported.append(out)
    return exported


def main():
    t0 = time.time()
    root = _out_root()
    step_dir, glb_dir = root / 'step', root / 'glb'
    manifest = dict(step=[], glb=[])
    for d in FINGERS:
        sp = export_digit_step(d, step_dir)
        tp = export_tip_only_step(d, step_dir)
        manifest['step'].append(dict(file=sp.name, kb=round(sp.stat().st_size / 1024, 1)))
        manifest['step'].append(dict(file=tp.name, kb=round(tp.stat().st_size / 1024, 1)))
        print(f'  {d:7}: full STEP {sp.stat().st_size // 1024} KB, tip STEP {tp.stat().st_size // 1024} KB', flush=True)
    thp = export_thumb_tip_step(step_dir)
    manifest['step'].append(dict(file=thp.name, kb=round(thp.stat().st_size / 1024, 1)))
    print(f'  thumb  : tip STEP {thp.stat().st_size // 1024} KB', flush=True)
    for gp in export_hand_glbs(glb_dir):
        manifest['glb'].append(dict(file=gp.name, kb=round(gp.stat().st_size / 1024, 1)))
        print(f'  hand   : GLB {gp.name} {gp.stat().st_size // 1024} KB', flush=True)
    manifest['elapsed_s'] = round(time.time() - t0, 1)
    (root / 'evidence_manifest_v3.json').write_text(json.dumps(manifest, indent=2))
    print(f'Exported V3 evidence in {manifest["elapsed_s"]}s -> {root}', flush=True)


if __name__ == '__main__':
    main()
