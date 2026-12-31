"""Append cover meshes to a GLB without touching the parts already in it, and write cover-only GLBs."""
from __future__ import annotations
import json, struct
from pathlib import Path
import numpy as np
from contour.glove.surface import normals

# mm world to glTF metres, Y up: x, z, -y
KNIT = {'name': 'contour_white_knit', 'pbrMetallicRoughness': {'baseColorFactor': [.86, .86, .845, 1.], 'metallicFactor': 0., 'roughnessFactor': .92}, 'doubleSided': True}
SATIN = {'name': 'contour_satin_nail', 'pbrMetallicRoughness': {'baseColorFactor': [.90, .885, .87, 1.], 'metallicFactor': 0., 'roughnessFactor': .34}, 'doubleSided': True}


def to_gltf(v): return np.stack([v[:, 0], v[:, 2], -v[:, 1]], 1)/1000.


def read(path):
    b = Path(path).read_bytes(); n = struct.unpack('<I', b[12:16])[0]; j = json.loads(b[20:20+n]); o = 20+n; m = struct.unpack('<I', b[o:o+4])[0]; return j, b[o+8:o+8+m]


def write(path, j, blob):
    blob += b'\0'*(-len(blob) % 4); j['buffers'] = [{'byteLength': len(blob)}]; t = json.dumps(j, separators=(',', ':')).encode(); t += b' '*(-len(t) % 4)
    Path(path).write_bytes(b'glTF'+struct.pack('<II', 2, 28+len(t)+len(blob))+struct.pack('<I', len(t))+b'JSON'+t+struct.pack('<I', len(blob))+b'BIN\0'+blob)


def empty(): return {'asset': {'version': '2.0', 'generator': 'contour.glove'}, 'scene': 0, 'scenes': [{'nodes': []}], 'nodes': [], 'meshes': [], 'materials': [], 'accessors': [], 'bufferViews': []}, b''


def add(j, blob, nodes):
    """nodes: (name, vertices mm, faces, material dict)."""
    out = bytearray(blob+b'\0'*(-len(blob) % 4)); mats = {m.get('name'): i for i, m in enumerate(j['materials'])}

    def push(a, target, kind, lim=False):
        j['bufferViews'].append({'buffer': 0, 'byteOffset': len(out), 'byteLength': a.nbytes, 'target': target}); out.extend(a.tobytes()); out.extend(b'\0'*(-len(out) % 4))
        acc = {'bufferView': len(j['bufferViews'])-1, 'componentType': 5126 if a.dtype == np.float32 else 5125, 'count': len(a) if a.ndim > 1 else a.size, 'type': kind}
        if lim: acc |= {'min': a.min(0).tolist(), 'max': a.max(0).tolist()}
        j['accessors'].append(acc); return len(j['accessors'])-1

    for name, v, f, mat in nodes:
        if mat['name'] not in mats: j['materials'].append(mat); mats[mat['name']] = len(j['materials'])-1
        n = normals(v, f); g = to_gltf(v).astype('<f4'); i = push(f.astype('<u4').ravel(), 34963, 'SCALAR'); p = push(g, 34962, 'VEC3', True); q = push(np.ascontiguousarray(to_gltf(n)*1000.).astype('<f4'), 34962, 'VEC3')
        j['meshes'].append({'name': name, 'primitives': [{'attributes': {'POSITION': p, 'NORMAL': q}, 'indices': i, 'mode': 4, 'material': mats[mat['name']]}]}); j['nodes'].append({'name': name, 'mesh': len(j['meshes'])-1}); j['scenes'][0]['nodes'].append(len(j['nodes'])-1)
    return j, bytes(out)


def meshes(path, prefix=''):
    """{name: (vertices mm in Contour world, faces)} straight from the file's buffers."""
    j, b = read(path); out = {}
    for n in j['nodes']:
        if 'mesh' not in n or not n['name'].startswith(prefix): continue
        pr = j['meshes'][n['mesh']]['primitives'][0]

        def arr(i):
            a = j['accessors'][i]; w = j['bufferViews'][a['bufferView']]; o = w.get('byteOffset', 0)+a.get('byteOffset', 0); k = 3 if a['type'] == 'VEC3' else 1
            r = np.frombuffer(b, {5126: '<f4', 5125: '<u4', 5123: '<u2'}[a['componentType']], a['count']*k, o); return r.reshape(-1, 3)
        v = arr(pr['attributes']['POSITION']).astype(float); f = arr(pr['indices']).astype(np.int64); M = np.array(n.get('matrix', np.eye(4).T.ravel())).reshape(4, 4).T; v = v@M[:3, :3].T+M[:3, 3]
        out[n['name']] = (np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)*1000., f)
    return out
