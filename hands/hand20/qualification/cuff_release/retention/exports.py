"""Reads finished `slim.build` export folders, so new glove skins go into the study without hand edits.

A folder is used only if its own manifest reports no errors and the hashes of the files read match it.
"""
from __future__ import annotations
import hashlib, json
from pathlib import Path
import numpy as np
import trimesh
from .. import collar as C

COVERS = dict(balanced=('seam', 'balanced_glove', 'balanced_cuff'), organic=('pearl', 'organic_skin', 'organic_cuff'))
TOUCH = dict(volume_mm3=.01, depth_mm=.005)            # more shared volume or depth than this between glove and collar is refused. STL chord error is 0.018


def read(folder):
    """One export: cover, pose, the glove and collar meshes in palm world mm, and what identifies the files."""
    d = Path(folder); raw = (d / 'manifest.json').read_bytes(); m = json.loads(raw)
    if m['schema'] != 'hand20.export.v1' or m['units'] != 'mm' or m['errors'] or m['diagnostic'] or m['variant'] not in COVERS: raise ValueError(f'{d.name}: not a finished Seam or Pearl export')
    cover, *names = COVERS[m['variant']]; parts = {p['name']: p for p in m['parts']}; out = []
    for n in names:
        p = parts[n]; f = d / p['stl']
        if hashlib.sha256(f.read_bytes()).hexdigest() != p['stl_sha256']: raise ValueError(f'{n}: file does not match its manifest')
        out.append(trimesh.load(f).apply_transform(np.array(p['world_from_stl'])))
    return dict(cover=cover, pose=m['pose'], glove=out[0], collar=out[1], ident=dict(parts=len(parts), manifest_sha256=hashlib.sha256(raw).hexdigest(), glove_sha256=parts[names[0]]['stl_sha256'], collar_sha256=parts[names[1]]['stl_sha256']))


def inside(m, top=45.):
    """Length round the inside of the glove wrist at each height Y. The thumb base is included above about Y 10."""
    from shapely import linestrings, polygonize
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    y0 = float(m.vertices[:, 1].min()) + .1; m = m.submesh([np.flatnonzero(m.triangles[:, :, 1].min(1) < top + 1)], append=True); rows = []
    for y in np.r_[y0, np.arange(np.ceil(y0), top, 1.)]:
        for e in (.013, .037, -.021):
            s = trimesh.intersections.mesh_plane(m, (0, 1., 0), (0, float(y) + e, 0)); g = [p for p in polygonize([unary_union(linestrings(np.round(s[..., [0, 2]], 3)))]).geoms if p.area > 1]
            holes = [Polygon(k) for p in g for k in p.interiors]
            if holes: rows.append((round(float(y), 1), round(max(holes, key=lambda k: k.area).length, 1))); break
    if len(rows) < 40: raise ValueError('the glove wrist is not a closed ring')
    return dict(y=[a for a, _ in rows], mm=[b for _, b in rows])


def contact(glove, collar):
    """Shared volume and depth between glove and collar. Faces that only touch give zero in both.

    Not a collision library's contact depth: for two faces that share a surface that number is meaningless. It gave
    0.053 mm with 20 contacts and 5.7 mm with all of them for the same Pearl files, which share 0.00001 mm3."""
    v = trimesh.boolean.intersection([collar, glove], engine='manifold'); p = np.r_[glove.vertices, glove.triangles_center]; lo, hi = collar.bounds; p = p[((p > lo - .5) & (p < hi + .5)).all(1)]
    d = trimesh.proximity.signed_distance(collar, p); i = int(d.argmax()); return dict(volume_mm3=round(float(abs(v.volume)) if len(v.faces) else 0., 5), depth_mm=round(max(float(d[i]), 0.), 4), gap_mm=round(max(float(-d[i]), 0.), 4), at=[round(float(q), 2) for q in p[i]])


def same_collar(m):
    """The exported collar is the one this study is about."""
    c = C.collar(); b = c.BoundingBox(); return bool(abs(m.volume / c.Volume() - 1) < .002 and np.abs(m.bounds - [[b.xmin, b.ymin, b.zmin], [b.xmax, b.ymax, b.zmax]]).max() < .02)
