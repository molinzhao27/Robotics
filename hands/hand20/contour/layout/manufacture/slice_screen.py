"""Quantitative 2D horizontal Z-layer line-width & sliver screener for Kobra X 0.4 mm nozzle (0.16 mm layers).

Uses trimesh + shapely (NO slicer invoked, NO networkx dependency) to slice any STL parallel to the
build plate at 0.16 mm layer midplanes and detect:
  1. Thin walls / slivers narrower than `min_width_mm` (default 0.44 mm for 0.4 mm nozzle) via exact
     2D morphological opening: `sliver = P(z) \\ open(P(z), r = min_width_mm / 2)`.
  2. Exact mesh Z_min grounding (`mesh_zmin_mm`).
"""
from __future__ import annotations
import sys
from pathlib import Path
import numpy as np
import trimesh
from shapely.geometry import LineString
from shapely.ops import polygonize, unary_union


def _slice_polygon_at_z(mesh: trimesh.Trimesh, z: float):
    segs = trimesh.intersections.mesh_plane(mesh, [0.0, 0.0, 1.0], [0.0, 0.0, float(z)])
    if segs is None or len(segs) == 0:
        return None
    pts = np.round(segs[:, :, :2], 4)
    lines = [LineString([a, b]) for a, b in pts if a[0] != b[0] or a[1] != b[1]]
    if not lines:
        return None
    raw_polys = [p.buffer(0) for p in polygonize(unary_union(lines)) if p.area > 1e-5]
    if not raw_polys:
        return None
    poly = raw_polys[0]
    for p in raw_polys[1:]:
        poly = poly.symmetric_difference(p)
    poly = poly.buffer(0)
    return None if poly.is_empty else poly


def screen_stl(stl_path: Path, layer_h: float = 0.16, min_width_mm: float = 0.44, min_area_mm2: float = 0.05) -> dict:
    mesh = trimesh.load(str(stl_path), force='mesh')
    z_min = float(mesh.bounds[0][2])
    z_max = float(mesh.bounds[1][2])
    r = min_width_mm / 2.0

    zs = np.arange(max(0.20, z_min + 0.12), z_max - 0.05, layer_h)

    hits = []
    max_area = 0.0
    for z in zs:
        poly = _slice_polygon_at_z(mesh, float(z))
        if poly is None:
            continue
        opened = poly.buffer(-r).buffer(r)
        diff = poly.difference(opened).buffer(0)
        if diff.is_empty:
            continue
        geoms = list(diff.geoms) if hasattr(diff, 'geoms') else [diff]
        for g in geoms:
            a = float(g.area)
            if a < min_area_mm2:
                continue
            minx, miny, maxx, maxy = g.bounds
            span = max(maxx - minx, maxy - miny)
            if a >= 0.08 or span >= 0.9:
                max_area = max(max_area, a)
                hits.append({
                    'bed_z_mm': round(float(z), 2),
                    'area_mm2': round(a, 3),
                    'bed_box_mm': [round(minx, 2), round(miny, 2), round(maxx, 2), round(maxy, 2)],
                })

    hits.sort(key=lambda h: -h['area_mm2'])
    return {
        'stl': stl_path.name,
        'mesh_zmin_mm': round(z_min, 6),
        'mesh_zmax_mm': round(z_max, 3),
        'layers_checked': int(len(zs)),
        'min_width_threshold_mm': min_width_mm,
        'sliver_hits_count': len(hits),
        'max_sliver_area_mm2': round(max_area, 3),
        'top_slivers': hits[:12],
    }


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        rep = screen_stl(Path(arg))
        print(f"{rep['stl']}: zmin={rep['mesh_zmin_mm']} hits={rep['sliver_hits_count']} max_area={rep['max_sliver_area_mm2']}mm2")
        for h in rep['top_slivers'][:5]:
            print('  ', h)
