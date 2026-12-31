"""Horizontal geometry sections of the shipped files. This produces no toolpaths."""
import numpy as np
import trimesh
from shapely.geometry import Polygon

from audit8d import CAP, PAIR, check, read, sha
from meshes import FINE, body, tess, stable_cap


def sections(m, h):
    # Closed raw meshes first, then a manifold cross-section and an independent polygon
    # area check. No snapping, mesh repair, offsetting, or support generation.
    check(m.is_volume and m.is_watertight and m.is_winding_consistent, 'section input')
    solid = body(m)
    z_tri = m.triangles[:,:,2]
    rows = []
    for z in h:
        high = z_tri > z
        crossed = high.any(1) & ~high.all(1)
        tri, mask = m.faces[crossed], high[crossed]
        cutting = mask != np.roll(mask,-1,axis=1)
        edges = np.stack([tri, np.roll(tri,-1,axis=1)],axis=-1)[cutting]
        _, counts = np.unique(np.sort(edges,axis=1),axis=0,return_counts=True)
        check(len(counts)>0 and (counts==2).all() and (cutting.sum(1)==2).all(),
              ('open triangle chain',z))
        outline=solid.slice(float(z))
        loops = [Polygon(v) for v in outline.to_polygons()]
        check(loops and all(p.is_valid and not p.is_empty for p in loops),('invalid contour',z))
        parent = [sum(1 for others in loops if others!=poly and others.contains(poly))
                  for poly in loops]
        area = sum((-1)**degree*p.area for p,degree in zip(loops,parent))
        islands = sum(d%2==0 for d in parent)
        check(area>0 and abs(area-outline.area())<1e-6 and islands==len(outline.decompose()),
              ('section area or topology',z))
        rows.append(dict(z_mm=float(z), loops=len(loops), islands=islands,
                         crossed_edges=len(counts), area_mm2=area))
    return rows

def run(j):
    records={}
    for key in PAIR:
        meta=read(j.proof/'meshes.json')['items'][key]
        stl=j.geo/meta['file']
        check(sha(stl)==meta['sha256'],'bed mesh')
        disk=trimesh.load_mesh(stl)
        settings=meta['prior_settings']
        initial=float(settings['initial_layer_print_height'])
        height=float(settings['layer_height'])
        top=disk.bounds[1,2]
        h=np.r_[initial/2,np.arange(initial+height/2,top,height)]
        rows=sections(disk,h)
        first=disk.triangles[:,:,2].max(axis=1)<1e-6
        groups=np.array([r['islands'] for r in rows])
        records[key]=dict(filename=meta['file'], shortest_edge_mm=float(disk.edges_unique_length.min()),
                          nominal_step_mm=height, first_station_area_mm2=rows[0]['area_mm2'],
                          bed_flat_area_mm2=float(disk.area_faces[first].sum()),
                          stations=len(h), closed=True, maximum_islands=groups.max(),
                          section_samples=rows)
        if key==CAP:
            original=stable_cap(tess(j.native(key),FINE[key]))
            original.apply_transform(np.asarray(meta['local_to_bed']))
            old=sections(original,h)
            diff=np.array([r['area_mm2'] for r in old])-np.array([r['area_mm2'] for r in rows])
            islands=np.array([r['islands'] for r in old])
            changes=[dict(z_mm=z,before=b,after=a) for z,b,a in zip(h,islands,groups) if a!=b]
            records[key].update(baseline_maximum_islands=islands.max(),
                                topology_differences=changes,
                                max_section_area_removed_mm2=float(diff.max()),
                                first_station_area_change_mm2=float(-diff[0]))
            check(not np.any(groups>islands), ('new detached cross sections',changes))
        print(key,len(rows),'closed sections, max islands',groups.max(),
              'first area',rows[0]['area_mm2'], 'base', records[key]['bed_flat_area_mm2'])
    j.save('sections',dict(items=records, toolpaths_generated=False, print_authorization=False))
