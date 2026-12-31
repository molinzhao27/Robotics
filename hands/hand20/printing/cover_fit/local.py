"""Rebuild only the questioned covers and the four replacement fasteners."""
import argparse
from pathlib import Path

import numpy as np
import trimesh
from handcad.core import place
from handcad.export_mesh import write_stl
from slim import mechanical_digits as digit, mechanical_palm as palm

from evidence import P, CHECK, REPLACED, published, require, sha, write


def generated():
    for part in digit._thumb_mcp_parts():
        yield part.name, part.link, part.shape
    joint = 'little_mcp'
    pad = digit._palm_panel(joint,'little_pip')
    yield 'plate_little_mcp_clamp', joint, place(pad,P.drive_frame(joint))
    for part in digit._thumb_ip_parts():
        yield part.name, part.link, part.shape
    for part in palm.build_palm()+list(palm.replacements().values()):
        yield part.name, part.link, part.shape


def run(plate, cache, proof):
    prior,_ = published(plate)
    solids = {}
    result = {}
    cache.mkdir(parents=True, exist_ok=True)
    for n, link, world in generated():
        p = prior[n]
        require(world.isValid() and len(world.Solids())==1 and link==p['link']==p['body']
                and p['body_from_stl']==np.eye(4).tolist(), n+' geometry')
        require(sha(plate/p['stl'])==p['stl_sha256'], n+' production file')
        F = P.frames()[link]
        local = place(world, np.linalg.inv(F))
        volume = world.Volume(1e-6)
        target = cache/(n+'.stl')
        stats = write_stl(target,local,volume,p['printable'],F)
        local.exportBrep(str(cache/(n+'.brep')))
        solids[n] = local
        a = trimesh.load_mesh(target,process=False)
        b = trimesh.load_mesh(plate/p['stl'],process=False)
        err = None
        if a.triangles.shape==b.triangles.shape:
            err = float(np.linalg.norm(a.triangles-b.triangles,axis=2).max())
        result[n] = dict(link=link,source_sha256=stats['stl_sha256'],production_sha256=p['stl_sha256'],
                         triangles=len(a.faces),production_triangles=len(b.faces),mm3=volume,
                         volume_delta_mm3=volume-p['volume_mm3'],max_triangle_vertex_delta_mm=err,
                         coincident_vertices=err is not None and err<1e-5,
                         world_from_local=F.tolist(),neutral_center_mm=list(world.Center().toTuple()))
        print(n,len(a.faces),len(b.faces),err,stats['stl_sha256']==p['stl_sha256'],flush=True)
        write(cache/'local.json',result)
    require(result.keys()==CHECK|REPLACED, 'cover subset')
    from slim.architecture.motion_audit import mesh_error
    from slim import palm as base
    checks = {}
    for n,x in solids.items():
        mesh = trimesh.load_mesh(plate/prior[n]['stl'],process=False)
        result[n]['sampled_sag_mm'] = float(mesh_error(x,mesh.triangles))
        write(cache/'local.json',result)

    def seat(label, a, c):
        ix = a.intersect(c)
        require(ix.isValid(),label+' boolean')
        checks[label] = dict(solids=len(ix.Solids()),overlap_mm3=sum(x.Volume(1e-6) for x in ix.Solids()))
        print(label,checks[label],flush=True)
        write(cache/'seats.json',checks)
    seat('nail and cap',solids['plate_thumb_ip_nail'],solids['plate_thumb_ip_shell'])
    for n in sorted(REPLACED):
        seat(n+' and shield',solids[n],solids['plate_shield'])
    frame = base._frame(base.fixings())
    require(frame.isValid() and abs(frame.Volume(1e-6)-prior['palm_frame']['volume_mm3'])<1e-5,'frame')
    frame.exportBrep(str(cache/'palm_frame.brep'))
    seat('palm panel and frame',solids['plate_palm'],frame)
    write(proof/'local.json',dict(plate_manifest_sha256=sha(plate/"manifest.json"),parts=result,exact=checks))


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for item in ('plate','cache','proof'):
        ap.add_argument('--'+item,type=Path,required=True)
    run(**vars(ap.parse_args()))
