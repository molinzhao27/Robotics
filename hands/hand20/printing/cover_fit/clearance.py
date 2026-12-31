"""Focused R120 Plate screen. Reuse the distance methods, never the stored motion decisions."""
import argparse
from itertools import combinations
from pathlib import Path
import resource

import fcl
import numpy as np
from slim.architecture import motion_guard as G
from slim.wiring import routes, shapes

from evidence import P, CHECK, THUMB, read, require, sha, write
from placement import angles, components


def sampled_vertices(path, p):
    # Identical 400-point stride to Guard._loom_fits, without loading millions of triangles.
    count = p['triangles']
    require(sha(path)==p['stl_sha256'] and path.stat().st_size==84+50*count,p['name'])
    data = np.memmap(path,dtype=[('v','<f4',(4,3)),('attr','<u2')],offset=84,mode='r')
    idx = np.arange(0,count*3,max(1,count*3//400))
    return np.asarray(data['v'][idx//3,1+idx%3],float)


class CoverStudy(G.Guard):
    """Every added cover and replacement screw against the corresponding 443-part scene."""
    def __init__(self, items, changed):
        self.lands = CHECK
        self.fcl, self._tubes, self._rates = fcl, {}, {}
        self._shapes, self._od = shapes, routes.OD
        self.J = {j.name:j for j in P.joints()}
        self.chain = {'palm':()}
        for n,j in self.J.items():
            self.chain[n] = self.chain[j.parent]+(n,)
        self.items, self.by_name, self.parts = items, {}, {}
        frames = P.frames()
        for n,(path,p) in items.items():
            F = frames[p['link']]
            if p['meta'].get('role')=='loom':
                body = self._loom(n)
                v = sampled_vertices(path,p)
                self.parts[n] = p['link'],v@F[:3,:3].T+F[:3,3]
                self._loom_fits(n,self._loom_lines(body,0.))
            else:
                mesh = G._stl(path,p['stl_sha256'])
                v = mesh@F[:3,:3].T+F[:3,3]
                key = (p['link'],*G._cluster(n,p['meta'],p['group']))
                skin = G.MESH
                body = G._Body(key,[n],v,np.zeros(len(v),np.int8),skin=skin)
                self._rigid(body)
                self.parts[n] = p['link'],v
            self.by_name[n] = body
        self.bodies = list(self.by_name.values())
        require(len(self.bodies)==443 and sum(b.loom for b in self.bodies)==25,'scene count')
        self.pairs, self.single, self.fixed = [], {}, []
        for a,b in combinations(self.bodies,2):
            if a.names[0] not in changed and b.names[0] not in changed:
                continue
            common = set(self.chain[a.link]) & set(self.chain[b.link])
            free = (self._depends(a)|self._depends(b))-common
            require(not self._exempt(a,b),'unexpected cover exemption')
            if not free:
                self.fixed.append((a,b))
            elif len(free)==1:
                self.single.setdefault(free.pop(),[]).append((a,b))
            else:
                self.pairs.append((a,b))
        self.each = [(a,b) for pairs in self.single.values() for a,b in pairs] + self.pairs
        k = len(changed)
        require(len(self.fixed)+len(self.each)==k*(443-k)+k*(k-1)//2,'pair inventory')

    def _shape_loom(self, body, angle):
        if len(self._tubes)>32:
            self._tubes.clear()
        super()._shape_loom(body,angle)

    def shared_link(self):
        """Intentional lands are measured as built and kept out of moving-pair targets."""
        D = P.delta()
        self._place(D,P.pose(),self.bodies)
        closest, touching, lands = {}, [], {}
        low = self._boxes(D,self.fixed)
        for i in np.flatnonzero(low<=3):
            a,b = self.fixed[i]
            dist, names = self._gap(a,b)
            if dist>3:
                continue
            for first,second in (names,names[::-1]):
                if first in self.lands:
                    if first not in closest or dist<closest[first]['mm']:
                        closest[first] = dict(part=second,mm=dist)
                    if dist<.3:
                        lands.setdefault(first,{})[second] = dist
            if dist<=0:
                touching.append(names)
        return dict(nearest=closest,within_0p3_mm=lands,touching=touching)

    def snapshot(self, q, meet):
        D = P.delta(q)
        self._place(D,q,self.bodies)
        lower = self._boxes(D,self.each)
        nearest, bad = {}, []
        for i in np.flatnonzero(lower<3.):
            a,b = self.each[i]
            dist, pair = self._gap(a,b)
            if dist>3:
                continue
            kind = self._kind(a,b,set()) if i>=len(self.each)-len(self.pairs) else (
                    'loom_hinge' if a.loom or b.loom else 'hinge')
            margin = dist-a.skin-b.skin-G.NEED[kind]
            row = dict(pair=pair,gap_mm=round(dist,6),reserve_mm=round(margin,6),kind=kind)
            if dist<=0 or margin<0:
                bad.append(row)
            tags = [kind]
            tags += [x for x in pair if x in self.lands]
            if any('thumb' in name for name in pair):
                tags.append('thumb')
                if a.loom or b.loom:
                    tags.append('thumb_and_wire')
                if 'palm' in (a.link,b.link):
                    tags.append('thumb_and_palm')
            if THUMB.intersection(pair):
                tags.append('thumb_cover')
                if not all('thumb' in name for name in pair):
                    tags.append('thumb_cover_outside_thumb')
            for tag in tags:
                if tag not in nearest or row['reserve_mm']<nearest[tag]['reserve_mm']:
                    nearest[tag] = row
        result = dict(broad=list(P.motion_warnings(q))+list(G.plate_warnings(q)),
                      near=nearest,shortfalls=sorted(bad,key=lambda x:x['reserve_mm']))
        if meet:
            pair = ('thumb_ip_pad',f'plate_{meet}_dip_cup')
            result['bare_pad_to_cup_mm'] = self._gap(*(self.by_name[s] for s in pair))[0]
        return result

    def inspection(self, waypoints):
        out = []
        kinds = [self._kind(a,b,set()) for a,b in self.pairs]
        for x,y in zip(waypoints,waypoints[1:]):
            u,v = [np.array([q[k] for k in P.JOINTS]) for q in (x,y)]
            screen = G._screen_leg(u,v)
            row = self._leg(u,v,self.pairs,[G.NEED[k] for k in kinds],kinds)
            out.append(dict(broad=screen,**row))
        return out


    def project_meshes(self, project, cache):
        """Change just the eight differently triangulated meshes and retain only their pairs."""
        require(sha(cache/'archive.npz')==project['archive_sha256'],'project cache')
        self.lands = set(project['alternate_meshes'])
        with np.load(cache/'archive.npz',allow_pickle=False) as store:
            require(set(store.files)==self.lands and len(store.files)==8,'kit delta')
            for n in store.files:
                row = project['parts'][n]
                b = self.by_name[n]
                F = P.frames()[b.link]
                require(row['local_sha256']==self.items[n][1]['stl_sha256'] and
                        store[n].shape==(row['project_faces'],3,3) and row['link']==b.link,n)
                b.tris = store[n]@F[:3,:3].T+F[:3,3]
                b.owner = np.zeros(len(b.tris),np.int8)
                self._rigid(b)
                self.parts[n] = b.link,b.tris

        def selected(pairs):
            return [(a,b) for a,b in pairs if self.lands.intersection((a.names[0],b.names[0]))]
        self.fixed = selected(self.fixed)
        self.single = {j:subset for j,x in self.single.items() if (subset:=selected(x))}
        self.pairs = selected(self.pairs)
        self.each = selected(self.each)
        self._rates.clear()
        require(len(self.fixed)+len(self.each)==8*(443-8)+8*7//2,'kit pair count')


def screen(hand, poses, paths, cache, kit):
    report = dict(fixed_pairs=len(hand.fixed),hinge_pairs=sum(map(len,hand.single.values())),
                  other_moving_pairs=len(hand.pairs),anchors=hand.shared_link(),
                  nested_moving_part_at_neutral=hand._swallowed(poses['neutral']),
                  poses={},hinges={},approaches={})
    print('Fixed contacts',report['anchors']['touching'],flush=True)
    for name,q in poses.items():
        meet = 'index' if name=='round_ok' else name[6:] if name.startswith('pinch_') else None
        row = hand.snapshot(q,None if kit else meet)
        report['poses'][name] = row
        if row['broad'] or row['shortfalls']:
            print(name,row['broad'],row['shortfalls'][:3],flush=True)
    write(cache,report)
    for name in sorted(hand.single):
        rec = hand.sweep_hinge(name)
        report['hinges'][name] = rec
        print(name,rec['state'],rec['samples'],flush=True)
        write(cache,report)
    for name,waypoints in paths.items():
        rows = hand.inspection(waypoints)
        report['approaches'][name] = rows
        print(name,[(r['state'],r['samples'],r.get('contact')) for r in rows],flush=True)
        write(cache,report)
    return report


def run(bare, plate, waypoints, contacts, register, proof, cache):
    cache.mkdir(parents=True,exist_ok=True)
    poses, paths = angles(waypoints,contacts,register)
    parts, changed, info = components(bare,plate)
    require(sha(Path(G.__file__))=='0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9'
            and G.NEED==dict(rigid=.40,hinge=.20,loom=.10,loom_hinge=.02,pads=0.)
            and G.PLATE_CURL_GAP==2.2,'guard criteria')
    hand = CoverStudy(parts,changed)
    print('Loaded',len(hand.bodies),'parts, peak KiB',resource.getrusage(0).ru_maxrss,flush=True)
    info.update(units='mm',physical_test=False,production_release=False,
                named_alias='pinch = pinch_index',motion_pins_used=False,
                limits='Provisional default mesh allowances. Full audit with measured allowances still required.',
                need_mm=G.NEED,default_mesh_mm=G.MESH,loom_mm=G.LOOM_MESH,feed_mm=G.FEED_MESH,
                changed=sorted(changed),guard_sha256=sha(Path(G.__file__)))
    write(proof/'placement.json',info)
    for kit,name in ((False,'production'),(True,'projects_fit')):
        if kit:
            hand.project_meshes(read(proof/'projects.json'),cache)
        report = screen(hand,poses,paths,cache/(name+'.json'),kit)
        write(proof/(name+'.json'),report)
        print(name,'peak KiB',resource.getrusage(0).ru_maxrss,flush=True)


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    for k in ('bare','plate','waypoints','contacts','register','proof','cache'):
        ap.add_argument('--'+k,type=Path,required=True)
    run(**vars(ap.parse_args()))
