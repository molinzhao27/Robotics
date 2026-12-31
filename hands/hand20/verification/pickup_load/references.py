"""Bounded cache for the native 361-solid audit followed by the 55 reference audit.

The original replay selects every pair, time, and threshold. Only retention of
its exact FCL trees is controlled here. A fresh Solids starts each audit after
an eviction. All requested reference meshes use build_reference_loom_fcl.
"""
from collections import OrderedDict
import ctypes
import gc
import os
from pathlib import Path
import numpy as np
from slim.simulation.audit import Solids
from tools.working_grip import replay as native
from scene import check, digest, rss


def trim():
    gc.collect()
    ctypes.CDLL(None).malloc_trim(0)


def resident_mb():
    return int(Path('/proc/self/statm').read_text().split()[1])*os.sysconf('SC_PAGE_SIZE')/2**20


class Geometry:
    """Keep both caches if they fit. Evict only between native audit stages."""
    def __init__(self,data):
        self.data=data
        self.rows={p['name']:p for p in data['parts'] if p['process']=='reference' and p['group']!='drive'}
        check(len(self.rows)==55,'reference coverage')
        for n,p in self.rows.items():
            check(np.array_equal(p['body_from_stl'],np.eye(4)),n+' local coordinates')
            check(digest(p['stl'])==p['stl_sha256'],n+' mesh')
        self.bodies={k:p['body'] for k,p in self.rows.items()}
        self.cache=OrderedDict()
        self.created={}
        self.requests={}
        self.prefer_wrist_eviction=os.getenv('R120_EVICT_WRIST','0')=='1'
        self.solid=None
        self.solid_builds=0
        self.tris=0
        self.peak_tris=0
        self._budget_mb=int(os.environ.get('R120_CACHE_MB','5250'))
        check(1200<=self._budget_mb<=5350,'cache ceiling')
        self.audit_complete=False

    def _evict(self):
        # The approach asks for five large wrist meshes interleaved with the
        # rest of the hand. Keep frequently reused fingers resident. This
        # changes only deletion order. Even immediate reloads must rebuild
        # the native BVH and every query still runs on its exact mesh.
        if self.prefer_wrist_eviction:
            wrist=next((n for n in self.cache if n.startswith('loom_j')
                        and self.created[n]<=2),None)
            if wrist is not None:
                self.cache.move_to_end(wrist,last=False)
        name,entry=self.cache.popitem(last=False)
        self.tris-=self.rows[name]['triangles']
        del entry

    def _make_space(self,max_mb):
        if resident_mb()>max_mb:
            trim()
        while self.cache and resident_mb()>max_mb:
            self._evict()
            trim()

    def begin(self):
        self.audit_complete=False
        if self.solid is None:
            self._make_space(self._budget_mb-1700)
            self.solid=Solids(self.data)
            self.solid_builds+=1
        check(len(self.solid.names)==361,'solid coverage')
        print('Solid audit',self.solid_builds,'resident MiB',int(resident_mb()),flush=True)
        return self

    def __getattr__(self,name):
        # The native verifier must finish the solid audit before using the
        # separate reference lookup. A changed call order fails explicitly.
        if self.solid is None or self.audit_complete:
            raise RuntimeError('unexpected solid request outside solid audit '+name)
        return getattr(self.solid,name)

    def __getitem__(self,key):
        self.requests[key]=self.requests.get(key,0)+1
        if not self.audit_complete:
            self.audit_complete=True
            trim()
        if key in self.cache:
            self.cache.move_to_end(key)
            return self.cache[key]
        p=self.rows[key]
        n=p['triangles']
        # Leave room for temporary STL parsing and BVH construction.
        goal=self._budget_mb-n*490/2**20
        if self.solid is not None and resident_mb()>goal:
            self.solid=None
            trim()
        self._make_space(goal)
        names,links,objects,radii=native.build_reference_loom_fcl(dict(self.data,parts=[p]))
        check(names==[key] and links[key]==p['body'] and radii[key][1]>0,key)
        self.cache[key]=objects[key]
        self.tris+=n
        self.peak_tris=max(self.tris,self.peak_tris)
        self.created[key]=self.created.get(key,0)+1
        if n>500000 or self.created[key]==2:
            print('Reference',key,self.created[key],'resident MiB',round(resident_mb()),
                  'cached triangles',self.tris,'peak KiB',rss(),flush=True)
        return self.cache[key]


def make_refs(data):
    trim()
    geo=Geometry(data)
    names=list(geo.rows)
    bounds=native.build_ref_loom_bounds(data,names)
    copied={k:(c,r,v.copy()) for k,(c,r,v) in bounds.items()}
    del bounds
    trim()
    return names,geo.bodies,geo,copied
