"""Audited working-hand scene. The original 416-part guard owns loading and geometry."""
import resource
import time
from slim import profile as P
from slim.architecture import motion_guard as G
from tools.working_hand import motion as W
from .active import STAMP, SKELETON, WIRES, reference
from .common import HERE, GUARD, digest, fingerprint, read, require, write
from .evidence import clear
from .export_check import check_export, check_pin


class Working(W.Hand):
    """Only limit the lifetime of native BVH cache entries, never the swept pairs or search."""
    def _shape_loom(self, body, angle):
        if len(self._tubes)>40:
            self._tubes.clear()
        super()._shape_loom(body,angle)

    def __init__(self, study, scene, proof, manifest_sha):
        sources=reference(study,proof)
        m,table,report=check_export("working",scene,manifest_sha,WIRES["slim/wiring/shapes.npz"],proof)
        _,pin=check_pin(m,report)
        require(pin==W.pinned() and sources==pin["sources_sha256"],"pin disagreement or stale CAD source")
        require(G.NEED==dict(rigid=.4,hinge=.2,loom=.1,loom_hinge=.02,pads=0.) and
                G.PLATE_CURL_GAP==2.2 and G.RATE_MARGIN==1.25 and G.SCREEN_STEP==1. and G.MESH==.025 and
                G.FEED_MESH==.06 and G.LOOM_MESH==.015 and G.MAX_SAMPLES==4000 and
                digest(G.__file__)==GUARD and callable(G._moving_curve),"guard changed")
        super().__init__(scene)
        require(self._pin==pin and self.manifest==m and digest(scene/"manifest.json")==manifest_sha,
                "inputs changed while loading")
        counts=dict(parts=len(self.parts),bodies=len(self.bodies),looms=sum(bool(b.loom) for b in self.bodies),
            flexible=sum(bool(b.flex) for b in self.bodies),multi=len(self.pairs),hinges=len(self.single),
            hinge_pairs=sum(map(len,self.single.values())),factory_exemptions=len(self.exempt))
        require(counts==dict(parts=416,bodies=112,looms=25,flexible=15,multi=5010,hinges=20,
                            hinge_pairs=820,factory_exemptions=50),"unexpected working-hand topology "+str(counts))
        self.identity=dict(variant="working",method=self.method_sha256,scene=self.scene_sha256,
            mesh_manifest_sha256=manifest_sha,skeleton_sha256=SKELETON,wire_stamp=STAMP,wire_files=WIRES,
            guard_sha256=GUARD,motion_sha256=digest(W.__file__),counts=counts,targets_mm=G.NEED,
            plate_curl_mm=G.PLATE_CURL_GAP,sources_sha256=sources,mesh_allowance_mm=self._allow,
            inventory_file_sha256=report["inventory_file_sha256"],inventory_sha256=G._sha(pin),
            parents=pin["parents"],parent_receipt_sha256=report["parent_receipt_sha256"],
            evidence=G.EVIDENCE,limits=list(W.LIMITS),
            sweep_software={n:digest(HERE/n) for n in ("sweep.py","guard.py","production.py","operate.py")},
            moving_curve="G1 tangent arcs through dual midpoints, straight clamps, 0.002 mm maximum chord sag.",
            pair_sets=dict(multi=fingerprint([[a.names,b.names] for a,b in self.pairs]),
              excluded=fingerprint([[a.names,b.names,reason] for a,b,reason in self.exempt]),
              single={j:fingerprint([[a.names,b.names] for a,b in pairs]) for j,pairs in self.single.items()}))
        print("verified",self.scene_sha256,self.method_sha256,counts,flush=True)

    def bind_hinges(self, path, expected=None):
        doc=dict(identity=self.identity,hinges={})
        if expected is not None:
            require(digest(path)==expected,"changed hinge checkpoint")
            prev=read(path)
            require(prev["identity"]==self.identity and set(prev["hinges"])<=set(P.JOINTS),"foreign hinge data")
            doc=prev
        else:
            require(not path.exists(),"existing hinge checkpoint requires explicit SHA")
        for n in P.JOINTS:
            if n not in doc["hinges"]:
                t=time.monotonic()
                row=self.sweep_hinge(n)
                doc["hinges"][n]=row
                write(path,doc)
                print("hinge",n,row["state"],row["samples"],round(time.monotonic()-t,2),"s",flush=True)
            clear(doc["hinges"][n])
        self._hinges=doc["hinges"]
        print("hinges",digest(path),"max_rss_kib",resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,flush=True)
        return digest(path)

    def hinges(self):
        require(self._hinges is not None,"no independent native sweeps")
        return self._hinges
