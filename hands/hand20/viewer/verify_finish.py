"""Compare the actual neutral cover members and studio finishes to the production mechanism."""
from __future__ import annotations
from collections import Counter
from hashlib import sha256
from pathlib import Path
import argparse
import importlib.util
import json
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parent)]
spec=importlib.util.spec_from_file_location("hand20_materials_build", HERE/"build.py")
V=importlib.util.module_from_spec(spec)
spec.loader.exec_module(V)
from tools.white_finish.role_map import STRUCTURAL_WARM_WHITE, EXISTING_FINGERTIP_WHITE

NODE = """
const fs=require('node:fs'),vm=require('node:vm')
const read=name=>fs.readFileSync(name,'utf8')
const ctx={console,matchMedia:()=>({matches:false}),SPEC:{profile:'slim'}}
ctx.self=ctx.window=ctx.globalThis=ctx
vm.createContext(ctx)
vm.runInContext(read('vendor/three.min.js'),ctx)
vm.runInContext(read('src/stage.js'),ctx)
const out=vm.runInContext(`(()=>{
 const metrics=m=>[m.color.r,m.color.g,m.color.b,m.roughness,m.metalness,m.envMapIntensity]
 return Object.fromEntries(['metal','plastic'].map(name=>{
   const m=studioMaterial('present',null),target=studioMaterial(name,null)
   applyPresentMaterial(m,'white',name)
   const white=metrics(m)
   applyPresentMaterial(m,'engineering',name)
   const engineering=metrics(m)
   applyPresentMaterial(m,'white',name)
   return [name,{white,engineering,restored:metrics(m),original:metrics(target)}]
 }))
})()`,ctx)
process.stdout.write(JSON.stringify(out))
"""


def expect(condition, message):
    if not condition:
        raise V.Rejected(message)


def read(folder, name):
    raw=(folder/"manifest.json").read_bytes()
    m=json.loads(raw)
    expect(m["variant"] == name and m["pose"] == "neutral" and not m["diagnostic"] and not m["errors"]
           and m["skeleton_sha256"]=="f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e",
           "foreign neutral export "+name)
    for p in m["parts"]:
        path=Path(p["stl"])
        expect(len(path.parts)==2 and path.parts[0] in ("reference","stl") and path.name==p["name"]+".stl",
               "unexpected part path")
        p["file"]=folder/path
        expect(sha256(p["file"].read_bytes()).hexdigest()==p["stl_sha256"],"altered "+p["name"])
    return m,sha256(raw).hexdigest()


def check(mechanism,working,**covers):
    base,digest=read(mechanism,"mechanism")
    expect(digest=="39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816","stale mechanism")
    found={"mechanism":base}
    result={"schema":"hand20.viewer.finishes.v1","mechanism_sha256":digest,"covers":{}}
    baseparts={p["name"]:p["stl_sha256"] for p in base["parts"]}
    expect(len(baseparts)==len(base["parts"])==412,"unexpected part count")
    for name,folder in covers.items():
        if folder is None:
            continue
        m,sha=read(folder,name)
        found[name]=m
        common={p["name"]:p["stl_sha256"] for p in m["parts"] if p["group"] not in V.COVER_GROUPS}
        swaps=sorted(n for n in common if baseparts.get(n)!=common[n])
        expect(common.keys()==baseparts.keys() and swaps==(sorted(V.SWAP_SCREWS) if name=="mechanical" else []),
               "different shared parts in "+name)
        result["covers"][name]=dict(manifest_sha256=sha,unchanged=len(common)-len(swaps),replaced=swaps)
    layers=V.split(found,V.Report(False))
    if working is not None:
        m,sha=read(working,"working")
        expect(sha=="270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d","stale working export")
        expect(baseparts=={p["name"]:p["stl_sha256"] for p in m["parts"] if p["name"] in baseparts},
               "working mechanism differs")
        layers["working"]=m["parts"]
        result["working_sha256"]=sha
    for key in ("mechanism","working"):
        if key not in layers:
            continue
        rows=layers[key]
        white={p["name"] for p in rows if V.finish(p,"slim")=="present"}
        expect(white==STRUCTURAL_WARM_WHITE and len(white)==40,"incorrect presentation roles")
        engineering=Counter(V.finish(p,"slim",mode="engineering") for p in rows if p["name"] in white)
        expect(engineering=={"metal":25,"plastic":15},"lost engineering materials")
        others=[p for p in rows if p["name"] not in white]
        expect(all(V.finish(p,"slim",mode="engineering")==V.finish(p,"slim") for p in others),"hardware override")
        tips=[p for p in rows if p["name"] in EXISTING_FINGERTIP_WHITE]
        expect(len(tips)==(5 if key=="working" else 1) and all(p["color"]=="#E6E5E0" for p in tips),"changed tips")
        result[key]=dict(parts=len(rows),structure=len(white),engineering=dict(engineering),tips=len(tips),
                         unchanged_other_parts=len(others))
    modes=json.loads(subprocess.run(["node","--single-threaded","--v8-pool-size=1","-e",NODE],
              cwd=HERE,stdout=subprocess.PIPE,check=True,timeout=30).stdout)
    for row in modes.values():
        expect(row["white"]==row["restored"]==[1,1,1,.8,0,1] and row["engineering"]==row["original"],
               "material switch does not restore native studio values")
    result["material_channels"]=["linear_r_gain","linear_g_gain","linear_b_gain","roughness","metalness","environment_gain"]
    result["materials"]=modes
    return result


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mechanism",type=Path)
    for name in ("working",*V.COVERS):
        ap.add_argument("--"+name,type=Path)
    print(json.dumps(check(**vars(ap.parse_args())),indent=2))
