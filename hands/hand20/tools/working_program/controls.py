"""Run against the installed inputs and mutated copies, never edit live model or evidence files."""
from pathlib import Path
import shutil
import tempfile
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G,motion_sources
from slim.reach import paths
from slim.wiring import shapes
from .common import GUARD, read,write,verify,require,digest
from .active import ACTIVE,STAMP,WIRES,register,reference
from .native import TABLE,table_at,registered_positions,preflight
from .sweep import ramp

def refused(records,label,call):
    try:
        call()
    except (ValueError,TypeError,RuntimeError,KeyError,FileNotFoundError,SystemExit) as exc:
        records[label]=dict(rejected=True,kind=type(exc).__name__,reason=str(exc)[:180])
        return
    raise ValueError("accepted negative control "+label)


def input_tests(study,proof):
    source=motion_sources.PROJECT
    expected=reference(study,proof)
    q=registered_positions(proof)
    table=table_at(paths.DEFAULT_TABLE,q)
    records={}
    with tempfile.TemporaryDirectory() as tmp:
        root=Path(tmp)
        for name in [*ACTIVE,*WIRES,"slim/architecture/motion_guard.py"]:
            target=root/name
            target.parent.mkdir(exist_ok=True,parents=True)
            shutil.copyfile(source/name,target)
        pinned=ACTIVE|WIRES|{"slim/architecture/motion_guard.py":GUARD}
        verify(root,pinned)
        for name in pinned:
            path=root/name
            with path.open("ab") as f:
                f.write(b" ")
            refused(records,"mutated "+name,lambda:verify(root,pinned))
            shutil.copyfile(source/name,path)
        verify(root,pinned)
        altered=root/"table.json"
        for label,edit in (
                ("sub_microdegree_change",lambda t:t["paths"][0]["waypoints"][-2]["q_deg"].__setitem__(0,
                    t["paths"][0]["waypoints"][-2]["q_deg"][0]+1e-9)),
                ("drop_approach",lambda t:t["paths"][0]["waypoints"].pop(-2)),
                ("stale_reach_key",lambda t:t.update(geometry_key="0"*64)),
                ("route_removed",lambda t:t["paths"].pop()),
                ("false_contact",lambda t:t["paths"][0]["waypoints"][1].update(name="contact_index")),
                ("restored_full_middle_fan",lambda t:t["paths"][3]["waypoints"][-2]["q_deg"].__setitem__(8,-.2)),
                ("interpolation_changed",lambda t:t["paths"][0]["waypoints"][1].update(s=.01))):
            doc=read(paths.DEFAULT_TABLE)
            edit(doc)
            write(altered,doc)
            refused(records,label,lambda:table_at(altered,q))
        for case,value in (("NaN",'{"x":NaN}'),("overflow",'{"x":1e400}'),("duplicate_key",'{"x":1,"x":2}')):
            altered.write_text(value)
            refused(records,case,lambda:read(altered))
        from .active import REGISTER
        for n in REGISTER:
            shutil.copyfile(proof/n,root/n)
        register(root)
        reg=read(root/"round_ok.json")
        reg["joint_degrees"]=q["pinch_index"]
        write(root/"round_ok.json",reg)
        refused(records,"contact_substituted_for_display",lambda:register(root))
    # Independently recover the sign geometry in the native formula at all breakpoints.
    cases=dwells=0
    max_error=0.
    for row in table["paths"]:
        for left,right in zip(row["waypoints"],row["waypoints"][1:]):
            a,b=(np.array(x["q_deg"]) for x in (left,right))
            for x,y in ((a,b),(b,a)):
                for sign in (-1,1):
                    lag=sign/11
                    actual=ramp(x,y,sign)
                    require(np.array_equal(actual,ramp(y,x,-sign)[::-1]),"different reverse curve")
                    require(all(np.array_equal(v[x==y],x[x==y]) for v in actual),"stationary axis moved")
                    single=np.array_equal(x[:16],y[:16]) or np.array_equal(x[16:],y[16:])
                    stationary=sum(np.array_equal(u,v) for u,v in zip(actual,actual[1:]))
                    require(stationary==int(single),"wrong dwell count")
                    dwells+=stationary
                    for t,v in zip((0.,1/11,10/11,1.),actual,strict=True):
                        u=np.clip(np.array([t-max(lag,0.)]*16+[t+min(lag,0.)]*4)/(1-abs(lag)),0.,1.)
                        max_error=max(max_error,float(np.max(abs(v-(x+u*(y-x))))))
                    cases+=1
    require(max_error<1e-12,"timing formulas disagree")
    return dict(table_sha256=TABLE,stamp=STAMP,guard=GUARD,negative_tests=records,exact_dwell_instances=dwells,
                signed_leg_instances=cases,max_lag_formula_error_deg=max_error,source_count=len(expected))


def wires(q):
    d={n.name:n for n in P.joints()}
    out={}
    for pose,v in q.items():
        moving,static=[],[]
        for name,sets in shapes.world(v).items():
            link=name.removeprefix("loom_")
            live=link in d and d[link].parent!="palm"
            curves=[]
            for strand in sets:
                curve=G._moving_curve(strand) if live else G._smooth(strand)
                require(np.isfinite(curve).all() and np.max(abs(curve[[0,-1]]-strand[[0,-1]]))<1e-9,
                        "moving or static clamps "+name)
                curves.append(len(curve))
            (moving if live else static).append(sum(curves))
        require((len(moving),len(static))==(15,10),"wire partition")
        out[pose]=dict(g1_nodes=sum(moving),fixed_nodes=sum(static))
    return out


if __name__=="__main__":
    import argparse
    from .assemble import profile_data
    from .production import plan
    from .runtime import reader_test
    a=argparse.ArgumentParser(description=__doc__)
    for k in ("study","proof"):
        a.add_argument("--"+k,type=Path,required=True)
    vals=a.parse_args()
    r=input_tests(vals.study,vals.proof)
    print("rejections",len(r["negative_tests"]),"lag",r["signed_leg_instances"],r["max_lag_formula_error_deg"],flush=True)
    r["g1_routes"]=wires(registered_positions(vals.proof))
    write(vals.proof/"input_tests.json",r)
    print("G1 wire readback",len(r["g1_routes"]),flush=True)
    run=reader_test(vals.study,vals.proof)
    write(vals.proof/"runtime.json",run)
    q,table=preflight(vals.study,vals.proof,paths.DEFAULT_TABLE,broad=True)
    require(read(vals.proof/"consumer_check.json")["screen_holds"]=={},"broad screen holds")
    write(vals.proof/"profile.overlay.json",profile_data(q,vals.proof))
    print("native staged edge count",len(plan(table)))
