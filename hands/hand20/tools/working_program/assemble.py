"""Compose exact registered paths from independently verified native legs."""
from slim import profile as P
from slim.reach import paths as published_paths
from .active import ACTIVE, SKELETON, STAMP, WIRES, register
from .common import STEP,TITLE,digest,read,require
from . import display
from .evidence import check_edge,model
from .graph import expected_pad,targets,publish,assemble as connect
from .native import TABLE,node,registered_positions,table_at
from .production import BATCHES,CONTROLS,checkpoint

GROUPS = BATCHES | {"display":display.BATCH}
NEGATIVES = CONTROLS | {"display":[display.TERMINAL]}

SCOPE = ("Nominal digital movement of the 416-part R120 L8 hand. Rigid mesh intervals use joint-rate "
         "bounds and sampled CAD allowances. Wire rates and broad posture checks are sampled. "
         "No tolerance, load, glove, controller or physical qualification.")
HOLDS = (
    "Round OK is for display. Its thumb witness pitch exceeds the 80 degree contact limit.",
    "The four contact poses have positive undeformed gaps and thumb edge witnesses. Grip, force and load are unqualified.",
    "Use the registered wire bank and 416-part guard. Other exports require separate validation.",
    "These are fixed relative timing stresses on each leg. No continuous tracking-error or speed envelope is claimed.",
)


def digits(q):
    return {d:[q[j] for j in P.JOINTS if j.startswith(d+"_")] for d in P.DIGITS}


def profile_data(q,proof):
    register(proof)
    rows={k:digits(q["pinch_index" if k=="pinch" else k]) for k in P.CONFIG["poses"]}
    require(rows==P.CONFIG["poses"] and len(rows)==11,"profile drift")
    return dict(schema="hand20.r120l8.poses.v1",model=TITLE,source_sha256=ACTIVE,skeleton_sha256=SKELETON,
        purpose="Exact readback of the 11 explicit named poses. Neutral is implicit. Round OK remains viewer-only.",
        poses=rows,viewer_poses={"round_ok":read(proof/"round_ok.json")},
        aliases={"flat":"neutral","splay":"spread","pinch":"pinch_index"},
        wire_stamp=STAMP,physical_release=False,motor_approval=False)


def audit_batch(proof,group,q,meta,hinge):
    doc=read(checkpoint(proof,group))
    require(doc["scene"]==meta["scene"] and doc["method"]==meta["method"] and
            doc["hinge_sha256"]==hinge and doc["batch"]==group and
            set(doc["checks"])==set(GROUPS[group]) and set(doc["controls"])==set(NEGATIVES.get(group,())),
            "stale, altered or partial batch "+group)
    if group=="display":
        require(doc["original_sha256"]==display.ORIGINAL and doc["display_sha256"]==digest(display.__file__),
                "unregistered replacement staging")
    accepted,failed,controls={},{},{}
    for key,row in doc["checks"].items():
        a,b=key.split(">")
        pad=expected_pad(b)
        require(row["q0"]==q[a] and row["q1"]==q[b] and row["pad"]==pad,"altered angles "+key)
        if row["passed"] is True:
            check_edge(row,q[a],q[b],pad,meta)
            accepted[key]=dict(identifier=row["identifier"],pad=pad,group=group)
        else:
            failures=[dict(stress_percent=int(sign)*10,stage=i,measurement=stage)
                      for sign,case in row["signed"].items()
                      for i,stage in enumerate(case["stages"],1) if stage["state"]!="clear"]
            failed[key]=dict(synchronized=row["synchronized"]["verdict"],timing_holds=failures,
                reasons=row["synchronized"]["reasons"],evidence=checkpoint(proof,group).name)
    for key,c in doc["controls"].items():
        a,b=key.split(">")
        g=c["guard"]
        require(c["q0"]==q[a] and c["q1"]==q[b] and g["scene_sha256"]==meta["scene"]
                and g["skeleton_sha256"]==SKELETON and g["parts_checked"]==416 and
                g["meets"]==[None,None] and g["motor_approval"] is False,"foreign control")
        controls[key]=dict(verdict=g["verdict"],cause=g["cause"],reasons=g["reasons"])
    if group in ("closure","fan"):
        direct={"neutral":{"thumb_ip_pad","plate_middle_dip_cup"},
                "open":{"middle_dip_tip","thumb_ip_tip"},
                "personal":{"middle_dip_tip","thumb_ip_pad"},
                "rest":{"drive_thumb_ip_stator","middle_dip_tip"}}
        for key,c in doc["controls"].items():
            neg=c["guard"]
            hit=neg["legs"][0]["contact"]
            start=key.split(">")[0].removesuffix("+fan")
            require(neg["verdict"]=="blocked" and neg["cause"]=="contact" and
                    set(hit["pair"])==direct[start] and hit["t"]==.75 and hit["gap_mm"]==0.,
                    "lost direct fist negative control "+key)
            controls[key]["hit"]=hit
    if group in ("viewer","display","contacts"):
        require(all(c["verdict"]=="blocked" for c in controls.values()),"lost pad control")
    return accepted,failed,controls


def native_paths(table,q,edges):
    """Use the native table verbatim, including the home pose and every approach knot."""
    routes={}
    for row in table["paths"]:
        k=row["id"].replace("contact_","pinch_")
        names=[node(t["name"]) for t in row["waypoints"]]
        record=connect(q,edges,names,row["fan"])
        require(record["waypoints_deg"]==[dict(zip(P.JOINTS,t["q_deg"],strict=True)) for t in row["waypoints"]],
                "native vectors changed "+k)
        require(all(abs(nt-t["s"])<5.00001e-6 for nt,t in zip(record["progress"],row["waypoints"],strict=True)),
                "native path progress "+k)
        record["progress"]=[t["s"] for t in row["waypoints"]]
        record["waypoint_names"]=[t["name"] for t in row["waypoints"]]
        routes[k]=dict(**record,standard=True)
    require(len(routes)==44,"incomplete native route set")
    return routes


def sampled_gaps(proof,edges):
    """Keep the raw sampled witnesses distinct from certified separation after allowances."""
    closest={}
    counts={"hinges":0,"synchronized":0,"extra_target":0,"timing":0}
    def include(span,kind,where):
        counts[kind]+=span["samples"]
        for target,value in span.get("tight",{}).items():
            require(value["gap_mm"]>0. and 0.<=value["t"]<=1.,"invalid clear witness")
            if target not in closest or closest[target]["gap_mm"]>value["gap_mm"]:
                closest[target]=dict(value,source=where)
    for name,span in read(proof/"active.hinges.json")["hinges"].items():
        include(span,"hinges",name)
    for group in GROUPS:
        for name,row in read(checkpoint(proof,group))["checks"].items():
            if name not in edges:
                continue
            include(row["synchronized"]["legs"][0],"synchronized",name)
            if "hard_target" in row:
                include(row["hard_target"],"extra_target",name+" target")
            for sign,c in row["signed"].items():
                for i,span in enumerate(c["stages"],1):
                    include(span,"timing",f"{name} {int(sign)*10:+} percent segment {i}")
    return dict(samples=counts,smallest_sampled_gap=closest,
        interpretation="Raw mesh distances at inspected samples before subtracting mesh allowances. "
                       "A witness identifies the local fraction t of the named leg, stress segment or hinge. "
                       "Wire clearance between samples is estimated.")


def package(proof,hinge):
    meta=model(proof,hinge)
    q=display.positions(registered_positions(proof))
    display.original(proof,q)
    table=table_at(published_paths.DEFAULT_TABLE,q)
    edges,failed,controls,external={},{},{},{}
    for group in GROUPS:
        valid,negative,raw=audit_batch(proof,group,q,meta,hinge)
        if group=="block":
            external["transfer_11"]=dict(proven=sorted(valid),held=negative,
                use="Hand self-clearance only. The object, contact dynamics, release and payload are excluded.")
            continue
        require(not set(valid)&set(edges),"repeated edge")
        edges.update(valid)
        failed.update(negative)
        controls.update(raw)
    routes=native_paths(table,q,edges)
    extra,missing=publish(q,edges)
    routes.update({k:p for k,p in extra.items() if not p["standard"]})
    require(not missing and len(routes)==56,"unresolved registered paths "+str(missing))
    require(set(failed)=={"near_ok>round_ok"} and "near_ok>round_ok" not in edges,
            "unexpected held leg or missing negative timing control")
    for name in ("neutral","open","personal","rest"):
        require(routes[name+">round_ok"]["nodes"]==[name,display.ENTRY,"round_ok"],
                "display path must settle the thumb before the closing leg")
    used={e["edge"] for r in routes.values() for e in r["legs"]}
    require(used<=set(edges) and not used.intersection(failed),"unmeasured leg")
    summary=dict(total_routes=len(routes),standard_routes=44,display_routes=len(routes)-44,
        timing_cases=len(routes)*2*3,hinges=20,accepted_legs=len(edges),refused_legs=len(failed),
        directions=2,nominal_parts=416,loom_meshes=25,strict_load_release=False,
        used_legs=len(used),refused_routes=len(missing))
    # Prior successful stand-offs and a fan bridge are kept in the evidence.
    # Only legs needed by an actual registered route go into the player.
    selected={k:v for k,v in edges.items() if k in used}
    data=dict(schema="hand20.r120l8.motion.v1",model=TITLE,scope=SCOPE,model_sha256=ACTIVE,
        input_step_sha256=STEP,wire_stamp=STAMP,wire_files=WIRES,method=meta["method"],scene=meta["scene"],
        waypoints_sha256=TABLE,manifest_sha256=meta["mesh_manifest_sha256"],parents=meta["parents"],
        inventory_sha256=meta["inventory_sha256"],joint_order=list(P.JOINTS),positions=q,targets=targets(q),
        edges=selected,routes=routes,refused_legs=failed,refused_routes=missing,controls=controls,
        unused_clear_legs=sorted(set(edges)-used),additional_checks=external,holds=list(HOLDS),
        summary=summary,measurements=sampled_gaps(proof,selected),
        motor_approval=False,physical_release=False,
        timing="Use synchronized joint-space interpolation or the specified signed 10 percent timing stress on each "
               "leg. A positive sign delays fingers. Reverse the sign for the exact time-reversed geometry.")
    return data,profile_data(q,proof)
