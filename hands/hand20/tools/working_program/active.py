"""Exact R120 L8 motion identities, including the independent display register."""
from pathlib import Path
import numpy as np
from slim import profile as P
from slim.architecture import motion_guard as G, motion_sources
from slim.wiring import shapes,simulate
from .common import GUARD, MAIN, STEP, STUDY, digest, inputs, read, require, verify

PROFILE = "065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5"
SKELETON = "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e"
ACTIVE = MAIN | {"slim/architecture/profile.json":PROFILE}
STAMP = "0ba8aacb2a20a409"
WIRES = {
    "slim/wiring/routes.py":"cc4f42150e9b3781f9f9a56898d430cd09ea8ae516b93cc598b04eaae03606db",
    "slim/wiring/shapes.npz":"786f0674f5a422d8605882424c5459882338129426352686a28be55ea823e2e5",
    "slim/wiring/summary.json":"5d5bf0a7983a2b768193e43ca7cdfaa7afe4363f952027fcf12952a37cc46618",
}
REGEN = "4e1dc713670ee359625c7fb94527c007204d013bfc81593e442a94fc39a83bd7"
PAD_SHA = "4ac1d59c344c15ae827fbd9783c7c8d40b81e51c5ee6c20bafc27e822c132663"
REGISTER = {
    "round_ok.json":"d459883dee7a8f7fd82655151aed9b6d3086a0cd737e59e3b924d80486f99f54",
    "reach256.targets.json":"bee1ecc2dc04297d22c90f722b1312029d2d9f9d40f98338c072ac651104abe1",
    "reach256.profile_poses.json":"51dcbf65f3a0c54e58c8b946981548a826cce75f69da06a40297832d925a6ec8",
    "reach256.confirmed.json":"1c2d1b897ee966f453f479bd77f5ecfcb8d399742fd9a0eb137f4bbbc33ad9fe",
}


def register(proof):
    verify(proof,REGISTER)
    verify(Path(P.__file__).resolve().parents[1], ACTIVE)
    selected=read(proof/"reach256.targets.json")
    ready=read(proof/"reach256.confirmed.json")
    visual=read(proof/"round_ok.json")
    contact=read(proof/"reach256.profile_poses.json")
    require(G.profile_sha()==SKELETON==visual["primary_skeleton_sha256"] and
            ready["step_sha256"]==visual["selected_step_sha256"]==STEP and
            ready["regen_manifest_sha256"]==REGEN and ready["mesh_sources"]["thumb_ip_pad"]==PAD_SHA and
            ready["geometry"]==selected["geometry"]==MAIN,"contact registration")
    require(len(P.POSES)==12 and P.pose("pinch")==P.pose("pinch_index") and
            P.pose("pinch_index") != selected["round_ok"]==visual["joint_degrees"] and
            P.pose("open")==visual["open_degrees"]==selected["open"] and
            selected["neutral"]==P.pose("neutral"), "pose aliases or display changes")
    for j,row in zip(P.joints(), selected["joint_frames"],strict=True):
        require((j.name,j.parent,j.axis,j.limits)==(row["name"],row["parent"],tuple(row["axis"]),tuple(row["limits"]))
                and np.max(abs(j.origin-row["origin"]))<1e-12,"foreign frame "+j.name)
    for name,t in selected["poses"].items():
        rec=ready["poses"][name]
        require(rec["strict"] is True and rec["q"]==t["q"]==P.pose(name) and
                t["pose"]==P.CONFIG["poses"][name]==contact[name], "unconfirmed "+name)
        p=rec["STEP"]
        require(.0 < p["gap_mm"] <= .25 and p["angle_reserve_deg"]>0 and not p["containment"] and
                .0 < rec["regenerated_mesh"]["gap"]<=.25 and 0.<=rec["approach_deg"]<=45. and
                all(abs(p[k]["lateral_deg"])<=45. and -30.<=p[k]["pitch_deg"]<=80.
                    for k in ("finger","thumb")) and
                all(abs(a)<=45. and -30.<=b<=80. for a,b in rec["mesh_angles_deg"]),"pad hold "+name)
        require(all(t["near"][k] == t["q"][k] for k in P.JOINTS[-4:]),"contact thumb motion")
    return selected


def reference(study, proof):
    selected=register(proof)
    source=Path(P.__file__).resolve().parents[1]
    pins=inputs()
    verify(study,pins["study"])
    original=read(study/STUDY/"inventory.json")
    verify(source, WIRES)
    expected=original["sources_sha256"]|ACTIVE|{k:v for k,v in WIRES.items() if not k.endswith("summary.json")}
    expected.update({k:v for k,v in pins["base"].items() if k.startswith("tools/white_finish/")})
    changed=motion_sources.changed(expected)
    require(motion_sources.PROJECT==source and not changed, "source mismatch "+str(changed))
    require(digest(G.__file__)==GUARD and STAMP==simulate.stamp() and
            digest(shapes.SHAPES)==expected["slim/wiring/shapes.npz"], "guard or bank")
    meta=read(shapes.SUMMARY)
    require(meta["sources"]==simulate.sources() and meta["stamp"]==STAMP and
            meta["solver"]==simulate.solver_meta() and meta["wire_od"]==.63, "bank metadata")
    require(len(shapes.world())==25, "loom count")
    samples=read(study/STUDY/"poses.json")
    for n in ("neutral","open","fist","personal","spread","hero","rest"):
        require(P.pose(n)==samples[n if n=="neutral" else n+"_fit"]["q"], "changed "+n)
    require(selected["round_ok"]==samples["reach_index"]["q"],"Round OK mismatch")
    oblique=read(study/STUDY/"grasp/block/transfer_11_nominal.json")["spec"]["oblique"]
    from .native import BASE_TARGETS
    require(digest(proof/"targets.json")==BASE_TARGETS and oblique["name"]=="transfer_11","wrong block study")
    positions=read(proof/"targets.json")
    for phase in ("pre","grip"):
        row=positions["block_"+phase]["q"]
        require([row[j] for j in P.JOINTS]==np.asarray(oblique["trial"][phase]).ravel().tolist(),
                "wrong hand pose from block study "+phase)
    return expected


def contact_set(proof):
    from .catalog import fan_pose
    out={}
    record={}
    for name,row in register(proof)["poses"].items():
        d=row["d"]
        keys=["pregrasp_"+d,"near_"+d,name]
        for key,v in zip(keys,(row["pregrasp"],row["near"],row["q"]),strict=True):
            require(v==P.pose(v,check_limits=True) and not P.motion_warnings(v) and not G.plate_warnings(v),
                    "unusable waypoint "+key)
            out[key]=v
        rest = fan_pose("rest",P.pose("rest"))
        for i in range(40,-1,-1):
            idle={j:float(np.round(rest[j] * (i/40.),2)) for j in P.JOINTS[:16:4] if j!=d+"_spread"}
            trial=[out[k]|idle for k in keys]
            low=100.
            for a,b in zip(trial,trial[1:]):
                for n in range(41):
                    v={k:a[k]+(b[k]-a[k])*n/40 for k in P.JOINTS}
                    low=min(low,min(P.finger_gaps(v).values()))
                    if low<.56 or P.motion_warnings(v) or G.plate_warnings(v):
                        low=-1
                        break
                if low<.56:
                    break
            if low>=.56:
                out.update({k+"+fan":v for k,v in zip(keys,trial)})
                record[d]=dict(scale=i/40,idle=idle,min_sampled_strip_mm=low,samples_per_leg=41)
                break
        else:
            raise ValueError("no viable spread for "+d)
    return out,record


def contacts(proof):
    return contact_set(proof)[0]
