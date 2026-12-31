"""Verify the registered inputs and export transformations without claiming mesh clearance."""
import numpy as np
from slim import profile as P
from slim.reach import paths
from slim.architecture import motion_guard as G
from slim.wiring import shapes
from .active import SKELETON, STAMP, WIRES, reference
from .common import GUARD,fingerprint,read,require
from .native import TABLE,leg_names,registered_positions,table_at
from .reader import transforms


def transform_check(q):
    world_to_gltf=np.diag([-.001,.001,-.001,1.])
    neutral=P.frames()
    inverse=np.diag([-1000.,1000.,-1000.])
    joints={j.name:j for j in P.joints()}
    moving={"loom_"+j.name:j.parent for j in P.joints() if j.parent!="palm"}
    worst_frame=worst_wire=0.
    counts={"rigid_frames":0,"moving_strands":0,"static_strands":0,"centerline_vertices":0}
    for name,coords in q.items():
        out=transforms(coords)
        world=shapes.world(coords)
        frames=P.frames(coords)
        require(out["wire_stamp"]==STAMP and out["wire_od_m"]==.00063 and
            set(out["moving_looms"])==set(moving) and len(moving)==15 and
            set(out["rigid_delta_gltf"])==set(frames) and len(frames)==21 and
            set(out["wire_centerlines_gltf"])==set(out["solved_loom_nodes_gltf"])==set(world) and len(world)==25,
            "unregistered rigid or wire data "+name)
        for link,F in frames.items():
            T=out["rigid_delta_gltf"][link]@world_to_gltf@neutral[link]
            worst_frame=max(worst_frame,float(np.max(abs(T-world_to_gltf@F))))
            counts["rigid_frames"]+=1
        for part,nodes in world.items():
            raw=np.asarray(out["solved_loom_nodes_gltf"][part])@inverse
            require(len(nodes)==4 and np.max(abs(raw-nodes))<1.e-9,"wrong strand order "+part)
            active=part in moving
            if active:
                # Reconstruct as the guard does. Grow the moving mesh on its
                # neutral carrier first, then place the carrier on the pose.
                flex=moving[part]
                F=P.drive_frame(flex)
                carrier=joints[flex].parent
                delta=frames[carrier]@np.linalg.inv(neutral[carrier])
                local=shapes._tails(shapes.crossing(flex,coords[flex]))@F[:3,:3].T+F[:3,3]
            else:
                local=nodes
            for pts,line in zip(local,out["wire_centerlines_gltf"][part],strict=True):
                actual=np.asarray(line)@inverse
                expected=G._moving_curve(pts)@delta[:3,:3].T+delta[:3,3] if active else G._smooth(pts)
                require(actual.shape==expected.shape and np.isfinite(actual).all(),"centerline shape "+part)
                worst_wire=max(worst_wire,float(np.max(abs(actual-expected))))
                counts["moving_strands" if active else "static_strands"]+=1
                counts["centerline_vertices"]+=len(line)
    require(worst_frame<1.e-11 and worst_wire<1.e-9,"coordinate conversion changed geometry")
    return dict(**counts,max_frame_element_error_gltf=worst_frame,max_centerline_coordinate_error_mm=worst_wire)


def inspect(study,proof):
    src=reference(study,proof)
    q=registered_positions(proof)
    table=table_at(paths.DEFAULT_TABLE,q)
    check=read(proof/"consumer_check.json")
    runtime=read(proof/"runtime.json")
    inputs=read(proof/"input_tests.json")
    require(check["profile"]==SKELETON and check["wire_stamp"]==runtime["stamp"]==inputs["stamp"]==STAMP and
            runtime["wire_inputs"]==WIRES and check["wire_sha256"]==WIRES["slim/wiring/shapes.npz"] and
            check["guard_sha256"]==runtime["guard_sha256"]==inputs["guard"]==GUARD and
            check["table_sha256"]==runtime["waypoints_sha256"]==inputs["table_sha256"]==TABLE and
            check["edge_users"]==leg_names(table) and check["screen_holds"]=={},"stale consumer records")
    require(set(runtime["positions"])==set(inputs["g1_routes"])==set(q) and
            all(runtime["positions"][k]["angles_sha256"]==fingerprint(v) and
                runtime["positions"][k]["warnings"]==[] for k,v in q.items()),"wrong input q")
    require(runtime["viewer"]["directions"]==88 and runtime["viewer"]["unguarded_playbacks"]==0 and
            inputs["signed_leg_instances"]==640 and len(inputs["negative_tests"])>=18 and
            all(t["rejected"] for t in inputs["negative_tests"].values()),"incomplete consumer checks")
    return dict(scope="Input identity and transformation checks only. Requires independent mesh sweeps for playback.",
        variant="working",profile=SKELETON,wire_stamp=STAMP,guard=GUARD,table=TABLE,source_entries=len(src),
        targets=len(q),native_routes=len(table["paths"]),unique_legs=len(check["edge_users"]),
        signed_leg_instances=inputs["signed_leg_instances"],negative_controls=len(inputs["negative_tests"]),
        transform_readback=transform_check(q),viewer_readback=runtime["viewer"],motor_approval=False,
        physical_release=False)
