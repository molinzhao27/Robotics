"""Pinned R120 L8 regression. Success reproduces the interference and the motion refusal."""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
from pathlib import Path

import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.wiring import routes, shapes, simulate
from tools.rig import guard_bridge as bridge, motion, staged_motion
from tools.working_program import reader

HERE = Path(__file__).resolve().parent
ROOT = Path(P.__file__).resolve().parents[1]
C, M = "thumb_cmc", "thumb_mcp"
YOKE, SCREW, CLAMP = "thumb_mcp_yoke", "thumb_mcp_rotor_screw_3", "plate_thumb_mcp_clamp"
R, SAG = .315, .00015  # mm
MANIFEST = {"working": "270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d",
            "plate": "a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f"}


def check(ok, why):
    if not ok:
        raise AssertionError(why)


def rejected(error, reason, func, *args, **kwargs):
    try:
        func(*args, **kwargs)
    except error as exc:
        check(reason in str(exc), str(exc))
        return
    raise AssertionError(f"{func.__name__} accepted an off-program request")


def pinned(path, expected):
    data = path.read_bytes()
    check(hashlib.sha256(data).hexdigest() == expected, f"stale or foreign input {path.name}")
    return data


def inputs():
    pins = pinned(HERE / "sources.sha256", "6e759b72ea88a1d5912651882953a1f0b672e776a4d70bf1fea87ead41cbddae")
    for row in pins.decode().splitlines():
        digest, name = row.split("  ")
        pinned(ROOT / name, digest)
    for module in (G, shapes, routes, simulate, reader, bridge, staged_motion, motion):
        check(Path(module.__file__).resolve().is_relative_to(ROOT), "mixed source trees")
    check(simulate.stamp() == "0ba8aacb2a20a409" and routes.OD == 2 * R, "wire revision")
    data = pinned(HERE / "faces.jsonl", "9a403314934648404e53e9599e899be4aa90d7f6d342c8ce3611589a000a23a2")
    return {(r["part"], r["face"]): np.array(r["face_vertices"]) for r in map(json.loads, data.splitlines())}


def check_export(root, guard, faces):
    digest = MANIFEST[guard]
    manifest = json.loads(pinned(root / "manifest.json", digest))
    binding = bridge.verify_export_against_inventory(manifest, ROOT, manifest_sha256=digest)
    check(binding[guard + "_assured"] and not binding["motor_approval"], "wrong rig guard")
    parts = {p["name"]: p for p in manifest["parts"]}
    check((CLAMP in parts) == (guard == "plate"), "cross-variant clamp")
    for name in (YOKE, SCREW, CLAMP) if guard == "plate" else (YOKE, SCREW):
        p = parts[name]
        check(p["link"] == M and np.allclose(p["world_from_stl"], P.frames()[M], rtol=0, atol=1e-10),
              "part outside MCP frame")
        tri = G._stl(root / p["stl"], p["stl_sha256"])
        for (part, face), vertices in faces.items():
            if part == name:
                check(np.array_equal(tri[face], vertices), f"changed {name} face {face}")
    print(guard, "real manifest and rig inventory verified, witness faces match", digest)


def line(q, lane=1):
    """B1-S3 from T18 to T19, in the rotated thumb_mcp link. Lane numbers start at 1."""
    nodes = shapes._tails(shapes.crossing(C, q[C]))[lane - 1]
    t = np.linalg.inv(P.drive_frame(C, q)) @ P.frames(q)[M]
    return (G._moving_curve(nodes, sag=SAG) - t[:3, 3]) @ t[:3, :3]


def crossings(points, part, pairs, faces):
    for i, face in pairs:
        a, b, c = faces[part, face]
        p, q = points[i:i+2]
        t, u, v = np.linalg.solve(np.column_stack([q-p, a-b, a-c]), a-p)
        check(min(t, 1-t, u, v, 1-u-v) > 1e-6, f"no interior crossing of {part} face {face}")


def witnesses(faces, program):
    q = [P.pose({C: c, M: m}, check_limits=True) for c, m in
         [(-11, 0), (-15, 0), (1, 75), (5.171875, 75)]]
    for pose in q:
        flags = P.motion_warnings(pose) + G.plate_warnings(pose)
        print("pose", pose[C], pose[M], "broad warnings", list(flags))
        if pose[C] != 1:
            check(not flags, "broad screen changed")
    # The small annulus deliberately removes every counterbore all the way through.
    flange, screw, positive, clamp = (line(p, 4 if p[C] == 1 else 1) for p in q)
    crossings(flange, YOKE, [(133, 1542), (145, 1984)], faces)
    crossings(screw, SCREW, [(125, 38), (133, 67)], faces)
    crossings(clamp, CLAMP, [(238, 735), (296, 2798)], faces)
    a = np.deg2rad([30, 150, 210, 270, 330])
    holes = 5.1 * np.column_stack([np.cos(a), np.sin(a)])
    x, y, z = flange[142:144].mean(axis=0)
    radius = np.hypot(y, z)
    depth = min(x-9.95, 11.2-x, 7.3-radius, radius-2.3, np.hypot(y, z-5.35)-1.2,
                np.linalg.norm(holes-[y, z], axis=1).min()-1.325) - SAG
    check(abs(depth - .125646211097) < 1e-9, "lost flange interior")
    x, y, z = .25*screw[126] + .75*screw[127]
    head = min(x-10.65, 11.15-x, 1.2-np.linalg.norm(holes[2]-[y, z])) - SAG
    check(abs(head - .081302481453) < 1e-9, "lost head interior")
    print("inside after sag, mm", {"flange": float(depth), "head": float(head)})
    print("two centreline crossings each for yoke, screw 3, Plate clamp")
    p, r = line(P.pose({C: -8.5}, check_limits=True))[132:134]
    a = np.array([.028642960872265, 0., .971357039127735]) @ faces[YOKE, 1553]
    gap = float(np.linalg.norm(p + .692173998639848*(r-p) - a) - R)
    check(abs(gap + .039742868211) < 1e-9, "lost jacket-only reference gap")
    print("CMC -8.5 MCP 0 lane 1 to yoke jacket reference gap mm", gap)
    # Any curve point closer than the jacket radius to a finite yoke edge is enough.
    # Project each chord onto the plane perpendicular to the edge, then clamp both parameters.
    _, a, b = faces[YOKE, 698]
    u = b - a
    plane = np.eye(3) - np.outer(u, u)/(u @ u)
    p, d = positive[:-1]-a, np.diff(positive, axis=0)
    v = d @ plane
    t = np.clip(-np.sum(p*v, axis=1) / np.maximum(np.sum(v*v, axis=1), 1e-24), 0, 1)
    w = p + t[:, None]*d
    f = np.clip((w @ u)/(u @ u), 0, 1)
    dist = np.linalg.norm(w - f[:, None]*u, axis=1)
    i = int(dist.argmin())
    check(dist[i] + SAG < R, "lost positive CMC yoke contact")
    print("CMC +1 MCP 75 lane 4 to yoke edge 698", json.dumps(dict(
        segment=i, fraction=t[i], edge_fraction=f[i], point=(a+w[i]).tolist(),
        edge=(a+u*f[i]).tolist(), gap_upper_bound_mm=dist[i]-R+SAG)))
    for name, i, t, face, want in [("open", 124, .369931215616009, 1621, 2.217290473371),
                                   ("neutral", 127, .194841450901620, 1542, 1.700180978440)]:
        p, r = line(program.pose(name)["q_deg"])[i:i+2]
        gap = np.linalg.norm(p + t*(r-p) - faces[YOKE, face][2]) - R
        check(abs(gap-want) < 1e-9, f"changed {name} reference gap")
        print(name, "lane 1 to yoke reference gap mm", float(gap))
    return q


def refusal(program, poses):
    check(len(program.paths()) == 56, "working register changed")
    rejected(ValueError, "no verified route", program.path, "open", "off_program")
    for q in poses:
        rejected(ValueError, "pose name", program.pose, q)
    row = program.path("open", "rest")
    check(reader.sample(row, 1.) == program.pose("rest")["q_deg"], "registered path changed")
    # These helpers consume raw data. A modified copy has no clearance standing.
    row["waypoints"][-1]["q_deg"] = poses[0]
    check(reader.sample(row, 1.) == poses[0] and reader.transforms(poses[0])["joints_deg"] == poses[0],
          "raw sampler or FK contract changed")
    for guard in ("working", "plate"):
        plan = staged_motion.build_staged_motion(ROOT, [("open", "rest")], guard=guard)
        result = bridge.verify_motion_plan(plan, ROOT, guard=guard)
        check(result["ok"] and not result["motor_approval"], "lost real positive control")
        rejected(KeyError, "No verified path", bridge.resolve_clip_transition,
                 "open", "off_program", project_root=ROOT, guard=guard)
        rejected(G.SceneError, "this hand needs", bridge.verify_motion_plan, plan, ROOT,
                 guard="plate" if guard == "working" else "working")
        for q in poses:
            edited = copy.deepcopy(plan)
            edited["moves"][-1]["deg"] = q
            track = motion.keys(edited, P.POSES, list(P.JOINTS))
            check(motion.sample(track, edited["seconds"]) == q, "raw keying contract changed")
            rejected(G.SceneError, "waypoint vectors tampered/stale", bridge.verify_motion_plan,
                     edited, ROOT, guard=guard, allow_kinematic_unqualified=q[C] > 0)
        print(guard, "valid clip accepted, unknown route, wrong guard and four edited clips rejected")


def run(working=None, plate=None):
    faces = inputs()
    program = reader.load(ROOT / "verification/working416")
    for guard, folder in (("working", working), ("plate", plate)):
        if folder is not None:
            check_export(folder, guard, faces)
    refusal(program, witnesses(faces, program))
    print("PASS regression reproduced. HOLD independent jogs. No motor approval.")


def test_cmc_interference():
    run()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--working", type=Path, help="pinned neutral 416 export")
    cli.add_argument("--plate", type=Path, help="pinned neutral 443 export")
    args = cli.parse_args()
    run(args.working, args.plate)

