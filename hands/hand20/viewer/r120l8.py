"""Strict offline inputs for the single -120 degree, 8 degree lift HAND20 viewer.

The neutral mesh export and full sweep program are inputs. Playback never obtains a trajectory
by interpolating pose presets. A rejected guard record supplies no fallback.
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G, motion_sources
from slim.wiring import routes, shapes, simulate
from tools.white_finish.role_map import audit_part_names

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CHECKS = HERE / "checks"
MODEL = "HAND20_R120_L8"
PROFILE = "065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5"
SKELETON = "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e"
VISUAL = "d459883dee7a8f7fd82655151aed9b6d3086a0cd737e59e3b924d80486f99f54"
TARGETS = "bee1ecc2dc04297d22c90f722b1312029d2d9f9d40f98338c072ac651104abe1"
SELECTED_GLB = "504f390c81d9d18efe86b4ef8531b9190116158410e2578a3ba882251e20b390"
GUARD = "0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9"
STAMP = "0ba8aacb2a20a409"
WIRES = {
    "slim/wiring/routes.py": "cc4f42150e9b3781f9f9a56898d430cd09ea8ae516b93cc598b04eaae03606db",
    "slim/wiring/shapes.npz": "786f0674f5a422d8605882424c5459882338129426352686a28be55ea823e2e5",
    "slim/wiring/summary.json": "5d5bf0a7983a2b768193e43ca7cdfaa7afe4363f952027fcf12952a37cc46618",
}
BARE_MANIFEST = "39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816"
PRODUCTION = dict(
    manifest="270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d",
    parent_receipt="0f2dccdf0235c0aad7e6f32da9d79d78d365fe7e12c9536486e8187547361afb",
)
METHOD = "166c4117d7058d1bfa3507548890986188dce09f4821f2969efbd5b555b07a59"
NATIVE = "51c9f62bbb9c1e419bc4cd48a70728741cf1418ca8ad4c6d9f268b279426f099"
DIRECT = "f1e6cd79e27963dbce3badd35ddb95ae41fe1ce7d780b54dcd67dd27f4b619c4"
HINGES = "49a2c61666fc8158b3504413fd5ca4e279305b6cb4b2536741b4e9d3c1eee0f7"
ORIGINAL = "84257813daa0d7c4399ff24659337e9807b23c29ea0ce258b4df57fe62f7b950"
DISPLAY = "b5afc52ef57ad50c0fa31a4da30f085effc33ab500eac41962664580ac455e21"
DISPLAY_STARTS = ("neutral", "open", "personal", "rest")
DISPLAY_IDS = {"neutral>open", "open>personal", "open>spread", "neutral>fist", "neutral>rest",
               "neutral>personal", "neutral>spread", "neutral>hero", *(x+">round_ok" for x in DISPLAY_STARTS)}
PROGRAM = "2ac2b141c2a092dd7b45f3d02f0602f240517d315aa078c186094be82e7e30c0"
PROGRAM_RELEASE = "696bce0fa6a28483e06f910e1e8b3313f636890a8177af33b9cecbc9f815acf7"
PROGRAM_TESTS = "52b3073fe13dc8d45e28990e6d257b2767b6c30da7b2c495259f5c6cd611febe"
GROUPS = ("viewer", "display", "closure", "natural", "fan", "contacts", "contact_fan")
INVENTORY = "71d07a1f01666f4a07bf4c2ec65be07531f3fcea36b0f6877e2bbfc4969b4d00"
ASSEMBLIES = dict(
    step="3c2bfec94d0f5ef0c38ff77b9272bb9f3b7638311201cb10ef64a5b23147d881",
    glb="441019c7d311b8a782b2dba4f17dd87bbaf0e0c53a344a59d22b83eb3edfdf91",
)
SCENE = "5b63a88b6dd3c76dfe92732b7817c44fc3d0c0e4086afbb5ee78637da8bf73c1"
PLATE_MANIFEST = "a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f"
THUMB_PARTS = {
    "tap_thumb_cmc": "4de774dc6f26a45b6555af3d8b19ed519718800910804d39df7fb4ec658330b0",
    "tap_thumb_mcp": "6c910c438271a76ab2c5150cfb4a2641a0bf13aaf4dd5db2ef0ed0a5a71afa96",
    "loom_thumb_mcp": "de2560d8a3149f87b3926178c0a6cb1a2d4d1eff12ccbbe3d4acd4c26b3a29c4",
    "thumb_ip_pad": "4ac1d59c344c15ae827fbd9783c7c8d40b81e51c5ee6c20bafc27e822c132663",
}
PADS = {
    "thumb_ip_pad": THUMB_PARTS["thumb_ip_pad"],
    "plate_index_dip_cup": "ac87f2b0713ce3c1ac940ca19bd681859f06ff63b1448e57828ca151f520ec51",
    "plate_middle_dip_cup": "12ec226018c11ea871458e16141de39d5e9455e91a919dac680deaee0e2a1524",
    "plate_ring_dip_cup": "017489ff9bce1c01b782e0dbfa1cce424b864c2eee586e63ba8a7861069fd87b",
    "plate_little_dip_cup": "234e1982eea35817e188a0b033b3bb4f9421020a5181f6134e1131afa488d8b0",
}
REGISTERED = {
    **WIRES,
    "slim/architecture/motion_guard.py": GUARD,
    "slim/architecture/motion_sources.py": "ae3ba30d9e9868ec2497dd7fbfe41128dbfba89a42459e88df106a392ed44a3e",
    "tools/tip_study/core.py": "0eacdd1e2439c5c156369b002892119e7d08a564fd0b0df46320001eb7b2493f",
    "tools/working_hand/motion.py": "befdb8aa9e935206cf94c053fb153cac9a6701f886967910d26fd71e4ce8d063",
    "tools/working_hand/motion_reader.py": "e910da9726d17ccaafe57b99bf71d309f3d0827fcc463681ff8c4bf5b7ca479d",
    "slim/architecture/motion_audit.py": "df3212d9a68251f62d21bdca832bc6594785262d748b413341e4b2bf7b7c5c18",
    "slim/reach/reach_bodies.py": "537502ef056a66da020fde5e6530e62442b980518376c58c857df8e0d16a40c6",
    "slim/reach/paths.py": "9e005eccc2b7a051427613e03975f4cb17a105a5c1d06694d760cf165e88ab3d",
    "slim/reach/results/contacts.json": "74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f",
    "slim/architecture/profile.json": PROFILE,
    "slim/profile.py": "85401675aad6b11430091d92f962a61e7e2d0baa33983d4d9cdffbec99c4dad1",
    "slim/thumb.py": "c62b3e0c058dc9abf371126fabf0ef564e41d4e6a8c562e538b28abfc81c8817",
    "tools/white_finish/role_map.py": "bba305c7426910be0e2643aa365ef0bfabd096590c02debf04bdb0b18eada9ee",
}
GAPS = dict(rigid=.4, hinge=.2, loom=.1, loom_hinge=.02, pads=0.)
LIMITS = [*(v for v in G.LIMITS if not v.startswith("Only the Plate cover")),
          "Only the 416-part working hand: the bare mechanism with four fingertip cups. No nail, panel, clamp, "
          "shield or skin is covered."]
PINCHES = tuple("pinch_"+d for d in ("index", "middle", "ring", "little"))
NAMES = ("neutral", "open", "rest", "spread", "personal", "hero", "fist", "pinch", *PINCHES)
TABLE = "336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8"
GEOMETRY_KEY = "55246f209a0b5f165742d7a86aae989973b92efd29ecc894e9ee30917466ec93"
RELEASE = "94c19c6fbf8f857947ab4a3e20740993c2164fb1ef23aa479136aa2bc9d6e0db"


class Refusal(ValueError):
    """An identity, pose or clearance record is missing or inconsistent."""


def require(valid, message):
    if not valid:
        raise Refusal(message)


def file_bytes(path, expected):
    require(path.is_file() and not path.is_symlink(), f"expected regular file {path.name}")
    raw = path.read_bytes()
    require(hashlib.sha256(raw).hexdigest() == expected, f"content hash mismatch for {path.name}")
    return raw


def receipt(path, expected):
    def fields(pairs):
        require(len(dict(pairs)) == len(pairs), "duplicate key in "+path.name)
        return dict(pairs)

    def finite(value):
        n = float(value)
        require(math.isfinite(n), "nonfinite value in "+path.name)
        return n

    return json.loads(file_bytes(path, expected), object_pairs_hook=fields, parse_float=finite, parse_constant=finite)


def valid_q(q):
    require(type(q) is dict and set(q) == set(P.JOINTS) and all(
        type(v) in (int, float) and math.isfinite(v) for v in q.values()), "expected 20 finite joint angles")
    require(P.pose(q, check_limits=True) == q and not P.motion_warnings(q) and not G.plate_warnings(q),
            "failed joint, outline, drive or cup screen")
    return q


def endpoints():
    """Do not add Round OK to the profile or let an old pinch alias the visual endpoint."""
    for name, sha in REGISTERED.items():
        file_bytes(ROOT/name, sha)
    require(motion_sources.PROJECT == ROOT and all(
        Path(module.__file__).resolve().is_relative_to(ROOT) for module in (P, G, shapes, routes, simulate)),
        "mixed source directories")
    thumb = P.CONFIG["digits"]["thumb"]
    require(G.profile_sha() == SKELETON and thumb["roll"] == -120 and thumb["seat_cant_deg"] == 8,
            "wrong profile or thumb mount")
    visual = receipt(HERE/"round_ok_overlay.json", VISUAL)
    targets = receipt(CHECKS/"reach256.targets.json", TARGETS)
    require(visual["profile_sha256"] == PROFILE and visual["primary_skeleton_sha256"] == SKELETON
            and visual["selected_glb_sha256"] == SELECTED_GLB and visual["name"] == "round_ok"
            and targets["schema"] == "hand20.reach256.targets.v1" and targets["units"] == "degrees",
            "wrong registration")
    require(set(P.POSES) == set(NAMES) and len(P.JOINTS) == 20 and len(P.LINKS) == 21,
            "expected the canonical 12 poses, 20 joints and 21 links")
    require(targets["joint_frames"] == [
        dict(name=j.name, parent=j.parent, origin=j.origin.tolist(), axis=list(j.axis),
             limits=list(j.limits)) for j in P.joints()], "different joint frame, axis or limits")
    require(P.pose("neutral") == targets["neutral"] and P.pose("open") == visual["open_degrees"] == targets["open"]
            and P.pose("pinch_index") == P.pose("pinch") != visual["joint_degrees"] == targets["round_ok"],
            "stale Round OK, open or index approach")
    require(set(targets["poses"]) == set(PINCHES) and all(
        targets["poses"][name]["q"] == P.pose(name) for name in PINCHES), "substituted contact target")
    return {"round_ok": valid_q(visual["joint_degrees"]), **{n: valid_q(P.pose(n)) for n in NAMES}}


def release():
    require(RELEASE, "no registered production release")
    pins = receipt(CHECKS/"viewer.json", RELEASE)
    require(pins["schema"] == "hand20.viewer.r120l8.registration.v1" and pins["mount"] == MODEL
            and pins["skeleton"] == SKELETON and pins["profile"] == PROFILE and pins["stamp"] == STAMP
            and pins["bank"] == WIRES["slim/wiring/shapes.npz"] and pins["wire_summary"] == WIRES["slim/wiring/summary.json"]
            and pins["inventory"] == INVENTORY and pins["scene"] == SCENE and pins["table"] == TABLE and pins["guard"] == GUARD
            and all(pins[k] == v for k,v in PRODUCTION.items()) and pins["motor_approval"] is False
            and pins["physical_release"] is False and pins["cleared"] == 56 and pins["method"] == METHOD
            and pins["allowlist"] == NATIVE and pins["viewer_hinges"] == HINGES and pins["viewer_routes"] == ORIGINAL
            and pins["display"] == DISPLAY and pins["direct"] == DIRECT and pins["program"] == PROGRAM
            and pins["program_release"] == PROGRAM_RELEASE and pins["program_tests"] == PROGRAM_TESTS, "wrong production release")
    return pins


def fingerprint(data):
    return hashlib.sha256(json.dumps(data, separators=(",",":"), sort_keys=True, allow_nan=False).encode()).hexdigest()


def pair_index(rows):
    """Read the guard's actual pair membership without loading or sweeping collision geometry."""
    class Schedule:
        _depends = G.Guard._depends
        _exempt = staticmethod(G.Guard._exempt)

    schedule = Schedule()
    schedule.chain = {"palm": ()}
    joints = {j.name: j for j in P.joints()}
    for j in joints.values():
        schedule.chain[j.name] = (*schedule.chain[j.parent], j.name)
    groups, looms = {}, []
    for p in rows:
        if p["meta"].get("role") == "loom":
            looms.append(p["name"])
        else:
            key = (p["link"], *G._cluster(p["name"], p["meta"], p["group"]))
            groups.setdefault(key, []).append(p["name"])
    schedule.bodies = [G._Body(k,names,None,None) for k,names in groups.items()]
    for name in sorted(looms):
        to = name.removeprefix("loom_")
        parent = joints[to].parent if to in joints else "palm"
        flex = None if parent == "palm" else parent
        link = joints[flex].parent if flex else "palm"
        schedule.bodies.append(G._Body((link,"loom",to), [name], None, None, flex))
    G.Guard._pairs(schedule)
    counts = dict(parts=len(rows), bodies=len(schedule.bodies), looms=len(looms),
                  flexible=sum(bool(b.flex) for b in schedule.bodies), multi=len(schedule.pairs),
                  hinges=len(schedule.single), hinge_pairs=sum(map(len,schedule.single.values())),
                  factory_exemptions=len(schedule.exempt))
    # T18 and T19 may ignore only their own incoming and outgoing conductors.
    taps = ("tap_thumb_cmc", "tap_thumb_mcp")
    terminals = {n:[] for n in taps}
    for a,b,why in schedule.exempt:
        for x,y in ((a,b),(b,a)):
            for n in x.names:
                if n in terminals:
                    require(why == "wire on its own terminal" and len(y.names)==1, "unexpected tap exclusion")
                    terminals[n] += y.names
    terminals = {k:sorted(v) for k,v in terminals.items()}
    require(terminals == {"tap_thumb_cmc":["loom_thumb_cmc","loom_thumb_mcp"],
                          "tap_thumb_mcp":["loom_thumb_ip","loom_thumb_mcp"]},
            "unexpected T18 or T19 collision exemption")
    pair_sets = dict(multi=fingerprint([[a.names,b.names] for a,b in schedule.pairs]),
                     excluded=fingerprint([[a.names,b.names,r] for a,b,r in schedule.exempt]),
                     single={j:fingerprint([[a.names,b.names] for a,b in pairs])
                             for j,pairs in schedule.single.items()})
    return dict(counts=counts,pair_sets=pair_sets,terminal_exemptions=terminals)


def verify_parts(parts):
    from tools.tip_study.core import BARE_GUARD_SCREW_SPEC, GUARD_SCREW_IDS, _matches_guard_spec
    by_name = {p["name"]: p for p in parts}
    require(len(by_name) == len(parts), "duplicate parts")
    for n, sha in THUMB_PARTS.items():
        require(n in by_name and by_name[n]["stl_sha256"] == sha, "foreign part "+n)
    require(all(by_name[n]["meta"]["tap"] == tap for n, tap in (
        ("tap_thumb_cmc","T18"), ("tap_thumb_mcp","T19"))), "incorrect tap assignment")
    require(len(GUARD_SCREW_IDS)==4 and all(_matches_guard_spec(by_name.get(n, {}), BARE_GUARD_SCREW_SPEC)
            for n in GUARD_SCREW_IDS), "expected the four short palm-guard screws")


def inventory_parts(m):
    parts = G.inventory(m)
    return {p["name"]:[*parts[p["name"]],p["process"],p["material"],p["sku"]] for p in m["parts"]}


def pinned_inventory(folder, m):
    """Match the working-hand parent record to its active measured inventory, independently of clearance."""
    from tools.working_hand import motion_reader as W
    checked = receipt(W.INVENTORY, INVENTORY)
    inventory = W.pinned()
    require(checked == inventory and
            receipt(folder/"working_hand.json", PRODUCTION["parent_receipt"])["parents"] == inventory["parents"],
            "working export parents and inventory disagree")
    require(PRODUCTION["manifest"] == inventory["manifest_sha256"] and inventory["skeleton_sha256"] == SKELETON
            and inventory["parts"] == inventory_parts(m), "different production inventory")
    return inventory


def load_scene(folder):
    """The loader always requires the same pinned export as the approved guard."""
    pins = release()
    m = read_export(folder, pins)
    pinned_inventory(folder, m)
    return m


def read_export(folder, pins):
    """Independently validate mesh identities and working parentage. Grants no clearance."""
    require(all(pins[k] == v for k,v in PRODUCTION.items()), "unregistered working export")
    m = receipt(folder/"manifest.json", pins["manifest"])
    require(m["schema"] == "hand20.export.v1" and m["variant"] == "working" and m["module"] == "all"
            and m["profile"] == "slim" and m["units"] == "mm" and m["pose"] == "neutral" and
            m["joint_degrees"] == P.pose("neutral") and m["skeleton_sha256"] == SKELETON and
            not m["diagnostic"] and not m["errors"] and not m["motion"]["inherits_motion_pins"] and
            m["joint_limits_degrees"] == {j.name: list(j.limits) for j in P.joints()},
            "foreign, diagnostic, partial or non-neutral export")
    from tools.working_hand import motion_reader as W
    failure = W.identity_errors(m)
    require(not failure, "foreign working export " + ", ".join(failure[:3]))
    parent = receipt(folder/"working_hand.json", pins["parent_receipt"])
    ancestors = parent["parents"]
    require(parent["variant"] == "working" and parent["pose"] == "neutral" and parent["parts"] == 416
            and parent["manifest_sha256"] == pins["manifest"] and parent["proof"]["identical_to_bare"] == 412
            and parent["proof"]["identical_to_plate"] == 4 and parent["proof"]["altered"] == 0
            and parent["proof"]["removed"] == 0 and ancestors["wire_stamp"] == STAMP
            and ancestors["bare_manifest_sha256"] == BARE_MANIFEST
            and ancestors["plate_manifest_sha256"] == PLATE_MANIFEST and ancestors["skeleton_sha256"] == SKELETON
            and ancestors["sources_table_sha256"] == G._sha(motion_sources.table())
            and {n:p["stl_sha256"] for n,p in parent["contacts"].items()} == PADS,
            "wrong parent hand, source table or cup receipts")
    rows = m["parts"]
    verify_parts(rows)
    require({p["name"]: p["stl_sha256"] for p in rows if p["name"] in PADS} == PADS,
            "unexpected fingertip mesh")
    require(len(rows) == 416 and audit_part_names([p["name"] for p in rows])["ok"], "incorrect part inventory")
    frames = P.frames()
    require(set(frames) == set(m["world_from_body"]) and all(
        np.max(np.abs(T - m["world_from_body"][k])) < 1e-9 for k, T in frames.items()), "changed body frames")
    for p in rows:
        name = Path(p["stl"])
        require(len(name.parts) == 2 and name.parts[0] in {"stl", "reference"} and
                name.name == p["name"]+".stl" and not (folder/name.parent).is_symlink(), "foreign mesh path")
        p["file"] = folder/name
        file_bytes(p["file"], p["stl_sha256"])
        require(p["link"] == p["body"] and np.max(np.abs(
            frames[p["link"]] @ np.asarray(p["body_from_stl"]) - p["world_from_stl"])) < 1e-7,
            "wrong part attachment "+p["name"])
    return m


def identity(m, pins):
    """Compare the scene assembled from the actual checked files with the one swept by the guard."""
    from tools.working_hand import motion_reader as W
    inventory = W.pinned()
    require(inventory_parts(m) == inventory["parts"], "inventory changed before packaging")
    file_bytes(W.INVENTORY, pins["inventory"])
    file_bytes(W.ALLOWLIST, pins["allowlist"])
    require(inventory["parents"]["wire_stamp"] == pins["stamp"] and
            inventory["parents"]["bare_manifest_sha256"] == BARE_MANIFEST and
            inventory["parents"]["skeleton_sha256"] == SKELETON and
            inventory["parents"]["sources_table_sha256"] == G._sha(inventory["sources_sha256"]) and
            not motion_sources.changed(inventory["sources_sha256"]), "different working-hand parents")
    solved = {p["name"] for p in m["parts"] if p["meta"].get("role") == "loom"}
    require(simulate.stamp() == pins["stamp"] == STAMP and routes.OD == .63 and len(solved) == 25, "wrong wire solve")
    bank = file_bytes(shapes.SHAPES, pins["bank"])
    info = receipt(shapes.SUMMARY, pins["wire_summary"])
    require(info["stamp"] == pins["stamp"] and info["solver"] == simulate.solver_meta() and
            info["wire_od"] == routes.OD and info["sources"] == simulate.sources(), "wire receipt mismatch")
    shapes._data.cache_clear()
    require(set(shapes.world()) == solved and sum(bool(p["meta"].get("crosses")) for p in m["parts"]) == 15,
            "incomplete wire shapes")
    scene = [[p["name"], p["link"], p["stl_sha256"], np.round(p["world_from_stl"], 9).tolist()]
             for p in m["parts"]] + [G._sha(bank)]
    digest = G._sha([SKELETON, scene])
    method = W._method_sha(digest, inventory)
    require(pins["scene"] == digest == SCENE and pins["method"] == method and G.NEED == GAPS
            and G.PLATE_CURL_GAP == 2.2 and G.RATE_MARGIN == 1.25 and G.SCREEN_STEP == 1.
            and G.LOOM_MESH == .015 and G.FEED_MESH == .06 and G.MESH == .025 and G.MAX_SAMPLES == 4000
            and callable(G._moving_curve),
            "changed placements, wire bank, method or gap thresholds")
    pairs = pair_index(m["parts"])
    require(pairs["counts"] == dict(parts=416, bodies=112, looms=25, flexible=15, multi=5010,
            hinges=20, hinge_pairs=820, factory_exemptions=50), "different collision topology")
    return dict(**pairs, manifest=pins["manifest"], skeleton=SKELETON, profile=PROFILE, visual=VISUAL,
                guard_sha256=GUARD, visual_sweeps=pins["viewer_routes"], visual_hinges=pins["viewer_hinges"],
                display_sha256=DISPLAY, direct_sha256=DIRECT, program_sha256=PROGRAM, program_release=PROGRAM_RELEASE,
                targets=TARGETS, scene=digest, method=method, bank=pins["bank"], wires=pins["stamp"],
                parent_receipt=pins["parent_receipt"], bare_parent=BARE_MANIFEST, plate_parent=PLATE_MANIFEST,
                inventory_sha256=pins["inventory"], allowlist_sha256=pins["allowlist"],
                native_table=TABLE, release=RELEASE, playback=True, roll_deg=-120, lift_deg=8, motor_approval=False,
                load_qualified=False, physical_release=False, strict_pad_qualified=False)


def clear_span(row):
    """Every accepted interval must be closed by actual samples with no unresolved pairs."""
    return (row["state"] == "clear" and row["cause"] is None and row["below_target"] == []
            and type(row["samples"]) is int and row["samples"] > 0 and not {"left","contact"}.intersection(row))


def valid_hinges(record, source):
    require(record["not_checked"] == LIMITS and record["scene_sha256"] == source["scene"] and record["method_sha256"] == source["method"] and
            record["skeleton_sha256"] == SKELETON and record["required_gap_mm"] == GAPS and
            record["plate_curl_gap_mm"] == 2.2 and record["evidence"] == G.EVIDENCE and
            record["parts"] == 416 and set(record["hinges"]) == set(P.JOINTS), "missing or stale hinge coverage")
    for name, row in record["hinges"].items():
        require(row["method_sha256"] == source["method"] and clear_span(row) and "hinge" in row["tight"] and all(
                    k in ("hinge", "loom_hinge") and rec["gap_mm"] >= GAPS[k] for k, rec in row["tight"].items()),
                "invalid individual sweep "+name)


def validate_leg(leg, pad):
    require(clear_span(leg) and set(leg["tight"]) == ({"rigid","loom","pads"} if pad else {"rigid","loom"}),
            "incomplete synchronized sweep")
    for kind, detail in leg["tight"].items():
        require(detail["gap_mm"] >= GAPS[kind] and len(detail["pair"]) == 2 and 0 <= detail["t"] <= 1,
                "below-target or invalid sweep evidence")
        if kind == "pads":
            require(set(detail["pair"]) == {f"plate_{pad}_dip_cup", "thumb_ip_pad"} and detail["gap_mm"] > 0,
                    "wrong fingertip permission or undeformed gap")


def waypoints(names, qs, progress):
    require(len(qs) == len(names) == len(progress) >= 2 and progress[0] == 0 and progress[-1] == 1
            and all(b > a for a, b in zip(progress, progress[1:])), "invalid route progress")
    return [dict(name=n, s=u, q=[q[k] for k in P.JOINTS]) for n, q, u in zip(names, map(valid_q, qs), progress)]


def label(name):
    return name.replace("contact_", "pinch_")


def native_table():
    from slim.architecture import motion_audit as A
    from slim.reach import paths, reach_bodies
    key = G._sha([reach_bodies.source_hashes(ROOT), reach_bodies.LINEAR, reach_bodies.ANGULAR,
                  Path(reach_bodies.__file__).read_text()])
    require(key == GEOMETRY_KEY, "changed contact geometry sources")
    targets = receipt(CHECKS/"reach256.targets.json", TARGETS)
    contacts = receipt(ROOT/"slim/reach/results/contacts.json", REGISTERED["slim/reach/results/contacts.json"])
    require(contacts["geometry"] == key, "stale contact geometry")
    for n in PINCHES:
        q = targets["poses"][n]
        for group, tag in (("poses", "q"), ("pregrasp", "pregrasp"), ("near", "near")):
            require([a for d in P.DIGITS for a in contacts[group][n][d]] == [q[tag][j] for j in P.JOINTS],
                    "changed contact "+n+" "+group)
        require(all(q["near"][j] == q["q"][j] for j in P.JOINTS[-4:]), "thumb must hold on approach")
    raw = receipt(ROOT/"slim/reach/results/waypoints.json", TABLE)
    table = paths.load_table(verify_endpoints=True)
    require(table == raw and table["geometry_key"] == GEOMETRY_KEY and
            table["joints"] == list(P.JOINTS) and len(table["paths"]) == 44, "stale native motion table")
    try:
        A.check_table(table)
    except SystemExit as exc:
        raise Refusal("invalid native motion endpoints") from exc
    for name, q in table["endpoints"].items():
        if "+fan" not in name and not name.startswith("pregrasp_"):
            require(q == [P.pose(label(name))[k] for k in P.JOINTS], "different native endpoint "+name)
    for row in table["paths"]:
        a,b = row["id"].split(">")
        w = row["waypoints"]
        for i, near in ((0,1),(-1,-2)):
            endpoint = w[i]["name"].removesuffix("+fan")
            if endpoint.startswith("contact_"):
                tip = endpoint.removeprefix("contact_")
                require(w[near]["name"].removesuffix("+fan") == "pregrasp_"+tip+"_near"
                        and w[near]["q_deg"][16:] == w[i]["q_deg"][16:], "wrong terminal motion")
        require(w[0]["name"] == a and w[-1]["name"] == b and w[0]["q_deg"] == table["endpoints"][a] and
                w[-1]["q_deg"] == table["endpoints"][b], "different native path endpoints")
    direct = receipt(ROOT/"slim/reach/results/direct.json", DIRECT)
    # This release pins the direct observations themselves. The independent Plate
    # geometry report does not certify the working hand or bind these angles.
    require(key == contacts["geometry"] == table["geometry_key"] and [p["id"] for p in direct] ==
            [r["id"] for r in table["paths"]] and all(type(p["ok"]) is bool for p in direct)
            and sum(p["ok"] for p in direct) == 34, "missing direct-path evidence")
    return table


def native_paths(table, listed, source):
    from tools.working_hand import motion_reader as W
    require(set(listed["moves"]) == {r["id"] for r in table["paths"]}, "incomplete or foreign native allowlist")
    out = []
    for row in table["paths"]:
        key, fan = row["id"], row["fan"]
        entry = listed["moves"][key]
        ends = [n.removesuffix("+fan") for n in key.split(">")]
        meets = [n[8:] if n.startswith("contact_") else None for n in ends]
        require(entry["method_sha256"] == source["method"] and entry["waypoints_sha256"] == G._waypoint_sha(row)
                and entry["meets"] == meets, "unverified endpoints, method or waypoints for "+key)
        require(entry["verdict"] in ("clear", "blocked", "unproven"), "unknown path disposition")
        if entry["verdict"] != "clear":
            require(entry["reasons"] and entry["cause"], "refused path without a reason")
            continue
        checked = W.staged_move(*ends, fan=fan)
        require(checked["guard"] == entry and not checked["reversed"] and
                checked["waypoints"] == row["waypoints"], "native reader returned a different path")
        gaps = entry["smallest_sampled_gap"]
        require(entry["samples"] > 0 and not entry["reasons"] and not entry["cause"] and
                {"rigid","loom"} <= set(gaps) <= set(GAPS) and
                all(v["gap_mm"] >= GAPS[k] for k, v in gaps.items()), "missing samples or short gap")
        start, end = label(key).split(">")
        w = row["waypoints"]
        knots = waypoints([label(x["name"]) for x in w],
                          [dict(zip(P.JOINTS,x["q_deg"],strict=True)) for x in w], [x["s"] for x in w])
        permissions = [None]*(len(knots)-1)
        if meets[0]:
            permissions[0] = meets[0]
        if meets[-1]:
            permissions[-1] = meets[-1]
        if any(meets):
            pads = gaps["pads"]
            require(pads["gap_mm"] > 0 and any(
                finger and set(pads["pair"]) == {"plate_"+finger+"_dip_cup", "thumb_ip_pad"} for finger in meets),
                "invalid pad approach")
        else:
            require("pads" not in gaps, "unregistered pad permission")
        guard = dict(verdict="clear", waypoints_sha256=entry["waypoints_sha256"], exact_sha256=G._sha(knots),
                     native_id=key, receipt_sha256=source["allowlist_sha256"], samples=entry["samples"],
                     method_sha256=source["method"], scene_sha256=source["scene"], parts=416,
                     pad_permission=permissions, wire_stamp=source["wires"], motor_approval=False)
        out.append(dict(id=label(key), start=start, end=end, fan=fan, waypoints=knots, guard=guard))
    return out


def timing_evidence(row):
    """Verify signed leg identity and reverse symmetry. Only the nominal leg is playable."""
    a,b = (np.asarray([row[n][j] for j in P.JOINTS], float) for n in ("q0","q1"))
    require(not np.array_equal(a,b), "empty timing leg")
    single = np.array_equal(a[:16],b[:16]) or np.array_equal(a[16:],b[16:])

    def advance(first, last, steps):
        if steps == 0:
            return first
        if steps == 10:
            return last
        return np.where(first==last, first, ((10-steps)*first+steps*last)/10.)

    def ramp(x, y, sign):
        def step(f,t):
            if sign < 0:
                f,t = t,f
            return np.concatenate((advance(x[:16],y[:16],f), advance(x[16:],y[16:],t)))
        return [x,step(0,1),step(9,10),y]

    for sign in (-1,1):
        signed = row["signed"][str(sign)]
        q = ramp(a,b,sign)
        require(signed["reverse_sign"] == -sign and np.array_equal(q,signed["q"])
                and np.array_equal(q, ramp(b,a,-sign)[::-1]), "invalid signed timing trajectory")
        for x,y,v in zip(q[:-1],q[1:],signed["stages"],strict=True):
            if single:
                require(v == dict(state="clear",source="same one-clock image",samples=0,
                                  dwell=bool(np.array_equal(x,y))), "inconsistent timing reuse")
            else:
                require(clear_span(v), "invalid timing samples")


def _program(poses, source, pins, meta):
    """Fail closed on a foreign program, guard, direct report or source package."""
    manifest = receipt(CHECKS/"release.json", pins["program_release"])
    check = receipt(CHECKS/"release_test.json", pins["program_tests"])
    program = receipt(CHECKS/"program256.json", pins["program"])
    require(manifest["schema"] == "hand20.r120l8.release.v1" and manifest["variant"] == "working"
            and manifest["evidence"]["program256.json"] == pins["program"] == PROGRAM
            and manifest["evidence"]["active.hinges.json"] == HINGES
            and manifest["evidence"]["active.display.json"] == DISPLAY
            and manifest["evidence"]["active.viewer.json"] == ORIGINAL
            and manifest["evidence"]["round_ok.json"] == VISUAL
            and manifest["evidence"]["reach256.targets.json"] == TARGETS
            and manifest["installed"]["tools/working_hand/motion_allowlist.json"] == NATIVE
            and manifest["installed"]["tools/working_hand/motion_inventory.json"] == INVENTORY
            and all(manifest["software"][k] == v for k,v in meta["sweep_software"].items()),
            "incorrect program bindings")
    for name, sha in manifest["installed"].items():
        file_bytes(ROOT/name, sha)
    for doc in (manifest, program):
        require(doc["scene"] == source["scene"] and doc["method"] == METHOD
                and doc["manifest_sha256"] == source["manifest"] and doc["parents"] == meta["parents"]
                and doc["waypoints_sha256"] == TABLE and doc["motor_approval"] is False
                and doc["physical_release"] is False, "foreign program identity")
    attach = check["native_attachment"]
    require(check["release_sha256"] == PROGRAM_RELEASE and check["table"] == TABLE
            and check["movement_cases"] == 336 and check["positions"] == 5404
            and check["signed_segments_compared"] == 2172 and check["dwells"] == 232
            and check["blocked_timing_exposed"] is False and check["motor_approval"] is False
            and attach["directions"] == attach["guarded_playbacks"] == 88
            and attach["negative_playback_controls"] == 352 and attach["unguarded_playbacks"] == 0
            and attach["near_mutation_rejected"] is True and attach["live_bundles"] == 15
            and all(v["rejected"] is True for v in check["rejections"].values()), "failed program self-test")
    info = program["summary"]
    require(program["schema"] == "hand20.r120l8.motion.v1" and program["model"] == "HAND20_R120_L8"
            and program["inventory_sha256"] == meta["inventory_sha256"]
            and program["joint_order"] == list(P.JOINTS)
            and program["wire_stamp"] == STAMP and program["wire_files"] == WIRES
            and all(REGISTERED[k] == v for k,v in program["model_sha256"].items())
            and all(program["positions"][k] == v for k,v in poses.items() if k != "pinch")
            and set(program["refused_legs"]) == {"near_ok>round_ok"} and not program["refused_routes"]
            and info["total_routes"] == len(program["routes"]) == 56 and info["standard_routes"] == 44
            and info["display_routes"] == 12 and info["hinges"] == 20 and info["nominal_parts"] == 416
            and info["timing_cases"] == 336 and info["strict_load_release"] is False
            and info["used_legs"] == len(program["edges"]) == 46, "incomplete program")
    return program, manifest


def _signed_edges(program, manifest, batches):
    """Read back the checked angles, pad pair, timing cases and method for all 46 used legs."""
    for group in GROUPS:
        if group not in batches:
            name = "active."+group+".json"
            batches[group] = receipt(CHECKS/name, manifest["evidence"][name])
        doc = batches[group]
        require(doc["batch"] == group and doc["scene"] == SCENE and doc["method"] == METHOD
                and doc["hinge_sha256"] == HINGES, "wrong evidence batch "+group)
    # These direct shortcuts touch at 75 percent. Only the corresponding fold routes can play.
    negatives = batches["closure"]["controls"] | batches["fan"]["controls"]
    require(len(negatives) == 7, "lost fist controls")
    for key, control in negatives.items():
        a,b = key.split(">")
        denied = control["guard"]
        hit = denied["legs"][0]["contact"]
        require(control["q0"] == program["positions"][a] and control["q1"] == program["positions"][b]
                and denied["scene_sha256"] == SCENE and denied["parts_checked"] == 416
                and denied["verdict"] == "blocked" and denied["cause"] == "contact"
                and hit["gap_mm"] == 0 and hit["t"] == .75 and hit == program["controls"][key]["hit"]
                and key not in program["edges"], "lost direct fist collision")
    checked = {}
    for key, evidence in program["edges"].items():
        a,b = key.split(">")
        qa,qb = (program["positions"][n] for n in (a,b))
        permit = evidence["pad"]
        row = batches[evidence["group"]]["checks"][key]
        record = row["synchronized"]
        require(row["identifier"] == evidence["identifier"] == fingerprint([qa, qb, permit])
                and row["passed"] is True and row["q0"] == qa and row["q1"] == qb and row["pad"] == permit
                and record["meets"] == [None,permit] and record["skeleton_sha256"] == SKELETON
                and record["scene_sha256"] == SCENE and record["accepted"] is True
                and record["motor_approval"] is False and not record["reasons"]
                and record["verdict"] == "clear" and record["cause"] is None and record["parts_checked"] == 416
                and record["evidence"] == G.EVIDENCE and record["not_checked"] == list(G.LIMITS)
                and record["required_gap_mm"] == GAPS and len(record["legs"]) == 1, "stale leg "+key)
        validate_leg(record["legs"][0], permit)
        if permit:
            require(row["hard_target_pairs"] > 0 and row["hard_target_mm"] == .5 and clear_span(row["hard_target"]),
                    "invalid hard-pad approach "+key)
        if b == "round_ok":
            tight = record["legs"][0]["tight"]
            require(a == "ready_ok" and permit == "index" and tight["pads"]["gap_mm"] == .165
                    and tight["rigid"]["gap_mm"] == row["hard_target"]["tight"]["target"]["gap_mm"] == 2.0023,
                    "different Round OK approach")
        require(set(row["signed"]) == {"-1","1"} and all(
            len(v["stages"]) == 3 and v["mixed_pair_count"] == 1296 and v["mixed_wire_pairs"] == 396 and
            v["same_geometry_in_reverse"] is True and all(s["state"] == "clear" for s in v["stages"])
            for v in row["signed"].values()), "incomplete timing checks "+key)
        timing_evidence(row)
        checked[key] = record["legs"][0]
    return checked


def _attach(program, checked, native):
    """Retain every native waypoint, clock and permission. Copy only registered display routes."""
    known = {p["id"]:p for p in native}
    require(len(known) == 44 and set(program["routes"]) == set(known) | DISPLAY_IDS, "wrong program coverage")
    used, out = set(), []
    for key, spec in program["routes"].items():
        a,b = key.split(">")
        names = spec["nodes"]
        qs, times = spec["waypoints_deg"], spec["progress"]
        require("near_ok" not in names and qs == [program["positions"][n] for n in names]
                and len(names) == len(spec["legs"])+1 and spec["standard"] is (key in known), "foreign route "+key)
        if b == "round_ok":
            require(names == [a,"ready_ok","round_ok"], "wrong thumb staging")
        if b.removesuffix("+fan") == "fist":
            require(names[-2].removesuffix("+fan") == "fold", "missing intermediate fold")
        samples, permissions, evidence = [], [], []
        for i, link in enumerate(spec["legs"]):
            edge = link["edge"]
            x,y = names[i:i+2]
            expected = y+">"+x if link["reverse"] else x+">"+y
            data = program["edges"][edge]
            require(edge == expected and edge in checked and link["evidence"] == data["identifier"]
                    and link["pad"] == data["pad"], "misbound program segment "+key)
            used.add(edge)
            samples.append(checked[edge]["samples"])
            permissions.append(link["pad"])
            evidence.append(data["identifier"])
        if key in known:
            path = known[key]
            guard, knots = path["guard"], path["waypoints"]
            require(spec["fan"] == path["fan"] and [label(n) for n in spec["waypoint_names"]] == [k["name"] for k in knots]
                    and [k["q"] for k in knots] == [[q[n] for n in P.JOINTS] for q in qs]
                    and times == [k["s"] for k in knots] and permissions == guard["pad_permission"],
                    "changed native trajectory "+key)
        else:
            require(spec["fan"] == "slim" and permissions == [None]*(len(names)-2) + ["index" if b=="round_ok" else None]
                    and names[0] == a and names[-1] == b, "wrong display endpoints "+key)
            knots = waypoints(names, qs, times)
            guard = dict(verdict="clear", waypoints_sha256=G._sha(knots), exact_sha256=G._sha(knots),
                         receipt_sha256=DISPLAY if b=="round_ok" else ORIGINAL if key=="neutral>open" else PROGRAM,
                         scene_sha256=SCENE, parts=416, method_sha256=METHOD, pad_permission=permissions,
                         wire_stamp=STAMP, motor_approval=False)
            path = dict(id=key, start=a, end=b, fan="slim", waypoints=knots, guard=guard)
        guard.update(program_sha256=PROGRAM, legs=evidence, leg_samples=samples)
        out.append(path)
    require(used == set(checked), "signed edge coverage mismatch")
    return out



def program_paths(poses, source, pins, native):
    """Check the 416-part program and expose only its synchronized reader paths."""
    from tools.working_hand import motion_reader as W
    inventory = W.pinned()
    h = receipt(CHECKS/"active.hinges.json", pins["viewer_hinges"])
    document = receipt(CHECKS/"active.viewer.json", pins["viewer_routes"])
    display = receipt(CHECKS/"active.display.json", pins["display"])
    meta = h["identity"]
    require(document["batch"] == "viewer" and document["hinge_sha256"] == pins["viewer_hinges"]
            and display["batch"] == "display" and display["hinge_sha256"] == pins["viewer_hinges"]
            and display["original_sha256"] == pins["viewer_routes"] == ORIGINAL
            and display["display_sha256"] == "caa0fb12c343f36e2134ef38ffbe37968a6aec8049bbb6e69aa0d077b4f4abbc"
            and display["scene"] == document["scene"] == meta["scene"] == source["scene"]
            and display["method"] == document["method"] == METHOD
            and document["method"] == meta["method"] == source["method"] == W._method_sha(source["scene"], inventory)
            and meta["variant"] == "working" and meta["mesh_manifest_sha256"] == source["manifest"]
            and meta["inventory_file_sha256"] == source["inventory_sha256"]
            and meta["inventory_sha256"] == G._sha(inventory) and meta["parents"] == inventory["parents"]
            and meta["motion_sha256"] == motion_sources.file_sha(W.MOTION_FILE)
            and meta["counts"] == source["counts"] and meta["pair_sets"] == source["pair_sets"]
            and meta["mesh_allowance_mm"] == inventory["mesh_allowance_mm"]
            and meta["parent_receipt_sha256"] == pins["parent_receipt"]
            and meta["moving_curve"] == "G1 tangent arcs through dual midpoints, straight clamps, 0.002 mm maximum chord sag."
            and meta["sweep_software"] == pins["sweep_software"]
            and set(meta["sweep_software"]) == {"guard.py","production.py","sweep.py","operate.py"}
            and meta["plate_curl_mm"] == 2.2 and meta["evidence"] == G.EVIDENCE and meta["limits"] == LIMITS
            and meta["skeleton_sha256"] == SKELETON and meta["targets_mm"] == GAPS
            and meta["wire_stamp"] == source["wires"] and meta["wire_files"] == WIRES and
            meta["guard_sha256"] == motion_sources.file_sha(Path(G.__file__)) and
            meta["sources_sha256"] == inventory["sources_sha256"] and not motion_sources.changed(meta["sources_sha256"])
            and meta["counts"] == dict(parts=416, bodies=112, looms=25, flexible=15, multi=5010, hinges=20,
                                      hinge_pairs=820, factory_exemptions=50)
            and set(h["hinges"]) == set(P.JOINTS) and
            all(clear_span(v) for v in h["hinges"].values()), "Round OK guard does not match this hand")
    # The earlier approach passes at exact timing but misses when the thumb lags.
    # Preserve that result solely as a negative control. It must never become a playable knot.
    old = document["checks"]["near_ok>round_ok"]
    hit = old["signed"]["-1"]["stages"][1]["contact"]
    near = {j:v*.9 for j,v in poses["round_ok"].items()}
    require(set(document["checks"]) == {"neutral>open", "neutral>near_ok", "open>near_ok", "near_ok>round_ok"}
            and old["q0"] == near and old["q1"] == poses["round_ok"] and old["pad"] == "index"
            and old["synchronized"]["accepted"] is True and old["passed"] is False
            and old["signed"]["-1"]["stages"][1]["state"] == "blocked"
            and old["signed"]["-1"]["stages"][1]["cause"] == "contact"
            and hit["gap_mm"] == 0 and hit["t"] == 1 and set(hit["pair"]) ==
                {"plate_index_dip_cup","thumb_ip_pad"}, "lost negative timing control")
    terminal = display["checks"]["ready_ok>round_ok"]
    held = {j:poses["round_ok"][j] if j.startswith("thumb_") else near[j] for j in P.JOINTS}
    require(terminal["q0"] == held and held != near and terminal["q1"] == poses["round_ok"]
            and set(display["checks"]) == {"ready_ok>round_ok", *(a+">ready_ok" for a in DISPLAY_STARTS)},
            "different display staging")
    positions = poses | {"ready_ok": terminal["q0"]}
    for doc, entry, q in ((document,"near_ok",near), (display,"ready_ok",held)):
        require(set(doc["controls"]) == {entry+">round_ok"}, "lost no-permission control")
        control = doc["controls"][entry+">round_ok"]
        guard = control["guard"]
        require(control["q0"] == q and control["q1"] == positions["round_ok"]
                and guard["verdict"] == "blocked" and guard["accepted"] is False
                and guard["motor_approval"] is False and guard["meets"] == [None, None]
                and guard["scene_sha256"] == source["scene"] and guard["skeleton_sha256"] == SKELETON
                and guard["parts_checked"] == 416 and guard["reasons"], "invalid negative control")
    program, manifest = _program(poses, source, pins, meta)
    require(program["positions"]["ready_ok"] == held and program["positions"]["near_ok"] == near,
            "unregistered Round OK knot")
    checked = _signed_edges(program, manifest, {"viewer":document,"display":display})
    return _attach(program, checked, native)


def samples(paths):
    for path in paths:
        for reverse in (False, True):
            w = path["waypoints"]
            if reverse:
                w = [dict(k, s=round(1.-k["s"],5) if "native_id" in path["guard"] else 1.-k["s"]) for k in w[::-1]]
            for s in sorted({.0,.25,.5,.75,.95,1.,*(k["s"] for k in w)}):
                a,b = next((a,b) for a,b in zip(w,w[1:]) if a["s"] <= s <= b["s"])
                t = (s-a["s"])/(b["s"]-a["s"])
                yield dict(start=w[0]["name"], end=w[-1]["name"], fan=path["fan"], s=s,
                           q=[x if t==0. else y if t==1. else x+t*(y-x) for x,y in zip(a["q"],b["q"])])


def approved(manifest):
    from tools.working_hand import motion_reader as W
    poses, pins = endpoints(), release()
    source = identity(manifest, pins)
    table = native_table()
    approved = W.allowlist()
    valid_hinges(approved, source)
    paths = program_paths(poses, source, pins, native_paths(table, approved, source))
    require(len(paths) == len({row["id"] for row in paths}), "duplicate route")
    require(len(paths) == pins["cleared"] == 56 and sum("native_id" in p["guard"] for p in paths) == 44
            and {p["id"] for p in paths if "native_id" not in p["guard"]} == DISPLAY_IDS
            and all(k["name"] != "near_ok" for p in paths for k in p["waypoints"]), "changed clearance dispositions")
    motion = dict(schema="hand20.r120l8.paths.v1", paths=paths, samples=list(samples(paths)),
                  summary=dict(total=len(paths), staged_pass=len(paths), native=44, display=12,
                               direct_total=44, direct_pass=34, direct_fail=10))
    return poses, motion, source
