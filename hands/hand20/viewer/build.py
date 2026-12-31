"""Pack HAND20 exports into one HTML file that opens from disk.

    python build.py --variant all --out output          (in hands/hand20)
    python viewer/build.py output viewer/hand20.html

EXPORTS holds mechanism/, balanced/, organic/ and mechanical/, each written by
build.py. Release mode refuses missing variants, diagnostic exports and any
part that does not arrive in the page. --draft accepts them and labels the page.
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import re
import sys
import time
import zlib
from importlib import import_module
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from mesh import Library, pack, read_stl, weld as mesh_weld  # noqa: E402

COVERS = ("balanced", "organic", "mechanical")
COVER_GROUPS = set(COVERS)
# The one hardware change a cover may make: Plate's shield needs longer guard screws.
SWAP_COVER, SWAP_NEEDS = "mechanical", "plate_shield"
SWAP_SCREWS = tuple(f"palm_guard_{i}_screw" for i in range(1, 5))
SWAP_BARE, SWAP_FITTED = ("ISO 14581 M2x6", 1.9), ("ISO 14581 M2x8", 3.9)
# Same joint names, different positions. The exports say which hand they are.
PROFILES = {None: ("handcad.skeleton", "notes.json"), "slim": ("slim.profile", "notes-slim.json")}
LAYERS = {"drive": "drive", "transmission": "drive", "electronics": "wiring"}
SCRIPTS = ("mesh.js", "stage.js", "soft.js", "hand.js", "wires.js", "rules.js", "app.js")
WIRE = re.compile(r"(^|_)(loom|wire|lead|loop|flex|ribbon)s?(_|$)")


class Rejected(ValueError):
    pass


class Report:
    """Release problems stop the build. A draft carries them into the page."""

    def __init__(self, draft: bool):
        self.draft, self.problems = draft, []

    def problem(self, text: str):
        if not self.draft:
            raise Rejected(text)
        if text not in self.problems:
            self.problems.append(text)


# ---- Reading exports

def load_exports(root: Path, report: Report) -> dict[str, dict]:
    found = {}
    manifests = [(p, json.loads(p.read_text())) for p in sorted(root.glob("*/manifest.json"))]
    for path, m in sorted(manifests, key=lambda x: x[1].get("pose") != "neutral"):
        # The full production Slim neutral has a known 412-part parent. A different
        # parent must never qualify by agreeing with a second, equally stale cover.
        if (m.get("variant") == "mechanism" and m.get("pose") == "neutral" and m.get("profile") == "slim"
                and m.get("profile_schema") and m.get("module") == "all" and
                m.get("skeleton_sha256") == "f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e"):
            if (len(m["parts"]) != 412 or hashlib.sha256(path.read_bytes()).hexdigest() !=
                    "39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816"):
                report.problem("the neutral mechanism differs from the production 412-part parent")
        if m.get("schema") != "hand20.export.v1" or m.get("units") != "mm":
            raise Rejected(f"{path}: not a hand20.export.v1 manifest in mm")
        if m["diagnostic"]:
            report.problem(f"{path.parent.name} is a diagnostic export")
        for error in m["errors"]:
            report.problem(f"{path.parent.name}: {error}")
        for row in m["parts"]:
            row["file"] = path.parent / row["stl"]
        # Skins and wires shaped for one pose are separate, unposeable snapshots.
        soft = [p for p in m["parts"] if p.get("pose_mode", "rigid") == "posed_world"
                and (p["group"] in COVER_GROUPS) == (m["variant"] != "mechanism")]
        key = m["variant"]
        if m["pose"] != "neutral" and soft:
            key, m["parts"] = f"{key}@{m['pose']}", soft
        elif m["pose"] != "neutral" and m["variant"] in found:
            continue
        # Drafts may arrive one module at a time. Merge them by variant.
        old = found.get(key)
        if old is None:
            found[key] = m
        elif not report.draft:
            raise Rejected(f"{path}: second export for {key}")
        else:
            seen = {p["name"] for p in old["parts"]}
            old["parts"] += [p for p in m["parts"] if p["name"] not in seen]
            old["modules"] += m["modules"]
    if not found:
        raise Rejected(f"no manifest.json one level below {root}")
    for name in ("mechanism", *COVERS):
        if name not in found:
            report.problem(f"{name} is not exported yet")
        elif not report.draft and found[name]["module"] != "all":
            raise Rejected(f"{name} covers only {found[name]['module']}")
    return found


def swapped_screws(name: str, shared: dict, base: dict, rows: list[dict]) -> list[str]:
    """The four guard screws, if this cover fits its documented longer ones. All four or none."""
    changed = [n for n in SWAP_SCREWS if n in shared and n in base and shared[n].get("sku") != base[n].get("sku")]
    if not changed:
        return []

    def fits(p, sku, grip):
        m = p["meta"]
        return (p.get("sku"), m.get("sku"), m.get("grip_mm")) == (sku, sku, grip)

    exact = (name == SWAP_COVER and tuple(changed) == SWAP_SCREWS and any(p["name"] == SWAP_NEEDS for p in rows)
             and all(fits(base[n], *SWAP_BARE) and fits(shared[n], *SWAP_FITTED)
                     and shared[n]["meta"].get("replaces") == SWAP_BARE[0]
                     and all(shared[n][k] == base[n][k] for k in ("link", "group", "process", "material", "pose_mode"))
                     and np.allclose(shared[n]["world_from_stl"], base[n]["world_from_stl"], atol=1e-9) for n in changed))
    return changed if exact else []


def split(found: dict[str, dict], report: Report) -> dict[str, list[dict]]:
    """One shared mechanism plus the parts each cover adds or replaces."""
    base = {p["name"]: p for p in found.get("mechanism", {"parts": []})["parts"]}
    if len(base) != len(found.get("mechanism", {"parts": []})["parts"]):
        raise Rejected("repeated mechanism part name")
    layers = {"mechanism": list(base.values())}
    for name in COVERS:
        if name not in found:
            continue
        rows = found[name]["parts"]
        shared = {p["name"]: p for p in rows if p["group"] not in COVER_GROUPS}
        if len({p["name"] for p in rows}) != len(rows):
            raise Rejected(f"{name} repeats a part name")
        swapped = swapped_screws(name, shared, base, rows)
        if shared.keys() != base.keys():
            report.problem(f"{name} carries a different mechanism part list")
        elif other := [n for n, p in shared.items() if n not in swapped and p["stl_sha256"] != base[n]["stl_sha256"]]:
            report.problem(f"{name} carries different mechanism geometry: {', '.join(sorted(other)[:4])}")
        # These meshes leave the cover layer after splitting. Check their bytes first.
        for n, p in shared.items():
            if n not in swapped and "file" in p and hashlib.sha256(p["file"].read_bytes()).hexdigest() != p["stl_sha256"]:
                raise Rejected(f"{name} shared part {n} does not match its manifest hash")
        for n in swapped:
            base[n]["without"] = name  # the bare screw leaves when this cover goes on
        layers[name] = [p for p in rows if p["group"] in COVER_GROUPS]
        if layers[name]:
            layers[name] += [shared[n] for n in swapped]
        else:
            report.problem(f"{name} has no cover parts")
            del layers[name]
            continue
        if any(p.get("pose_mode", "rigid") == "posed_world" for p in layers[name]) and found[name]["pose"] != "neutral":
            raise Rejected(f"{name} must be exported in the neutral pose first")
    for key, m in found.items():
        if "@" in key and key.split("@")[0] in layers:
            layers[key] = m["parts"]
    return layers


# ---- Kinematics and part roles

def skeleton_data(sk, found, report) -> dict:
    digest = hashlib.sha256(json.dumps(sk.CONFIG, sort_keys=True).encode()).hexdigest()
    for name, m in found.items():
        if m["skeleton_sha256"] != digest:
            report.problem(f"{name} was exported with another skeleton.json")
        for link, t in sk.frames(m["joint_degrees"]).items():
            if not np.allclose(t, m["world_from_body"][link], atol=1e-6):
                report.problem(f"{name}: {link} frame disagrees with the skeleton")
                break
    return pack_skeleton(sk, sk.POSES)


def pack_skeleton(sk, poses, *, exact=False) -> dict:
    # Caller must first establish the neutral export and the model's identity.
    matrix = (lambda m: np.asarray(m).T.ravel().tolist()) if exact else columns
    neutral = sk.frames()
    rows = []
    for j in sk.joints():
        drive = np.linalg.inv(neutral[j.parent]) @ sk.drive_frame(j.name)
        rows.append(dict(name=j.name, digit=j.digit, parent=j.parent, origin=matrix(j.origin),
                         axis=list(j.axis), limits=list(j.limits), drive=matrix(drive)))
    # Python results travel with the page so the browser can check its own copy.
    check = {name: {d: t.round(5).tolist() for d, t in sk.tips(pose).items()} for name, pose in poses.items()}
    frames = {name: [np.asarray(t)[:3].T.ravel().round(5).tolist() for t in sk.frames(pose).values()]
              for name, pose in poses.items()}
    return dict(joints=rows, poses=poses, digits=list(sk.DIGITS), tips=check, frames=frames,
                links=list(neutral), lengths={d: list(sk.lengths(d)) for d in sk.DIGITS}, **coupling(sk))


def coupling(sk) -> dict:
    """Numbers behind feasible_pose() and Python answers to test the browser's copy."""
    if not hasattr(sk, "curl_gaps"):
        return {}
    from slim.architecture import motion_guard
    c, part = sk.CONFIG, sk.CONFIG["interface"]
    m_hi, p_hi, d_hi = c["finger_limits"]["mcp"][1], c["finger_limits"]["pip"][1], c["finger_limits"]["dip"][1]
    rules = dict(neighbours=list(zip(sk.FINGERS, sk.FINGERS[1:])), fingers=dict.fromkeys(sk.FINGERS, 1),
                 stack=list(sk.drive_stack()), radius=part["motor_diameter"] / 2, back=c["spread_offset"],
                 tip_allowance=part["tip_allowance"], seat=part["seat_radius"],
                 seat_z=[part["seat_x"][0] - .5, part["stator_ear_x"][1]],
                 hinge=sk._HINGE_R, bone=sk._BONE_R, tip=sk._TIP_R, tip_half_x=sk._TIP_HALF_X,
                 seat_half_x=sk._SEAT_HALF_X, root_end=list(sk._ROOT_END), margin=0.4, **c["spread_plan"],
                 plate_curl_gap=motion_guard.PLATE_CURL_GAP,
                 mcp_top=m_hi, pip_top=p_hi, dip_top=d_hi, derate=c["finger_limits"]["pip_derate"])
    joints, rng = sk.joints(), np.random.default_rng(20)
    tests = [sk.pose(p) for p in sk.POSES]
    tests += [sk.pose({f"{f}_mcp": m_hi, f"{f}_pip": p_hi, f"{f}_dip": d_hi}) for f in sk.FINGERS]
    tests += [sk.pose(p) for p in (
        {"little_mcp": 95, "little_pip": 110}, {"little_mcp": 70, "little_pip": 110, "little_dip": 80},
        {"index_spread": 2, "middle_spread": -7}, {"ring_spread": 8, "little_spread": -3, "little_pip": 40},
        {"thumb_opposition": 40, "thumb_cmc": 0}, {"thumb_opposition": 55, "thumb_cmc": 5.5},
        {f"{f}_{j}": v for f in sk.FINGERS for j, v in (("mcp", 95), ("pip", 55), ("dip", 40))})]
    for k in range(30):
        # Half of these reach the limits, half stay close to a named pose.
        far = {j.name: rng.uniform(*j.limits) for j in joints}
        near = tests[k % len(sk.POSES)]
        tests.append({n: round(float(far[n] if k % 2 else .75 * near[n] + .25 * far[n]), 2) for n in far})
    apart, rows = set(rules["neighbours"]), []
    for q in tests:
        try:
            fit = [round(v, 6) for v in sk.feasible_pose(q).values()]
        except ValueError:
            fit = None
        drives = min(g for (a, b), g in sk.drive_gaps(q).items()
                     if (a.split("_")[0], b.split("_")[0]) not in apart and (a, b) not in sk._NEXT)
        rows.append([list(q.values()), [round(g, 6) for g in sk.finger_gaps(q).values()], round(drives, 6), fit,
                     [round(g, 6) for g in sk.curl_gaps(q).values()], bool(sk.motion_warnings(q))])
    if hasattr(sk, "limit_cube_curl_report"):
        corners = {f: {k: round(float(v), 6) for k, v in row.items()} for f, row in sk.limit_cube_curl_report().items()}
    else:
        corners = {}
        for f in sk.FINGERS:
            q = {f"{f}_mcp": float(m_hi), f"{f}_pip": float(p_hi), f"{f}_dip": float(d_hi)}
            rep = sk.feasible_pose(q)
            corners[f] = dict(raw_curl_gap_mm=round(float(sk.curl_gaps(q)[f]), 6),
                              repaired_pip_deg=round(float(rep[f"{f}_pip"]), 6),
                              repaired_dip_deg=round(float(rep[f"{f}_dip"]), 6),
                              repaired_curl_gap_mm=round(float(sk.curl_gaps(rep)[f]), 6))
    # Fine for the bare hand, too far with Plate on: the index cup would sit in its own spread wires.
    folded = {"index_spread": -15., "index_mcp": 87., "index_pip": 110., "index_dip": 80.}
    if sk.motion_warnings(folded) or not motion_guard.plate_warnings(folded):
        raise Rejected("the example of the Plate curl rule no longer tells Plate from the bare hand")
    return dict(rules=rules, tests=rows, curl_corners=corners, plate_curl=dict(pose=folded))


def motion_data(sk, root: Path, waypoints_file: Path | None = None) -> dict | None:
    """Pack only the published verified staged paths from slim/reach/results/waypoints.json."""
    if not hasattr(sk, "curl_gaps"):
        return None
    table_path = waypoints_file or (root / "slim/reach/results/waypoints.json")
    if not table_path.is_file():
        if waypoints_file is not None:
            raise Rejected(f"{table_path}: waypoints file not found")
        return None
    try:
        from slim.reach import paths as rp
        table = rp.load_table(table_path, verify_endpoints=True)
    except Exception as exc:
        raise Rejected(f"{table_path}: {exc}") from exc
    raw_paths = table.get("paths") or []
    if not raw_paths:
        raise Rejected(f"{table_path}: no verified paths")
    packed = []
    for row in raw_paths:
        wps = row.get("waypoints") or []
        if len(wps) < 2:
            raise Rejected(f"{row.get('id')}: fewer than 2 waypoints")
        prev_s = -1.0
        clean_wps = []
        for w in wps:
            s = float(w["s"])
            if s < prev_s - 1e-9 or not 0.0 <= s <= 1.0:
                raise Rejected(f"{row.get('id')}: waypoints not monotonic in [0, 1]")
            q = [round(float(x), 5) for x in w["q_deg"]]
            if len(q) != len(sk.JOINTS):
                raise Rejected(f"{row.get('id')}: waypoint joint count mismatch")
            clean_wps.append(dict(s=round(s, 5), name=str(w["name"]), q=q))
            prev_s = s
        if clean_wps[0]["s"] > 1e-6 or clean_wps[-1]["s"] < 1.0 - 1e-6:
            raise Rejected(f"{row.get('id')}: waypoints must span 0 to 1")
        a, b = row["id"].split(">", 1)
        packed.append(dict(id=row["id"], fan=row.get("fan", "slim"),
                           start=a.replace("contact_", "pinch_"),
                           end=b.replace("contact_", "pinch_"),
                           waypoints=clean_wps))
    # staged_pass is only populated from an attached strict clearance audit, never assumed from len(packed).
    summary = dict(total=len(packed), staged_pass=None, direct_fail=None, direct_pass=None)
    direct_path = table_path.parent / "direct.json"
    key_path = table_path.parent / "geometry.json"
    if direct_path.is_file() and key_path.is_file():
        direct, solved = json.loads(direct_path.read_text()), json.loads(key_path.read_text())
        # Counts are quoted only from a report on these same moves and this same geometry.
        if (isinstance(direct, list) and all(isinstance(r, dict) and type(r.get("ok")) is bool for r in direct)
                and [r.get("id") for r in direct] == [p["id"] for p in packed]
                and solved.get("key") and solved["key"] == table.get("geometry_key")):
            summary["direct_pass"] = sum(1 for r in direct if r.get("ok"))
            summary["direct_fail"] = len(direct) - summary["direct_pass"]
    # Python FK samples across multiple paths, directions and timestamps for browser parity checks.
    samples = []
    probe_ids = [
        ("open", "pinch_index", "slim", False),
        ("open", "pinch_little", "slim", False),
        ("open", "fist", "slim", False),
        ("rest", "pinch_middle", "slim", False),
        ("pinch_little", "open", "slim", True),
        ("fist", "rest", "slim", True),
        ("open", "hero", "slim", False),
        ("open", "pinch_little", "personal", False),
    ]
    for start, end, fan, _ in probe_ids:
        try:
            path = rp.get_path(start, end, fan=fan, table=table)
        except KeyError:
            continue
        for s in (0.0, 0.25, 0.5, 0.75, 0.9, 1.0):
            q = rp.sample(path, s)
            tips = {d: t.round(5).tolist() for d, t in sk.tips(q).items()}
            samples.append(dict(start=start, end=end, fan=fan, s=s,
                                q=[round(float(q[j]), 5) for j in sk.JOINTS], tips=tips))
    return dict(schema=table["schema"], geometry_key=table.get("geometry_key"),
                summary=summary, paths=packed, samples=samples)


def audited(entry: dict, need: dict, pads: dict) -> dict:
    """What the page shows of one audit result. `gap` names the pair that broke its target."""
    out = dict(verdict=entry["verdict"], cause=entry.get("cause"), waypoints_sha256=entry["waypoints_sha256"])
    tight = entry.get("smallest_sampled_gap") or {}
    if entry["verdict"] == "clear":
        met = {f: pads[f] for f in entry.get("meets") or () if f in pads}
        return dict(out, **({"pads": met} if met else {}))
    short = sorted((row["gap_mm"] / need[kind], kind) for kind, row in tight.items() if row["gap_mm"] < need.get(kind, 0))
    if short:
        row, kind = tight[short[0][1]], short[0][1]
        out["gap"] = dict(mm=round(row["gap_mm"], 3), target=need[kind], pair=list(row["pair"]),
                          apart=all("no contact found" in r for r in entry.get("reasons") or ("",)))
    return out


def complete(entry: dict, need: dict) -> bool:
    """A clear result must carry its evidence: samples, no reasons, and wire and rigid gaps on target."""
    tight = entry.get("smallest_sampled_gap") or {}
    return (entry.get("samples", 0) > 0 and not entry.get("reasons") and not entry.get("cause")
            and {"rigid", "loom"} <= tight.keys() <= need.keys()
            and all(row["gap_mm"] >= need[kind] for kind, row in tight.items()))


def audit_problem(motion: dict | None, why: str) -> str:
    """Why a release may not ship these moves, or "". Every route needs its own current result."""
    if motion is None:
        return "the staged moves are missing"
    if why:
        return f"the motion audit is not for this hand: {why}"
    if open_ := sorted(p["id"] for p in motion["paths"] if "guard" not in p):
        return f"{len(open_)} of {len(motion['paths'])} staged moves have no result in the motion audit: {', '.join(open_[:4])}"
    return ""


def guard_motion(motion: dict, found: dict, layers: dict) -> str:
    """Attach `slim.architecture.motion_guard` results to the paths they were made for.

    A path gets a clear `guard` entry only when the list covers this skeleton, every packed
    mechanism part, the packed Plate export, the wire shapes the page moves and these
    exact waypoints. Returns why none was attached, or "". Without an entry the page says
    "Not checked" and does not play the move, and `audit_problem` stops a release.

    Each route stands alone. One solved again since the audit has no result, old or new,
    and is listed in summary["rerouted"]. On an unchanged route a refusal is kept even when
    parts have changed since, so a stale export never makes a refused move playable.
    """
    try:
        from slim.architecture import motion_guard as G
    except ImportError:
        return "motion_guard is not installed"
    try:
        from slim.reach import paths as rp
        from slim.wiring import shapes
        listed, pins = G.allowlist(), G.pinned()["parts"]
        need, moves, rerouted = listed["required_gap_mm"], {}, []
        table = {row["id"]: row for row in rp.load_table()["paths"]}
        for path in motion["paths"]:
            entry, row = listed["moves"].get(path["id"]), table.get(path["id"])
            if entry is None or (entry["verdict"] == "clear" and not complete(entry, need)):
                continue
            if (row is None or entry["waypoints_sha256"] != G._waypoint_sha(row)
                    or [[round(float(x), 5) for x in w["q_deg"]] for w in row["waypoints"]] != [w["q"] for w in path["waypoints"]]):
                rerouted.append(path["id"])
                path["newer"] = True
                continue
            moves[path["id"]] = entry
        # How near the soft pads come at each pinch, from moves that meet that finger alone.
        pads = {}
        for path in motion["paths"]:
            entry = moves.get(path["id"], {})
            meets, row = [f for f in entry.get("meets") or () if f], (entry.get("smallest_sampled_gap") or {}).get("pads")
            if entry.get("verdict") == "clear" and len(meets) == 1 and row:
                pads.setdefault(path["fan"], {}).setdefault(meets[0], round(row["gap_mm"], 3))
        entries = {k: audited(m, need, pads.get(table[k].get("fan", "slim"), {})) for k, m in moves.items()}
    except (ValueError, KeyError, TypeError, AttributeError, OSError) as exc:  # SceneError is a ValueError
        return f"{type(exc).__name__}: {exc}"
    motion["summary"]["rerouted"] = rerouted
    try:
        why = stale_scene(G, shapes, listed, pins, found, layers)
        if not why:
            # The module's own reader has the last word on every move called clear.
            bare = lambda name: name.removesuffix("+fan")  # noqa: E731
            for path in motion["paths"]:
                if entries.get(path["id"], {}).get("verdict") == "clear":
                    G.staged_move(bare(path["start"]), bare(path["end"]), fan=path["fan"])
    except (ValueError, KeyError, TypeError, AttributeError, OSError) as exc:
        why = f"{type(exc).__name__}: {exc}"
    for path in motion["paths"]:
        entry = entries.get(path["id"])
        if entry and (entry["verdict"] != "clear" or not why):
            path["guard"] = entry
    motion["summary"]["staged_pass"] = sum(
        1 for p in motion["paths"] if p.get("guard", {}).get("verdict") == "clear"
    )
    return why or ("" if any(m["verdict"] == "clear" for m in entries.values()) else "no packed path is on the list")


def stale_scene(G, shapes, listed, pins, found, layers) -> str:
    """Why the packed parts are not the audited ones, or ""."""
    plate = found.get("mechanical")
    if not plate or plate["module"] != "all" or plate["pose"] != "neutral" or plate["diagnostic"] or plate["errors"]:
        return "no complete neutral Plate export to compare"
    # A bare guard screw that Plate replaces is judged by Plate's own screw, which is in the scene.
    for label, rows in (("Plate", plate["parts"]), ("mechanism", [p for p in layers["mechanism"] if "without" not in p])):
        packed = G.inventory(dict(parts=rows))
        if changed := sorted(n for n, v in packed.items() if list(v) != list(pins.get(n, ()))):
            return f"{len(changed)} {label} parts differ from the audited export: {', '.join(changed[:7])}"
    if len(plate["parts"]) != len(pins):
        return "Plate parts differ from the audited export"
    # The digest motion_guard.Guard gives the scene it loaded, wire shapes included.
    scene = [[p["name"], p["link"], p["stl_sha256"], np.round(np.array(p["world_from_stl"], float), 9).tolist()]
             for p in plate["parts"]] + [G._sha(Path(shapes.SHAPES).read_bytes())]
    if G._sha([G.profile_sha(), scene]) != listed["scene_sha256"]:
        return "placements or wire shapes differ from the audited scene"
    return ""


def columns(t) -> list[float]:
    return [round(float(x), 7) for x in np.asarray(t).T.ravel()]


def points(row) -> np.ndarray:
    """Every corner in link coordinates."""
    t = np.array(row["body_from_stl"])
    return row["soup"].reshape(-1, 3) @ t[:3, :3].T + t[:3, 3]


def stack_roles(rows, sk) -> None:
    """Which joint a part belongs to, and where it sits along that drive axis."""
    neutral = sk.frames()
    frames = {j.name: (j.parent, j.child, sk.drive_frame(j.name)) for j in sk.joints()}
    for row in rows:
        name = row["name"]
        joint = row["meta"].get("joint") or next((j for j in frames if name.startswith(j + "_")), None)
        role = None
        if joint in frames:
            for word, tag in (("rotor_screw", "rotor_screw"), ("ear_screw", "ear_screw"),
                              ("adapter", "adapter"), ("_stator", "stator"), ("_rotor", "rotor"),
                              ("contacts", "contacts")):
                if word in name:
                    role = tag
                    break
        row["stack"] = [[joint, role]] if role else []
        if role or row["group"] in COVER_GROUPS | {"drive", "transmission", "electronics"}:
            continue
        # Structure: find metal on the seat plane or on the moving arm plane.
        world = points(row) @ neutral[row["link"]][:3, :3].T + neutral[row["link"]][:3, 3]
        for joint, (parent, child, frame) in frames.items():
            if row["link"] not in (parent, child):
                continue
            local = (world - frame[:3, 3]) @ frame[:3, :3]
            radius = np.hypot(local[:, 1], local[:, 2])
            if row["link"] == child and ((radius < 6.7) & (abs(local[:, 0] - 11.1) < 1.65)).any():
                row["stack"].append([joint, "arm"])
            elif row["link"] == parent and (
                    (radius < 9.7) & (radius > 8.1) & (abs(local[:, 0] - 0.75) < 0.05)).any():
                row["stack"].append([joint, "seat"])


def bends(row, sk) -> list[str] | None:
    """Joints that must stay where they were for this wire to keep its shape."""
    meta, chains = row["meta"], {j.name: j for j in sk.joints()}
    if row["group"] != "electronics":
        return None
    role = meta.get("role")
    if role in ("rear tap", "passive bench interposer", "saddle tie", "wrist", "digit"):
        return None
    if role == "loom":
        crosses = meta.get("crosses")
        return [crosses] if crosses in chains else []
    if not (meta.get("deformable") or row.get("pose_mode", "rigid") == "posed_world" or WIRE.search(row["name"])):
        return None
    if meta.get("destination") in chains and "source" in meta:
        return [meta["source"]] if meta["source"] in chains else []
    digit = meta.get("digit") or next((d for d in sk.DIGITS if re.search(rf"(^|_){d}(_|$)", row["name"])), None)
    if row["link"] == "palm" and digit is None:
        return []
    digit = digit or chains[row["link"]].digit
    return [k for k, j in chains.items() if j.digit == digit and row["link"] in (k, j.parent)]


def reach(row, sk) -> float:
    """Share of a cover part lying over bones other than its own or a neighbour's."""
    neutral, segments = sk.frames(), []
    chains = {j.name: j for j in sk.joints()}
    tips = sk.tips()
    for name, j in chains.items():
        after = [k for k in chains.values() if k.parent == name]
        end = neutral[after[0].child][:3, 3] if after else tips[j.digit]
        segments.append((name, neutral[name][:3, 3], end))
        if j.parent == "palm":
            segments.append(("palm", np.array([neutral[name][0, 3] * .6, 0, 0]), neutral[name][:3, 3]))
    t = neutral[row["link"]]
    p = points(row)[:: max(1, len(row["soup"]) * 3 // 4000)] @ t[:3, :3].T + t[:3, 3]
    distance = []
    for _, a, b in segments:
        u = np.clip((p - a) @ (b - a) / max((b - a) @ (b - a), 1e-9), 0, 1)
        distance.append(np.linalg.norm(p - a - u[:, None] * (b - a), axis=1))
    nearest = np.argmin(distance, axis=0)
    own = {row["link"]} | {k for k, j in chains.items() if j.parent == row["link"]}
    if row["link"] in chains:
        own.add(chains[row["link"]].parent)
    if row["link"] == "palm":
        # Palm covers legitimately surround the first two joints of each digit.
        own |= {k for k, j in chains.items() if j.parent in own}
    return float(np.mean([segments[i][0] not in own for i in nearest]))


# ---- Appearance and the parts list

# A builder may name the finish itself, with the words render/ uses.
ASKED = dict(knit="knit", twill="twill", silicone="skin", paint="shell", nail="nail", pivot_dark="dark",
             pad="soft", grip="grip")


def finish(row, profile=None, *, mode="white") -> str:
    """How a part is shaded. A Slim cover is judged by its outer material alone.

    Its notes describe a finish and its liner is inside, so neither may draw dots or yarn:
    Slim models the dots it has. The earlier hand's notes still name zones to shade.
    """
    if mode not in ("white", "engineering"):
        raise Rejected("unknown material mode")
    if mode == "white" and row["group"] not in COVER_GROUPS and row.get("name") in _white_structure_names():
        return "present"
    if row["group"] in COVER_GROUPS and row["meta"].get("render") in ASKED:
        return ASKED[row["meta"]["render"]]
    text = f"{row['material']} {row['meta'].get('finish', '')}".lower()
    if profile == "slim" and row["group"] in COVER_GROUPS:
        text = re.split(r"\b(?:on|over|lined with|backed by|with)\b", row["material"].lower())[0]
    rgb = np.array(list(bytes.fromhex(row["color"][1:])))
    dark = rgb.mean() < 90
    if row["group"] in COVER_GROUPS and not dark:
        # A skin whose finish notes mention its nails is still a skin.
        if re.search(r"nail", f"{row['name']} {row['material']}", re.I):
            return "nail"
        if re.search(r"dots? on (the )?(pad|tip|thenar)", text):
            return "dip" if row["process"] == "cast" or "silicone" in text else "knit"
        if re.search(r"grip dot|silicone dot|rubber dot|dotted|micro.?dot|grip.?knit", text):
            return "grip"
        if re.search(r"knit|fabric|textile|microfib|jersey|nylon.*spandex", text) or row["process"] == "textile":
            return "knit" if row["group"] == "balanced" else "twill"
        if re.search(r"silicone|tpe|tpu|elastomer|rubber|foam", text) or row["process"] == "cast":
            return "skin" if row["group"] == "organic" else "soft"
        if re.search(r"steel|brass|bronze|alumin", text):
            return "metal"
        return "shell" if rgb.min() > 200 else "soft"
    if re.search(r"tpu|tpe|silicone|rubber|elastomer|foam", text):
        return "soft"
    if row["color"].upper() == "#B8935A" or re.search(r"brass|bronze|copper", text):
        return "bronze"
    if re.search(r"steel|sus|alumin|7075|6061|titan", text):
        return "dark" if dark else "metal"
    if re.search(r"polyimide|flex|fep|ptfe|wire|cable|loom", text):
        return "flex"
    return "structure" if dark else "plastic"


def oval(x, y, cx, cy, rx, ry, degrees=0., power=2.1):
    """Millimetres inside a rounded oval, negative outside."""
    a = np.radians(degrees)
    u, v = (x - cx) * np.cos(a) + (y - cy) * np.sin(a), (y - cy) * np.cos(a) - (x - cx) * np.sin(a)
    return (1 - (np.abs(u / rx) ** power + np.abs(v / ry) ** power) ** (1 / power)) * min(rx, ry)


def grip_zone(row, pose, sk):
    """Where the knit carries grip dots: fingertip pads, thenar and heel, palm side only.

    Same ovals as render/materials.py. A finish, never an outline or a part.
    """
    frames, base = sk.frames(pose), sk.frames()
    world = np.array(row["world_from_stl"])

    def paint(points, normals):
        p, n = points @ world[:3, :3].T + world[:3, 3], normals @ world[:3, :3].T
        best = np.full(len(p), -9.)

        def add(frame, depth, *shape):
            nonlocal best
            q, m = (p - frame[:3, 3]) @ frame[:3, :3], n @ frame[:3, :3]
            inside = np.where(np.abs(q[:, 2]) < depth, oval(q[:, 0], q[:, 1], *shape), -9.)
            best = np.maximum(best, np.where(m[:, 2] < -.2, inside, -9.))

        for d in sk.DIGITS:
            last, tip = [j.name for j in sk.joints() if j.digit == d][-1], sk.lengths(d)[2]
            rx, at = (11.5, .52) if d == "thumb" else (10.5, .55)
            add(frames[last], 16, 0, at * tip, rx, .46 * tip, 0, 2.4)
        root, knuckle = base["thumb_opposition"][:3, 3], base["thumb_mcp"][:3, 3]
        lean = np.degrees(np.arctan2(knuckle[1] - root[1], knuckle[0] - root[0])) - 90
        centre = (root + knuckle) / 2 + [9, -1, 0]
        add(np.eye(4), 34, centre[0], centre[1], 14.5, 29, .8 * lean)
        add(np.eye(4), 34, .62 * base["little_mcp"][0, 3], 41, 14.5, 31, 7)
        return np.clip(best / 1.6 * 127 + 128, 0, 255).astype(np.int64)
    return paint


def words(name: str) -> str:
    text = name.replace("_", " ").strip()
    text = re.sub(r"\b(pip|dip|mcp|cmc|ip|pcb)\b", lambda m: m[0].upper(), text)
    return text[:1].upper() + text[1:]


def generic(name: str, sk) -> str:
    """Part family: the name without its joint, digit or instance number."""
    for token in (*sorted(sk.JOINTS, key=len, reverse=True), *sk.DIGITS):
        name = re.sub(rf"(^|_){token}(?=_|$)", "", name)
    return re.sub(r"_?\d+$|_\d+(?=_)", "", name).strip("_") or name


def bill(layers, sk) -> list[dict]:
    """Rows a person would order or print. Sub-shapes stay with their purchase."""
    rows, index = [], {}
    names = {p["name"]: p for layer, parts in layers.items() if "@" not in layer for p in parts}
    ordered = sorted(((layer, p) for layer, parts in layers.items() if "@" not in layer for p in parts),
                     key=lambda x: "included_in" in x[1]["meta"])
    for layer, p in ordered:
        host = names.get(p["meta"].get("included_in"))
        if host is not None and "bom" in host:
            p["bom"] = host["bom"]
            continue
        family = generic(p["name"], sk)
        key = (layer, p.get("sku") or family, p["material"], p["process"], p["color"])
        if key not in index:
            index[key] = len(rows)
            title = "Mosrac J1506 drive" if p.get("sku") == "Mosrac J1506" else words(family)
            keep = ("finish", "thread", "length_mm", "drive", "mass_g", "manufacturer", "uncertainty",
                    "source", "ratio", "penetration_mm", "engagement_mm", "fasteners", "role")
            meta = {k: v for k, v in p["meta"].items() if k in keep and v not in (None, "")}
            if p.get("sku") == "Mosrac J1506":
                meta["mass_g"] = 26
            rows.append(dict(title=title, layer=layer, group=p["group"], sku=p.get("sku"),
                             material=p["material"], process=p["process"], color=p["color"],
                             quantity=0, meta=meta))
        p["bom"] = index[key]
        rows[index[key]]["quantity"] += p["quantity"]
        if "without" in p:  # so many of these leave with that cover
            fewer = rows[index[key]].setdefault("fewer", {})
            fewer[p["without"]] = fewer.get(p["without"], 0) + p["quantity"]
    for layer, parts in layers.items():
        for p in parts if "@" in layer else ():
            twin = names.get(p["name"])
            p["bom"] = twin["bom"] if twin and "bom" in twin else 0
    order = {g: i for i, g in enumerate(("drive", "transmission", "finger", "thumb", "palm", "electronics", *COVERS))}
    rank = sorted(range(len(rows)), key=lambda i: (order[rows[i]["group"]], -rows[i]["quantity"], rows[i]["title"]))
    place = {old: new for new, old in enumerate(rank)}
    for parts in layers.values():
        for p in parts:
            p["bom"] = place[p["bom"]]
    return [rows[i] for i in rank]


# ---- Geometry and page

def wire_rig_data(sk, root: Path, layers: dict, motion: dict | None, *, verified_poses=None) -> tuple[dict | None, str | None, dict[str, int]]:
    """Pack the 15 moving crossing bundles from slim/wiring/shapes.npz for live JS evaluation."""
    if not hasattr(sk, "curl_gaps"):
        return None, None, {}
    shapes_path = root / "slim/wiring/shapes.npz"
    if not shapes_path.is_file():
        return None, None, {}
    mech = layers.get("mechanism", [])
    crossing_names = {p["name"] for p in mech if p["group"] == "electronics" and p["meta"].get("crosses")}
    if not crossing_names:
        return None, None, {}
    from mesh import _planes, _zigzag
    from slim.wiring import feeds, routes, shapes
    data = shapes._data()
    bundles, raw, index_map = [], bytearray(), {}
    for digit in feeds.PORTS:
        chain = [j.name for j in routes.CHAIN[digit]]
        for a, b in zip(chain, chain[1:]):
            name = f"loom_{b}"
            if name not in crossing_names:
                continue
            ang = data[f"{a}.angles"]
            nod = data[f"{a}.nodes"]  # (K, 4, 44, 3)
            D = routes._relative(a, 10.0) @ np.linalg.inv(routes._relative(a, 0.0))
            ax = np.array([D[2, 1] - D[1, 2], D[0, 2] - D[2, 0], D[1, 0] - D[0, 1]]) / 2
            ax /= np.linalg.norm(ax)
            if not (abs(abs(ax[0]) - 1.0) < 1e-6 and np.hypot(ax[1], ax[2]) < 1e-6):
                raise Rejected(f"wire crossing {a}: unexpected carry axis {ax.tolist()}")
            lo = nod.min((0, 1, 2))
            step = max(float((nod.max((0, 1, 2)) - lo).max()), 1e-6) / 65535.0
            q = np.round((nod - lo) / step).astype(np.int64).reshape(-1, 3)
            if verified_poses is None:
                raw += _planes(_zigzag(q, 65536), 2)
            else:
                if nod.shape != (len(ang), 4, 44, 3) or not np.isfinite(nod).all() or not np.all(np.diff(ang) > 0):
                    raise Rejected("invalid moving wire controls for "+name)
                raw += np.ascontiguousarray(nod, dtype="<f8").tobytes()
            index_map[name] = len(bundles)
            bundles.append(dict(
                name=name, joint=a, axis=1 if ax[0] > 0 else -1,
                angles=ang.tolist() if verified_poses is not None else [round(float(x), 5) for x in ang],
                lo=[round(float(x), 5) for x in lo], step=step,
            ))
    if not bundles:
        return None, None, {}
    chunk = base64.b64encode(zlib.compress(bytes(raw), 9)).decode()

    # Independent Python world-space centerline checks across named, interior, midpoint, crossover & reverse poses.
    if verified_poses is not None:
        # Never consult the generic hand's waypoint or pose files for this working hand.
        check_poses = list(verified_poses.items())
    else:
        check_poses = [(pname, sk.pose(pname)) for pname in
                       ("neutral", "open", "hero", "rest", "fist", "pinch_index", "pinch_middle",
                        "pinch_ring", "pinch_little") if pname in sk.POSES]
    if motion and verified_poses is None:
        from slim.reach import paths as rp
        table = rp.load_table(root / "slim/reach/results/waypoints.json", verify_endpoints=True)
        for start, end, s_vals in (
            ("open", "pinch_little", (0.25, 0.5, 0.75)),
            ("open", "fist", (0.5,)),
            ("pinch_little", "open", (0.5,)),
            ("rest", "pinch_ring", (0.5,)),
        ):
            try:
                path = rp.get_path(start, end, fan="slim", table=table)
            except KeyError:
                continue
            for sv in s_vals:
                check_poses.append((f"{start}>{end}@{sv}", rp.sample(path, sv)))
    sample_nodes = (0, 1, 11, 22, 33, 44, 45)
    checks = []
    for label, qpose in check_poses:
        W = shapes.world(qpose, tails=True)
        pts = {}
        for b in bundles:
            arr = W[b["name"]][:, sample_nodes, :]  # (4, 7, 3)
            pts[b["name"]] = np.round(arr, 4).tolist()
        checks.append(dict(label=label, q=[float(qpose[j]) if verified_poses is not None else round(float(qpose[j]), 5) for j in sk.JOINTS],
                           nodes=list(sample_nodes), pts=pts))
    rig_spec = dict(od=float(routes.OD), end=float(shapes.END), bundles=bundles, checks=checks)
    if verified_poses is not None:
        rig_spec["curve"] = "g1-midpoint-v1"
    return rig_spec, chunk, index_map


def prune_posed_wires(layers: dict[str, list[dict]], sk, live_wires: dict[str, int]) -> None:
    """Keep only genuinely bending non-wireRig wires in posed mechanism@<pose> snapshots."""
    for key in [k for k in layers if k.startswith("mechanism@")]:
        kept = [p for p in layers[key] if bends(p, sk) and p["name"] not in live_wires]
        if kept:
            layers[key] = kept
        else:
            del layers[key]


DOT_TRIANGLES = 160


def _white_structure_names() -> frozenset[str]:
    """Authoritative structural warm-white part IDs from tools/white_finish/role_map.py."""
    root = str(HERE.parent)
    if root not in sys.path:
        sys.path.insert(0, root)
    from tools.white_finish.role_map import STRUCTURAL_WARM_WHITE
    return STRUCTURAL_WARM_WHITE


def geometry(layers, sk, budgets, poses, live_wires: dict[str, int] | None = None, *, codec=None) -> tuple[list, list, dict[str, str]]:
    meshes, parts, chunks = [], [], {}
    mesh_library = Library if codec is None else codec.Library
    encode = pack if codec is None else codec.pack
    live_wires = live_wires or {}
    white_names = _white_structure_names()
    neutral = sk.frames()
    drives = {j.name: sk.drive_frame(j.name) for j in sk.joints()}
    for layer, rows in layers.items():
        # Layers load on their own, so none may borrow a mesh from another.
        data, library, first = bytearray(), mesh_library(), len(meshes)
        cover = layer.split("@")[0] != "mechanism"
        dotted = any("dots" in p["name"] for p in rows)  # modelled dots replace drawn ones
        for p in rows:
            if layer == "mechanism" and p["name"] in live_wires:
                parts.append(dict(n=p["name"], y=layer, l=p["link"], g=p["group"], m=-1, b=p["bom"],
                                  lr=live_wires[p["name"]], t=None, c=p["color"], f=p["finish"],
                                  k=LAYERS.get(p["group"], "structure"), s=p["stack"], q=p["quantity"],
                                  d=[round(float(x), 1) for x in np.ptp(points(p), axis=0)]))
                continue
            body = np.array(p["body_from_stl"])
            joint = p["meta"].get("joint")
            hint = None
            if joint in drives:
                hint = np.linalg.inv(neutral[p["link"]] @ body) @ drives[joint]
            knit = p["finish"] in ("knit", "dip")
            own, t = library.add(p["soup"], body, hint, alone=knit)
            i = first + own
            if i == len(meshes):
                budget, crease = budgets["cover" if cover else "mechanism"], 32.
                f = p["finish"]
                if f == "nail":
                    # Nail faces bend under 25 degrees and rims start at 35, so the edge stays crisp.
                    crease = 28.
                elif f in ("skin", "knit", "dip", "twill", "grip"):
                    crease = 65.
                elif f == "shell":
                    crease = 44.
                if (dots := p["meta"].get("dots")) and "dots" in p["name"]:
                    # Grip dots are a millimetre across. Spend by the dome, not by the set.
                    budget, crease = min(budget, int(dots) * DOT_TRIANGLES), 65.
                zone = grip_zone(p, poses[layer], sk) if knit else None
                if knit and dotted:
                    zone = lambda points, _: np.zeros(len(points), np.int64)  # noqa: E731
                blob, info = encode(p["soup"], budget, crease, zone)
                info.update(chunk=layer, at=len(data), size=len(blob))
                data += blob
                meshes.append(info)
            world = np.array(p["world_from_stl"]) @ np.linalg.inv(body) @ t
            check_bounds(p, meshes[i], library.soups[own], world)
            wire = bends(p, sk)
            ws = 1 if (layer == "mechanism" and p["name"] in white_names) else 0
            parts.append(dict(n=p["name"], y=layer, **({} if wire is None else {"w": wire}), **({"x": p["without"]} if "without" in p else {}), **({"ws": 1, "ef": finish(p, mode="engineering")} if ws else {}), l=p["link"], g=p["group"], m=i, b=p["bom"],
                              t=codec.matrix(t) if codec is not None else (None if np.allclose(t, np.eye(4), atol=1e-7) else columns(t)),
                              c=p["color"], f="present" if ws else p["finish"], k=LAYERS.get(p["group"], "structure"),
                              s=p["stack"], q=p["quantity"],
                              d=[round(float(x), 1) for x in np.ptp(points(p), axis=0)]))
        packed = zlib.compress(bytes(data), 9)
        chunks[layer] = base64.b64encode(packed).decode()
    return meshes, parts, chunks


def within_ring(ring, points, slack=.05) -> bool:
    """Whether every point lies inside a closed wall, both seen along the bone (XZ)."""
    if len(ring) < 3 or not len(points):
        return False
    mid = ring[:, ::2].mean(0)
    (x, z), (px, pz) = (ring[:, ::2] - mid).T, (points[:, ::2] - mid).T
    turn = np.arctan2(z, x)
    if np.diff(np.sort(np.r_[turn, turn.min() + 2 * np.pi])).max() > np.pi / 4:
        return False  # the wall is not closed around its middle
    order = np.argsort(turn)
    wall = np.interp(np.arctan2(pz, px), turn[order], np.hypot(x, z)[order], period=2 * np.pi)
    return bool((np.hypot(px, pz) <= wall + slack).all())


def tip_box(v, f, tip) -> list:
    """The part of a one-piece skin past its last joint, as a box in that bone's frame that holds no other finger."""
    f = f[((np.abs(v[f][:, :, 0]) < 24) & (np.abs(v[f][:, :, 2]) < 24)).all(1)]
    past = v[f][:, :, 1] > 0
    at_cut = np.isin(np.arange(len(v)), f[past.any(1) & ~past.all(1)])
    f = f[past.all(1)]
    used, g = np.unique(f, return_inverse=True)
    u, g = v[used], g.reshape(-1, 3)
    link = coo_matrix((np.ones(2 * len(g)), (np.r_[g[:, 0], g[:, 1]], np.r_[g[:, 1], g[:, 2]])), shape=(len(u),) * 2)
    label = connected_components(link, directed=False)[1]
    mine = label == label[np.argmin(np.linalg.norm(u - tip, axis=1))]
    own, at_cut = u[mine], at_cut[used]
    lo, hi = own.min(0) - .5, own.max(0) + .5
    lo[1] = 0
    for k in np.unique(label):
        other = u[label == k]
        near = other[((other > lo) & (other < hi)).all(1)]
        # The inside face of the same finger lies within its outside. A neighbour only grazes one flank.
        above, below = other.min(0) >= own.min(0) - .05, other.max(0) <= own.max(0) + .05
        # Where the cut goes through both walls, their first whole triangles start at any height just past it.
        # So a lower start is fine only for a wall that lies inside the finger all the way round at the cut.
        above[1] |= within_ring(u[mine & at_cut], u[(label == k) & at_cut])
        if not len(near) or (above & below).all():
            continue
        if near[:, 0].min() > 0:
            hi[0] = min(hi[0], near[:, 0].min() - .02)
        else:
            lo[0] = max(lo[0], near[:, 0].max() + .02)
    if hi[0] < 9 or lo[0] > -9:
        raise Rejected("a fingertip cannot be shown alone, because another finger lies across it")
    return [lo.round(2).tolist(), hi.round(2).tolist()]


def _reject_nonfinite(token: str):
    raise ValueError(f"non-finite JSON constant {token!r}")


def _option_c_section(root: Path, sk, report: Report | None) -> dict | None:
    """Load and strictly validate Option C fingertip design-target sections (Y/Z in mm, null holes).

    Fails closed on digest mismatch, stale source (even with matching length), non-finite/NaN
    values, wrong digit/axes/units, or truncation. Never stretches or invents data across open DIP.
    """
    data_dir = root / "verification/fingertips/data"
    json_path = data_dir / "option_c_reference.json"
    csv_path = data_dir / "option_c_middle.csv"
    if not json_path.is_file():
        return None
    try:
        from verification.fingertips import option_c as oc
    except Exception as exc:
        if report is not None:
            report.problem(f"option_c reference loader unavailable: {exc}")
        return None

    if not csv_path.is_file():
        if report is not None:
            report.problem("option_c_middle.csv is missing alongside option_c_reference.json")
        return None

    actual_digests = {
        "option_c_reference.json": hashlib.sha256(json_path.read_bytes()).hexdigest(),
        "option_c_middle.csv": hashlib.sha256(csv_path.read_bytes()).hexdigest(),
    }
    if any(actual_digests[k] != v for k, v in oc.OPTION_C_DIGESTS.items()):
        if report is not None:
            report.problem("option_c reference digest mismatch (stale or modified source)")
        return None

    try:
        doc = json.loads(json_path.read_text(encoding="utf-8"), parse_constant=_reject_nonfinite)
    except Exception as exc:
        if report is not None:
            report.problem(f"option_c_reference.json invalid JSON: {exc}")
        return None

    if doc.get("schema") != "hand20.option_c_tip_reference.v1":
        if report is not None:
            report.problem(f"option_c_reference.json unexpected schema {doc.get('schema')!r}")
        return None

    frame = doc.get("frame") or {}
    axes_txt = str(frame.get("axes") or "")
    origin_txt = str(frame.get("origin") or "")
    if frame.get("units") != "mm" or "+Y distal" not in axes_txt or "+Z dorsal" not in axes_txt or "Y=0.0 mm" not in origin_txt:
        if report is not None:
            report.problem(f"option_c_reference.json frame/axes/units invalid: {frame!r}")
        return None

    prov = doc.get("provenance") or {}
    for key in ("c_params_sha256", "draft_py_sha256"):
        val = str(prov.get(key) or "")
        if not re.fullmatch(r"[0-9a-f]{64}", val):
            if report is not None:
                report.problem(f"option_c_reference.json missing or invalid provenance {key}")
            return None

    digits_doc = doc.get("digits") or {}
    out_digits = {}
    for digit in oc.OPTION_C_DIGITS:
        d_doc = digits_doc.get(digit)
        if not isinstance(d_doc, dict):
            if report is not None:
                report.problem(f"option_c_reference.json missing digit {digit!r}")
            return None
        if d_doc.get("digit", digit) != digit:
            if report is not None:
                report.problem(f"option_c_reference.json digit mismatch for {digit!r}")
            return None
        if not re.fullmatch(r"[0-9a-f]{64}", str(d_doc.get("study_mesh_sha256") or "")):
            if report is not None:
                report.problem(f"option_c_reference.json invalid study_mesh_sha256 for {digit!r}")
            return None
        stations = d_doc.get("stations") or []
        if len(stations) < 20:
            if report is not None:
                report.problem(f"option_c_reference.json truncated stations for {digit!r} ({len(stations)})")
            return None
        ys, ds, ps = [], [], []
        prev_y = -1e9
        for st in stations:
            y = st.get("y_mm")
            if not isinstance(y, (int, float)) or isinstance(y, bool) or not np.isfinite(y) or y < prev_y - 1e-9:
                if report is not None:
                    report.problem(f"option_c_reference.json invalid or non-monotonic y_mm in {digit!r}")
                return None
            prev_y = float(y)
            zd, zp = st.get("allx_z_dorsal_mm"), st.get("allx_z_palmar_mm")
            for val in (zd, zp):
                if val is not None and (not isinstance(val, (int, float)) or isinstance(val, bool) or not np.isfinite(val)):
                    if report is not None:
                        report.problem(f"option_c_reference.json non-finite Z sample in {digit!r}")
                    return None
            if zd is not None and zp is not None and float(zd) < float(zp) - 1e-6:
                if report is not None:
                    report.problem(f"option_c_reference.json inverted Z axis (dorsal < palmar) in {digit!r}")
                return None
            ys.append(round(float(y), 4))
            ds.append(None if zd is None else round(float(zd), 4))
            ps.append(None if zp is None else round(float(zp), 4))

        expected_l3 = float(sk.lengths(digit)[2])
        measured_l3 = float((d_doc.get("measured_from_study_mesh") or {}).get("L3_apex_y_mm", -1))
        if abs(ys[0]) > 0.05 or abs(ys[-1] - expected_l3) > 0.05 or abs(measured_l3 - expected_l3) > 0.05:
            if report is not None:
                report.problem(
                    f"option_c_reference.json {digit} spans {ys[0]:.3f}..{ys[-1]:.3f} mm "
                    f"(measured {measured_l3:.3f}), disagrees with active L3 ({expected_l3:.3f} mm)"
                )
            return None
        if sum(v is not None for v in ds) < 2 or sum(v is not None for v in ps) < 2:
            if report is not None:
                report.problem(f"option_c_reference.json {digit} has too few finite Z samples")
            return None
        out_digits[digit] = dict(length_mm=round(expected_l3, 3), y_mm=ys, dorsal_z_mm=ds, palmar_z_mm=ps)

    return dict(
        kind="option_c_design_target",
        label="Option C target (not CAD)",
        title="Selected Option C design target (Y/Z mm, not CAD)",
        schema=doc["schema"],
        units="mm",
        axes=dict(y="+Y distal (mm)", z="+Z dorsal (mm)"),
        digests=actual_digests,
        digit="middle",
        digits=out_digits,
    )


def approved_section(root: Path, sk=None, report: Report | None = None) -> dict | None:
    """Fingertip reference side section in its own DIP bone frame (Y distal, Z dorsal, mm).

    Prefers the verified Option C design-target reference when its active L3 matches the skeleton
    and all digests/axes/units/stations verify cleanly; otherwise falls back to historical Panel A
    middle.csv ONLY when its length matches the active skeleton. Fails closed on stale or invalid data.
    """
    if sk is None:
        from slim import profile as sk

    opt_c_path = root / "verification/fingertips/data/option_c_reference.json"
    hist_path = root / "verification/fingertips/data/middle.csv"
    expected_mid = float(sk.lengths("middle")[2])

    # If Option C reference exists and active middle L3 is not historical Panel A (~26.187), use Option C strictly.
    if opt_c_path.is_file() and abs(expected_mid - 26.187) > 0.05:
        return _option_c_section(root, sk, report)

    if not hist_path.is_file():
        return None
    rows = [r.split(",") for r in hist_path.read_text().split()[1:]]
    rows = [[float(x) for x in r[:3]] for r in rows]
    if len(rows) < 2 or any(not np.isfinite(v) for r in rows for v in r):
        if report is not None:
            report.problem(f"{hist_path.name}: middle fingertip section is empty or malformed")
        return None
    min_y, max_y = min(r[0] for r in rows), max(r[0] for r in rows)
    if abs(max_y - expected_mid) > 0.05 or min_y < -0.05 or min_y > 0.05:
        if report is not None:
            report.problem(
                f"{hist_path.name}: middle fingertip section spans {min_y:.3f}..{max_y:.3f} mm, "
                f"which disagrees with active middle L3 ({expected_mid:.3f} mm)"
            )
        return None
    rows = rows[:-12:5] + rows[-12:]
    return dict(
        kind="historical_panel_a",
        label="Approved outline",
        units="mm",
        axes=dict(y="+Y distal (mm)", z="+Z dorsal (mm)"),
        digit="middle",
        line=[[y, z] for y, z, _ in rows] + [[y, z] for y, _, z in rows[-2::-1]],
    )


def nail_frames(rows, sk, pose) -> dict:
    """Where each nail sits, faces and points sideways, on its own fingertip bone. For aiming the camera."""
    q = sk.pose(pose)
    frames, tips, out = sk.frames(q), sk.tips(q), {}
    soft = [p for p in rows if p["group"] in COVER_GROUPS and p.get("pose_mode") == "posed_world"]
    skin = max(soft, key=lambda p: np.ptp(points(p), axis=0).prod(), default=None)  # not the dots, which have more triangles
    welded = skin and mesh_weld(points(skin).reshape(-1, 3, 3))
    for p in rows:
        digit = next((d for d in sk.DIGITS if d in p["name"].split("_")), None)
        if p["finish"] != "nail" or digit is None:
            continue
        last = [j.name for j in sk.joints() if j.digit == digit][-1]
        to_last = np.linalg.inv(frames[last])
        v = points(p) @ (to_last @ frames[p["link"]])[:3, :3].T + (to_last @ frames[p["link"]])[:3, 3]
        tip = to_last[:3, :3] @ tips[digit] + to_last[:3, 3]
        c, along = (v.min(0) + v.max(0)) / 2, tip / np.linalg.norm(tip)
        out_ = np.linalg.svd(v - v.mean(0), full_matrices=False)[2][2]
        # Outward means away from the bone, which runs from the joint to the tip.
        out_ = out_ if out_ @ (c - along * (c @ along)) > 0 else -out_
        side = np.cross(along, out_)
        cut = {}
        if skin:
            to = to_last @ frames[skin["link"]]
            cut["b"] = tip_box(welded[0] @ to[:3, :3].T + to[:3, 3], welded[1], tip)
        out[digit] = dict(**cut, j=last, c=c.round(2).tolist(), n=out_.round(4).tolist(), s=(side / np.linalg.norm(side)).round(4).tolist())
    return out


def check_bounds(row, info, soup, world):
    """The placed instance must land where the CAD manifest says it is."""
    p = soup.reshape(-1, 3) @ world[:3, :3].T + world[:3, 3]
    error = np.abs(np.array([p.min(0), p.max(0)]) - row["bounds_mm"]).max()
    if error > 0.06:
        raise Rejected(f"{row['name']}: instance is {error:.3f} mm away from its manifest bounds")


def measured(rows) -> dict | None:
    if not rows:
        return None
    b = np.array([p["bounds_mm"] for p in rows])
    return dict(lo=b[:, 0].min(0).round(2).tolist(), hi=b[:, 1].max(0).round(2).tolist())


def inline(value) -> str:
    return json.dumps(value, separators=(",", ":"), allow_nan=False).replace("<", "\\u003c")


def page(spec, chunks, *, scripts=SCRIPTS) -> str:
    html = (HERE / "src/index.html").read_text()
    font = base64.b64encode((HERE / "vendor/instrument-sans.woff2").read_bytes()).decode()
    licenses = "\n\n".join(
        f"{title}\n\n{(HERE / 'vendor' / file).read_text().strip()}" for title, file in (
            ("three.js r187 and OrbitControls", "LICENSE-three.txt"),
            ("Instrument Sans", "LICENSE-instrument-sans.txt")))
    code = "\n".join((HERE / "src" / n).read_text() for n in scripts)
    fields = {
        "STYLE": (HERE / "src/style.css").read_text().replace("FONT_DATA", font),
        "LICENSES": licenses.replace("&", "&amp;").replace("<", "&lt;"),
        "THREE": (HERE / "vendor/three.min.js").read_text(),
        "SPEC": inline(spec),
        "CHUNKS": "\n".join(f'<script type="text/plain" id="geo-{k}">{v}</script>' for k, v in chunks.items()),
        "CODE": '(()=>{"use strict";\n' + code + "\n})()",
    }
    for name in ("THREE", "CODE"):
        if re.search(r"</script|<!--", fields[name], re.I):
            raise Rejected(f"{name} would close its script tag")
    return re.sub(r"\{\{(\w+)\}\}", lambda m: fields[m[1]], html)


def build(exports: Path, out: Path, root: Path, draft: bool, budgets: dict,
          notes_file: Path | None = None, waypoints_file: Path | None = None) -> dict:
    started = time.time()
    sys.path.insert(0, str(root))

    report = Report(draft)
    found = load_exports(exports, report)
    profiles = {m.get("profile") for m in found.values()}
    if len(profiles) != 1 or not profiles <= PROFILES.keys():
        raise Rejected(f"exports mix or use unknown profiles: {sorted(map(str, profiles))}")
    profile = profiles.pop()
    sk, default_notes = import_module(PROFILES[profile][0]), PROFILES[profile][1]
    notes_file = notes_file or HERE / default_notes
    layers = split(found, report)
    drives = sum(p["group"] == "drive" and p["process"] == "buy" for p in layers["mechanism"])
    if drives != 20:
        report.problem(f"expected 20 drives, found {drives}")
    groups = {p["group"] for p in layers["mechanism"]}
    for group in ("finger", "thumb", "palm", "drive", "electronics", *(() if profile else ("transmission",))):
        if group not in groups:
            report.problem(f"mechanism has no {group} parts")
    for rows in layers.values():
        for p in rows:
            raw = p["file"].read_bytes()
            if hashlib.sha256(raw).hexdigest() != p["stl_sha256"]:
                raise Rejected(f"{p['file']} does not match its manifest hash")
            p["soup"], p["finish"] = read_stl(p["file"]), finish(p, profile)
        stack_roles(rows, sk)
    kinematics = skeleton_data(sk, found, report)
    motion = motion_data(sk, root, waypoints_file)
    unguarded = "no staged paths"
    if motion is not None:
        unguarded = guard_motion(motion, found, layers)
        kinematics["motion"] = motion
    unaudited = audit_problem(motion, unguarded) if profile == "slim" else ""
    if unaudited:
        report.problem(unaudited)
    wire_rig, wire_chunk, live_wires = wire_rig_data(sk, root, layers, motion)
    prune_posed_wires(layers, sk, live_wires)
    parts_list = bill(layers, sk)
    meshes, parts, chunks = geometry(layers, sk, budgets, {k: found[k]["pose"] for k in layers}, live_wires)
    if wire_chunk is not None:
        chunks["wirerig"] = wire_chunk

    notes = json.loads(notes_file.read_text())
    if "extends" in notes:
        notes = json.loads((notes_file.parent / notes.pop("extends")).read_text()) | notes
    covers = {}
    for name in COVERS:
        if not layers.get(name):
            continue
        spans = {p["name"]: round(reach(p, sk), 3) for p in layers[name]}
        soft = any(p.get("pose_mode", "rigid") == "posed_world" for p in layers[name])
        fixed = [n for n, share in spans.items() if share > 0.08]
        # Rigid shells follow the joints. A skin only exists in poses it was rebuilt for.
        sets = {"neutral": name, **{k.split("@")[1]: k for k in layers if k.startswith(name + "@")}}
        covers[name] = dict(poseable=not fixed and not soft, spanning=fixed, sets=sets,
                            size=measured(layers[name]), parts=sum(p["group"] in COVER_GROUPS for p in layers[name]))
    if len(parts) != sum(map(len, layers.values())):
        raise Rejected("parts were lost while packing")
    wires = {k.split("@")[1]: k for k in layers if k.startswith("mechanism@")}
    section = approved_section(root, sk, report) if profile == "slim" else None
    # delivery/build.py reads schema, draft, profile and moves from the first bytes of the spec. Keep them first and together.
    spec = dict(schema="hand20.viewer.v1", draft=draft, profile=profile or "baseline",
                moves="none" if motion is None else "unaudited" if unaudited else "audited", wires=wires, problems=report.problems, skeleton=kinematics,
                meshes=meshes, parts=parts, bom=parts_list, covers=covers, notes=notes,
                nails={k: f for k, rows in layers.items() if k != "mechanism" and (f := nail_frames(rows, sk, found[k]["pose"]))},
                section=section,
                size=measured(layers["mechanism"]), **({} if wire_rig is None else {"wireRig": wire_rig}))
    html = page(spec, chunks)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html)
    return dict(file=str(out), profile=profile or "baseline", bytes=len(html.encode()), parts={k: len(v) for k, v in layers.items()},
                meshes=len(meshes), covers=covers, problems=report.problems,
                checked_paths=sum(p.get("guard", {}).get("verdict") == "clear" for p in (motion or {}).get("paths", ())),
                refused_paths={p["id"]: p["guard"]["cause"] for p in (motion or {}).get("paths", ())
                               if p.get("guard", {}).get("verdict", "clear") != "clear"},
                rerouted_paths=((motion or {}).get("summary") or {}).get("rerouted", []),
                unchecked_reason=unguarded,
                wire_rig=None if wire_rig is None else len(wire_rig["bundles"]),
                triangles={k: sum(meshes[p["m"]]["i"] // 3 for p in parts if p["y"] == k and p["m"] >= 0) for k in layers},
                thinned=[[p["n"], meshes[p["m"]]["source"], meshes[p["m"]]["i"] // 3] for p in parts
                         if p["m"] >= 0 and meshes[p["m"]]["i"] // 3 < meshes[p["m"]]["source"] * .98][:40],
                seconds=round(time.time() - started, 1))


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("exports", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--draft", action="store_true", help="accept gaps and mark the page as a draft")
    p.add_argument("--root", type=Path, default=HERE.parent, help="folder holding handcad/")
    p.add_argument("--notes", type=Path, help="other names, facts and risks than the profile's own")
    p.add_argument("--waypoints", type=Path, help="verified slim.reach.waypoints/1 JSON table")
    p.add_argument("--mechanism-triangles", type=int, default=24000, help="ceiling per unique mechanism mesh")
    p.add_argument("--cover-triangles", type=int, default=140000, help="ceiling per unique cover mesh")
    a = p.parse_args(argv)
    try:
        result = build(a.exports, a.out, a.root.resolve(), a.draft,
                       dict(mechanism=a.mechanism_triangles, cover=a.cover_triangles),
                       a.notes, a.waypoints)
    except Rejected as error:
        p.exit(1, f"viewer: {error}\n")
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
