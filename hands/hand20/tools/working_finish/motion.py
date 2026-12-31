"""Do the pairs of the relieved cup still keep their gaps? Every hinge arc and every published path, on both hands.

Only one solid changed, and it lost material (`cup.check`). So at any pose, also between samples:
- pairs without the cup are the stock pairs, and the committed lists of the 416 and the 443 hand answer for them;
- no gap to the cup can be smaller than it was, because every point of the new cup is a point of the stock cup.

That is an argument about the solids. The numbers below are run on the real exported mesh of the relieved cup,
with its own mesh allowance and the gaps, sweeps and moving wires of `motion_guard`, for every pair the cup is in.
The stock export is loaded and checked by its own guard first, then the cup is exchanged in memory.

Nominal, unloaded geometry. Wires are sampled. This is no pin and no list, and no reader accepts it as one.
"""
from __future__ import annotations

from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from slim import profile as P
from slim.architecture import motion_audit as A, motion_guard as G, motion_sources
from tools.working_finish import core, cup, step_text
from tools.working_hand import motion as stock_motion

SCHEMA = "hand20.working_finish.changed_pairs.v1"
NEAR = 4.               # mm. Closer pairs are also compared gap by gap, stock against relieved
STEPS = 9               # poses per leg for that
NOISE = .02             # mm, existing comparison tolerance for two tessellations of one surface
PROOFS = {h: f"proof/motion_{h}.json" for h in ("416", "443")}
INPUTS = {
    "slim/architecture/motion_guard.py": "0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9",
    "slim/reach/results/waypoints.json": "336cc44d7fbe7a389a02c7dca5e9532fbef9282ce88adf1fea571709bb6c78d8",
    "slim/reach/results/contacts.json": "74e453d0499a321e2645542fbc68ec689218caa57317d8991ecb775a278d0f6f",
}


def _native(hand: str) -> dict:
    """Read this hand's own current audit. No fallback to a stored count or another variant."""
    for path, digest in INPUTS.items():
        if core.sha(motion_sources.PROJECT / path) != digest:
            raise core.FinishError(f"{path} differs from the selected R120 L8 program")
    listed = (stock_motion.allowlist if hand == "416" else G.allowlist)()
    hinges, moves = listed["hinges"], listed["moves"]
    method = listed["method_sha256"]
    if (listed["parts"] != int(hand) or listed["required_gap_mm"] != G.NEED or
            listed["skeleton_sha256"] != G.profile_sha() or
            set(hinges) != set(P.JOINTS) or any(row["state"] != "clear" or row["method_sha256"] != method
                                              for row in hinges.values())):
        raise core.FinishError(f"{hand}: wrong hand, gaps or native hinge audit")
    program = list(A._moves())
    if len(moves) != 44 or set(moves) != {name for name, *_ in program}:
        raise core.FinishError(f"{hand}: incomplete native path coverage")
    for name, row, _, meets in program:
        trial = moves.get(name, {})
        if (trial.get("verdict") != "clear" or trial.get("method_sha256") != method or
                trial.get("waypoints_sha256") != G._waypoint_sha(row) or trial.get("meets") != meets):
            raise core.FinishError(f"{hand}: no matching clear native path for {name}")
    return listed


def check_provenance(hand: str, result: dict) -> None:
    """Rebind the saved changed-pair result to native coverage and actual pad permissions."""
    listed = _native(hand)
    little = {name for name, row in listed["moves"].items() if "little" in row["meets"]}
    if (result.get("schema") != SCHEMA or result["parts"] != int(hand) or result.get("hand") != hand or
            result.get("program_files_sha256") != INPUTS or
            result.get("stock_inventory_sha256") != listed["inventory_sha256"] or
            result.get("stock_list_sha256") != G._sha(listed) or
            result.get("stock_list_method_sha256") != listed["method_sha256"] or
            result.get("wire_stamp") != stock_motion.core._wire_stamp() or result.get("required_gap_mm") != G.NEED or
            result.get("changed_pairs") != 109 or set(result["paths"]) != set(listed["moves"]) or
            set(result["pinch"]) != little or
            set(result.get("blocked_on_the_stock_hand_too", [])) != set(blocked_on_stock(result))):
        raise core.FinishError(f"{hand}: motion proof differs from the native audit or cup coverage")
    for name, _, poses, _ in A._moves():
        trial = result["paths"][name]
        # The guard visits both ends and at least the midpoint on every clear leg.
        if any(trial[k]["state"] != "clear" or trial[k]["samples"] < 3 * (len(poses) - 1)
               for k in ("stock", "relieved")):
            raise core.FinishError(f"{hand}: {name} lacks a clear sweep of each leg")
        if name in little:
            contact = result["pinch"][name]
            if len(contact["waypoints"]) != len(poses) or contact["goal"] != contact["waypoints"][-1]:
                raise core.FinishError(f"{hand}: {name} lacks a complete little contact record")


def tris(raw: bytes) -> np.ndarray:
    n = int.from_bytes(raw[80:84], "little")
    if len(raw) != 84 + 50 * n:
        raise core.FinishError("not a complete binary STL")
    rows = np.frombuffer(raw, np.dtype([("v", "<f4", (4, 3)), ("a", "<u2")]), n, 84)
    return rows["v"][:, 1:].astype(float)


class Changed:
    """A stock scene and the same scene with the relieved cup."""

    def __init__(self, hand: str, export: Path, finished: Path):
        self.listed = _native(hand)
        ids = core.read(finished / "finish.json")
        parent = core.STOCK_SHA256 if hand == "416" else ids["provenance"]["plate_443_manifest_sha256"]
        if (core.sha(export / "manifest.json") != parent or
                core.sha(finished / "manifest.json") != ids["manifest_sha256"] or
                ids["provenance"]["stock_416_manifest_sha256"] != core.STOCK_SHA256 or
                ids["provenance"]["module_files_sha256"] != core.module_files()):
            raise core.FinishError(f"{hand}: wrong parent, changed finished manifest or changed geometry code")
        # Finish reading the full STEP before the native guard allocates its
        # collision trees. Both still use the exact, unmodified export data.
        self.hand, row = hand, core._rows(core.read(finished / "manifest.json"))[cup.RELIEVED]
        raw = (finished / row["stl"]).read_bytes()
        if sha256(raw).hexdigest() != row["stl_sha256"]:
            raise core.FinishError("the cup mesh differs from its manifest")
        T = np.array(row["world_from_stl"])
        world = tris(raw) @ T[:3, :3].T + T[:3, 3]
        solid = cup.load(step_text.single((finished / "assembly.step").read_bytes(), cup.RELIEVED))
        self.mesh_error = A.mesh_error(solid, world) * 1.1                     # as motion_audit.pin
        del solid, raw
        self.g = g = {"416": stock_motion.Hand, "443": G.Guard}[hand](export)
        if g.method_sha256 != self.listed["method_sha256"] or g.scene_sha256 != self.listed["scene_sha256"]:
            raise core.FinishError(f"{hand}: the native audit belongs to another scene or method")
        self.old = next(b for b in g.bodies if cup.STOCK in b.names)
        if self.old.names != [cup.STOCK]:
            raise core.FinishError("the stock cup shares its body with other parts")
        self.new = g._rigid(G._Body(self.old.key, [cup.RELIEVED], world, np.zeros(len(world), int),
                                    skin=max(G.MESH, self.mesh_error)))
        self.pairs = [p for p in g.pairs if self.old in p]
        self.hinge = {j: [p for p in v if self.old in p] for j, v in g.single.items()}
        self.exempt = [p for p in g.exempt if self.old in p[:2]]

    def swap(self, pairs):
        return [tuple(self.new if b is self.old else b for b in p) for p in pairs]

    def leg(self, a, b, pairs, kinds):
        """The published check on one leg, stock and relieved, and the change of every near gap."""
        need = [G.NEED[k] for k in kinds]
        r = {n: self.g._leg(a, b, p, need, kinds) for n, p in (("stock", pairs), ("relieved", self.swap(pairs)))}
        low, high, at = np.inf, 0., None
        for t in np.linspace(0, 1, STEPS):
            q = dict(zip(P.JOINTS, (np.asarray(a, float) + t * (np.asarray(b, float) - a)).tolist()))
            D = P.delta(q)
            near = [p for p, d in zip(pairs, self.g._boxes(D, pairs)) if d < NEAR]
            both = near + self.swap(near)
            self.g._place(D, q, {id(b): b for p in both for b in p}.values())
            for p, s in zip(near, self.swap(near)):
                change = self.g._gap(*s)[0] - self.g._gap(*p)[0]
                if change < low:
                    low, at = change, [b.names[0] for b in s]
                high = max(high, change)
        return r, (float(low), float(high), at)


def _sum(legs) -> dict:
    out = {}
    for n in ("stock", "relieved"):
        states = Counter(r[n]["state"] for r, _ in legs)
        out[n] = {"state": "clear" if set(states) == {"clear"} else max(states, key=lambda s: s != "clear"),
                  "samples": sum(r[n]["samples"] for r, _ in legs), "smallest_gap": A._tight([r[n] for r, _ in legs])}
        bad = [r[n] for r, _ in legs if r[n]["state"] != "clear"]
        if bad:
            out[n]["below_target"] = bad[0].get("contact") or bad[0]["below_target"][:2]
    change = [c for _, c in legs if c[2]]
    if change:
        worst = min(change, key=lambda c: c[0])
        out["near_gap_change_mm"] = {"min": round(worst[0], 4), "max": round(max(c[1] for c in change), 4), "min_at": worst[2]}
    return out


def arcs(s: Changed) -> dict:
    """All twenty hinges over their full travel, the rest neutral. First the hinge rule, then every other cup pair."""
    out = {}
    for joint in P.JOINTS:
        a, b = ([P.pose({joint: v})[j] for j in P.JOINTS] for v in s.g.J[joint].limits)
        own = s.hinge.get(joint, [])
        kinds = ["loom_hinge" if x.loom or y.loom else "hinge" for x, y in own]
        row = {"own_pairs": len(own)}
        if own:
            row["own"] = _sum([s.leg(a, b, own, kinds)])
        row["others"] = _sum([s.leg(a, b, s.pairs, [s.g._kind(x, y, set()) for x, y in s.pairs])])
        out[joint] = row
    return out


def paths(s: Changed) -> dict:
    out = {}
    for name, row, poses, meets in A._moves():
        if s.listed["moves"][name]["waypoints_sha256"] != G._waypoint_sha(row) or s.listed["moves"][name]["verdict"] != "clear":
            raise core.FinishError(f"{name}: the stock hand has no clear result for these waypoints")
        V, legs = [[q[j] for j in P.JOINTS] for q in poses], []
        for i, (a, b) in enumerate(zip(V, V[1:]), 1):
            meet = {meets[0] if i == 1 else None, meets[1] if i == len(V) - 1 else None} - {None}
            legs.append(s.leg(a, b, s.pairs, [s.g._kind(x, y, meet) for x, y in s.pairs]))
        out[name] = _sum(legs)
        said, mine = (x.get("pads") for x in (s.listed["moves"][name]["smallest_sampled_gap"], out[name]["stock"]["smallest_gap"]))
        if said and cup.STOCK in said["pair"] and (not mine or abs(mine["gap_mm"] - said["gap_mm"]) > 1e-4):
            raise core.FinishError(f"{name}: the published pinch gap of the stock hand does not come back")
    return out


def _nearest(g, a, b):
    r = g.fcl.DistanceResult()
    d = g.fcl.distance(a, b, g.fcl.DistanceRequest(enable_nearest_points=True), r)
    return max(0., float(d)), np.array(r.nearest_points[0]), np.array(r.nearest_points[1])


def pinch(s: Changed, removed) -> dict:
    """Where the little tip meets the thumb, stock and relieved, and how far that is from the cut.

    `removed` is the mesh of the material that is gone, in assembly coordinates.
    """
    g, out = s.g, {}
    gone = g._bvh(np.asarray(removed.vertices), np.asarray(removed.faces))
    pad = next(b for b in g.bodies if b.key[1] == "pad" and b.key[2] == "thumb_ip")
    motor = next(b for b in g.bodies if "drive_little_dip_stator" in b.names)
    for name, _, poses, meets in A._moves():
        if "little" not in meets:
            continue
        rows = []
        for q in (poses if meets[1] == "little" else poses[::-1]):
            D, F = P.delta(q), P.frames(q)["little_dip"]
            g._place(D, q, [s.old, s.new, pad, motor])
            T = D["little_dip"]
            gone.setTransform(g.fcl.Transform(T[:3, :3], T[:3, 3]))
            (old, _, _), (new, at, _) = _nearest(g, s.old.obj, pad.obj), _nearest(g, s.new.obj, pad.obj)
            bare, on_motor, on_pad = _nearest(g, motor.obj, pad.obj)
            line = (np.linspace(on_motor, on_pad, 60) - T[:3, 3]) @ T[:3, :3]
            rows.append({"stock_mm": round(old, 4), "relieved_mm": round(new, 4),
                         "point_on_cup_mm": np.round((at - F[:3, 3]) @ F[:3, :3], 3).tolist(),
                         "thumb_pad_to_removed_mm": round(_nearest(g, gone, pad.obj)[0], 3),
                         "thumb_pad_to_motor_mm": round(bare, 3),
                         "removed_material_was_between": bool(removed.contains(line).any())})
        out[name] = {"waypoints": rows, "goal": rows[-1], "goal_change_mm": round(rows[-1]["relieved_mm"] - rows[-1]["stock_mm"], 5)}
    return out


def openings(s: Changed, removed) -> dict:
    """What the cut uncovers: gaps to the last motor, its link and the finger's wires while the last two joints bend."""
    g, out = s.g, {}
    link = P._BY_NAME["little_dip"].parent
    groups = {"motor": [b for b in g.bodies if "drive_little_dip_stator" in b.names],
              "link": [b for b in g.bodies if b.link == link and b.key[1] == "body"],
              "wires": [b for b in g.bodies if b.loom and b.names[0].startswith("loom_little")]}
    gone = g._bvh(np.asarray(removed.vertices), np.asarray(removed.faces))
    poses = [P.pose({"little_dip": float(a)}) for a in np.linspace(*g.J["little_dip"].limits, 33)] + \
            [P.pose({"little_pip": float(a)}) for a in np.linspace(*g.J["little_pip"].limits, 45)]
    best = {}
    for q in poses:
        D = P.delta(q)
        g._place(D, q, [s.old, s.new, *sum(groups.values(), [])])
        T = D["little_dip"]
        gone.setTransform(g.fcl.Transform(T[:3, :3], T[:3, 3]))
        for name, bodies in groups.items():
            for b in bodies:
                for which, obj in (("stock", s.old.obj), ("relieved", s.new.obj), ("removed_material", gone)):
                    d = _nearest(g, obj, b.obj)[0]
                    if d < best.get((name, which), (np.inf,))[0]:
                        best[name, which] = d, {j: round(q[j], 1) for j in ("little_pip", "little_dip")}
    for (name, which), (d, q) in best.items():
        out.setdefault(name, {})[which] = {"gap_mm": round(d, 4), "at_deg": q}
    return out


def mounted(s: Changed, removed) -> dict:
    """Gaps to every part on the cup's own link. These never move against it. 0 means the meshes touch or cross."""
    g, out = s.g, {}
    D = P.delta(P.pose("neutral"))
    g._place(D, P.pose("neutral"), [s.old, s.new])
    T = D["little_dip"]
    gone = g._bvh(np.asarray(removed.vertices), np.asarray(removed.faces))
    gone.setTransform(g.fcl.Transform(T[:3, :3], T[:3, 3]))
    for name, (link, t) in g.parts.items():
        if link != "little_dip" or name == cup.STOCK:
            continue
        v = t.reshape(-1, 3)
        obj = g._bvh(v, np.arange(len(v)).reshape(-1, 3))
        obj.setTransform(g.fcl.Transform(T[:3, :3], T[:3, 3]))
        old, new = (round(_nearest(g, b.obj, obj)[0], 4) for b in (s.old, s.new))
        if old < NEAR:
            out[name] = {"stock_mm": old, "relieved_mm": new, "removed_material_mm": round(_nearest(g, gone, obj)[0], 4)}
    return out


def _all(r):
    for joint, v in r["arcs"].items():
        for k in ("own", "others"):
            if k in v:
                yield f"arc {joint}, {k}", v[k]
    for name, v in r["paths"].items():
        yield f"path {name}", v


def blocked_on_stock(r: dict) -> list[str]:
    """One joint alone at its limit can bring two fingers together. The published hinge rule does not cover that."""
    return [name for name, v in _all(r) if name.endswith("others") and v["stock"]["state"] == "blocked"]


def errors(r: dict) -> list[str]:
    """What stops this from being a pass."""
    out, known = [], blocked_on_stock(r)
    if set(r["arcs"]) != set(P.JOINTS) or len(r["paths"]) != 44:
        out.append("not all twenty arcs and 44 paths")
    if [j for j, v in r["arcs"].items() if "own" in v] != ["little_dip"]:
        out.append("the cup has hinge pairs of its own on another joint")
    for name, v in _all(r):
        if v["stock"]["state"] != "clear" and name not in known:
            out.append(f"{name}: stock is {v['stock']['state']}")
        if v["relieved"]["state"] != "clear" and not (name in known and v["relieved"]["state"] == "blocked"):
            out.append(f"{name}: relieved is {v['relieved']['state']}, stock is {v['stock']['state']}")
        low = v.get("near_gap_change_mm", {}).get("min", 0.)
        if low < -NOISE:
            out.append(f"{name}: a gap shrank by {-low}")
    if r["exempt_pairs"]:
        out.append("a cup pair is exempt from the check")
    if len(r["pinch"]) != 8:
        out.append("not all eight little pinches")
    for name, v in r["pinch"].items():
        if abs(v["goal_change_mm"]) > NOISE or not 0 < v["goal"]["relieved_mm"] < .3:
            out.append(f"{name}: the tip no longer meets the thumb pad as before, {v['goal']['relieved_mm']} mm")
    for name, v in r["mounted"].items():
        if v["relieved_mm"] < v["stock_mm"] - NOISE:
            out.append(f"{name}: closer to the cup than before")
    return out


def run(hand: str, export: Path, finished: Path, removed) -> dict:
    s = Changed(hand, Path(export), Path(finished))
    r = {"schema": SCHEMA, "hand": hand, "parts": len(s.g.parts), "stock_manifest_sha256": core.sha(Path(export) / "manifest.json"),
         "finished_manifest_sha256": core.sha(Path(finished) / "manifest.json"),
         "module_files_sha256": core.module_files((*core.GEOMETRY_FILES, "motion.py")), "stock_list_method_sha256": s.listed["method_sha256"],
         "program_files_sha256": INPUTS, "stock_inventory_sha256": s.listed["inventory_sha256"],
         "stock_list_sha256": G._sha(s.listed), "wire_stamp": stock_motion.core._wire_stamp(),
         "required_gap_mm": G.NEED, "changed_pairs": len(s.pairs) + sum(map(len, s.hinge.values())),
         "pairs_without_the_cup": len(s.g.pairs) + sum(map(len, s.g.single.values())) - len(s.pairs) - sum(map(len, s.hinge.values())),
         "exempt_pairs": len(s.exempt), "mesh_allowance_mm": {"stock": s.old.skin, "relieved": round(s.new.skin, 4)},
         "mesh_skins_mm": round(s.old.skin + s.new.skin, 4),
         "arcs": arcs(s), "paths": paths(s), "pinch": pinch(s, removed), "openings": openings(s, removed), "mounted": mounted(s, removed),
         "scope": "Unloaded nominal geometry of the pairs that hold the relieved cup. Wires sampled. No pin, no list."}
    r["blocked_on_the_stock_hand_too"] = blocked_on_stock(r)
    r["errors"] = errors(r)
    r["passed"] = not r["errors"]
    return r
