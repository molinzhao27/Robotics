"""Check recorded pickups with the wires in the shape they take at each recorded pose. Runs no physics.

    python -m slim.simulation.replay_viewer.wires --manifest <working/manifest.json> [--pin <motion_inventory.json>] \
        <run>.replay.json ... [--out wires.json]

`agree.py` carries every wire as a rigid mesh in its neutral shape. Here all 25 looms, 100 wires, are drawn again
from `slim.wiring.shapes` at the achieved joint angles, and measured with the taps and the wrist board against the
object, the stand, the table, the rest of the hand and each other. Bodies, pairs, required gaps, mesh allowances
and the pairs that touch by design are those of `tools.working_hand.motion`, unchanged. Nothing is added to its
exemptions: for each of them this reports how far along and how deep the wire really touches its own tap.

A joint outside the solved travel of a wire stops the check, no angle is clipped. The pin must name this export.
Exit 1 means `wrong` is not empty: a contact, a gap below the required one, or a stretch that could not be cleared.
`artifacts` lists wires drawn into something they rest on by design. The outcome of a recording is never changed.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial import cKDTree

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.wiring import rod, routes, shapes, simulate
from tools.working_hand import motion
from .. import audit, rig as rigs
from . import agree, build, contract, records
from .contract import need

R, FINE = routes.OD / 2, .1     # Wire radius, and the spacing of points along a wire, mm.
TOUCH = .02                     # A free wire this close to its own tap counts as resting on it, mm.
FIXED = ("tap", "wrist")        # Rear taps, and the wrist board with its connectors and band.
LIMITS = (
    "Solved resting shapes, blended between solved angles. No sag, inertia, vibration, snagging or plugs.",
    "Between frames the hand is assumed to move straight from pose to pose. That part is a sampled estimate for wires.",
    "Between frames the gap to object, stand and table is an estimate: straight motion, less the bend seen across neighbouring frames.",
    "Wires carry no force here and never pushed on the object or the hand in the simulation.",
    "Nominal geometry. Not a physical test and not a motor approval.",
)


def fine(lines) -> list[np.ndarray]:
    return [G._smooth(w, FINE) for w in lines]


def bundle_gap(lines) -> float:
    """Smallest surface gap between two wires of one bundle, mm. Negative is an overlap."""
    x = fine(lines)
    trees = [cKDTree(w) for w in x]
    return min(float(trees[i].query(x[j])[0].min()) for i in range(len(x)) for j in range(i)) - 2 * R


def to_object(trial, x) -> np.ndarray:
    """`contract.object_distance` for many points in the object's frame."""
    x, size = abs(x), np.array(trial["size_mm"], float)
    if trial["shape"] == "sphere":
        return np.linalg.norm(x, axis=1) - size[0]
    if trial["shape"] == "cylinder":
        x, size = np.c_[np.hypot(x[:, 0], x[:, 1]), x[:, 2]], size[:2]
    d = x - size
    return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0)


def solved(joint, angle) -> np.ndarray:
    """The bundle over one joint, solved at this very angle by the solver behind the stored shapes."""
    data, r = shapes._data(), routes.route(joint)
    angles, nodes = data[f"{joint}.angles"], data[f"{joint}.nodes"]
    i = int(abs(angles - angle).argmin())
    h = np.array([routes.wire_length(joint, r, o) for o in routes.OFFSETS]) / (nodes.shape[2] - 1)
    x = rod.pin(routes.carry(nodes[i], joint, angles[i], angle), routes.start_strip(r), routes.ends(joint, angle, r), h)
    x, info = rod.relax(x, h, routes.OD, routes.obstacles(joint, angle), simulate.ITERS, simulate.TOL)
    need(info["residual"] <= simulate.MAX_RESIDUAL, f"the wires over {joint} did not settle at {angle}")
    return x


def between(track, gaps, measure, floor=np.inf):
    """Least gap from each frame to the next as (mm, index of the later frame). `track` is (frames, points, 3), relative to the thing.

    Every point is taken straight across, in steps where that could beat `floor`. The gap then loses half a step,
    and an eighth of the second difference, which is how far a steady acceleration leaves the straight line.
    """
    step = np.linalg.norm(np.diff(track, axis=0), axis=2).max(1)
    turn = np.r_[0., np.linalg.norm(np.diff(track, 2, axis=0), axis=2).max(1), 0.] / 8
    best = np.inf, 0
    for i in np.argsort((gaps[:-1] + gaps[1:] - step) / 2):
        bend = max(turn[i], turn[i + 1])
        low = (gaps[i] + gaps[i + 1] - step[i]) / 2 - bend
        if low >= min(best[0], floor):
            continue
        n = int(np.ceil(step[i] / .5))
        if n > 1:
            inner = [measure(track[i] + k / n * (track[i + 1] - track[i])) for k in range(1, n)]
            low = min(gaps[i], gaps[i + 1], *inner) - step[i] / n / 2 - bend
        best = min(best, (float(low), int(i) + 1))
    return best


class Least:
    """Smallest value per key, with where and when."""

    def __init__(self):
        self.rows = {}

    def __call__(self, key):
        return self.rows[key]["mm"] if key in self.rows else np.inf

    def keep(self, key, mm, parts, f):
        if mm < self(key):
            self.rows[key] = dict(mm=float(mm), parts=parts, t_s=f["t_s"], phase=f["phase"], q_deg=f["q_deg"])

    def table(self, pose=True):
        return {k: {a: round(b, 4) if a == "mm" else b for a, b in r.items() if pose or a != "q_deg"} for k, r in self.rows.items()}


class Wired:
    """The audited hand, reduced to the pairs that hold a wire, a tap or the wrist board."""

    def __init__(self, export, pin=None):
        if pin:     # Read by the audit's own loader, which refuses another export, profile or source file.
            motion.INVENTORY = Path(pin)
        g = self.g = motion.Hand(export)
        self.looms = [b for b in g.bodies if b.loom]
        self.taps = [b for b in g.bodies if b.key[1] in FIXED]
        mine = {id(b) for b in (*self.looms, *self.taps)}
        rows = [(p, g._kind(*p, set())) for p in g.pairs]
        rows += [(p, "loom_hinge" if p[0].loom or p[1].loom else "hinge") for ps in g.single.values() for p in ps]
        rows = [(p, k) for p, k in rows if id(p[0]) in mine or id(p[1]) in mine]
        self.pairs, self.kinds = [p for p, _ in rows], [k for _, k in rows]
        self.need = np.array([G.NEED[k] for k in self.kinds])
        self.groups = np.array(["wire_to_wire" if a.loom and b.loom else "wire_to_hand" if a.loom or b.loom else "tap_or_board_to_hand" for a, b in self.pairs])
        self.own = [(a, b) if a.loom else (b, a) for a, b, _ in g.exempt if a.loom or b.loom]
        known = {frozenset((id(a), id(b))) for a, b in (*self.pairs, *self.own)}
        self.still = [(a, b) for a in self.looms for b in g.bodies if a is not b and not (b.loom and id(b) < id(a)) and frozenset((id(a), id(b))) not in known]
        self.seen = {}

    def lines(self, b, q):
        return self.g._loom_lines(b, q[b.flex] if b.flex else 0.)

    def bundle(self, b, q):
        key = b.names[0], q[b.flex] if b.flex else 0.
        if key not in self.seen:
            self.seen[key] = bundle_gap(self.lines(b, q))
        return self.seen[key]

    def fixed(self) -> dict:
        """Wires and parts that never move against each other. The same in every pose, so measured once."""
        self.g._place(P.delta({}), P.pose({}), self.g.bodies)
        near = sorted((round(d, 3), *names) for d, names in (self.g._gap(a, b) for a, b in self.still) if d < G.NEED["loom"])
        return dict(pairs=len(self.still), note="On one link, unchanged from the export. An assembly question, not judged here.", closer_than_0_1_mm=near)

    def _on_tap(self, loom, tap, lines, smooth=True) -> tuple:
        """(how far from the clamped end a free wire still rests on its tap, how deep it enters). `lines` in neutral world of the wire's link."""
        flex, (along, depth) = loom.flex, (0., 0.)
        for w in lines if tap.key[2] == flex else lines[:, ::-1]:
            x = G._smooth(w, .3) if smooth else w      # The curve the audit draws, or the solved nodes alone.
            s = np.r_[0., np.linalg.norm(np.diff(x, axis=0), axis=1).cumsum()] - shapes.END      # 0 is the clamped end
            x, s = x[s > 0], s[s > 0]
            T = np.array([[*r, t] for r, t in zip(tap.obj.getRotation(), tap.obj.getTranslation())])
            local = ((x - T[:, 3]) @ T[:, :3] - tap.centre) @ P.frames()[tap.link][:3, :3]
            for i in np.flatnonzero((np.maximum(abs(local) - tap.half, 0) ** 2).sum(1) < (R + TOUCH) ** 2):
                d = agree.gap(tap.obj, self.g.fcl.CollisionObject(self.g.fcl.Sphere(1e-3), self.g.fcl.Transform(x[i]))) + 1e-3 - R
                if d < TOUCH:
                    along, depth = max(along, float(s[i])), max(depth, -d)
        return along, depth

    def own_taps(self, angles) -> dict:
        """The pairs exempt as `wire on its own terminal`, every 2 degrees over the angles that occur."""
        out = {}
        for loom, tap in self.own:
            lo, hi, rows = *angles[loom.flex], []
            for a in np.unique(np.r_[np.arange(lo, hi, 2.), hi]):
                T = P.delta({loom.flex: float(a)})[tap.link]
                tap.obj.setTransform(self.g.fcl.Transform(T[:3, :3], T[:3, 3]))
                rows.append((*self._on_tap(loom, tap, self.g._loom_lines(loom, float(a))), float(a)))
            deep = max(rows, key=lambda r: r[1])
            row = out[f"{loom.names[0]} / {tap.names[0]}"] = dict(rests_up_to_mm_from_its_clamp=round(max(r[0] for r in rows), 1), drawn_into_it_mm=round(deep[1], 3))
            if deep[1] > G.LOOM_MESH:
                T = P.delta({loom.flex: deep[2]})[tap.link]
                tap.obj.setTransform(self.g.fcl.Transform(T[:3, :3], T[:3, 3]))
                row |= dict(at_deg=round(deep[2], 3), at_the_solved_nodes_mm=round(self._on_tap(loom, tap, self.g._loom_lines(loom, deep[2]), False)[1], 3))
        return out

    def blend(self, V) -> dict:
        """The stored shapes are solved some degrees apart and blended. Compared here with a solution at the recorded angle furthest from a stored one."""
        out = {}
        for loom in self.looms:
            if loom.flex:
                seen = V[:, P.JOINTS.index(loom.flex)]
                a = float(seen[abs(seen[:, None] - shapes._data()[f"{loom.flex}.angles"]).min(1).argmax()])
                x, y = shapes.crossing(loom.flex, a), solved(loom.flex, a)
                out[loom.names[0]] = dict(at_deg=a, off_by_mm=round(float(np.linalg.norm(x - y, axis=2).max()), 4), bundle_gap_mm=round(bundle_gap(x), 4), bundle_gap_solved_mm=round(bundle_gap(y), 4))
        return out

    def check(self, doc, placed) -> dict:
        g, trial, frames = self.g, doc["trial"], doc["frames"]
        V = np.array([f["q_deg"] for f in frames], float)
        thing = g.fcl.CollisionObject(audit._shape(SimpleNamespace(**trial)))
        tall, least, phase, wrong = trial["stand_mm"], Least(), Least(), []
        post = g.fcl.CollisionObject(g.fcl.Cylinder(agree.POST, tall), g.fcl.Transform(np.array([0, 0, tall / 2]))) if tall else None
        floor, track, counts, past, turned = {}, {}, {}, {}, trial["shape"] != "sphere"
        ways = dict(wire_to_object=lambda x: to_object(trial, x).min() - R, wire_to_table=lambda x: x[:, 2].min() - R)
        if tall:
            ways["wire_to_stand"] = lambda x: to_object(dict(shape="cylinder", size_mm=[agree.POST, tall / 2]), x - [0, 0, tall / 2]).min() - R

        def keep(key, mm, parts, f):
            least.keep(key, mm, parts, f)
            phase.keep((key, f["phase"]), mm, parts, f)
            if mm <= 0:
                wrong.append(f"{' and '.join(parts)} touch at {f['t_s']} s")

        for f, links, v in zip(frames, placed, V, strict=True):
            q = dict(zip(P.JOINTS, v.tolist()))
            for n, j in g.J.items():
                over = max(j.limits[0] - q[n], q[n] - j.limits[1])
                if over > 0:
                    past[n] = max(past.get(n, 0.), round(over, 4))
            D, palm = P.delta(q), links["palm"]
            need(all(abs(palm @ T @ P.frames()[k] - links[k]).max() < 1e-6 for k, T in D.items()), "the wire frames are not those of the recording")
            counts[f["phase"]] = counts.get(f["phase"], 0) + 1
            # The hand and its own wires, in the palm frame. Boxes give a lower bound, so only pairs that could be the smallest are measured.
            g._place(D, q, g.bodies)
            low = g._boxes(D, self.pairs)
            for name in np.unique(self.groups):
                rows = np.flatnonzero(self.groups == name)
                for i in rows[np.argsort(low[rows])]:
                    if low[i] >= phase((name, f["phase"])):
                        break
                    keep(name, *g._gap(*self.pairs[i]), f)
            for b in self.looms:
                gap = self.bundle(b, q)
                least.keep("inside_one_bundle", gap, b.names, f)
                floor[b.names[0]] = min(gap, floor.get(b.names[0], np.inf))
            # The object, the stand and the table, in the world.
            at = contract.matrix(f["object_pos_mm"], f["object_quat_wxyz"])
            thing.setTransform(g.fcl.Transform(at[:3, :3], at[:3, 3]))
            for b in self.looms:
                T = palm @ D[b.link]
                x = np.concatenate(fine(self.lines(b, q))) @ T[:3, :3].T + T[:3, 3]
                near = (x - at[:3, 3]) @ (at[:3, :3] if turned else np.eye(3))      # A ball may spin, that moves no surface.
                for k, way in ways.items():
                    y = near if k == "wire_to_object" else x
                    keep(k, way(y), b.names, f)
                    track.setdefault((b.names[0], k), []).append((way(y), y))
            for b in self.taps:
                T = palm @ D[b.link]
                b.obj.setTransform(g.fcl.Transform(T[:3, :3], T[:3, 3]))
                label = b.names if len(b.names) == 1 else ["wrist board, connectors and band"]
                keep("tap_or_board_to_object", agree.gap(b.obj, thing), label, f)
                keep("tap_or_board_to_table", (b.tris.reshape(-1, 3) @ T[2, :3]).min() + T[2, 3], label, f)
                if tall:
                    keep("tap_or_board_to_stand", agree.gap(b.obj, post), label, f)
        for (name, k), rows in track.items():
            key, n = f"{k}_between_frames_about", min(len(y) for _, y in rows)
            pick = np.stack([y[np.linspace(0, len(y) - 1, n).round().astype(int)] for _, y in rows])   # One point count for every frame.
            mm, i = between(pick, np.array([d for d, _ in rows]), ways[k], least(key))
            least.keep(key, mm, [name], frames[i])
            if mm <= 0:
                wrong.append(f"{name}: contact is not excluded between {frames[i - 1]['t_s']} and {frames[i]['t_s']} s, {k.replace('_', ' ')}")
        # The way from each frame to the next, held to the gaps of the motion audit.
        legs, samples, blend = [], 0, self.blend(V)
        for i in range(len(V) - 1):
            r = g._leg(V[i], V[i + 1], self.pairs, self.need, self.kinds)
            samples += r["samples"]
            if r["state"] != "clear":
                legs.append(dict(from_s=frames[i]["t_s"], to_s=frames[i + 1]["t_s"], state=r["state"], why=G._text(r)))
        wrong += [f"{x['from_s']} to {x['to_s']} s {x['state']}: {x['why']}" for x in legs]
        angles = {b.flex: (float(V[:, P.JOINTS.index(b.flex)].min()), float(V[:, P.JOINTS.index(b.flex)].max())) for b in self.looms if b.flex}
        taps = self.own_taps(angles)
        artifacts = [f"{k}: drawn {r['drawn_into_it_mm']} mm into its own tap at {r['at_deg']} degrees, {r['at_the_solved_nodes_mm']} mm at the solved nodes" for k, r in taps.items() if "at_deg" in r]
        artifacts += [f"{k}: wires of one bundle drawn {-v:.3f} mm into each other" for k, v in floor.items() if v < -G.LOOM_MESH]
        return dict(outcome_as_recorded=doc["verdict"]["whole_pickup"]["whole_pickup_class"], frames=len(frames), frames_by_phase=counts,
                    least=least.table(), least_by_phase={f"{k} / {p}": v for (k, p), v in phase.table(False).items()},
                    bundle_gap_mm={k: round(v, 4) for k, v in sorted(floor.items(), key=lambda x: x[1])},
                    between_frames=dict(legs=len(V) - 1, clear=len(V) - 1 - len(legs), samples=samples, not_clear=legs),
                    joints_past_their_limit_deg=past, wire_joint_range_deg=angles, own_tap=taps, blended_against_solved=blend, artifacts=artifacts, wrong=wrong)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--pin", type=Path, help="motion_inventory.json of this export, if this checkout does not hold it")
    ap.add_argument("runs", type=Path, nargs="+")
    ap.add_argument("--evidence", type=Path, help="folder holding the files named in evidence.json, for the later recordings")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    try:
        hand, wired, report = contract.Hand(rigs.load("slim"), a.manifest), Wired(a.manifest.parent, a.pin), {}
        for path in a.runs:
            sha = contract.digest(path)
            doc = build.read(path, sha, hand, a.evidence and records.Evidence(a.evidence))
            report[path.name] = dict(replay_sha256=sha, **wired.check(doc, contract.check(doc, hand)[0]))
            print(path.name, report[path.name]["wrong"] or "nothing wrong", report[path.name]["artifacts"], file=sys.stderr, flush=True)
    except (ValueError, KeyError, OSError) as e:
        sys.exit(f"refused: {e}")
    text = json.dumps(dict(manifest_sha256=hand.sha, pin_sha256=contract.digest(motion.INVENTORY), wire_stamp=wired.g._pin["parents"]["wire_stamp"], method_sha256=wired.g.method_sha256,
                           looms=len(wired.looms), wires=sum(len(wired.lines(b, P.pose({}))) for b in wired.looms), taps=len(wired.taps) - 1,
                           moving_pairs=len(wired.pairs), own_tap_pairs=len(wired.own), required_gap_mm=G.NEED, fixed_on_one_link=wired.fixed(), limits=LIMITS, runs=report), indent=1)
    if a.out:
        a.out.write_text(text + "\n", encoding="utf-8")
    else:
        print(text)
    sys.exit(any(r["wrong"] for r in report.values()))


if __name__ == "__main__":
    main()
