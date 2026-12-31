"""Check every recorded frame against the real CAD surface of every part, wires included. Runs no physics.

    python -m slim.simulation.replay_viewer.agree --manifest <manifest.json> <run>.replay.json ... [--out agreement.json]

The solver collided convex pieces of the solid parts only. This places the real
triangles at the recorded poses and measures them against the object, the stand,
the table and each other. Exit 1 lists what does not agree.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import fcl
import numpy as np

from slim import profile
from .. import audit, replay, rig as rigs
from . import build, contract, records

TOUCH = .1     # A real overlap deeper than this, in mm, must be a recorded contact.
NEAR = 4.      # Beyond this the exact gap is not worked out.
POST = 16.     # Stand radius, as in the simulated scene.


class Parts:
    def __init__(self, hand):
        self.hand, self.solids = hand, audit.Solids(hand.data)
        self.wires, self.rows = set(hand.parts) - set(hand.pieces), {}
        for name, p in hand.parts.items():
            mesh = replay.load_mesh(hand.data, p)
            v, f = np.asarray(mesh.vertices, float), np.asarray(mesh.faces)
            m = fcl.BVHModel()
            m.beginModel(len(v), len(f))
            m.addSubModel(v, f)
            m.endModel()
            c = (v.min(0) + v.max(0)) / 2
            self.rows[name] = p["body"], fcl.CollisionObject(m), c, float(np.linalg.norm(v - c, axis=1).max()), v
        self.solids.place(hand.rig.sk.frames())
        self.mated = self.solids.meeting()   # Pairs that already touch as built.


def gap(a, b) -> float:
    """Distance in mm, negative by the overlap."""
    hit = fcl.CollisionResult()
    if fcl.collide(a, b, fcl.CollisionRequest(num_max_contacts=200, enable_contact=True), hit):
        return -max(abs(c.penetration_depth) for c in hit.contacts)
    return fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())


def measure(doc, placed, parts) -> dict:
    trial, hand = doc["trial"], parts.hand
    tall, reach = trial["stand_mm"], trial["size_mm"][0] if trial["shape"] == "sphere" else float(np.linalg.norm(trial["size_mm"]))
    thing = fcl.CollisionObject(audit._shape(SimpleNamespace(**trial)))
    post = fcl.CollisionObject(fcl.Cylinder(POST, tall), fcl.Transform(np.array([0, 0, tall / 2]))) if tall else None
    far = [np.inf, "", None]
    least = {k: far for k in ("solid_to_object", "wire_to_object", "solid_to_stand", "wire_to_stand", "solid_to_table", "wire_to_table", "finger_curl")}
    touched, wrong, meets, lost = set(), [], {}, 0.

    def keep(key, value, name, t):
        if value < least[key][0]:
            least[key] = [round(float(value), 3), name, t]

    for f, links in zip(doc["frames"], placed, strict=True):
        t, on = f["t_s"], {c["part"] for c in f["contacts"]}
        at = contract.matrix(f["object_pos_mm"], f["object_quat_wxyz"])
        thing.setTransform(fcl.Transform(at[:3, :3], at[:3, 3]))
        touched |= on
        for name, (link, body, c, r, v) in parts.rows.items():
            m, kind = links[link], "wire" if name in parts.wires else "solid"
            centre = m[:3, :3] @ c + m[:3, 3]
            body.setTransform(fcl.Transform(m[:3, :3], m[:3, 3]))
            if centre[2] - r < least[f"{kind}_to_table"][0]:
                keep(f"{kind}_to_table", (v @ m[2, :3]).min() + m[2, 3], name, t)
            if post and max(np.hypot(*centre[:2]) - POST, centre[2] - tall) - r < min(NEAR, least[f"{kind}_to_stand"][0]):
                keep(f"{kind}_to_stand", gap(body, post), name, t)
            if np.linalg.norm(centre - at[:3, 3]) > r + reach + NEAR:
                if name in on:
                    wrong.append(f"{name} is recorded touching at {t} s but is not near the object")
                continue
            x = gap(body, thing)
            if name in on:
                lost = max(lost, x)
            else:
                keep(f"{kind}_to_object", x, name, t)
                if x < (0 if kind == "wire" else -TOUCH):
                    wrong.append(f"{name} is {-x:.3f} mm into the object at {t} s with no recorded contact")
        own = {k: np.linalg.inv(links["palm"]) @ m for k, m in links.items()}
        parts.solids.place(own)
        for a, b in parts.solids.meeting() - parts.mated:
            meets.setdefault(" / ".join(sorted((parts.solids.names[a], parts.solids.names[b]))), t)
        curl = profile.curl_gaps(hand.rig.named(np.array(f["q_deg"])))
        keep("finger_curl", min(curl.values()), min(curl, key=curl.get), t)
    if lost > audit.ON_SURFACE_MM:
        wrong.append(f"a recorded contact is {lost:.3f} mm from the real surface of its part")
    seen = doc["verdict"]["whole_pickup"]["full_sequence_contacts"]
    for key, what in (("stand", "stand"), ("table", "table")):
        for kind in ("solid", "wire"):
            x, name, t = least[f"{kind}_to_{key}"]
            if x <= 0 and not any(h["fixture"] == key for h in seen["hand_fixture_contacts"]):
                wrong.append(f"{name} meets the {what} at {t} s with no recorded contact")
    if meets and not seen["hand_self_contacts"]:
        wrong += [f"{pair} meet at {t} s with no recorded contact" for pair, t in meets.items()]
    return dict(frames=len(placed), parts=len(parts.rows), wires=len(parts.wires), touching=sorted(touched), widest_gap_while_touching_mm=round(float(lost), 3),
                least_mm={k: (dict(mm=v[0], part=v[1], t_s=v[2]) if v[1] else f"over {NEAR:g}") for k, v in least.items() if tall or "stand" not in k},
                solver_contact_pairs=dict(hand_to_fixture=len(seen["hand_fixture_contacts"]), hand_to_hand=len(seen["hand_self_contacts"])), wrong=wrong)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("runs", type=Path, nargs="+")
    ap.add_argument("--evidence", type=Path, help="folder holding the files named in evidence.json, for the later recordings")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    try:
        hand = contract.Hand(rigs.load("slim"), a.manifest)
        parts, report = Parts(hand), {}
        for path in a.runs:
            sha = contract.digest(path)
            doc = build.read(path, sha, hand, a.evidence and records.Evidence(a.evidence))
            report[path.name] = dict(replay_sha256=sha, **measure(doc, contract.check(doc, hand)[0], parts))
    except (ValueError, OSError) as e:
        sys.exit(f"refused: {e}")
    text = json.dumps(dict(manifest_sha256=hand.sha, runs=report), indent=1)
    if a.out:
        a.out.write_text(text + "\n", encoding="utf-8")
    print(text)
    sys.exit(any(r["wrong"] for r in report.values()))


if __name__ == "__main__":
    main()
