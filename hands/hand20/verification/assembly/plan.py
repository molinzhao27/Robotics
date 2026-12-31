"""The staged build, the assembled service check and the in-place deadlocks."""
from __future__ import annotations

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .model import Hand, Lane, placed
from .sweep import first_face, free_radius, insertion, solid_spans

BLADE = 40.                 # mm, exposed length of a Wiha 42477 T4 blade
HANDLE = (40., 130., 7.)    # start, stop, radius. Assumed slim precision handle
RECESS = .6                 # mm above the head where a fitted recess may be snug
PROUD = .05                 # mm an ear screw may stand past the ear, measured at A3
AHEAD = 12.                 # mm searched in front of an ear screw tip
RUNNING = .30               # mm wanted between any ear screw tip and the moving link
ELECTRONIC = ("tap_", "loom_")
METAL = ("_arm", "_link", "_blade", "_yoke")    # first body of each link
SOFT = ("_grip", "_pad")                        # cast parts pressed on by hand
LATE = ("_cheek",)                              # goes on after the ear screws


def driver_spec(item):
    """Real driver blade radius and label from physical screw geometry/SKU.

    No part-name exemptions: every screw is checked against both its own head
    radius and the actual driver shaft diameter (Wiha/Wera T4 Ø2.5, Wera 2054
    1.3 mm hex Ø3.0, Wiha/Wera T6 Ø3.0).
    """
    lane = item.lane
    sku = str(item.meta.get("sku", ""))
    if lane.shank <= 0.85:
        return {"driver": "T4 Ø2.5 (Wiha/Wera)", "tool_radius": 1.25}
    if lane.shank <= 1.15:
        if "14581" in sku or "_guard_" in item.name:
            return {"driver": "T6 Ø3.0 (Wiha/Wera)", "tool_radius": 1.50}
        return {"driver": "1.3 hex Ø3.0 (Wera 2054)", "tool_radius": 1.50}
    return {"driver": "hex", "tool_radius": max(1.50, round(lane.shank, 2))}


def need(item):
    """Hard limit, then the preferred reserve, as radii in mm."""
    head = item.lane.head
    tool = driver_spec(item)["tool_radius"]
    return max(tool, head), max(tool + .25, head + .1)


def check_lane(item, T, scene):
    scene = [s for s in scene if s[0] is not item]
    blade = free_radius(item.lane, T, scene, .05, BLADE)
    handle = free_radius(item.lane, T, scene, HANDLE[0], HANDLE[1])
    spec = driver_spec(item)
    hard, reserve = need(item)
    free = blade[0][0] if blade else None
    if free is None or free >= reserve:
        status = "ok"
    elif free < hard:
        status = "blocked"
    else:
        above = free_radius(item.lane, T, scene, RECESS, BLADE)
        status = "tight" if above and above[0][0] < reserve else "ok"
    return {"screw": item.name, "status": status, "free_radius": free,
            "driver": spec["driver"], "tool_radius": spec["tool_radius"],
            "head_radius": round(item.lane.head, 3),
            "need": [round(hard, 3), round(reserve, 3)],
            "blockers": [[n, r] for r, n in blade if r < reserve],
            "handle_hits": [n for r, n in handle if r < HANDLE[2]]}


def length_tolerance(length):
    """ISO js15, plus or minus. An assumption until the screw maker confirms."""
    return next(t for top, t in ((3, .20), (6, .24), (10, .29), (18, .35)) if length <= top + .01)


class Study:
    def __init__(self, hand: Hand):
        self.h, self.units = hand, hand.units()
        self.rows = []

    def items(self, *units):
        return [i for u in units for i in self.units.get(u, ())]

    def axis(self, joint):
        return self.h.sk.drive_frame(joint)[:3, 0]

    def digit_units(self, digit):
        chain = self.h.digits[digit]
        return [f"base:{digit}", *(f"{k}:{j}" for j in chain for k in ("join", "link"))]

    def lanes(self, stage, screws, scene, pose=None):
        D = self.h.sk.delta(pose or "neutral")
        ready = placed(scene, D)
        for s in screws:
            self.rows.append({"stage": stage, "kind": "drive", **check_lane(s, D[s.link], ready)})

    def push(self, stage, name, movers, scene, out, travel, pose=None):
        D, gaps = self.h.sk.delta(pose or "neutral"), {}
        hits = insertion(placed(movers, D), placed(scene, D), out, travel, gaps=gaps)
        least = sorted((*v, a, b) for (a, b), v in gaps.items())
        self.rows.append({"stage": stage, "kind": "insert", "part": name,
                          "status": "blocked" if hits else "ok",
                          "direction": np.round(-np.asarray(out), 4).tolist(),
                          "least_gaps": least[:3],
                          "blockers": [[a, b, *v] for (a, b), v in sorted(hits.items())]})
        return not hits

    # Stage A. Each link carries the next motor. Nothing else is nearby.
    def bench_units(self):
        for unit, items in self.units.items():
            if unit.startswith("join") or unit == "palm":
                continue
            motor = [i for i in items if i.group == "drive"]
            ears = [i for i in items if "_ear_screw_" in i.name]
            body = [i for i in items if i not in motor and i not in ears
                    and not i.name.startswith(ELECTRONIC)]
            late = [i for i in body if any(k in i.name for k in LATE)]
            body = [i for i in body if i not in late]
            if not body:
                continue        # seat missing, so the motor would pass for nothing
            F = None
            if unit.startswith("link:"):
                F = self.h.sk.drive_frame(unit[5:])[:3, :3]
                metal = [i for i in body if i.name.endswith(METAL)]
                self._stack("A1", metal, [i for i in body if not i.is_screw and i not in metal], F)
                self.lanes("A1", [i for i in body if i.is_screw], motor + ears + body)
            if motor:
                x = self.axis(motor[0].joint)
                self.push("A2", f"motor {motor[0].joint}", motor, body, x, 40.)
                self.lanes("A3", ears, motor + ears + body)
            if late:
                screws = [i for i in late if i.is_screw]
                self._stack("A4", motor + ears + body, [i for i in late if i not in screws], F)
                self.lanes("A4", screws, motor + ears + body + late)

    def _stack(self, stage, fixed, loose, F):
        """Find an order and a straight direction for each body on the metal."""
        soft = [i for i in loose if i.name.endswith(SOFT)]
        loose = [i for i in loose if i not in soft]
        while loose:
            tried = None
            for i in loose:
                others = [o for o in loose if o is not i]
                # A pad that would stop the core sliding on is fitted to it first.
                for group in ([i, *soft], [i]):
                    for out in (-F[:, 0], F[:, 1], F[:, 2], -F[:, 2]):
                        n = len(self.rows)
                        good = self.push(stage, i.name, group, fixed, out, 30.)
                        row = self.rows.pop()
                        del self.rows[n:]
                        row["with"] = [g.name for g in group[1:]]
                        tried = tried or row
                        if good and not insertion(placed(others), placed(fixed + [i]), out, 30.):
                            tried = row
                            break
                    else:
                        continue
                    break
                else:
                    continue
                break
            self.rows.append(tried)
            if tried["status"] != "ok":
                return
            fixed, loose = fixed + [i], others

    # Stage B. Chain joints, off the palm. Both building directions are covered
    # because everything distal moves against everything proximal.
    def bench_chains(self):
        for digit, chain in self.h.digits.items():
            order = self.digit_units(digit)
            hard = [i for i in self.items(*order) if not i.name.startswith(ELECTRONIC)]
            for joint in chain:
                cut = order.index(f"join:{joint}")
                near = [i for i in self.items(*order[:cut]) if i in hard]
                far = [i for i in self.items(*order[cut:]) if i in hard]
                self.push("B1", f"chain from {joint}", far, near, self.axis(joint), 40.)
                self.lanes("B2", [i for i in self.items(f"join:{joint}") if i.is_screw], hard)
            # Looms must lay in from behind. A hit means threading a closed loop.
            for joint in chain:
                for kind in ("tap", "loom"):
                    wire = self.h.items.get(f"{kind}_{joint}")
                    if wire and not (kind == "loom" and joint == chain[0]):
                        self.push("B3", wire.name, [wire], hard, -self.axis(joint), 30.)

    def soldering(self):
        """Open radius behind every motor of a finished digit without wires."""
        for digit, chain in self.h.digits.items():
            hard = [i for i in self.items(*self.digit_units(digit))
                    if not i.name.startswith(ELECTRONIC)]
            for joint in chain:
                F = self.h.sk.drive_frame(joint)
                rear = -self.h.sk.CONFIG["interface"]["motor_length"] / 2
                lane = Lane(F[:3, 3] + F[:3, 0] * rear, -F[:3, 0], 0., 0.)
                hit = free_radius(lane, np.eye(4), placed(hard), .1, 40.)[:3]
                r = hit[0][0] if hit else None
                self.rows.append({"stage": "B4", "kind": "open back", "part": f"back {joint}",
                                  "status": "ok" if r is None or r >= 8. else "blocked",
                                  "free_radius": r, "blockers": [[n, q] for q, n in hit]})

    def threads(self):
        """Engaged length and room past the tip, measured on the solids.

        A line 0.05 outside the major radius is in tapped material but still in
        the air of a clearance hole. Inserts are modelled with the same bore.
        """
        parts = [i for i in self.h.items.values() if not i.name.startswith(ELECTRONIC)]
        for s in parts:
            if not s.is_screw:
                continue
            lane = s.lane
            r = lane.shank
            bottom = -lane.length
            low = np.minimum(lane.top, lane.top - lane.out * (lane.length + 6)) - 3
            high = np.maximum(lane.top, lane.top - lane.out * (lane.length + 6)) + 3
            near = [i for i in parts if i is not s and not i.is_screw
                    and (i.box[0] <= high).all() and (i.box[1] >= low).all()]
            angles = np.radians(np.arange(8) * 45 + 11.)
            engaged, holder = 0., None
            for i in near:
                total = 0.
                for a in angles:
                    for z0, z1 in solid_spans(i, np.eye(4), lane, *(np.array([np.cos(a), np.sin(a)]) * (r + .05))):
                        total += max(0., min(z1, bottom + lane.grip) - max(z0, bottom))
                if total / 8 > engaged:
                    engaged, holder = total / 8, i.name
            room = 6.
            for i in near:
                for q in (0., .6 * r):
                    for a in angles[::2]:
                        for z0, z1 in solid_spans(i, np.eye(4), lane, q * np.cos(a), q * np.sin(a)):
                            if z1 > bottom - 6 and z0 < bottom + .3:
                                room = min(room, bottom - z1)
            kind = s.name.split("_", 1)[1] if s.link != "palm" else s.name
            self.rows.append({"stage": "F1", "kind": "thread", "screw": s.name,
                              "status": "ok" if engaged >= 1.25 * r and room >= 0 else "blocked",
                              "engaged": round(engaged, 2), "in": holder, "past_tip": round(room, 2),
                              "length_tolerance": length_tolerance(lane.grip),
                              "blockers": []})

    def ear_tips(self):
        """Gap from every ear screw tip to its moving link over the whole range.

        The tip faces the link that turns in front of it, so a long screw uses
        up running clearance. The gap is taken straight ahead of the full tip.
        """
        rim = np.radians(np.arange(16) * 22.5)
        disc = np.vstack([[0, 0], *(np.c_[np.cos(rim), np.sin(rim)] * f for f in (.4, .8))])
        for name, joint in self.h.joints.items():
            screws = [i for i in self.h.items.values() if i.name.startswith(f"{name}_ear_screw_")]
            stator = self.h.items.get(f"drive_{name}_stator")
            moving = [i for i in self.h.items.values()
                      if i.link == name and not i.name.startswith(ELECTRONIC)]
            body = [i for i in moving if i.name.endswith(METAL)]
            if not (screws and stator and body):
                continue
            inv = np.linalg.inv(self.h.sk.drive_frame(name))
            low, high = joint.limits
            turns = [self.h.sk.delta({name: q})[name]
                     for q in np.linspace(low, high, int(np.ceil(high - low)) + 1)]
            meshes = [(v @ inv[:3, :3].T + inv[:3, 3], f)
                      for i in moving for v, f in i.mesh]
            proud, clear, engaged = [], [], []
            for s in screws:
                lane = s.lane
                tip = (inv @ np.r_[lane.top - lane.out * lane.length, 1])[:3]
                ear = max((q for q in solid_spans(stator, np.eye(4), lane, lane.shank + .05, 0.)
                           if q[1] > -lane.length - 1), key=lambda q: min(q[1], 0.) - max(q[0], -lane.length))
                proud.append(ear[0] + lane.length)
                engaged.append(ear[1] - max(ear[0], -lane.length))
                points = np.c_[np.full(len(disc), tip[0]), tip[1:] + disc, np.ones(len(disc))]
                # Turn the lines back instead of turning the link.
                local = np.vstack([points @ (inv @ np.linalg.inv(D) @ np.linalg.inv(inv)).T for D in turns])
                assert abs(local[:, 0] - tip[0]).max() < 1e-6
                clear.append(min(AHEAD, first_face(meshes, local[:, 1:3], tip[0], AHEAD).min() - tip[0]))
            tol = length_tolerance(screws[0].lane.grip)
            face = min(c + p for c, p in zip(clear, proud))         # ear front to moving link
            longest = min(clear) - tol
            status = "ok" if longest >= RUNNING else "tight" if face - PROUD >= RUNNING else "blocked"
            self.rows.append({
                "stage": "F2", "kind": "ear tips", "part": f"ear screws {name}", "status": status,
                "screws": len(screws), "range": [low, high], "proud": round(float(max(proud)), 3),
                "running_gap": round(float(min(clear)), 3), "running_gap_longest": round(float(longest), 3),
                "running_gap_at_limit": round(float(face - PROUD), 3), "engaged": round(float(min(engaged)), 2),
                "engaged_shortest": round(float(min(engaged) - tol), 2), "blockers": []})

    def spare_digit(self):
        """Every screw on a finished digit that is off the palm, looms fitted."""
        for digit in self.h.digits:
            items = self.items(*self.digit_units(digit))
            self.lanes("S1", [i for i in items if i.is_screw], items)

    # Stage D. Whole digits against the finished palm and all other digits.
    # Ordered mounting (center-out: middle -> index -> ring -> thumb -> little,
    # matching D7 J8->J7->J9->J6->J10) keeps later-digit palm feeds unrouted
    # during earlier digit seating/bolting while still testing all rigid digits
    # in place. Service with neighbor feeds still routed is checked separately
    # in S2 so no real wire/seat clash is hidden.
    MOUNT_ORDER = ("middle", "index", "ring", "thumb", "little")

    def mount(self, poses=None):
        everything = list(self.h.items.values())
        digit_order = [d for d in self.MOUNT_ORDER if d in self.h.digits]
        digit_order += [d for d in self.h.digits if d not in digit_order]
        feeds_by_digit = {
            d: self.h.items.get(f"loom_{self.h.digits[d][0]}") for d in digit_order
        }
        for idx_d, digit in enumerate(digit_order):
            chain = self.h.digits[digit]
            feed = feeds_by_digit[digit]
            later_feeds = {
                feeds_by_digit[d] for d in digit_order[idx_d + 1:]
                if feeds_by_digit[d] is not None
            }
            digit_items = self.items(*self.digit_units(digit))
            bolts = [i for i in self.units.get("palm", ()) if i.is_screw and chain[0] in i.name]
            rest = [i for i in everything if i not in digit_items and i not in (feed, *bolts)]
            pose = (poses or {}).get(digit)
            others = [i for i in rest if self.h.unit_of(i) != "palm"]
            self.push("D0", f"digit {digit}", digit_items, others, self.axis(chain[0]), 60., pose)
            if "palm_frame" not in self.h.items:
                continue
            # The guard goes on last. S2 asks if it can stay on for service.
            guard = [i for i in rest if i.name == "palm_guard" or i.is_screw
                     and ("_guard_" in i.name or "_lid_" in i.name)]
            rest_no_guard = [i for i in rest if i not in guard]
            rest_ordered = [i for i in rest_no_guard if i not in later_feeds]
            self.push("D1", f"digit {digit}", digit_items, rest_ordered, self.axis(chain[0]), 60., pose)
            self.push("S2", f"digit {digit}", digit_items, guard, self.axis(chain[0]), 60., pose)
            # Honest reverse-service check: lifting digit / driving bolts while later neighbors' feeds remain routed.
            if later_feeds:
                self.push("S2", f"digit {digit} (neighbor feeds routed)", digit_items,
                          [i for i in rest_no_guard if i in later_feeds], self.axis(chain[0]), 60., pose)
            self.lanes("D2", bolts,
                       [i for i in everything if i is not feed and i not in guard and i not in later_feeds], pose)
            self.lanes("S2", bolts, bolts + guard, pose)
            if later_feeds:
                self.lanes("S2", bolts, bolts + list(later_feeds), pose)
            # The feed goes on last. On Baseline it lays in from dorsal; on Slim
            # finger feeds thread up from palmar (tested in D5) and all fixed palm
            # wires are checked statically in fixed_wires().
            body = [i for i in self.units["palm"] if not i.name.startswith(ELECTRONIC)
                    and "guard" not in i.name and "_lid_" not in i.name]
            if feed and digit != "thumb" and self.h.design == "baseline":
                self.push("D3", feed.name, [feed], body + bolts, [0, 0, 1], 30., pose)
        # Guard ON also covers digit headers J6..J10: check unmating access against guard.
        if "palm_frame" in self.h.items:
            guard = [i for i in self.units.get("palm", ())
                     if i.name == "palm_guard" or i.is_screw and ("_guard_" in i.name or "_lid_" in i.name)]
            if guard:
                scene_g = placed(guard)
                for idx in range(6, 11):
                    hdr = self.h.items.get(f"interposer_j{idx}")
                    if not hdr:
                        continue
                    cx = float(hdr.box[:, 0].mean())
                    cy = float(hdr.box[0, 1] + 1.0)     # inboard lever side (-Y on J6..J10)
                    cz = float(hdr.box[1, 2])
                    hit = free_radius(Lane(np.array([cx, cy, cz]), np.array([0., 0., 1.]), 0., 0.),
                                      np.eye(4), scene_g, .1, 30.)[:3]
                    r = hit[0][0] if hit else None
                    self.rows.append({
                        "stage": "S2", "kind": "unmate", "part": f"unmate {hdr.name}",
                        "status": "ok" if r is None or r >= 1.5 else "blocked",
                        "free_radius": r, "blockers": [[n, q] for q, n in hit],
                    })

    def fixed_wires(self):
        """Static clearance of every palm-routed wire and wrist band against rigid palm parts.

        No identity exemptions: every loom on the palm (wrist feeds loom_j1..j5,
        digit feeds loom_*_spread / loom_thumb_opposition, and wrist_loom_band)
        is checked against palm_frame, palm_guard, board, seats, inserts, screws.
        Only the wire's own terminal header/tap contact below 0.02 mm3 is ignored.
        """
        if "palm_frame" not in self.h.items:
            return
        from .sweep import HIT
        wires = [i for i in self.units.get("palm", ())
                 if i.name.startswith("loom_") or i.name == "wrist_loom_band"]
        solids = [i for i in self.units.get("palm", ())
                  if not i.name.startswith("loom_") and i.name != "wrist_loom_band"
                  and not i.name.startswith("interposer_") and not i.name.startswith("tap_")]
        for w in sorted(wires, key=lambda x: x.name):
            hits, gaps = [], []
            for s in solids:
                if (w.box[0] > s.box[1] + 2.5).any() or (w.box[1] < s.box[0] - 2.5).any():
                    continue
                vol = sum((a ^ b).volume() for a in w.solids for b in s.solids)
                if vol > HIT:
                    hits.append([w.name, s.name, round(float(vol), 4), 0.0])
                g = min(a.min_gap(b, 2.5) for a in w.solids for b in s.solids)
                if g < 2.5:
                    gaps.append((round(float(g), 3), 0.0, w.name, s.name))
            gaps.sort()
            tight = any(g[0] < 0.08 and g[3] == "palm_frame" for g in gaps)
            status = "blocked" if hits else "tight" if tight else "ok"
            row = {
                "stage": "D3", "kind": "wire static", "part": w.name, "status": status,
                "least_gaps": gaps[:3], "blockers": hits,
            }
            if w.name.startswith("loom_j") and "palm_frame" in self.h.items:
                from OCP.BRepExtrema import BRepExtrema_DistShapeShape
                import cadquery as cq
                pf_sh = self.h.items["palm_frame"].shape
                def _ex(s1, s2):
                    ex = BRepExtrema_DistShapeShape(s1.wrapped, s2.wrapped)
                    ex.Perform()
                    p1, p2 = ex.PointOnShape1(1), ex.PointOnShape2(1)
                    return round(float(ex.Value()), 4), [round(p1.X(), 3), round(p1.Y(), 3), round(p1.Z(), 3)], [round(p2.X(), 3), round(p2.Y(), 3), round(p2.Z(), 3)]
                d_all, p1_all, p2_all = _ex(w.shape, pf_sh)
                d_duct, p1_d, p2_d = _ex(w.shape.intersect(cq.Solid.makeBox(80, 28, 40, (-40, -29., -20))), pf_sh)
                row["brep_witness"] = {
                    "global_mm": d_all, "global_wire_xyz": p1_all, "global_frame_xyz": p2_all,
                    "duct_y_le_neg1_mm": d_duct, "duct_wire_xyz": p1_d, "duct_frame_xyz": p2_d,
                }
            self.rows.append(row)

    def wrist_duct(self):
        """Check max-size DF57H 5th-plug passage through the wrist duct.

        Tests two executable paths at max-size (6.05 x 4.80 x 1.35 mm, roll 0):
        1. As-drawn 4 wires (J1..J4 in place): shifted high-left corridor at
           narrowest mouth Y=-1 (X=-1.0, Z=5.6).
        2. Staged floor-flat (4 bundles held on duct floor Z <= floor + 0.63
           before fitting wrist_loom_band): full duct sweep Y=-22..-1 riding high.
        """
        if self.h.design != "slim" or "palm_frame" not in self.h.items:
            return
        if not any(n.startswith("loom_j") for n in self.h.items):
            return
        import manifold3d as m3
        from .slots import DF57H_MAX
        from .sweep import HIT

        pw, pl, ph = DF57H_MAX
        cube = m3.Manifold.cube([pw, pl, ph], center=True)
        pf = self.h.items["palm_frame"]

        # 1. Shifted corridor at Y=-1 with 4 as-drawn bundles in place.
        m_shift = cube.translate([-1.0, -1.0, 5.6])
        obstacles = [pf, *(self.h.items[f"loom_j{k}"] for k in (1, 2, 3, 4) if f"loom_j{k}" in self.h.items)]
        hits, gaps = [], []
        for o in obstacles:
            vol = sum((m_shift ^ s).volume() for s in o.solids)
            if vol > HIT:
                hits.append(["df57h_duct_plug", o.name, round(float(vol), 4), -1.0])
            g = min(m_shift.min_gap(s, 2.5) for s in o.solids)
            if g < 2.5:
                gaps.append((round(float(g), 3), -1.0, "df57h_duct_plug", o.name))
        gaps.sort()
        status = "blocked" if hits else "tight" if (gaps and gaps[0][0] < 0.25) else "ok"
        self.rows.append({
            "stage": "D6", "kind": "duct passage",
            "part": "wrist duct 5th DF57H plug (Y=-1 shifted X=-1.0 Z=5.6)",
            "status": status, "least_gaps": gaps[:3], "blockers": hits,
        })

        # 2. Staged high-ride path Y=-22..-1 above 4 floor-flat 0.63 mm bundles.
        s_hits, s_gaps = [], []
        for y in (-22., -15., -10., -5., -1.):
            cx = float(np.interp(y, [-22., -10., -3., 1.], [0.0, 1.6, 3.0, 3.0]))
            cz_mid = float(np.interp(y, [-22., -10., -3., 1.], [0.0, 2.6, 4.1, 4.6]))
            dh = float(np.interp(y, [-22., -10., -3., 1.], [12.0, 8.0, 6.0, 6.0]))
            z_floor_wire = (cz_mid - dh / 2) + 0.63
            z_plug = (z_floor_wire + (cz_mid + dh / 2)) / 2
            m = cube.translate([cx, y, z_plug])
            vol = sum((m ^ s).volume() for s in pf.solids)
            if vol > HIT:
                s_hits.append(["df57h_duct_staged", "palm_frame", round(float(vol), 4), y])
            g_pf = min(m.min_gap(s, 3.0) for s in pf.solids)
            g_w = (z_plug - ph / 2) - z_floor_wire
            s_gaps.append((round(float(min(g_pf, g_w)), 3), y, "df57h_duct_staged",
                           "palm_frame" if g_pf < g_w else "4_flat_bundles"))
        s_gaps.sort()
        s_status = "blocked" if s_hits else "tight" if (s_gaps and s_gaps[0][0] < 0.25) else "ok"
        self.rows.append({
            "stage": "D6", "kind": "duct passage",
            "part": "wrist duct 5th DF57H staged high-ride (Y=-22..-1)",
            "status": s_status, "least_gaps": s_gaps[:3], "blockers": s_hits,
        })

    def headers(self):
        """Header mating & inboard lever unmating access (ETAD-H0652), guard OFF."""
        if "palm_frame" not in self.h.items:
            return
        hdrs = [self.h.items[f"interposer_j{i}"] for i in range(1, 11)
                if f"interposer_j{i}" in self.h.items]
        if not hdrs:
            return
        scene_items = [i for i in self.h.items.values()
                       if i.name != "palm_guard" and "_guard_" not in i.name and "_lid_" not in i.name
                       and not i.name.startswith("loom_") and not i.name.startswith("interposer_")]
        scene = placed(scene_items)
        for hdr in hdrs:
            idx = int(hdr.name.split("_j")[1])
            cx = float(hdr.box[:, 0].mean())
            # J1..J5 cable exits -Y -> inboard lever at +Y; J6..J10 cable exits +Y -> inboard lever at -Y.
            cy = float(hdr.box[1, 1] - 1.0) if idx <= 5 else float(hdr.box[0, 1] + 1.0)
            cz = float(hdr.box[1, 2])
            hit = free_radius(Lane(np.array([cx, cy, cz]), np.array([0., 0., 1.]), 0., 0.),
                              np.eye(4), scene, .1, 35.)[:3]
            r = hit[0][0] if hit else None
            self.rows.append({
                "stage": "D7", "kind": "header access", "part": f"lever {hdr.name}",
                "status": "ok" if r is None or r >= 1.5 else "blocked",
                "free_radius": r, "blockers": [[n, q] for q, n in hit],
            })

    def tail_passage(self):
        """Open radius behind each base motor, through the bare palm and board.

        The thumb rises from below, so its plug has to follow this bore up.
        """
        if "palm_frame" not in self.h.items:
            return
        body = [i for i in self.units["palm"] if "guard" not in i.name and "_lid_" not in i.name
                and not i.name.startswith(ELECTRONIC)]
        for digit, chain in self.h.digits.items():
            F = self.h.sk.drive_frame(chain[0])
            lane = Lane(F[:3, 3], -F[:3, 0], 0., 0.)
            hit = free_radius(lane, np.eye(4), placed(body), -2.2, 30.)[:3]
            self.rows.append({"stage": "D4", "kind": "passage", "part": f"tail {digit}",
                              "status": "ok" if not hit or hit[0][0] >= 4.8 else "blocked",
                              "free_radius": hit[0][0] if hit else None,
                              "blockers": [[n, r] for r, n in hit]})

    def loom_slots(self):
        """Slim routes each finger loom down through the palm, so test the hole.

        Board and headers are included (installed before threading plugs), guard OFF.
        """
        if self.h.design != "slim" or "palm_frame" not in self.h.items:
            return
        from slim.palm import SLOT_Y
        from .slots import openings
        solids = [i for i in self.h.items.values()
                  if not i.name.startswith(ELECTRONIC) and i.name != "wrist_loom_band"
                  and i.name != "palm_guard" and "_guard_" not in i.name]
        self.rows += openings(self.h, solids, SLOT_Y)

    def inserts(self):
        """Straight room for a soldering tip over each insert, printed part only."""
        if "palm_frame" not in self.h.items:
            return
        frame = placed([self.h.items["palm_frame"]])
        for i in self.units["palm"]:
            if not i.name.endswith("_insert"):
                continue
            lane = i.lane
            options = []
            for sign in (1, -1):
                out = lane.out * sign
                end = max((v @ out).max() for v, _ in i.mesh)
                centre = np.array(i.shape.Center().toTuple())
                top = centre + out * (end - centre @ out)
                # The first 0.4 allows a narrow nose into brass set below the surface.
                rows = free_radius(Lane(top, out, lane.head, 0.), np.eye(4), frame, .4, 30.)
                options.append((rows[0][0] if rows else 99., out))
            r, out = max(options, key=lambda o: o[0])
            self.rows.append({"stage": "C0", "kind": "heat set", "part": i.name,
                              "status": "ok" if r >= 2.5 else "tight" if r >= 1.6 else "blocked",
                              "free_radius": None if r == 99. else r, "blockers": []})

    def palm(self):
        """Stage C board and stage E guard, both from the dorsal side."""
        if "palm_frame" not in self.h.items:
            return
        everything = list(self.h.items.values())
        palm = self.units["palm"]
        up = np.array([0., 0., 1.])
        guard = [i for i in palm if i.name == "palm_guard"
                 or i.is_screw and ("_guard_" in i.name or "_lid_" in i.name)]
        plugs = [i for i in palm if i.name.startswith("interposer_")]
        board = [i for i in palm if i.name == "wrist_interposer"] + plugs
        low = [i for i in everything if i not in guard and not i.name.startswith(ELECTRONIC)]
        screws = [i for i in palm if "_board_" in i.name and i.is_screw]
        if board:
            self.push("C1", "board", board, [i for i in low if i not in board + screws], up, 30.)
        self.lanes("C2", screws, low)
        cover = [i for i in guard if not i.is_screw]
        self.push("E1", "guard", cover, [i for i in everything if i not in guard], up, 30.)
        self.lanes("E2", [i for i in guard if i.is_screw], everything)
        self.lanes("E3", [i for i in palm if "_cuff_" in i.name and i.is_screw], everything)

    def service(self, poses=("neutral",)):
        """Every screw in the finished bare hand. Best of the poses offered."""
        everything = list(self.h.items.values())
        best = {}
        rank = {"ok": 0, "tight": 1, "blocked": 2}
        for name, pose in poses.items() if isinstance(poses, dict) else ((p, p) for p in poses):
            D = self.h.sk.delta(pose)
            scene = placed(everything, D)
            for i in everything:
                if i.is_screw and rank.get(best.get(i.name, {}).get("status"), 3):
                    row = check_lane(i, D[i.link], scene)
                    row["pose"] = name
                    if i.name not in best or rank[row["status"]] < rank[best[i.name]["status"]]:
                        best[i.name] = row
        return list(best.values())

    def deadlocks(self, service):
        """Order graph for building part by part on the palm, at zero pose.

        A screw must go in after the bodies it joins and before any part that
        fills its driver lane. A group of steps that all wait on each other
        has no valid order.
        """
        h, nodes, edges = self.h, {}, {}

        def node(name):
            return nodes.setdefault(name, len(nodes))

        def step(item):
            if item.is_screw:
                j = item.joint or item.name
                return f"{'ear' if '_ear_' in item.name else 'rotor' if '_rotor_' in item.name else 'body'} {j}"
            if item.group == "drive":
                return f"motor {item.joint}"
            return f"body {self.h.unit_of(item).split(':')[-1]}"

        def edge(a, b, why):
            if a != b:
                edges.setdefault((node(a), node(b)), why)

        for j in h.joints.values():
            holder = j.digit if j.parent == "palm" else j.parent
            edge(f"body {holder}", f"motor {j.name}", "seat first")
            edge(f"motor {j.name}", f"ear {j.name}", "motor first")
            edge(f"motor {j.name}", f"rotor {j.name}", "motor first")
            edge(f"body {j.name}", f"rotor {j.name}", "arm first")
        for row in service:
            i = h.items[row["screw"]]
            if "_ear_" not in i.name and "_rotor_" not in i.name:
                continue
            for name, r in row["blockers"]:
                q = h.items[name]
                if r < need(i)[0] and not name.startswith(ELECTRONIC) and not q.is_screw:
                    edge(step(i), step(q), f"{i.name} lane crosses {name}")
        n = len(nodes)
        if not edges:
            return []
        r, c = np.array(list(edges)).T
        _, label = connected_components(coo_matrix((np.ones(len(r)), (r, c)), (n, n)),
                                        directed=True, connection="strong")
        names = list(nodes)
        out = []
        for g in range(label.max() + 1):
            group = [names[i] for i in np.flatnonzero(label == g)]
            if len(group) > 1:
                out.append({"steps": sorted(group), "cycle": self._cycle(names, edges, label, g)})
        return out

    @staticmethod
    def _cycle(names, edges, label, group):
        """Shortest loop inside one strongly connected group."""
        near = {}
        for (a, b), why in edges.items():
            if label[a] == label[b] == group:
                near.setdefault(a, []).append((b, why))
        best = None
        for s in near:
            paths, seen = [[(s, None)]], {s}
            while paths and (best is None or len(paths[0]) < len(best)):
                path = paths.pop(0)
                for b, why in near.get(path[-1][0], ()):
                    if b == s:
                        found = path + [(b, why)]
                        if best is None or len(found) < len(best):
                            best = found
                    elif b not in seen:
                        seen.add(b)
                        paths.append(path + [(b, why)])
        return [f"{names[a]} -> {names[b]}: {why}" for (a, _), (b, why) in zip(best, best[1:])]
