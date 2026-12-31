"""Conservative vector broad phase and explicit HAND20 interface policy."""
from __future__ import annotations

from dataclasses import dataclass
from fnmatch import fnmatchcase

import numpy as np

from handcad.core import SKINS
from .model import BASELINE

# Absolute roundoff on running targets only. Never pad touch or volume tests.
TARGET_ROUNDOFF_MM = 1e-9


@dataclass(frozen=True)
class Limits:
    rigid_mm: float = .4
    cover_mm: float = .8
    touch_mm: float = 1e-5
    noise_mm3: float = 1e-6
    near_mm: float = 0.
    slim_tip_slide_mm: float = .20


@dataclass
class Check:
    i: int
    j: int
    poses: list[int]
    variants: tuple[str, ...]
    relation: str
    target: float
    interface: str | None
    relative: np.ndarray | None
    overlap: bool
    shape_ids: tuple[int, int] | None = None

    def task(self):
        a, b = self.shape_ids or (self.i, self.j)
        return a, b, self.relative, self.overlap


def interfaces(parts, design=BASELINE):
    """Only named endpoints. No blanket adjacent-link or same-link exclusions."""
    sk = design.sk
    rules = {}

    def mate(a, b, label):
        rules[frozenset((a, b))] = label

    present = {p.name for p in parts}
    for j in sk.joints():
        name = j.name
        stator = f"drive_{name}_stator"
        rotor = f"drive_{name}_rotor"
        contacts = f"drive_{name}_contacts"
        adapter = f"{name}_rotor_adapter"
        mate(stator, rotor, "motor_running")
        mate(stator, contacts, "rear_pads")
        if design.name == "baseline":
            mate(rotor, adapter, "output_land")
        mate(contacts, f"tap_{name}", "rear_splice")
        mate(stator, f"tap_{name}", "rear_splice")
        for i in range(1, 6):
            mate(rotor, f"{name}_rotor_screw_{i}", "rotor_thread")
        for i in range(1, 5):
            mate(stator, f"{name}_ear_screw_{i}", "ear_thread")
        arm = f"{name}_arm"
        tip = f"{name}_tip"
        bridge, bar = f"{name}_bridge", f"{name}_nut_bar"
        if design.name == "slim":
            blade, metal, cheek = f"{name}_blade", f"{name}_link", f"{name}_cheek"
            arm = blade if blade in present else metal
            mate(metal, cheek, "cheek_land")
            for i in (1, 2):
                mate(f"{name}_cheek_screw_{i}", metal, "cheek_thread")
                mate(f"{name}_cheek_screw_{i}", cheek, "cheek_clamp")
        mate(arm, tip, "tip_pocket" if arm.endswith("_link") else "tip_cheek")
        mate(tip, f"{name}_grip", "grip_land")
        if design.name == "slim":
            mate(tip, f"{name}_pad", "pad_land")
        mate(arm, bridge, "bridge_clamp")
        mate(bar, bridge, "nut_pocket")
        mate(f"{name}_seat", f"{j.parent}_bridge", "seat_lap")
        for i in range(1, 3):
            mate(f"{name}_arm_screw_{i}", arm, "arm_fastener")
            if bar in present:
                mate(f"{name}_arm_screw_{i}", bar, "nut_thread")
            else:
                mate(f"{name}_arm_screw_{i}", bridge, "bridge_fastener")
            mate(f"{name}_tip_screw_{i}", tip, "tip_clamp")
            mate(f"{name}_tip_screw_{i}", arm, "tip_thread")
            mate(f"{name}_seat_screw_{i}", f"{name}_seat", "lap_thread")
            mate(f"{name}_seat_screw_{i}", f"{j.parent}_bridge", "lap_clamp")
        if j.parent == "palm":
            base = f"palm_{name}_seat"
            mate(base, "palm_frame", "base_land")
            stem = base if design.name == "slim" else f"palm_{name}"
            for i in (1, 2):
                mate(base, f"{stem}_{i}_screw", "base_clamp")
                mate(base, f"{stem}_{i}_insert", "base_insert")
    for p in parts:
        joint, seat = p.meta.get("joint"), p.meta.get("seat")
        if joint in sk.JOINTS and p.name in {f"{joint}_seat", f"palm_{joint}_seat"}:
            seat = joint
        if joint in sk.JOINTS and p.name in {
                f"{joint}_arm", f"{joint}_yoke", f"{joint}_blade", f"{joint}_link"}:
            if design.name == "slim":
                mate(p.name, f"drive_{joint}_rotor", "root_land")
            else:
                mate(p.name, f"{joint}_rotor_adapter", "arm_land")
            for i in range(1, 6):
                mate(p.name, f"{joint}_rotor_screw_{i}", "arm_clamp")
        if seat in sk.JOINTS and p.group in {"finger", "thumb", "palm"}:
            mate(p.name, f"drive_{seat}_stator", "ear_seat")
            for i in range(1, 5):
                mate(p.name, f"{seat}_ear_screw_{i}", "seat_clamp")
        if p.group == "palm" and p.name.endswith("_insert"):
            mate(p.name, "palm_frame", "insert_pocket")
            mate(p.name, p.name.removesuffix("insert") + "screw", "insert_thread")
        if p.group == "electronics" and p.meta.get("role") == "loom":
            for endpoint in (p.meta.get("source"), p.meta.get("destination")):
                if endpoint in sk.JOINTS:
                    mate(p.name, f"tap_{endpoint}", "route_terminal")
                elif isinstance(endpoint, str) and endpoint.startswith("J") and endpoint[1:].isdigit():
                    mate(p.name, f"interposer_{endpoint.lower()}", "route_terminal")
    guard_mount = "guard" if design.name == "slim" else "lid"
    for body, mount in [("wrist_interposer", "board"), ("palm_guard", guard_mount)]:
        washers = [f"palm_{mount}_insulator_{i}" if design.name == "slim"
                   else f"palm_{mount}_{i}_insulator" for i in range(1, 5)]
        insulated = any(w in present for w in washers)
        for i, washer in enumerate(washers, 1):
            landing = washer if insulated else body
            if landing != body:
                mate(landing, body, "board_insulator")
            mate("palm_frame", landing, f"{mount}_boss")
            mate(body, f"palm_{mount}_{i}_screw", f"{mount}_clamp")
            mate(landing, f"palm_{mount}_{i}_insert", f"{mount}_insert")
    mate("palm_frame", "palm_wrist_band", "bonded_band")
    mate("palm_frame", "wrist_loom_band", "saddle_slot")
    for i in range(1, 11):
        mate("wrist_interposer", f"interposer_j{i}", "connector_base")
    for i in range(1, 6):
        mate("wrist_loom_band", f"loom_j{i}", "saddle_strap")
    return rules


def classify(check, items, measurement, limits):
    """Return a level and finding code. Never exempt a mating penetration."""
    if "error" in measurement:
        return "error", "kernel_error"
    rigid = items[check.i].channel == items[check.j].channel == "rigid"
    risk = "hard" if rigid else "review"
    volume, gap = measurement["common_mm3"], measurement["gap_mm"]
    if measurement.get("method") == "interior_proof" or volume > limits.noise_mm3:
        return risk, "interference"
    if volume:
        return "review", "trace_overlap"
    touching = gap <= limits.touch_mm
    short = check.target - gap > TARGET_ROUNDOFF_MM
    if check.interface == "route_terminal":
        return ("info", "route_terminal") if touching else ("review", "route_disconnect")
    if check.interface == "motor_running":
        return (risk, "motor_contact") if touching else ("info", "motor_running_gap")
    if check.interface == "tip_pocket" and check.relation == "same_link":
        # Slim long fingers have 0.12 mm slide allowance around the metal
        # tongue. The screws locate the printed tip. Penetrations still fail.
        if gap <= limits.slim_tip_slide_mm + limits.touch_mm:
            return "info", "tongue_fit"
    if check.interface and check.relation == "same_link":
        return ("info", "nominal_mate") if touching else (risk, "missing_mate")
    if check.relation == "same_link":
        if touching:
            return "review", "unassigned_contact"
        if short:
            return ("info", "fixed_gap") if rigid else ("review", "flexible_fit")
    elif touching:
        return risk, "moving_contact"
    elif short:
        return risk, "running_clearance"
    return ("info", "near") if gap <= limits.near_mm else ("clear", "clear")


def _selector(items, patterns):
    selected = np.zeros(len(items), dtype=bool)
    for pattern in patterns:
        key, sep, glob = pattern.partition(":")
        if not sep:
            key, glob = "name", key
        if key not in ("name", "group", "link", "joint", "channel"):
            raise ValueError(f"unsupported selector {key!r}")
        matches = []
        for item in items:
            p = item.part
            value = {"name": p.name, "group": p.group, "link": p.link,
                     "joint": p.meta.get("joint"), "channel": item.channel}[key]
            matches.append(isinstance(value, str) and fnmatchcase(value, glob))
        if not any(matches):
            raise ValueError(f"selector matched no parts: {pattern}")
        selected |= np.asarray(matches)
    return selected


def _pairs(items, focus, against):
    masks = np.array([item.variants for item in items])
    i, j = np.triu_indices(len(items), 1)
    keep = (masks[i] & masks[j]) != 0
    if against and not focus:
        raise ValueError("--against requires --focus")
    if focus:
        left = _selector(items, focus)
        right = _selector(items, against) if against else np.ones(len(items), dtype=bool)
        keep &= (left[i] & right[j]) | (left[j] & right[i])
    i, j = i[keep], j[keep]
    return i, j, masks[i] & masks[j]


def _distances(centres, radii, moves, i, j):
    # Transform a box's centre and project its three half-axes onto each
    # world axis. The resulting boxes enclose the moved B-reps at every angle.
    R = moves[:, :3, :3]
    c = np.einsum("nij,nj->ni", R, centres) + moves[:, :3, 3]
    r = np.einsum("nij,nj->ni", abs(R), radii)
    d = np.maximum(0., abs(c[i] - c[j]) - r[i] - r[j])
    return np.sqrt(np.einsum("ni,ni->n", d, d))


def plan(items, variants, samples, paths, limits, focus=(), against=(), design=BASELINE):
    """One job per pair and unique set of joint angles on its connecting path.

    Ancestor motion cancels in inv(delta[a]) @ delta[b]. No rounding of joint
    values and no sharing between differently shaped parts, even on one link.
    """
    sk = design.sk
    i, j, masks = _pairs(items, focus, against)
    visible = {v: (masks & (1 << k)) != 0 for k, v in enumerate(variants)}
    for v, subset in visible.items():
        if not subset.any() and any(v not in sample.unsupported for sample in samples):
            raise ValueError(f"{v}: no distinct pairs in selection")
    boxes = np.array([item.box for item in items])
    posed = {k: it.snapshots for k, it in enumerate(items) if it.snapshots is not None}
    skin = np.array([item.part.group in SKINS for item in items])
    targets = np.where(skin[i] | skin[j], limits.cover_mm, limits.rigid_mm)
    cutoff = np.maximum(targets, limits.near_mm) + limits.touch_mm
    rules = interfaces([item.part for item in items], design)
    by_name = {item.part.name: k for k, item in enumerate(items) if item.part.group not in SKINS}
    # Even an accidentally displaced seat needs a numeric missing-contact report.
    forced = {tuple(sorted(by_name[n] for n in pair)): rule for pair, rule in rules.items()
              if pair <= by_name.keys()}
    pair_ids = i * len(items) + j
    mandatory = np.isin(pair_ids, [a * len(items) + b for a, b in forced])
    internal = np.isin(pair_ids, [a * len(items) + b for (a, b), rule in forced.items()
                                  if rule == "motor_running"])
    links = np.array([sk.LINKS.index(it.part.link) for it in items])
    rigid = np.array([it.channel == "rigid" for it in items])
    deforming = np.array([it.snapshots is not None for it in items])
    moving = (links[i] != links[j]) | deforming[i] | deforming[j]
    free_rigid = moving & rigid[i] & rigid[j] & ~internal
    by_links = {(a, b): tuple(k for k in sk.JOINTS if (k in paths[a]) != (k in paths[b]))
                for a in paths for b in paths}
    jobs, coverage = {}, {}
    for index, sample in enumerate(samples):
        active = {v: subset for v, subset in visible.items() if v not in sample.unsupported}
        coverage[sample.name] = {v: {"status": "unsupported", "error": reason}
                                 for v, reason in sample.unsupported.items()}
        if not active:
            continue
        moves = np.array([sample.delta[item.part.link] for item in items])
        sources = list(range(len(items)))
        shown = sum(1 << n for n, v in enumerate(variants) if v in active)
        for k, views in posed.items():
            if items[k].variants & shown:
                view = views[sample.name]
                sources[k], boxes[k], moves[k] = view.shape_id, view.box, np.eye(4)
        centres = boxes.mean(axis=1)
        radii = (boxes[:, 1] - boxes[:, 0]) * .5
        lower = _distances(centres, radii, moves, i, j)
        candidates = ((lower <= cutoff) | mandatory) & np.logical_or.reduce(list(active.values()))
        # Never issue an empty pass. Even a far-only selection gets a real
        # distance witness on the pair with the lowest box bound.
        for subset in active.values():
            if not (candidates & subset).any():
                candidates[np.argmin(np.where(subset, lower, np.inf))] = True
        for v, subset in active.items():
            rejected = lower[subset & ~candidates]
            outside = lower[subset & free_rigid & ~candidates]
            coverage[sample.name][v] = dict(
                pairs=int(subset.sum()), broad_rejected=int(rejected.size),
                min_rejected_bound_mm=float(rejected.min()) if rejected.size else None,
                exact=int((candidates & subset).sum()), counts={},
                moving_rigid=dict(pairs=int((subset & free_rigid).sum()), nearest_exact=None,
                                  rejected_bound_mm=float(outside.min()) if outside.size else None))
        for pair in np.flatnonzero(candidates):
            a, b = int(i[pair]), int(j[pair])
            la, lb = items[a].part.link, items[b].part.link
            joints = by_links[la, lb]
            signature = tuple(sample.angles[k] for k in joints)
            snapshot = a in posed or b in posed
            members = tuple(v for v, subset in active.items() if subset[pair])
            # An organic part can deform with every joint, even when its
            # nominal link and every angle on the pair's path are unchanged.
            key = (a, b, index if snapshot else signature, members)
            if key in jobs:
                jobs[key].poses.append(index)
                continue
            relative = np.linalg.inv(moves[a]) @ moves[b] if snapshot or any(signature) else None
            relation = ("posed_world" if snapshot else "same_link" if la == lb else
                        "adjacent" if len(joints) == 1 else "nonadjacent")
            jobs[key] = Check(a, b, [index], members, relation, float(targets[pair]),
                              forced.get((a, b)), relative, bool(lower[pair] <= limits.touch_mm),
                              (sources[a], sources[b]))
    if not jobs:
        raise ValueError("no pair checks scheduled")
    return list(jobs.values()), coverage
