"""Accept or refuse one recorded trial. Nothing here runs physics or changes a recorded number.

A file is drawn only if its hand can be rebuilt from the same export and every
recorded state agrees with that hand. It is called final only if pins.json
names its exact hash, because `publishable` is just a flag set by whoever ran it.
"""
from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from slim.architecture.motion_guard import profile_sha
from .. import audit, grasp, inertia, replay
from ..trial_replay.recorder import phase_at

HERE = Path(__file__).resolve().parent
SIM = HERE.parent
SCHEMA = "hand20.slim.trial_replay.v0.2"
UNITS = dict(length="mm", angle="deg", force="N", torque="N*m", time="s", quaternion="wxyz")
GRIP = ("soft_elastomer_pad", "intended_rigid_tip")
CLEAN = ("clean_whole_pickup_full_soft", "clean_whole_pickup_hybrid", "clean_whole_pickup_rigid_tip_only")
UNKNOWN_DEPTH = .5   # Used where a recording has no contact depth, mm. The deepest contact in the 40 mm ball recordings is 0.48.
PIN_KEYS = ("manifest_json", "grasps_json", "assumptions_json")
SOURCES = dict(assumptions_json="assumptions.json", grasp_py="grasp.py", score_py="score.py", audit_py="audit.py",
               replay_py="replay.py", comparative_py="comparative.py", recorder_py="trial_replay/recorder.py",
               whole_pickup_py="trial_replay/whole_pickup.py")
# These decide the collision shapes, the friction and the part roles, so even a preview needs them unchanged.
NEEDED = ("assumptions_json", "grasp_py", "audit_py", "replay_py")


class Refused(ValueError):
    pass


def need(ok, why):
    if not ok:
        raise Refused(why)


def digest(path) -> str:
    return sha256(Path(path).read_bytes()).hexdigest()


def matrix(pos, quat) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(quat, scalar_first=True).as_matrix()
    t[:3, 3] = pos
    return t


def object_distance(trial, p) -> float:
    """Signed distance from a point in the object's frame to its surface, mm."""
    p, size = np.abs(p), np.array(trial["size_mm"], float)
    if trial["shape"] == "sphere":
        return float(np.linalg.norm(p) - size[0])
    if trial["shape"] == "cylinder":
        p, size = np.array([np.hypot(p[0], p[1]), p[2]]), size[:2]
    d = p - size
    return float(np.linalg.norm(np.maximum(d, 0)) + min(d.max(), 0))


class Hand:
    """The exported parts and the same convex pieces MuJoCo collided with."""

    def __init__(self, rig, manifest):
        self.rig, self.sha, self.glb = rig, digest(manifest), None
        raw, use = json.loads(Path(manifest).read_text()), manifest
        if raw.get("variant") == "working":   # 416 parts, read by the tool that runs them. It checks the proof, every file and the cast pads.
            from tools.working_grip import load_verified_working_416
            self.data, pieces, _, _ = load_verified_working_416(rig, Path(manifest), expected_manifest_sha256=self.sha)
            self._keep(raw, pieces)
            return
        if not any((Path(manifest).parent / p["stl"]).is_file() for p in raw["parts"]):
            from . import glb   # The part files were not kept. The assembly file holds the same triangles.
            self._folder = TemporaryDirectory(prefix="replay-parts-")   # Removed with this object.
            use, self.glb = glb.unpack(manifest, self._folder.name)
        self.data = inertia.read_manifest(rig, use)   # Checks frames, limits and every STL hash.
        self._keep(raw, replay.pieces(self.data, "slab"))

    def _keep(self, raw, pieces):
        need(raw.get("skeleton_sha256") == profile_sha(), "the hand export was made from another profile")
        self.skeleton = raw["skeleton_sha256"]
        self.parts = {p["name"]: p for p in self.data["parts"]}
        self.pieces = {}
        for name, link, _, v in pieces:
            self.pieces.setdefault(name, (link, []))[1].append(v)
        self._planes = {}

    def distance(self, part, p) -> float:
        """How far a point in link frame sits outside the nearest collision piece. Negative is inside."""
        if part not in self._planes:
            self._planes[part] = [ConvexHull(v).equations for v in self.pieces[part][1]]
        return min(float((e[:, :3] @ p + e[:, 3]).max()) for e in self._planes[part])


def friction(cfg, role) -> float:
    """MuJoCo uses the larger of the pair, and only approved pads get the soft value."""
    return max(cfg["mu"], cfg["soft_mu"] or 0) if role == GRIP[0] else cfg["mu"]


def source_drift(doc) -> list[str]:
    """Simulation files that differ from the ones the trial was recorded with."""
    want = doc["provenance"]["sha256"]
    return [k for k, f in SOURCES.items() if not (SIM / f).is_file() or want.get(k) != digest(SIM / f)]


def status(doc, sha, pins) -> tuple[bool, list[str]]:
    """(final, reasons it is only a preview)."""
    have, why = doc["provenance"]["sha256"], []
    row = next((r for r in pins["final"] if r["replay"] == sha), None)
    if row is None:
        why.append("its hash is not on the list of final trials")
    elif any(row.get(k) != have.get(k) for k in PIN_KEYS):
        why.append("its inputs differ from the ones signed off")
    if have.get("manifest_json") in pins["never_final"]:
        why.append(pins["never_final"][have["manifest_json"]])
    if not doc["publishable"]:
        why.append("the recorder marked it as not for publishing")
    if doc["provenance"].get("provisional") is not False:
        why.append("the hand export was provisional")
    if any(w in doc["trial"]["case"].lower() for w in ("smoke", "historic", "preflight", "draft")):
        why.append("it is labelled as a test run")
    if " by tools.working_grip" in (doc.get("adopted_from") or ""):
        why.append("it is an analysis trace of tools.working_grip, which is never a result")
    elif doc.get("adopted_from"):
        why.append("it does not record all the simulation code that made it")
    elif drift := source_drift(doc):
        why.append("simulation code has changed since: " + ", ".join(drift))
    return not why, why


def check(doc, hand) -> tuple[list, dict]:
    """Refuse a file that disagrees with itself or with the hand. Returns (link frames per frame, measured errors)."""
    need(doc.get("schema") == SCHEMA, f"expected {SCHEMA}, got {doc.get('schema')}")
    need(doc["qualification"] == "simulation_replay_only" and doc["controller_or_hardware_claim"] is False,
         "it claims more than a simulation replay")
    need(doc["units"] == UNITS and doc["frames_convention"]["world"] == "Z-up right-handed mm", "unknown units or axes")
    need(doc["collision_model"] == "mujoco_convex_slab_approximation", "it was not run on the exported collision pieces")
    p, rig = doc["provenance"], hand.rig
    need(p["rig"] == rig.name and p["geometry_id"] == rig.geometry_id(), "it was run on another hand geometry")
    need(p["skeleton_sha256"] == hand.skeleton, "it was run on another profile")
    need(p["manifest_sha256"] == p["sha256"]["manifest_json"] == hand.sha, "it was run on another hand export")
    need((p["variant"], p["part_count"]) == (hand.data["variant"], len(hand.parts)), "part count or variant differs")
    adopted = bool(doc.get("adopted_from"))   # Read by adopt.py, which compares any source hashes itself.
    changed = [] if adopted else sorted(set(source_drift(doc)) & set(NEEDED))
    need(not changed, "collision, friction or part roles have changed since it was run: " + ", ".join(changed))
    cfg, trial, frames, dt = doc["simulation_config"], doc["trial"], doc["frames"], doc["simulation_config"]["dt_s"]
    need(cfg["duration_s"] == grasp.END and cfg["mu"] > 0, "unexpected run length or friction")
    names, n = doc["commanded"]["joint_names"], round(cfg["duration_s"] / dt)
    need(names == list(rig.sk.JOINTS), "joint order differs")
    steps = sorted(set(range(0, n, cfg["stride_steps"])) | {n - 1})
    need([f["step"] for f in frames] == steps == sorted(steps) and len(frames) == cfg["frame_count"], "frames are missing or out of order")

    whole, history = doc["verdict"]["whole_pickup"], doc["verdict"]["historical_lift_only"]
    seen = whole["full_sequence_contacts"]["parts"]
    limits = np.rad2deg(rig.limits)
    z0 = frames[0]["object_pos_mm"][2]
    missing = set(doc.get("missing", ()))   # Only records.py sets this, for numbers a recording never held.
    need(missing <= {"friction", "depth", "support"} and (adopted or not missing), "it leaves out numbers this page needs")
    worst = dict(link_mm=0., hand_surface_mm=0., object_surface_mm=0., friction_ratio=0., balance=0.)
    placed, hold, grip = [], [], []
    for f in frames:
        at = f"at {f['t_s']} s"
        need(abs(f["t_s"] - f["step"] * dt) < 1e-4 and f["phase"] == phase_at(f["t_s"], release=cfg["release"]), f"time or phase is wrong {at}")
        q = np.array(f["q_deg"])
        need(len(q) == 20 and (q > limits[:, 0] - .2).all() and (q < limits[:, 1] + .2).all(), f"a joint is outside its range {at}")
        for k in ("palm_quat_wxyz", "object_quat_wxyz"):
            need(abs(np.linalg.norm(f[k]) - 1) < 1e-4, f"{k} is not a rotation {at}")
        need(abs(f["object_pos_mm"][2] - z0 - f["lift_mm"]) < 2e-3, f"lift is wrong {at}")
        need(f["at_cap"] is None and adopted if f["peak_torque_Nm"] is None else f["at_cap"] == (f["peak_torque_Nm"] >= cfg["torque_cap_Nm"] - 1e-5),
             f"torque limit flag is wrong {at}")
        need(abs(sum(c["normal_N"] for c in f["contacts"]) - f["normal_total_N"]) < 1e-3, f"contact forces do not add up {at}")
        palm, thing = matrix(f["palm_pos_mm"], f["palm_quat_wxyz"]), matrix(f["object_pos_mm"], f["object_quat_wxyz"])
        links = {k: palm @ t for k, t in rig.sk.frames(rig.named(q)).items()}
        placed.append(links)
        push = np.zeros(3)
        for c in f["contacts"]:
            what = f"{c['part']} {at}"
            part = hand.parts.get(c["part"])
            need(part and c["part"] in hand.pieces, f"unknown part {what}")
            need(c["body"] == part["body"] and c["material"] == part["material"], f"link or material differs, {what}")
            role = audit.classify_contact_part(c["part"], part["material"])
            need(c["bucket"] == role and c["approved_soft"] == (role == GRIP[0]), f"role differs, {what}")
            need(c["part"] in seen and c["normal_N"] <= seen[c["part"]]["peak_normal_N"] + 1e-3, f"stronger than the full-rate record, {what}")
            local, world, depth = np.array(c["pos_local_mm"]), np.array(c["pos_world_mm"]), UNKNOWN_DEPTH if "depth" in missing else c["max_depth_mm"]
            t = links[c["body"]]
            off = float(np.linalg.norm(t[:3, :3] @ local + t[:3, 3] - world))
            need(off < .01, f"contact is {off:.3f} mm from its link, {what}")
            # A patch is the average of its points. On a curved face that sits slightly inside, and
            # across two collision pieces it can sit slightly outside both.
            a = hand.distance(c["part"], local)
            b = object_distance(trial, thing[:3, :3].T @ (world - thing[:3, 3]))
            need(-1 < a < depth + .25 and -1 < b < depth + .05, f"contact is off the surface ({a:.2f}, {b:.2f} mm), {what}")
            normal, rub = np.array(c["normal_world"]), np.zeros(3) if "friction" in missing else np.array(c["friction_world_N"])
            ratio = float(np.linalg.norm(rub) / max(c["normal_N"], .05))
            need(ratio <= friction(cfg, role) * 1.02 + 1e-3, f"friction is above its limit, {what}")
            push += c["normal_N"] * normal + rub
            for k, v in dict(link_mm=off, hand_surface_mm=abs(a), object_surface_mm=abs(b), friction_ratio=ratio).items():
                worst[k] = max(worst[k], v)
        if f["t_s"] >= grasp.HOLD and f["contacts"] and not f["support_N"]:
            hold.append(push)
            grip.append(sum(friction(cfg, c["bucket"]) * c["normal_N"] for c in f["contacts"]))
    score = history["score"]
    need(abs(frames[-1]["lift_mm"] - score["end_lift_mm"]) < 2e-3, "end lift differs from the verdict")
    need(max(f["slip_mm"] for f in frames) <= score["max_slip_mm"] + 2e-3 + (doc.get("slack_mm", 0.) if adopted else 0.), "movement in the hand is above the recorded peak")
    if score["retained"] and not cfg["shake_mps2"]:   # Forces on a held object must add up to its weight.
        weight = trial["mass_g"] * 9.81e-3
        short = np.linalg.norm(np.array(hold) - [0, 0, weight], axis=1)
        if "friction" in missing:   # Only a bound: what the straight pushes leave over must be within reach of friction.
            need((short <= grip).all(), "the recorded pushes cannot hold the object at this friction")
        else:
            worst["balance"] = float(np.linalg.norm(np.mean(hold, axis=0) - [0, 0, weight]) / weight)
            need(worst["balance"] < .1, "forces on the held object do not carry its weight")
    bad = [k for k, v in seen.items() if v["bucket"] not in GRIP]
    clean = whole["whole_pickup_class"] in CLEAN
    need(clean == (not whole["no_go_reasons"]) and not (clean and (bad or not score["retained"])), "the verdict contradicts its own reasons")
    if adopted and not doc.get("exact"):   # Its link points were worked out from its world points, so this one would compare a number with itself.
        worst["link_mm"] = None
        if score["retained"]:
            worst["solver_balance"] = abs(score["mean_up_N"] - score["weight_N"]) / score["weight_N"]   # At every solver step.
    if "friction" in missing:
        worst["friction_ratio"] = worst["balance"] = None
    return placed, {k: v if v is None else round(v, 5) for k, v in worst.items()}


def sliding(doc, placed) -> list[dict]:
    """Slide of each contact since it began, mm. Worked out from the recorded poses, so it is derived.

    A point fixed to the hand part and one fixed to the object start together at
    a recorded contact. Their sideways separation one frame later is the slide.
    """
    out, total, frames = [], {}, doc["frames"]
    for k, f in enumerate(frames):
        now = {c["part"]: c for c in f["contacts"]}
        total = {p: total.get(p, 0.) for p in now}
        if k:
            a, b = (matrix(g["object_pos_mm"], g["object_quat_wxyz"]) for g in (frames[k - 1], f))
            for c in frames[k - 1]["contacts"]:
                if c["part"] not in now:
                    continue
                world = np.array([*c["pos_world_mm"], 1.])
                gap = (placed[k][c["body"]] @ np.array([*c["pos_local_mm"], 1.]) - b @ np.linalg.inv(a) @ world)[:3]
                n = np.array(c["normal_world"])
                total[c["part"]] += float(np.linalg.norm(gap - n * (n @ gap)))
        out.append({p: round(v, 3) for p, v in total.items()})
    return out


def creep(doc, slide) -> dict | None:
    """The most a contact slid during the hold although its friction never reached the limit.

    Solid friction would stop this. MuJoCo softens friction, so held objects drift.
    """
    cfg, rows = doc["simulation_config"], {}
    if "friction" in doc.get("missing", ()):
        return None
    for f, s in zip(doc["frames"], slide, strict=True):
        if f["phase"] == "hold":
            for c in f["contacts"]:
                use = np.linalg.norm(c["friction_world_N"]) / max(1e-6, friction(cfg, c["bucket"]) * c["normal_N"])
                rows.setdefault(c["part"], []).append((s[c["part"]], float(use)))
    slid = [(r[-1][0] - r[0][0], max(u for _, u in r)) for r in rows.values() if max(u for _, u in r) < .98]
    return dict(mm=round(max(slid)[0], 2), use=round(max(slid)[1], 3)) if slid else None
