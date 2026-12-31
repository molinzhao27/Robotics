"""Self-contained reproducible sibling replay for the locked 95 g Option C cylinder controller.

Analysis-only simulation (`analysis_only_simulation: true`, `eligible_or_publishable: false`).
Replays the locked `stock227` winner (`s3_ease_hi_tilt10`, `fp=180643c5a78ded22...`) alongside the
adverse saturated baseline (`stock226_cyl_baseline`, `0.210 N*m` / `3.122 s` at cap / `3.05 N`
`drive_thumb_mcp_stator` contact) against a verified 416-part `tools.working_hand` export.

Honest power-wrap reporting:
  - Explicitly distinguishes (1) `soft_elastomer_pad`, (2) `structural_finger_wrap` (intentional
    bare-palm power-wrap contact on links/cheeks/yokes/blades), and (3) `unacceptable_contact`
    (screw, motor stator/rotor/drive, wire/tap/loom, nail, clearance hood, unknown material).
  - Never makes a fake `pad_only_clean` claim when structural wrap contacts occur.
  - Reuses `tools.working_grip`'s fail-closed `hand_self_contacts` / `hand_fixture_contacts`,
    time-resolved achieved `curl_gaps` (`>= 2.2 mm`), `<= 60 deg` CMC reserve, `0.21 N*m` torque cap
    and saturation reporting, and 55-body reference wire/tap clearance (object + table).
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass, replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from simulation.model import quat, vec, xml
from slim.simulation import audit as audits, grasp, inertia, model as models, replay as sim_replay, rig as rigs, score
from slim.simulation.comparative import clean_grasp_verdict
from slim.simulation.grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, dump, shifted,
)
from slim.simulation.rig import CONTACT, MM, SERVO
from slim.simulation.search.geometry import object_fcl
from slim.simulation.search.robustness import build_reference_loom_fcl
from slim.simulation.tips_only.compare import classify_tips_only_verdict
from slim.simulation.trial_replay.whole_pickup import StepContactAccumulator, evaluate_whole_pickup

from .locked import (
    CMC_RESERVE_MAX_DEG,
    FRICTION_MU_NOMINAL,
    HALF_STEP_DT_S,
    LOCKED_GEOMETRY_ID,
    SELF_CURL_MIN_MM,
    _trial_from_locked,
)
from .manifest import EXPECTED_REFERENCE_PARTS, load_verified_working_416
from .replay import (
    APPROACH_SAMPLE_S,
    CURL_SAMPLE_S,
    MOTION_SAMPLE_S,
    _motion_sample_pairs,
    build_ref_loom_bounds,
    compute_motion_min_ref_clearances_mm,
    measure_trajectory_curl_gaps,
    require_contact_list,
)

CYLINDER_SCHEMA = "hand20.working_grip.cylinder_replay.v0.1"
TORQUE_CAP_NM = float(SERVO["torque_cap_Nm"])
TORQUE_SAT_THRESHOLD_NM = TORQUE_CAP_NM - 0.001
LOW_FRICTION_MU = float(CONTACT["slick_friction"])  # 0.08

LOCKED_CYL_FINGERPRINT_SHA256 = "180643c5a78ded2222b2f494ab739c7ae46b3a1aba9c2bdfdd60919f37d648ad"
ADVERSE_BASELINE_FINGERPRINT_SHA256 = "77137131d5eccc2a883f0200537723753453af6d23c64fa07094d8bb49abfe60"

STOCK227_CHECK_CASES: tuple[tuple[str, dict[str, float]], ...] = (
    ("chk_o0_+++", dict(up=1.2, along=1.2, depth=1.2)),
    ("chk_o7_---", dict(up=-1.2, along=-1.2, depth=-1.2)),
)
STOCK227_CHECK_SHA256 = "ab2d1b282d3cb228bacf951bf19e3f6183d5571b521ba3eb2ef05dfbb79b2580"

CYL_HOLDOUT16_SEED = 20261230228
CYL_HOLDOUT16_BOUND_MM = 2.0

# Structural finger/thumb link bodies allowed ONLY as explicitly labeled bare-palm power-wrap contacts
# (never motor stators/rotors/drives, screws, wires/taps/looms, nails, or clearance hoods).
STRUCTURAL_WRAP_SUFFIXES = ("_link", "_cheek", "_yoke", "_blade")
UNACCEPTABLE_NAME_TOKENS = ("drive_", "stator", "rotor", "screw", "tap_", "loom_", "nail", "hood", "shell", "board", "pcb")

LOCKED_CYL_DICT = {
    "name": "s3_ease_hi_tilt10",
    "strategy": "subtle_wrist_tilt",
    "tilt_x_deg": 10.0,
    "trial": {
        "name": "cylinder",
        "shape": "cylinder",
        "size_mm": [20, 72],
        "mass_g": 95,
        "center_mm": [1.862, 95.082, -39.463],
        "pre": [
            [-0.496, 1.874, 8.439, 7.984],
            [0.32, 3.745, 10.088, 7.832],
            [0.204, 3.584, 4.644, 1.668],
            [-0.3, 3.613, 0.0, 0.0],
            [80.461, 35.898, 53.821, 21.714],
        ],
        "grip": [
            [0.252, 36.404, 56.495, 49.727],
            [-0.129, 43.376, 66.709, 50.515],
            [0.163, 32.933, 47.88, 58.668],
            [-0.351, 18.303, 13.229, 59.578],
            [41.52, 27.73, 43.882, 30.056],
        ],
        "digits": ["index", "middle", "ring", "little", "thumb"],
        "across": True,
        "stand_mm": 0,
        "geometry_id": LOCKED_GEOMETRY_ID,
    },
}

ADVERSE_BASELINE_CYL_DICT = {
    "name": "stock226_cyl_baseline",
    "strategy": "baseline",
    "tilt_x_deg": 0.0,
    "trial": {
        "name": "cylinder",
        "shape": "cylinder",
        "size_mm": [20, 72],
        "mass_g": 95,
        "center_mm": [1.862, 95.082, -39.463],
        "pre": [
            [-0.496, 1.874, 8.439, 7.984],
            [0.32, 3.745, 10.088, 7.832],
            [0.204, 3.584, 4.644, 1.668],
            [-0.3, 3.613, 0.0, 0.0],
            [80.461, 35.898, 53.821, 21.714],
        ],
        "grip": [
            [0.252, 47.404, 62.495, 49.727],
            [-0.129, 47.376, 66.709, 50.515],
            [0.163, 43.933, 53.88, 58.668],
            [-0.351, 18.303, 13.229, 59.578],
            [57.52, 21.73, 43.882, 22.056],
        ],
        "digits": ["index", "middle", "ring", "little", "thumb"],
        "across": True,
        "stand_mm": 0,
        "geometry_id": LOCKED_GEOMETRY_ID,
    },
}

PRIOR_STOCK227_BENCHMARK = {
    "note": (
        "Provisional 412+4 stock227 reference only (NOT final newly-wired 416 proof). Preserves both "
        "the adverse saturated baseline (0.210 N*m, 3.122 s at cap, 3.05 N drive_thumb_mcp_stator hit) "
        "and the locked s3_ease_hi_tilt10 winner (0.1462 N*m, 0.0 s at cap, 0.0 N stator hit, "
        "5 explicit bare-palm structural finger wrap contacts)."
    ),
    "adverse_baseline": {
        "candidate_id": "stock226_cyl_baseline",
        "peak_torque_Nm": 0.210,
        "at_cap_s": 3.122,
        "stator_hit_N": 3.05,
        "stator_part": "drive_thumb_mcp_stator",
    },
    "locked_winner": {
        "candidate_id": "s3_ease_hi_tilt10",
        "fingerprint_sha256": LOCKED_CYL_FINGERPRINT_SHA256,
        "peak_torque_Nm": 0.1462,
        "torque_margin_pct": 30.4,
        "at_cap_s": 0.0,
        "stator_hit_N": 0.0,
        "pad_load_share": 0.1731,
        "structural_wrap_parts": ["index_mcp_cheek", "little_mcp_link", "middle_mcp_cheek", "thumb_ip_blade", "thumb_mcp_yoke"],
        "motion_min_loom_mm": 2.214,
    },
}


@dataclass(frozen=True)
class CylSpec:
    name: str
    strategy: str
    trial: Trial
    tilt_x_deg: float = 0.0


def build_cyl_holdout16(seed: int = CYL_HOLDOUT16_SEED) -> tuple[tuple[str, dict[str, float]], ...]:
    """Predeclared independent 16-case placement holdout in [-2.0, +2.0]^3 mm (2 per octant, disjoint from check2)."""
    rng = np.random.default_rng(seed)
    octants = [(su, sa, sd) for su in (1, -1) for sa in (1, -1) for sd in (1, -1)]
    out, idx = [], 0
    for _ in range(2):
        for oi, (su, sa, sd) in enumerate(octants):
            u = round(float(np.clip(su * rng.uniform(0.25, 1.90) + rng.normal(0.0, 0.08), -CYL_HOLDOUT16_BOUND_MM, CYL_HOLDOUT16_BOUND_MM)), 2)
            a = round(float(np.clip(sa * rng.uniform(0.25, 1.90) + rng.normal(0.0, 0.08), -CYL_HOLDOUT16_BOUND_MM, CYL_HOLDOUT16_BOUND_MM)), 2)
            d = round(float(np.clip(sd * rng.uniform(0.25, 1.90) + rng.normal(0.0, 0.08), -CYL_HOLDOUT16_BOUND_MM, CYL_HOLDOUT16_BOUND_MM)), 2)
            out.append((f"cyl16_{idx:02d}_o{oi}", dict(up=u, along=a, depth=d)))
            idx += 1
    return tuple(out)


CYL_HOLDOUT16_CASES = build_cyl_holdout16(CYL_HOLDOUT16_SEED)
CYL_HOLDOUT16_SHA256 = sha256(
    json.dumps(CYL_HOLDOUT16_CASES, sort_keys=True, separators=(",", ":")).encode("utf-8")
).hexdigest()


def cyl_recipe_fingerprint(d: dict) -> str:
    tr = _trial_from_locked(d["trial"])
    payload = json.dumps(
        dict(name=d["name"], strategy=d["strategy"], trial=dump(tr), tilt_x_deg=float(d["tilt_x_deg"])),
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return sha256(payload).hexdigest()


def build_locked_cylinder_spec(d: dict = LOCKED_CYL_DICT) -> CylSpec:
    fp = cyl_recipe_fingerprint(d)
    if fp != LOCKED_CYL_FINGERPRINT_SHA256:
        raise ValueError(f"Locked cylinder recipe tampered: got {fp}, expected {LOCKED_CYL_FINGERPRINT_SHA256}")
    return CylSpec(
        name=d["name"],
        strategy=d["strategy"],
        trial=_trial_from_locked(d["trial"]),
        tilt_x_deg=float(d["tilt_x_deg"]),
    )


def build_adverse_baseline_cylinder_spec(d: dict = ADVERSE_BASELINE_CYL_DICT) -> CylSpec:
    fp = cyl_recipe_fingerprint(d)
    if fp != ADVERSE_BASELINE_FINGERPRINT_SHA256:
        raise ValueError(f"Adverse baseline cylinder recipe tampered: got {fp}, expected {ADVERSE_BASELINE_FINGERPRINT_SHA256}")
    return CylSpec(
        name=d["name"],
        strategy=d["strategy"],
        trial=_trial_from_locked(d["trial"]),
        tilt_x_deg=float(d["tilt_x_deg"]),
    )


def verify_cylinder_locked_integrity() -> dict[str, str]:
    """Fail-closed SHA-256 verification of locked cylinder winner, adverse baseline, check2, and holdout16."""
    win_fp = cyl_recipe_fingerprint(LOCKED_CYL_DICT)
    if win_fp != LOCKED_CYL_FINGERPRINT_SHA256:
        raise ValueError(f"Locked cylinder winner SHA mismatch: {win_fp} != {LOCKED_CYL_FINGERPRINT_SHA256}")
    base_fp = cyl_recipe_fingerprint(ADVERSE_BASELINE_CYL_DICT)
    if base_fp != ADVERSE_BASELINE_FINGERPRINT_SHA256:
        raise ValueError(f"Adverse baseline SHA mismatch: {base_fp} != {ADVERSE_BASELINE_FINGERPRINT_SHA256}")
    chk_sha = sha256(
        json.dumps(STOCK227_CHECK_CASES, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    if chk_sha != STOCK227_CHECK_SHA256:
        raise ValueError(f"STOCK227_CHECK_CASES SHA mismatch: {chk_sha} != {STOCK227_CHECK_SHA256}")
    ho_sha = sha256(
        json.dumps(CYL_HOLDOUT16_CASES, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    if ho_sha != CYL_HOLDOUT16_SHA256:
        raise ValueError(f"CYL_HOLDOUT16_CASES SHA mismatch: {ho_sha} != {CYL_HOLDOUT16_SHA256}")
    return {
        "locked_cylinder_sha256": win_fp,
        "adverse_baseline_sha256": base_fp,
        "stock227_check2_sha256": chk_sha,
        "cylinder_holdout16_sha256": ho_sha,
    }


def classify_cylinder_contact_role(part_name: str, material: str | None) -> str:
    """Explicit 3-way honest classification for bare-palm cylinder power-wrap contacts.

    Returns one of:
      - `soft_elastomer_pad`: approved cast fingertip cup or thumb_ip_pad
      - `structural_finger_wrap`: bare structural finger/thumb link/cheek/yoke/blade (explicitly labeled)
      - `unacceptable_contact`: screw, motor stator/rotor/drive, wire/tap/loom, nail, hood, palm/board, or unknown
    """
    low = part_name.lower()
    if any(tok in low for tok in UNACCEPTABLE_NAME_TOKENS):
        return "unacceptable_contact"
    bucket = audits.classify_contact_part(part_name, material)
    if bucket == "soft_elastomer_pad":
        return "soft_elastomer_pad"
    if bucket in ("screw", "nail", "clearance_hood", "unknown_material"):
        return "unacceptable_contact"
    if low.endswith(STRUCTURAL_WRAP_SUFFIXES) and any(
        low.startswith(f"{d}_") for d in ("index", "middle", "ring", "little", "thumb")
    ):
        return "structural_finger_wrap"
    return "unacceptable_contact"


def build_cyl_scene(rig, inertials, spec: CylSpec, *, off_kw=None, mu=None, cad=None):
    """Exact unmodified `stock227` cylinder MuJoCo scene builder (horizontal or subtle wrist tilt)."""
    tr = shifted(spec.trial, **(off_kw or {}))
    if abs(spec.tilt_x_deg) < 1e-9:
        return grasp.scene(rig, inertials, tr, mu=mu, cad=cad), None
    tree = models.hand(rig, inertials, keyframes=False)
    world, actuators = tree.find("worldbody"), tree.find("actuator")
    mu_val = CONTACT["sliding_friction"] if mu is None else mu
    surface = tree.find("default/geom")
    surface.set("friction", vec([mu_val, 0.0, 0.0]))
    surface.set("condim", "3")
    R0 = grasp.stage_rotation(tr)
    R = Rotation.from_euler("x", spec.tilt_x_deg, degrees=True).as_matrix() @ R0
    app_axis = R[:, 2]
    obj_w = np.array([0.0, 0.0, tr.size_mm[-1] * MM])
    w_arr = obj_w - R @ (np.array(tr.center_mm) * MM)
    start = w_arr + APPROACH * app_axis
    palm = world.find("body")
    world.remove(palm)
    stage = ET.SubElement(world, "body", name="carriage", pos=vec(start))
    ET.SubElement(stage, "inertial", mass="0.2", pos="0 0 0", diaginertia="0.0002 0.0002 0.0002")
    for name, direction in (("stage_x", [1, 0, 0]), ("stage_y", [0, 1, 0]), ("stage_z", [0, 0, 1])):
        ET.SubElement(stage, "joint", name=name, type="slide", axis=vec(direction))
        ET.SubElement(
            actuators, "position", name=name, group="1", joint=name, kp="25000", kv="300",
            forcerange="-50 50", ctrlrange="-0.08 0.08",
        )
    palm.set("quat", quat(R))
    stage.append(palm)
    support = dict(
        contype="1", conaffinity=str(models.every(rig)), friction="0.65 0 0", condim="3", rgba="0.65 0.66 0.66 1",
    )
    ET.SubElement(world, "geom", name="table", type="plane", size="0.35 0.35 0.01", **support)
    body = ET.SubElement(world, "body", name="object", pos=vec(obj_w))
    ET.SubElement(body, "freejoint", name="object")
    ET.SubElement(
        body, "geom", name="object", type=tr.shape, size=vec(np.array(tr.size_mm) * MM),
        mass=vec(tr.mass_g / 1000.0), contype="1", conaffinity=str(models.every(rig)), rgba="0.94 0.52 0.18 1",
    )
    if cad is not None:
        cad(tree)
    return tree, app_axis


def simulate_cylinder_416(
    rig,
    inertials,
    data: dict,
    spec: CylSpec,
    *,
    cad,
    solids: audits.Solids,
    ref_ctx,
    off_kw: dict | None = None,
    unpowered: bool = False,
    release: bool = False,
    mu: float | None = None,
    dt: float = 0.001,
    case_label: str = "nominal",
) -> dict:
    """Run unmodified MuJoCo cylinder physics with fail-closed self-contact, curl, wire, and saturation audits."""
    tr = shifted(spec.trial, **(off_kw or {}))
    grasp.check(rig, tr)
    tree, app_axis = build_cyl_scene(rig, inertials, spec, off_kw=off_kw, mu=mu, cad=cad)
    m = mj.MjModel.from_xml_string(xml(tree))
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1
    d = mj.MjData(m)
    joints, digits = rig.sk.JOINTS, rig.sk.DIGITS
    pre, grip = np.deg2rad(np.ravel(tr.pre)), np.deg2rad(np.ravel(tr.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    hand_v = np.array([m.joint(j).dofadr[0] for j in joints])
    d.qpos[hand_q] = pre
    n = round(END / dt)
    t = np.arange(n) * dt
    scale = _ramp(t, CLOSE, PRELOAD) * (1.0 - _ramp(t, RELEASE_START, RELEASE_END) if release else 1.0)
    targets = pre[None, :] + scale[:, None] * (grip - pre)[None, :]
    if app_axis is None:
        stage = np.column_stack((-APPROACH * _ramp(t, START, CLOSE), LIFT * _ramp(t, RAISE, HOLD)))
    else:
        stage = (
            -APPROACH * _ramp(t, START, CLOSE)[:, None] * app_axis[None, :]
            + LIFT * _ramp(t, RAISE, HOLD)[:, None] * np.array([[0.0, 0.0, 1.0]])
        )
    controls = np.column_stack((targets, stage))

    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id}
    groups = (*digits, "palm")
    group_idx = {
        i: groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
        for i in range(m.ngeom)
        if i not in supports and i != object_geom
    }
    part_mat = {p["name"]: str(p.get("material") or "") for p in data["parts"]}

    mj.mj_forward(m, d)
    gap = min(
        mj.mj_geomDistance(m, d, i, object_geom, 0.3, None)
        for i in group_idx
        if (
            (m.geom_contype[i] & m.geom_conaffinity[object_geom])
            or (m.geom_contype[object_geom] & m.geom_conaffinity[i])
        )
    )
    initial_self_depth = max(
        (
            max(0.0, -c.dist)
            for c in d.contact
            if c.geom1 not in supports and c.geom2 not in supports and object_geom not in (c.geom1, c.geom2)
        ),
        default=0.0,
    )

    q, speed, torque = [np.empty((n, 20)) for _ in range(3)]
    wrist, center, rotation, palm_quat = np.empty((n, 3)), np.empty((n, 3)), np.empty((n, 4)), np.empty((n, 4))
    normal = np.zeros((n, len(groups)))
    supported, table_touch, self_depth, object_depth, hand_up = np.zeros((5, n))
    force, touches, self_pairs, brushed = np.zeros(6), [], {}, {}
    every_40ms = round(0.04 / dt)
    acc = StepContactAccumulator(dt, release=release)
    part_all: dict[str, dict] = {}

    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i], palm_quat[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj], d.xquat[palm]
        torque[i] = d.actuator_force[:20]

        step_obj: dict[str, list] = {}
        step_fix: list[tuple[str, str, float, float]] = []
        step_self: list[tuple[str, str, str, str, float, float]] = []

        for k, c in enumerate(d.contact):
            a, b = c.geom1, c.geom2
            if a == object_geom or b == object_geom:
                other = b if a == object_geom else a
                mj.mj_contactForce(m, d, k, force)
                if other in supports:
                    supported[i] += force[0]
                    continue
                normal[i, group_idx[other]] += force[0]
                depth_mm = max(0.0, -float(c.dist) / MM)
                object_depth[i] = max(object_depth[i], -c.dist)
                sign = 1.0 if b == object_geom else -1.0
                frame = c.frame.reshape(3, 3) * sign
                hand_up[i] += frame[:, 2] @ force[:3]
                if i % every_40ms == 0 and force[0] > 1e-4:
                    link = m.geom_bodyid[other]
                    local = d.xmat[link].reshape(3, 3).T
                    touches.append((
                        t[i], m.geom(other).name, m.body(link).name, force[0],
                        local @ (c.pos - d.xpos[link]) / MM, local @ frame[0],
                        float(np.linalg.norm(force[1:3]) / force[0]),
                    ))
                if force[0] > 1e-4:
                    gname = m.geom(other).name
                    pname = audits.part_of(gname) if gname.startswith("cad_") else gname
                    bname = m.body(m.geom_bodyid[other]).name
                    mat = part_mat.get(pname, "")
                    bkt = audits.classify_contact_part(pname, mat)
                    role = classify_cylinder_contact_role(pname, mat)
                    cur = step_obj.get(pname)
                    if cur is None:
                        step_obj[pname] = [bname, mat, bkt, float(force[0]), depth_mm]
                    else:
                        cur[3] += float(force[0])
                        if depth_mm > cur[4]:
                            cur[4] = depth_mm
                    rec = part_all.setdefault(pname, dict(role=role, peak_N=0.0, sum_N=0.0))
                    rec["peak_N"] = max(rec["peak_N"], float(force[0]))
                    rec["sum_N"] += float(force[0])
            elif a in supports or b in supports:
                table_touch[i] = 1
                hand_id = b if a in supports else a
                fix_id = a if a in supports else b
                hname, fname = m.geom(hand_id).name, m.geom(fix_id).name
                brushed.setdefault(hname, round(float(t[i]), 3))
                mj.mj_contactForce(m, d, k, force)
                step_fix.append((hname, fname, float(force[0]), max(0.0, -float(c.dist) / MM)))
            else:
                depth_mm = max(0.0, -float(c.dist) / MM)
                self_depth[i] = max(self_depth[i], -c.dist)
                ga, gb = m.geom(a).name, m.geom(b).name
                ba, bb = m.body(m.geom_bodyid[a]).name, m.body(m.geom_bodyid[b]).name
                pair = tuple(sorted((ga, gb)))
                self_pairs[pair] = max(self_pairs.get(pair, 0.0), depth_mm)
                mj.mj_contactForce(m, d, k, force)
                step_self.append((ga, gb, ba, bb, float(force[0]), depth_mm))

        acc.record_step(float(t[i]), {k: tuple(val) for k, val in step_obj.items()}, step_fix, step_self)

    if np.any(d.warning.number) or not np.isclose(d.time, END, atol=dt):
        raise RuntimeError(f"{spec.name}: MuJoCo warning or reset {d.warning.number}")

    v = dict(
        t=t, q=q, speed=speed, torque=torque, wrist=wrist, center=center, rotation=rotation, normal=normal,
        supported=supported, table_touch=table_touch, self_depth=self_depth, object_depth=object_depth,
        start_gap=gap, initial_self_depth=initial_self_depth, hand_up=hand_up, palm_quat=d.xquat[palm].copy(),
        touches=touches, self_pairs=self_pairs, brushed=brushed, loads=None,
    )
    sc = score.score(rig, tr, case_label, v)
    ta = audits.audit(rig, solids, tr, v, samples=12)
    hc = clean_grasp_verdict(sc, ta)
    ht = classify_tips_only_verdict(sc, ta)
    wp = evaluate_whole_pickup(v, acc, sc, hc, ht, ta["path"], release=release)
    contacts = wp["full_sequence_contacts"]

    # Honest torque & saturation audit (0.21 N*m cap)
    abs_tq = np.abs(torque)
    rms_tq = np.sqrt(np.mean(torque * torque, axis=0))
    peak_tq = float(abs_tq.max())
    worst_j = joints[int(np.argmax(abs_tq.max(axis=0)))]
    at_cap_s = round(float((abs_tq.max(axis=1) >= TORQUE_SAT_THRESHOLD_NM).sum() * dt), 3)
    margin_pct = round(100.0 * max(0.0, TORQUE_CAP_NM - peak_tq) / TORQUE_CAP_NM, 1)
    torque_saturated = bool(at_cap_s > 0.0)

    # Achieved CMC & time-resolved curl audit
    max_cmd_cmc = round(float(np.rad2deg(targets[:, 17]).max()), 3)
    max_act_cmc = round(float(max(np.rad2deg(q[:, 17]).max(), np.rad2deg(d.qpos[hand_q[17]]))), 3)
    within_60 = bool(max_cmd_cmc <= CMC_RESERVE_MAX_DEG and max_act_cmc <= CMC_RESERVE_MAX_DEG)
    curl = measure_trajectory_curl_gaps(
        rig, np.asarray(tr.pre), np.asarray(tr.grip), targets, q, d.qpos[hand_q], dt
    )

    # 55-body reference wire/tap clearance (object + table)
    r_names, r_bodies, r_bvhs, r_bounds, cyl_fcl, cyl_r_mm = ref_ctx
    wire_clr = compute_motion_min_ref_clearances_mm(
        rig, r_names, r_bodies, r_bvhs, r_bounds, cyl_fcl, cyl_r_mm,
        q, wrist, palm_quat, center, rotation, _motion_sample_pairs(n, dt), stand_mm=0.0,
    )

    # Honest 3-way object contact breakdown (NEVER fake pad_only_clean!)
    tot_sum = sum(r["sum_N"] for r in part_all.values()) or 1.0
    pad_parts = {k: round(r["peak_N"], 3) for k, r in part_all.items() if r["role"] == "soft_elastomer_pad"}
    wrap_parts = {k: round(r["peak_N"], 3) for k, r in part_all.items() if r["role"] == "structural_finger_wrap"}
    unacc_parts = {k: round(r["peak_N"], 3) for k, r in part_all.items() if r["role"] == "unacceptable_contact"}
    pad_share = round(sum(r["sum_N"] for r in part_all.values() if r["role"] == "soft_elastomer_pad") / tot_sum, 4)
    wrap_peak_N = round(max(wrap_parts.values(), default=0.0), 3)
    unacc_peak_N = round(max(unacc_parts.values(), default=0.0), 3)

    fix_hits = len(require_contact_list(contacts, "hand_fixture_contacts"))
    self_hits = len(require_contact_list(contacts, "hand_self_contacts"))
    wire_hit = bool(float(wire_clr["motion_min_loom_mm"]) <= 0.0 or float(wire_clr["wire_table_min_mm"]) <= 0.0)
    unacc_fail = bool(unacc_peak_N > 1e-4 or wire_hit)
    safety_fail = bool(unacc_fail or fix_hits > 0 or self_hits > 0)
    pad_only_clean = bool(
        bool(sc["retained"])
        and len(wrap_parts) == 0
        and not safety_fail
        and within_60
        and bool(curl["curl_rule_2_2mm_ok"])
        and not torque_saturated
    )
    power_wrap_safe_retained = bool(
        bool(sc["retained"])
        and not safety_fail
        and within_60
        and bool(curl["curl_rule_2_2mm_ok"])
        and not torque_saturated
    )

    return dict(
        candidate=spec.name,
        strategy=spec.strategy,
        case=case_label,
        sim_retained=bool(sc["retained"]),
        pad_only_clean=pad_only_clean,
        power_wrap_safe_retained=power_wrap_safe_retained,
        safety_contact_failure=safety_fail,
        unacceptable_contact_failure=unacc_fail,
        torque_saturated=torque_saturated,
        failed=sc["failed"],
        end_lift_mm=sc["end_lift_mm"],
        max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"],
        end_normal_N=sc["end_normal_N"],
        peak_torque_Nm=round(peak_tq, 4),
        torque_margin_pct=margin_pct,
        worst_joint=worst_j,
        at_cap_s=at_cap_s,
        max_rms_Nm=round(float(rms_tq.max()), 4),
        within_60deg_cmc=within_60,
        max_cmd_thumb_cmc_deg=max_cmd_cmc,
        max_actual_thumb_cmc_deg=max_act_cmc,
        pad_load_share=pad_share,
        pad_parts_peak_N=json.dumps(pad_parts, sort_keys=True),
        structural_wrap_contact_count=len(wrap_parts),
        structural_wrap_peak_N=wrap_peak_N,
        structural_wrap_parts_peak_N=json.dumps(wrap_parts, sort_keys=True),
        unacceptable_contact_count=len(unacc_parts),
        unacceptable_peak_N=unacc_peak_N,
        unacceptable_parts_peak_N=json.dumps(unacc_parts, sort_keys=True),
        fixture_hits=fix_hits,
        self_hits=self_hits,
        **curl,
        **wire_clr,
    )


def evaluate_cylinder_controls(ctrl_rows: list[dict]) -> dict[str, bool]:
    by = {r["case"]: r for r in ctrl_rows}
    held_open = by["held_open"]
    limp = by["unpowered_limp"]
    rel = by["release"]
    low_f = by["low_friction_mu0.08"]
    half = by["half_step_dt0.0005"]
    return dict(
        held_open_dropped=bool((not held_open["sim_retained"]) and float(held_open["end_lift_mm"]) < 5.0),
        unpowered_limp_dropped=bool((not limp["sim_retained"]) and float(limp["peak_torque_Nm"]) == 0.0),
        release_dropped=bool((not rel["sim_retained"]) and float(rel["end_normal_N"]) < 0.02 and float(rel["end_lift_mm"]) < 15.0),
        low_friction_dropped=bool((not low_f["sim_retained"]) and float(low_f["end_lift_mm"]) < 15.0),
        half_step_safe_retained=bool(half["power_wrap_safe_retained"]),
        controls_ok=bool(
            (not held_open["sim_retained"]) and float(held_open["end_lift_mm"]) < 5.0
            and (not limp["sim_retained"]) and float(limp["peak_torque_Nm"]) == 0.0
            and (not rel["sim_retained"]) and float(rel["end_normal_N"]) < 0.02 and float(rel["end_lift_mm"]) < 15.0
            and (not low_f["sim_retained"]) and float(low_f["end_lift_mm"]) < 15.0
            and bool(half["power_wrap_safe_retained"])
        ),
    )


def _write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def run_cylinder_replay(
    manifest_path: Path,
    *,
    expected_manifest_sha256: str,
    out_dir: Path,
    mode: str = "full",
    expected_skeleton_sha256: str | None = None,
    expected_wire_stamp: str | None = None,
    bare_parent: Path | None = None,
    bare_sha256: str | None = None,
    plate_parent: Path | None = None,
    plate_sha256: str | None = None,
) -> dict:
    """Run reproducible cylinder replay on a verified 416 working manifest."""
    if mode not in ("nominal", "check", "full"):
        raise ValueError(f"Unsupported mode {mode!r}; expected 'nominal', 'check', or 'full'")

    t0 = monotonic()
    locked_hashes = verify_cylinder_locked_integrity()
    rig = rigs.load("slim")
    data416, pieces416, cov416, proof = load_verified_working_416(
        rig,
        manifest_path,
        expected_manifest_sha256=expected_manifest_sha256,
        expected_skeleton_sha256=expected_skeleton_sha256,
        expected_wire_stamp=expected_wire_stamp,
        bare_parent=bare_parent,
        bare_sha256=bare_sha256,
        plate_parent=plate_parent,
        plate_sha256=plate_sha256,
    )

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    inert416 = inertia.resolve(rig, data416)
    solids416 = audits.Solids(data416)
    cad416 = sim_replay.contacts(rig, pieces416)

    win_spec = build_locked_cylinder_spec()
    base_spec = build_adverse_baseline_cylinder_spec()

    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data416)
    if len(ref_names) != EXPECTED_REFERENCE_PARTS:
        raise ValueError(f"Expected {EXPECTED_REFERENCE_PARTS} reference bodies, got {len(ref_names)}")
    ref_bounds = build_ref_loom_bounds(data416, ref_names)
    cyl_fcl = object_fcl(win_spec.trial)
    ref_ctx = (ref_names, ref_bodies, ref_bvhs, ref_bounds, cyl_fcl, float(np.linalg.norm([20.0, 72.0])))

    # 1. Adverse baseline nominal + locked winner nominal
    base_row = simulate_cylinder_416(rig, inert416, data416, base_spec, cad=cad416, solids=solids416, ref_ctx=ref_ctx, case_label="baseline_nominal")
    win_nom = simulate_cylinder_416(rig, inert416, data416, win_spec, cad=cad416, solids=solids416, ref_ctx=ref_ctx, case_label="nominal")

    # 2. Locked stock227 check2 offsets (modes: check, full)
    chk_rows = []
    if mode in ("check", "full"):
        for clbl, kw in STOCK227_CHECK_CASES:
            chk_rows.append(
                simulate_cylinder_416(rig, inert416, data416, win_spec, cad=cad416, solids=solids416, ref_ctx=ref_ctx, off_kw=kw, case_label=clbl)
            )

    # 3. Independent predeclared 16 holdouts (mode: full)
    ho_rows = []
    if mode == "full":
        for clbl, kw in CYL_HOLDOUT16_CASES:
            ho_rows.append(
                simulate_cylinder_416(rig, inert416, data416, win_spec, cad=cad416, solids=solids416, ref_ctx=ref_ctx, off_kw=kw, case_label=clbl)
            )

    # 4. Five mandatory controls on locked winner
    w_open = replace(win_spec, trial=replace(win_spec.trial, grip=win_spec.trial.pre))
    ctrl_specs = (
        ("held_open", w_open, {}),
        ("unpowered_limp", win_spec, dict(unpowered=True)),
        ("release", win_spec, dict(release=True)),
        ("low_friction_mu0.08", win_spec, dict(mu=LOW_FRICTION_MU)),
        ("half_step_dt0.0005", win_spec, dict(dt=HALF_STEP_DT_S)),
    )
    ctrl_rows = [
        simulate_cylinder_416(rig, inert416, data416, sp_c, cad=cad416, solids=solids416, ref_ctx=ref_ctx, case_label=clbl, **kw_c)
        for clbl, sp_c, kw_c in ctrl_specs
    ]
    ctrl_summary = evaluate_cylinder_controls(ctrl_rows)

    _write_csv(out_dir / "replay_cylinder_nominal_and_baseline.csv", [base_row, win_nom])
    if chk_rows:
        _write_csv(out_dir / "replay_cylinder_stock227_check2.csv", chk_rows)
    if ho_rows:
        _write_csv(out_dir / "replay_cylinder_holdout16.csv", ho_rows)
    _write_csv(out_dir / "replay_cylinder_controls.csv", ctrl_rows)

    all_win = [win_nom, *chk_rows, *ho_rows]
    summary = dict(
        schema=CYLINDER_SCHEMA,
        analysis_only_simulation=True,
        eligible_or_publishable=False,
        controller_or_hardware_claim=False,
        contact_honesty_note=(
            "Bare-palm 5-finger cylinder wrap contacts proximal structural finger/thumb links "
            "(structural_finger_wrap) in addition to cast elastomer pads. pad_only_clean is reported "
            "honestly as False whenever structural wrap occurs; screw/motor/wire/nail/hood contacts are "
            "strictly flagged as unacceptable_contact_failure."
        ),
        assumptions_and_limitations={
            "friction_mu_nominal": FRICTION_MU_NOMINAL,
            "torque_cap_Nm": TORQUE_CAP_NM,
            "thermal_or_current_model": None,
            "hardware_status": "Analysis-only MuJoCo simulation; NOT motor commands or hardware qualification.",
            "sampling_discretization": (
                f"55-body reference wire/tap clearances (object + table) sampled at {APPROACH_SAMPLE_S*1000:.0f} ms "
                f"approach / {MOTION_SAMPLE_S*1000:.0f} ms motion + final step; achieved curl gap at "
                f"{CURL_SAMPLE_S*1000:.0f} ms + final post-step q. Discrete sampling is not a continuous swept-volume proof."
            ),
        },
        mode=mode,
        wall_s=round(monotonic() - t0, 2),
        mujoco_version=mj.__version__,
        geometry_id=rig.geometry_id(),
        manifest_sha256=proof["manifest_sha256"],
        working_hand_proof=proof,
        collision_coverage=cov416,
        locked_hashes=locked_hashes,
        prior_stock227_benchmark=PRIOR_STOCK227_BENCHMARK,
        adverse_baseline_nominal=base_row,
        locked_winner=dict(
            candidate_id=win_spec.name,
            strategy=win_spec.strategy,
            tilt_x_deg=win_spec.tilt_x_deg,
            nominal_power_wrap_safe_retained=bool(win_nom["power_wrap_safe_retained"]),
            nominal_pad_only_clean=bool(win_nom["pad_only_clean"]),
            check2_safe_retained=sum(bool(r["power_wrap_safe_retained"]) for r in chk_rows),
            check2_total=len(chk_rows),
            holdout16_safe_retained=sum(bool(r["power_wrap_safe_retained"]) for r in ho_rows),
            holdout16_total=len(ho_rows),
            failed_holdout_cases=[r["case"] for r in ho_rows if not r["power_wrap_safe_retained"]],
            max_peak_torque_Nm=max(float(r["peak_torque_Nm"]) for r in all_win),
            any_torque_saturated=any(bool(r["torque_saturated"]) for r in all_win),
            any_unacceptable_contact=any(bool(r["unacceptable_contact_failure"]) for r in all_win),
            max_actual_cmc_deg=max(float(r["max_actual_thumb_cmc_deg"]) for r in all_win),
            actual_min_curl_gap_mm=min(float(r["actual_min_curl_gap_mm"]) for r in all_win),
            min_motion_loom_mm=min(float(r["motion_min_loom_mm"]) for r in all_win),
            min_wire_table_mm=min(float(r["wire_table_min_mm"]) for r in all_win),
            controls=ctrl_summary,
        ),
    )
    (out_dir / "working_grip_cylinder_summary.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(
        f"WORKING_GRIP_CYLINDER ({mode}) DONE in {summary['wall_s']}s | "
        f"base_sat={base_row['torque_saturated']} (unacc={base_row['unacceptable_peak_N']}N) | "
        f"win_nom={win_nom['power_wrap_safe_retained']} chk={summary['locked_winner']['check2_safe_retained']}/{len(chk_rows)} "
        f"ho16={summary['locked_winner']['holdout16_safe_retained']}/{len(ho_rows)} ctrls={ctrl_summary['controls_ok']}",
        flush=True,
    )
    return summary


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--manifest", type=Path, required=True, help="Unified 416-part tools.working_hand manifest.json")
    p.add_argument("--expected-manifest-sha256", required=True, help="Full 64-hex SHA-256 of manifest.json")
    p.add_argument("--expected-skeleton-sha256", default=None, help="Optional explicit 64-hex skeleton SHA-256")
    p.add_argument("--expected-wire-stamp", default=None, help="Optional explicit wire stamp from tools.working_hand")
    p.add_argument("--bare-parent", type=Path, default=None, help="Optional bare parent export dir")
    p.add_argument("--bare-sha256", default=None, help="Optional 64-hex SHA-256 of bare parent manifest.json")
    p.add_argument("--plate-parent", type=Path, default=None, help="Optional Plate parent export dir")
    p.add_argument("--plate-sha256", default=None, help="Optional 64-hex SHA-256 of Plate parent manifest.json")
    p.add_argument("--mode", choices=("nominal", "check", "full"), default="full", help="nominal | check (+2 stock227) | full (+2 +16 holdout)")
    p.add_argument("--out", type=Path, required=True, help="Output directory")
    args = p.parse_args(argv)
    run_cylinder_replay(
        args.manifest,
        expected_manifest_sha256=args.expected_manifest_sha256,
        out_dir=args.out,
        mode=args.mode,
        expected_skeleton_sha256=args.expected_skeleton_sha256,
        expected_wire_stamp=args.expected_wire_stamp,
        bare_parent=args.bare_parent,
        bare_sha256=args.bare_sha256,
        plate_parent=args.plate_parent,
        plate_sha256=args.plate_sha256,
    )


if __name__ == "__main__":
    main()
