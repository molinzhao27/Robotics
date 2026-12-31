"""Self-contained reproducible replay for the locked Option C SIDE ball pickup (`M4_side231` vs `M3_side230`).

Analysis-only simulation (`analysis_only_simulation: true`, `research_only: true`,
`no_certification: true`, `no_bench_or_hardware_claim: true`, `no_deformable_wire_claim: true`).
Not motor commands, not a bench/hardware/thermal claim, and not a deformable moving-wire proof
(actual full moving-wire replay runs separately).

Packages the frozen `M4_side231` zero-tilt `sphere_side` controller (`-0.50 mm` tangential `along`
palm shift + `+0.10 s` open-loop thumb close delay, `fp = ae8bbc05a88ea74f...`) alongside the
preserved `M3_side230` baseline, the pre-locked unseen 24-case uniform stratified 3D holdout set
(`seed = 231`, `SHA-256 = 1c76e799268ce0dc...`), and 5 physics controls (`half_step_dt0.0005`,
`unpowered_limp`, `release`, `held_open`, `low_friction_mu0.08`) against a verified 416-part
`tools.working_hand` export (`361` solids + `55` reference wires).
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic

import mujoco as mj
import numpy as np

from slim.architecture import motion_guard
from slim.simulation import audit as audits, grasp, inertia, replay as sim_replay, rig as rigs, score
from slim.simulation.grasp import (
    APPROACH, CLOSE, END, HOLD, LIFT, PRELOAD, RAISE, RELEASE_END, RELEASE_START, START,
    Trial, _ramp, _tuple, shifted,
)
from slim.simulation.rig import CONTACT, MM
from slim.simulation.search.geometry import object_fcl
from slim.simulation.search.robustness import build_reference_loom_fcl

from .locked import CMC_RESERVE_MAX_DEG, LOCKED_GEOMETRY_ID, SELF_CURL_MIN_MM
from .manifest import EXPECTED_REFERENCE_PARTS, load_verified_working_416
from .replay import (
    _motion_sample_pairs,
    build_ref_loom_bounds,
    compute_motion_min_ref_clearances_mm,
    evaluate_safety_and_clean,
    measure_trajectory_curl_gaps,
)

SIDE_BALL_SCHEMA = "hand20.working_grip.side_ball_replay.v0.1"
HOLDOUT24_SCHEMA = "hand20.side231.holdout24_lock.v1"
HOLDOUT24_SEED = 231
HOLDOUT24_BOUNDS_MM = (-1.2, 1.2)
HOLDOUT24_LOCK_SHA256 = "1c76e799268ce0dc8f8493c90b16d7eac54caf29e94fd849b57ca504924a1e5b"

M4_THUMB_DELAY_S = 0.10
M4_FINGERPRINT_SHA256 = "ae8bbc05a88ea74fca47c32fc726051a36a23073be3888a81d5abcf5dbc1a5f2"
SOURCE_SCRIPT_SHA256 = "6d1e8e7098b458040d51ddcfc155bd80bcb5e5b9e74b8114d4cd641cbf8c1772"

# Separate structural pad-force indicator limits (N) — diagnostic only, not a certification claim
STRUCT_LIMIT_N: dict[str, float] = {
    "index": 5.0,
    "middle": 5.0,
    "ring": 5.0,
    "little": 2.0,
    "thumb": 5.0,
}

# Locked fixture & object invariants (fail closed if mutated)
EXPECTED_SPHERE_RADIUS_MM = 18
EXPECTED_SPHERE_MASS_G = 32
EXPECTED_STAND_MM = 95
EXPECTED_NOMINAL_PAIR_MU = 0.25
EXPECTED_SUPPORT_PAIR_MU = 0.65

DISCLAIMER = dict(
    analysis_only_simulation=True,
    research_only=True,
    eligible_or_publishable=False,
    no_certification=True,
    no_bench_or_hardware_claim=True,
    no_deformable_wire_claim=True,
    note=(
        "Simulation-only MuJoCo + rigid neutral reference-mesh replay on a verified 416-part export. "
        "Not bench-tested hardware, not motor commands, and not a deformable moving-wire proof "
        "(full moving-wire replay runs separately)."
    ),
)

# Preserved M3_side230 recipe (simultaneous close ramp, thumb_delay_s = 0.0)
M3_RECIPE: dict = {
    "name": "sphere_side",
    "shape": "sphere",
    "size_mm": [EXPECTED_SPHERE_RADIUS_MM],
    "mass_g": EXPECTED_SPHERE_MASS_G,
    "center_mm": [-21.114, 86.326, -79.143],
    "pre": [
        [-10.117, 49.971, 36.999, 7.351],
        [1.5, 46.422, 46.079, 8.377],
        [0.0, 9.0, 14.0, 6.0],
        [0.0, 9.0, 14.0, 6.0],
        [34.878, 57.863, 56.01, 8.404],
    ],
    "grip": [
        [-2.265, 54.675, 40.367, 10.611],
        [-3.696, 52.885, 50.774, 12.023],
        [0.0, 9.0, 14.0, 6.0],
        [0.0, 9.0, 14.0, 6.0],
        [23.294, 49.724, 47.054, 0.66],
    ],
    "digits": ["index", "middle", "thumb"],
    "across": True,
    "stand_mm": EXPECTED_STAND_MM,
    "geometry_id": LOCKED_GEOMETRY_ID,
}

# Frozen M4_side231 recipe: M3 + along=-0.50 mm + open-loop thumb close delay = +0.10 s (identical joint angles)
M4_RECIPE: dict = {
    **M3_RECIPE,
    "center_mm": [-21.114, 85.826, -79.143],
}

# Pre-locked unseen 24-case uniform stratified 3D holdout array (seed=231, 3/octant in [-1.2, +1.2]^3 mm)
HOLDOUT24_SIDE231: tuple[dict, ...] = (
    {"case": "h24_o0_+++_0", "octant": 0, "up": 0.657, "along": 1.045, "depth": 0.185},
    {"case": "h24_o0_+++_1", "octant": 0, "up": 0.49, "along": 0.662, "depth": 0.51},
    {"case": "h24_o0_+++_2", "octant": 0, "up": 0.757, "along": 0.163, "depth": 1.109},
    {"case": "h24_o1_++-_0", "octant": 1, "up": 0.226, "along": 0.5, "depth": -1.023},
    {"case": "h24_o1_++-_1", "octant": 1, "up": 0.25, "along": 0.277, "depth": -1.091},
    {"case": "h24_o1_++-_2", "octant": 1, "up": 0.701, "along": 0.315, "depth": -1.031},
    {"case": "h24_o2_+-+_0", "octant": 2, "up": 0.467, "along": -1.056, "depth": 0.975},
    {"case": "h24_o2_+-+_1", "octant": 2, "up": 0.76, "along": -0.12, "depth": 0.149},
    {"case": "h24_o2_+-+_2", "octant": 2, "up": 0.457, "along": -0.677, "depth": 1.024},
    {"case": "h24_o3_+--_0", "octant": 3, "up": 1.113, "along": -0.697, "depth": -0.6},
    {"case": "h24_o3_+--_1", "octant": 3, "up": 0.522, "along": -0.511, "depth": -0.92},
    {"case": "h24_o3_+--_2", "octant": 3, "up": 1.018, "along": -0.526, "depth": -0.407},
    {"case": "h24_o4_-++_0", "octant": 4, "up": -0.03, "along": 1.154, "depth": 0.537},
    {"case": "h24_o4_-++_1", "octant": 4, "up": -0.966, "along": 0.444, "depth": 1.118},
    {"case": "h24_o4_-++_2", "octant": 4, "up": -0.95, "along": 0.857, "depth": 0.487},
    {"case": "h24_o5_-+-_0", "octant": 5, "up": -0.971, "along": 0.551, "depth": -0.592},
    {"case": "h24_o5_-+-_1", "octant": 5, "up": -0.924, "along": 1.174, "depth": -0.378},
    {"case": "h24_o5_-+-_2", "octant": 5, "up": -1.109, "along": 0.706, "depth": -0.467},
    {"case": "h24_o6_--+_0", "octant": 6, "up": -0.216, "along": -0.684, "depth": 0.331},
    {"case": "h24_o6_--+_1", "octant": 6, "up": -0.917, "along": -0.015, "depth": 0.872},
    {"case": "h24_o6_--+_2", "octant": 6, "up": -0.347, "along": -0.661, "depth": 1.183},
    {"case": "h24_o7_---_0", "octant": 7, "up": -0.4, "along": -1.071, "depth": -0.361},
    {"case": "h24_o7_---_1", "octant": 7, "up": -1.054, "along": -0.456, "depth": -0.09},
    {"case": "h24_o7_---_2", "octant": 7, "up": -0.035, "along": -0.921, "depth": -0.609},
)

# The two unseen holdout24 cases where M3_side230 failed (stand graze / late-hold roll) and M4_side231 recovered
M3_UNSEEN_DIFFICULT_CASES: tuple[str, ...] = ("h24_o0_+++_0", "h24_o4_-++_1")

PRIOR_SIDE231_REFERENCE = dict(
    source_script_sha256=SOURCE_SCRIPT_SHA256,
    holdout24_lock_sha256=HOLDOUT24_LOCK_SHA256,
    m4_fingerprint_sha256=M4_FINGERPRINT_SHA256,
    M3_side230_holdout24="22/24",
    M4_side231_holdout24="24/24",
    M3_side230_failures=list(M3_UNSEEN_DIFFICULT_CASES),
    controls_pass="5/5",
    prior_side230_preserved=dict(winner="M3_side230", dev6="6/6", holdout16_clean="12/16"),
    effective_friction_correction=dict(
        actual_hand_object_pair_mu=EXPECTED_NOMINAL_PAIR_MU,
        actual_support_object_pair_mu=EXPECTED_SUPPORT_PAIR_MU,
        source_param="slim/simulation/assumptions.json:contact.sliding_friction (0.25), soft_mu=None",
        upstream_mislabel="mu=0.35 in side231/side-wires233/compare236 summaries was a wrong label for the 24/24 set; actual runs used default 0.25. Smaller r=18 mm ball and +-1.2 mm holdout range still differ from r=20 mm +-2.2 mm runs.",
    ),
)


def compute_holdout24_sha256(cases: list[dict] | tuple[dict, ...]) -> str:
    return sha256(json.dumps(list(cases), sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()


def compute_recipe_fingerprint(recipe: dict, thumb_delay_s: float) -> str:
    payload = dict(trial=recipe, thumb_delay_s=thumb_delay_s)
    return sha256(json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")).hexdigest()


def inspect_effective_friction(
    m: mj.MjModel,
    *,
    mu_arg: float | None = None,
    soft_mu_arg: float | None = None,
) -> dict:
    """Inspect compiled MuJoCo geom friction and derived pair contact friction (max(f1, f2) rule).

    Distinguishes model configuration parameters (`sliding_friction`, `mu_arg`, `soft_mu_arg`)
    from actual compiled geom friction and effective MuJoCo pair contact friction.
    """
    obj_id = m.geom("object").id
    table_id = m.geom("table").id
    stand_id = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "stand")
    obj_mu = float(m.geom_friction[obj_id][0])
    table_mu = float(m.geom_friction[table_id][0])
    stand_mu = float(m.geom_friction[stand_id][0]) if stand_id >= 0 else None

    soft_mus: list[float] = []
    hard_mus: list[float] = []
    for i in range(m.ngeom):
        nm = mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, i) or ""
        if nm in ("object", "table", "stand"):
            continue
        if "_soft_" in nm or nm.endswith("_pad"):
            soft_mus.append(float(m.geom_friction[i][0]))
        else:
            hard_mus.append(float(m.geom_friction[i][0]))

    soft_mu_val = max(soft_mus) if soft_mus else obj_mu
    hard_mu_val = max(hard_mus) if hard_mus else obj_mu
    support_mu_val = max(x for x in (table_mu, stand_mu) if x is not None)
    return dict(
        model_default_sliding_friction=float(CONTACT["sliding_friction"]),
        model_assumptions_elastomer_friction=float(CONTACT["elastomer_friction"]),
        model_mu_arg=None if mu_arg is None else float(mu_arg),
        model_soft_mu_arg=None if soft_mu_arg is None else float(soft_mu_arg),
        object_geom_mu=round(obj_mu, 6),
        soft_pad_geom_mu=round(soft_mu_val, 6),
        hard_cad_geom_mu=round(hard_mu_val, 6),
        stand_geom_mu=None if stand_mu is None else round(stand_mu, 6),
        table_geom_mu=round(table_mu, 6),
        effective_pair_soft_object_mu=round(max(soft_mu_val, obj_mu), 6),
        effective_pair_hard_object_mu=round(max(hard_mu_val, obj_mu), 6),
        effective_pair_support_object_mu=round(max(support_mu_val, obj_mu), 6),
    )


def verify_expected_pair_friction(info: dict, *, expected_hand_object_mu: float) -> None:
    """Fail closed if actual compiled MuJoCo hand-object pair friction disagrees with expected value."""
    got_soft = float(info["effective_pair_soft_object_mu"])
    got_hard = float(info["effective_pair_hard_object_mu"])
    if abs(got_soft - expected_hand_object_mu) > 1e-6 or abs(got_hard - expected_hand_object_mu) > 1e-6:
        raise ValueError(
            f"Effective hand-object pair friction mismatch: soft={got_soft}, hard={got_hard}, "
            f"expected={expected_hand_object_mu}"
        )


def _validate_fixture_invariants(trial: Trial) -> None:
    if trial.shape != "sphere" or tuple(trial.size_mm) != (EXPECTED_SPHERE_RADIUS_MM,):
        raise ValueError(f"Locked SIDE ball object mismatch: shape={trial.shape!r}, size_mm={trial.size_mm!r}")
    if int(trial.mass_g) != EXPECTED_SPHERE_MASS_G:
        raise ValueError(f"Locked SIDE ball mass mismatch: got {trial.mass_g} g, expected {EXPECTED_SPHERE_MASS_G} g")
    if int(trial.stand_mm) != EXPECTED_STAND_MM or not bool(trial.across):
        raise ValueError(f"Locked SIDE ball fixture mismatch: stand_mm={trial.stand_mm}, across={trial.across}")
    if trial.geometry_id != LOCKED_GEOMETRY_ID:
        raise ValueError(f"Stale geometry_id {trial.geometry_id!r}, expected {LOCKED_GEOMETRY_ID!r}")


def build_m3_trial() -> Trial:
    tr = Trial(**{k: _tuple(v) for k, v in M3_RECIPE.items()})
    _validate_fixture_invariants(tr)
    return tr


def build_m4_trial() -> Trial:
    tr = Trial(**{k: _tuple(v) for k, v in M4_RECIPE.items()})
    _validate_fixture_invariants(tr)
    return tr


def verify_side_ball_integrity(holdout24_lock_path: Path | None = None) -> tuple[dict, ...]:
    """Fail closed if locked M3/M4 recipes, fixture invariants, or holdout24 array/hash have drifted."""
    m3 = build_m3_trial()
    m4 = build_m4_trial()
    if m3.pre != m4.pre or m3.grip != m4.grip:
        raise ValueError("M4_side231 must preserve exact M3_side230 pre/grip joint angles")
    delta_c = np.asarray(m4.center_mm, dtype=float) - np.asarray(m3.center_mm, dtype=float)
    if not np.allclose(delta_c, [0.0, -0.5, 0.0], atol=1e-6):
        raise ValueError(f"M4_side231 center delta drifted: {delta_c.tolist()}, expected [0.0, -0.5, 0.0]")

    fp4 = compute_recipe_fingerprint(M4_RECIPE, M4_THUMB_DELAY_S)
    if fp4 != M4_FINGERPRINT_SHA256:
        raise ValueError(f"M4_side231 fingerprint mismatch: got {fp4}, expected {M4_FINGERPRINT_SHA256}")

    emb_sha = compute_holdout24_sha256(HOLDOUT24_SIDE231)
    if emb_sha != HOLDOUT24_LOCK_SHA256 or len(HOLDOUT24_SIDE231) != 24:
        raise ValueError(f"Embedded HOLDOUT24_SIDE231 integrity failure: sha={emb_sha}, len={len(HOLDOUT24_SIDE231)}")

    if holdout24_lock_path is not None:
        raw = json.loads(Path(holdout24_lock_path).read_text(encoding="utf-8"))
        if raw.get("schema") != HOLDOUT24_SCHEMA or raw.get("seed") != HOLDOUT24_SEED:
            raise ValueError(f"Invalid holdout24 lock schema/seed: {raw.get('schema')!r}/{raw.get('seed')!r}")
        cases = raw.get("cases") or []
        calc_sha = compute_holdout24_sha256(cases)
        if raw.get("sha256") != HOLDOUT24_LOCK_SHA256 or calc_sha != HOLDOUT24_LOCK_SHA256:
            raise ValueError(
                f"Tampered or stale holdout24 lock file: declared={raw.get('sha256')}, calc={calc_sha}, expected={HOLDOUT24_LOCK_SHA256}"
            )
        return tuple(cases)

    return HOLDOUT24_SIDE231


def unwrap_spin(t: np.ndarray, q: np.ndarray) -> dict:
    lift = int(t.searchsorted(RAISE))
    ql = q[lift:]
    dots_adj = np.sum(ql[1:] * ql[:-1], axis=1)
    sign_flips = int(np.sum(dots_adj < 0.0))
    step_deg = np.rad2deg(2.0 * np.arccos(np.clip(np.abs(dots_adj), 0.0, 1.0)))
    dt_ms = float((t[1] - t[0]) * 1000.0)
    return dict(
        cumulative_spin_deg=round(float(step_deg.sum()), 2),
        max_adj_deg_ms=round(float(step_deg.max() / dt_ms) if step_deg.size else 0.0, 4),
        quat_sign_flips=sign_flips,
    )


def simulate_controller(
    rig,
    inertials,
    trial: Trial,
    *,
    cad,
    thumb_delay_s: float = 0.0,
    dt: float = 0.001,
    unpowered: bool = False,
    release: bool = False,
    mu: float | None = None,
) -> tuple[dict, np.ndarray]:
    """Run exact unmodified MuJoCo physics; open-loop thumb close delay when thumb_delay_s > 0."""
    _validate_fixture_invariants(trial)
    grasp.check(rig, trial)
    expected_pair_mu = float(CONTACT["sliding_friction"]) if mu is None else float(mu)
    if abs(thumb_delay_s) < 1e-9:
        m_chk = grasp.compiled(rig, inertials, trial, cad=cad, mu=mu)
        fric_info = inspect_effective_friction(m_chk, mu_arg=mu)
        verify_expected_pair_friction(fric_info, expected_hand_object_mu=expected_pair_mu)
        v = grasp.simulate(rig, inertials, trial, cad=cad, dt=dt, unpowered=unpowered, release=release, mu=mu)
        v["effective_friction"] = fric_info
        t = v["t"]
        pre_r, grip_r = np.deg2rad(np.ravel(trial.pre)), np.deg2rad(np.ravel(trial.grip))
        cf = _ramp(t, CLOSE, PRELOAD)
        if release:
            cf = cf * (1.0 - _ramp(t, RELEASE_START, RELEASE_END))
        return v, pre_r[None, :] + cf[:, None] * (grip_r - pre_r)[None, :]

    m = grasp.compiled(rig, inertials, trial, cad=cad, mu=mu)
    fric_info = inspect_effective_friction(m, mu_arg=mu)
    verify_expected_pair_friction(fric_info, expected_hand_object_mu=expected_pair_mu)
    m.opt.timestep = dt
    if unpowered:
        m.opt.disableactuator = 1
    d = mj.MjData(m)
    joints, digits = rig.sk.JOINTS, rig.sk.DIGITS
    pre, grip = np.deg2rad(np.ravel(trial.pre)), np.deg2rad(np.ravel(trial.grip))
    hand_q = np.array([m.joint(j).qposadr[0] for j in joints])
    hand_v = np.array([m.joint(j).dofadr[0] for j in joints])
    d.qpos[hand_q] = pre
    n = round(END / dt)
    t = np.arange(n) * dt

    f_finger = _ramp(t, CLOSE, PRELOAD)
    f_thumb = _ramp(t, CLOSE + thumb_delay_s, PRELOAD)
    if release:
        rel = 1.0 - _ramp(t, RELEASE_START, RELEASE_END)
        f_finger = f_finger * rel
        f_thumb = f_thumb * rel
    scale = np.repeat(f_finger[:, None], 20, axis=1)
    scale[:, 16:20] = f_thumb[:, None]
    targets = pre[None, :] + scale * (grip - pre)[None, :]
    controls = np.column_stack((targets, -APPROACH * _ramp(t, START, CLOSE), LIFT * _ramp(t, RAISE, HOLD)))

    palm, obj, object_geom = m.body("palm").id, m.body("object").id, m.geom("object").id
    supports = {m.geom("table").id} | ({m.geom("stand").id} if trial.stand_mm else set())
    groups = (*digits, "palm")
    group_idx = {
        i: groups.index(m.body(m.geom_bodyid[i]).name.split("_")[0])
        for i in range(m.ngeom) if i not in supports and i != object_geom
    }
    mj.mj_forward(m, d)
    gap = min(
        mj.mj_geomDistance(m, d, i, object_geom, 0.3, None) for i in group_idx
        if ((m.geom_contype[i] & m.geom_conaffinity[object_geom])
            or (m.geom_contype[object_geom] & m.geom_conaffinity[i]))
    )
    initial_self_depth = max(
        (max(0.0, -c.dist) for c in d.contact
         if c.geom1 not in supports and c.geom2 not in supports
         and object_geom not in (c.geom1, c.geom2)),
        default=0.0,
    )
    q, speed, torque = [np.empty((n, 20)) for _ in range(3)]
    wrist, center, rotation = np.empty((n, 3)), np.empty((n, 3)), np.empty((n, 4))
    normal = np.zeros((n, len(groups)))
    supported, table_touch, self_depth, object_depth, hand_up = np.zeros((5, n))
    force, touches, self_pairs, brushed = np.zeros(6), [], {}, {}
    observed_pair_mus: list[float] = []
    every_40ms = round(0.04 / dt)

    for i, ctrl in enumerate(controls):
        d.ctrl[:] = ctrl
        q[i], speed[i] = d.qpos[hand_q], d.qvel[hand_v]
        mj.mj_step(m, d)
        wrist[i], center[i], rotation[i] = d.xpos[palm], d.xpos[obj], d.xquat[obj]
        torque[i] = d.actuator_force[:m.nu - 2]
        for k, c in enumerate(d.contact):
            a, b = c.geom1, c.geom2
            if a == object_geom or b == object_geom:
                other = b if a == object_geom else a
                mj.mj_contactForce(m, d, k, force)
                if other in supports:
                    supported[i] += force[0]
                    continue
                if force[0] > 1e-4:
                    observed_pair_mus.append(float(c.friction[0]))
                normal[i, group_idx[other]] += force[0]
                object_depth[i] = max(object_depth[i], -c.dist)
                frame = c.frame.reshape(3, 3) * (1 if b == object_geom else -1)
                hand_up[i] += frame[:, 2] @ force[:3]
                if i % every_40ms == 0 and force[0] > 1e-4:
                    link = m.geom_bodyid[other]
                    local = d.xmat[link].reshape(3, 3).T
                    touches.append((
                        t[i], m.geom(other).name, m.body(link).name, force[0],
                        local @ (c.pos - d.xpos[link]) / MM, local @ frame[0],
                        float(np.linalg.norm(force[1:3]) / force[0]),
                    ))
            elif a in supports or b in supports:
                table_touch[i] = 1
                brushed.setdefault(m.geom(b if a in supports else a).name, round(float(t[i]), 3))
            else:
                self_depth[i] = max(self_depth[i], -c.dist)
                pair = tuple(sorted((m.geom(a).name, m.geom(b).name)))
                self_pairs[pair] = max(self_pairs.get(pair, 0.0), max(0.0, -float(c.dist) / MM))

    fric_info = dict(
        fric_info,
        observed_hand_object_pair_mu_min=round(min(observed_pair_mus), 6) if observed_pair_mus else None,
        observed_hand_object_pair_mu_max=round(max(observed_pair_mus), 6) if observed_pair_mus else None,
    )
    v = dict(
        t=t, q=q, speed=speed, torque=torque, wrist=wrist, center=center, rotation=rotation, normal=normal,
        supported=supported, table_touch=table_touch, self_depth=self_depth, object_depth=object_depth,
        start_gap=gap, initial_self_depth=initial_self_depth, hand_up=hand_up, palm_quat=d.xquat[palm].copy(),
        touches=touches, self_pairs=self_pairs, brushed=brushed, loads=None,
        effective_friction=fric_info,
    )
    return v, targets


def eval_416_case(
    rig,
    inert416,
    data416,
    cad416,
    ref_ctx,
    trial: Trial,
    *,
    controller_id: str,
    thumb_delay_s: float,
    label: str,
    split: str,
    dt: float = 0.001,
    unpowered: bool = False,
    release: bool = False,
    mu: float | None = None,
) -> dict:
    v, targets = simulate_controller(
        rig, inert416, trial, cad=cad416, thumb_delay_s=thumb_delay_s,
        dt=dt, unpowered=unpowered, release=release, mu=mu,
    )
    sc = score.score(rig, trial, label, v)
    sp = unwrap_spin(v["t"], v["rotation"])
    n = len(v["t"])
    t = v["t"]
    hold_i = int(t.searchsorted(HOLD))

    curl = measure_trajectory_curl_gaps(rig, np.array(trial.pre), np.array(trial.grip), targets, v["q"], v["q"][-1], dt)
    max_cmc = round(float(np.rad2deg(v["q"][:, 17]).max()), 3)
    cmc_ok = bool(max_cmc <= CMC_RESERVE_MAX_DEG)
    fixture_hits = len(v["brushed"])
    hand_self_contacts = len(v["self_pairs"])

    digits = rig.sk.DIGITS
    peak_pad_N = {d: round(float(v["normal"][:, i].max()), 3) for i, d in enumerate(digits)}
    steady_pad_N = {d: round(float(v["normal"][hold_i:, i].mean()), 3) for i, d in enumerate(digits)}
    max_struct_ratio = round(max(peak_pad_N[d] / STRUCT_LIMIT_N[d] for d in digits), 3)
    pad_struct_ok = bool(all(peak_pad_N[d] <= STRUCT_LIMIT_N[d] for d in digits))

    r_names, r_bodies, r_bvhs, r_bounds, sph_fcl, sph_r = ref_ctx
    if len(r_names) != EXPECTED_REFERENCE_PARTS:
        raise ValueError(f"Expected {EXPECTED_REFERENCE_PARTS} reference bodies, got {len(r_names)}")
    palm_q_arr = np.repeat(v["palm_quat"][None, :], n, axis=0)
    wire_cl = compute_motion_min_ref_clearances_mm(
        rig, r_names, r_bodies, r_bvhs, r_bounds, sph_fcl, sph_r,
        v["q"], v["wrist"], palm_q_arr, v["center"], v["rotation"],
        _motion_sample_pairs(n, dt), stand_mm=float(trial.stand_mm),
    )

    part_mat = {p["name"]: str(p.get("material") or "") for p in data416["parts"]}
    part_hold: dict[str, dict] = {}
    forb_peak = 0.0
    for ts, gname, body, fn, *_ in v["touches"]:
        if ts >= RAISE and fn > 1e-4:
            pname = audits.part_of(gname) if gname.startswith("cad_") else gname
            bkt = audits.classify_contact_part(pname, part_mat.get(pname, ""))
            rec = part_hold.setdefault(pname, dict(bucket=bkt, peak_N=0.0, sum_N=0.0))
            rec["peak_N"] = max(rec["peak_N"], float(fn))
            rec["sum_N"] += float(fn)
            if bkt != "soft_elastomer_pad":
                forb_peak = max(forb_peak, float(fn))
    tot_sum = sum(r["sum_N"] for r in part_hold.values()) or 1.0
    pad_share = round(
        sum(r["sum_N"] for r in part_hold.values() if r["bucket"] == "soft_elastomer_pad") / tot_sum, 4
    )
    clean_soft = bool(sc["retained"] and forb_peak <= 1e-4 and pad_share >= 0.9999)
    safety_fail, clean_416 = evaluate_safety_and_clean(
        clean_whole_pickup_full_soft=clean_soft,
        within_60deg_cmc=cmc_ok,
        curl_rule_2_2mm_ok=bool(curl["curl_rule_2_2mm_ok"]),
        forb_peak_N=forb_peak,
        fixture_hits=fixture_hits,
        self_hits=hand_self_contacts,
        motion_min_loom_mm=wire_cl["motion_min_loom_mm"],
        wire_table_min_mm=wire_cl["wire_table_min_mm"],
        wire_stand_min_mm=wire_cl["wire_stand_min_mm"],
        effective_pair_mu=v["effective_friction"]["effective_pair_soft_object_mu"],
        observed_pair_mu_max=v["effective_friction"].get("observed_hand_object_pair_mu_max"),
    )
    peak_tq = float(sc["peak_torque_Nm"])
    dropped = bool(sc["end_lift_mm"] < 40.0)
    return dict(
        split=split,
        controller=controller_id,
        case=label,
        retained=bool(sc["retained"]),
        clean_416=clean_416,
        dropped=dropped,
        safety_fail=safety_fail,
        failed=sc["failed"],
        end_lift_mm=sc["end_lift_mm"],
        max_slip_mm=sc["max_slip_mm"],
        max_rotation_deg=sc["max_rotation_deg"],
        cumulative_spin_deg=sp["cumulative_spin_deg"],
        quat_sign_flips=sp["quat_sign_flips"],
        peak_torque_Nm=peak_tq,
        torque_margin_pct=round(100.0 * max(0.0, 0.21 - peak_tq) / 0.21, 1),
        at_cap_s=sc["at_cap_s"],
        end_normal_N=sc["end_normal_N"],
        peak_idx_N=peak_pad_N["index"],
        peak_mid_N=peak_pad_N["middle"],
        peak_th_N=peak_pad_N["thumb"],
        steady_idx_N=steady_pad_N["index"],
        steady_mid_N=steady_pad_N["middle"],
        steady_th_N=steady_pad_N["thumb"],
        max_struct_ratio=max_struct_ratio,
        pad_struct_ok=pad_struct_ok,
        pad_load_share=pad_share,
        forbidden_peak_N=round(forb_peak, 4),
        hand_self_contacts=hand_self_contacts,
        fixture_hits=fixture_hits,
        max_actual_cmc_deg=max_cmc,
        cmc_60_ok=cmc_ok,
        actual_min_curl_gap_mm=curl["actual_min_curl_gap_mm"],
        curl_rule_2_2mm_ok=bool(curl["curl_rule_2_2mm_ok"]),
        motion_min_loom_mm=wire_cl["motion_min_loom_mm"],
        wire_table_min_mm=wire_cl["wire_table_min_mm"],
        wire_stand_min_mm=wire_cl["wire_stand_min_mm"],
        effective_pair_mu=v["effective_friction"]["effective_pair_soft_object_mu"],
        observed_pair_mu_max=v["effective_friction"].get("observed_hand_object_pair_mu_max"),
    )


def _write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def run_side_ball_replay(
    manifest_path: Path,
    *,
    expected_manifest_sha256: str,
    out_dir: Path,
    mode: str = "equivalence",
    cases_filter: tuple[str, ...] | None = None,
    holdout24_lock_path: Path | None = None,
    expected_skeleton_sha256: str | None = None,
    expected_wire_stamp: str | None = None,
    bare_parent: Path | None = None,
    bare_sha256: str | None = None,
    plate_parent: Path | None = None,
    plate_sha256: str | None = None,
) -> dict:
    """Run locked SIDE ball replay (`equivalence`, `controls`, or `full`) against a verified 416 export."""
    if mode not in ("equivalence", "controls", "full"):
        raise ValueError(f"Unsupported mode {mode!r}; expected 'equivalence', 'controls', or 'full'")

    t0 = monotonic()
    holdout24 = verify_side_ball_integrity(holdout24_lock_path)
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
    inert416 = inertia.resolve(rig, data416)
    cad416 = sim_replay.contacts(rig, pieces416)
    ref_names, ref_bodies, ref_bvhs, _ = build_reference_loom_fcl(data416)
    ref_bounds = build_ref_loom_bounds(data416, ref_names)

    m3 = build_m3_trial()
    m4 = build_m4_trial()
    ref_ctx = (ref_names, ref_bodies, ref_bvhs, ref_bounds, object_fcl(m3), float(EXPECTED_SPHERE_RADIUS_MM))

    # 1. Paired nominal (M3_side230 vs M4_side231)
    nom_rows = [
        eval_416_case(rig, inert416, data416, cad416, ref_ctx, m3, controller_id="M3_side230", thumb_delay_s=0.0, label="nominal", split="nominal"),
        eval_416_case(rig, inert416, data416, cad416, ref_ctx, m4, controller_id="M4_side231", thumb_delay_s=M4_THUMB_DELAY_S, label="nominal", split="nominal"),
    ]

    # 2. Holdout cases (subset for equivalence / --cases, or all 24 for full)
    if mode == "full":
        selected_items = list(holdout24)
    elif mode == "equivalence":
        want = set(cases_filter) if cases_filter else set(M3_UNSEEN_DIFFICULT_CASES)
        selected_items = [item for item in holdout24 if item["case"] in want]
        if len(selected_items) != len(want):
            missing = sorted(want - {item["case"] for item in selected_items})
            raise ValueError(f"Unknown holdout24 case name(s): {missing}")
    else:
        selected_items = []

    paired_rows: list[dict] = []
    for item in selected_items:
        kw = dict(up=item["up"], along=item["along"], depth=item["depth"])
        r3 = eval_416_case(rig, inert416, data416, cad416, ref_ctx, shifted(m3, **kw), controller_id="M3_side230", thumb_delay_s=0.0, label=item["case"], split="holdout24")
        r4 = eval_416_case(rig, inert416, data416, cad416, ref_ctx, shifted(m4, **kw), controller_id="M4_side231", thumb_delay_s=M4_THUMB_DELAY_S, label=item["case"], split="holdout24")
        r3.update(octant=item["octant"], **kw)
        r4.update(octant=item["octant"], **kw)
        paired_rows.extend([r3, r4])

    # 3. Five physics controls on frozen M4_side231 (run in controls & full modes)
    ctrl_rows: list[dict] = []
    controls_ok: bool | None = None
    if mode in ("controls", "full"):
        m4_open = replace(m4, grip=m4.pre)
        for clbl, tr_c, kw_c in (
            ("half_step_dt0.0005", m4, dict(dt=0.0005)),
            ("unpowered_limp", m4, dict(unpowered=True)),
            ("release", m4, dict(release=True)),
            ("held_open", m4_open, {}),
            ("low_friction_mu0.08", m4, dict(mu=CONTACT["slick_friction"])),
        ):
            ctrl_rows.append(
                eval_416_case(rig, inert416, data416, cad416, ref_ctx, tr_c, controller_id="M4_side231", thumb_delay_s=M4_THUMB_DELAY_S, label=clbl, split="control", **kw_c)
            )
        cm = {r["case"]: r for r in ctrl_rows}
        controls_ok = bool(
            cm["half_step_dt0.0005"]["clean_416"]
            and not cm["unpowered_limp"]["retained"]
            and cm["unpowered_limp"]["peak_torque_Nm"] == 0.0
            and not cm["release"]["retained"]
            and not cm["held_open"]["retained"]
            and not cm["low_friction_mu0.08"]["retained"]
        )

    out_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(out_dir / "side_ball_paired_nominal.csv", nom_rows)
    if paired_rows:
        _write_csv(out_dir / "side_ball_paired_holdout.csv", paired_rows)
    if ctrl_rows:
        _write_csv(out_dir / "side_ball_controls.csv", ctrl_rows)

    winner_recipe = dict(
        candidate_id="M4_side231",
        base_recipe_id="M3_side230",
        delta_center_mm=dict(up=0.0, along=-0.5, depth=0.0),
        thumb_close_delay_s=M4_THUMB_DELAY_S,
        fingerprint_sha256=M4_FINGERPRINT_SHA256,
        trial=M4_RECIPE,
    )
    (out_dir / "side_ball_winner_recipe.json").write_text(json.dumps(winner_recipe, indent=2) + "\n", encoding="utf-8")

    m3_h = [r for r in paired_rows if r["controller"] == "M3_side230"]
    m4_h = [r for r in paired_rows if r["controller"] == "M4_side231"]
    n_h = len(selected_items)
    holdout_summary = (
        dict(
            M3_side230=dict(
                clean_pass=f"{sum(1 for r in m3_h if r['clean_416'])}/{n_h}",
                drops=sum(1 for r in m3_h if r["dropped"]),
                max_spin_deg=max(r["cumulative_spin_deg"] for r in m3_h),
                max_torque_Nm=max(r["peak_torque_Nm"] for r in m3_h),
                max_struct_ratio=max(r["max_struct_ratio"] for r in m3_h),
            ),
            M4_side231=dict(
                clean_pass=f"{sum(1 for r in m4_h if r['clean_416'])}/{n_h}",
                drops=sum(1 for r in m4_h if r["dropped"]),
                max_spin_deg=max(r["cumulative_spin_deg"] for r in m4_h),
                max_torque_Nm=max(r["peak_torque_Nm"] for r in m4_h),
                max_struct_ratio=max(r["max_struct_ratio"] for r in m4_h),
            ),
        )
        if n_h > 0
        else None
    )

    active_skel = proof.get("parents", {}).get("skeleton_sha256") or motion_guard.profile_sha()
    summary = dict(
        schema=SIDE_BALL_SCHEMA,
        disclaimer=DISCLAIMER,
        mode=mode,
        cases_evaluated=[item["case"] for item in selected_items],
        verified_inputs=dict(
            working_manifest_sha256=expected_manifest_sha256,
            bare_parent_sha256=bare_sha256,
            plate_parent_sha256=plate_sha256,
            skeleton_sha256=active_skel,
            wire_stamp=proof.get("parents", {}).get("wire_stamp"),
            total_parts=cov416["total_manifest_parts"],
            solid_parts=cov416["solid_part_count"],
            reference_parts=cov416["omitted_reference_count"],
        ),
        holdout24_lock_sha256=HOLDOUT24_LOCK_SHA256,
        holdout24_seed=HOLDOUT24_SEED,
        m4_fingerprint_sha256=M4_FINGERPRINT_SHA256,
        m3_fingerprint_sha256=compute_recipe_fingerprint(M3_RECIPE, 0.0),
        prior_side231_reference=PRIOR_SIDE231_REFERENCE,
        wall_s=round(monotonic() - t0, 2),
        paired_holdout_summary=holdout_summary,
        controls_ok=controls_ok,
        nominal=nom_rows,
        paired_holdout=paired_rows,
        controls=ctrl_rows,
    )
    (out_dir / "side_ball_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return summary


def build_arg_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--manifest", type=Path, required=True, help="Path to verified 416 working manifest.json")
    ap.add_argument("--expected-manifest-sha256", type=str, required=True, help="Full 64-hex SHA-256 of manifest.json")
    ap.add_argument("--expected-skeleton-sha256", type=str, default=None, help="Optional expected skeleton SHA-256")
    ap.add_argument("--expected-wire-stamp", type=str, default=None, help="Optional expected wire bank stamp")
    ap.add_argument("--bare-parent", type=Path, default=None, help="Optional bare 412 parent directory for full verify")
    ap.add_argument("--bare-sha256", type=str, default=None, help="Optional bare 412 manifest SHA-256")
    ap.add_argument("--plate-parent", type=Path, default=None, help="Optional Plate 443 parent directory for full verify")
    ap.add_argument("--plate-sha256", type=str, default=None, help="Optional Plate 443 manifest SHA-256")
    ap.add_argument("--holdout24-lock", type=Path, default=None, help="Optional side231_holdout24_lock.json to verify against embedded lock")
    ap.add_argument("--mode", choices=("equivalence", "controls", "full"), default="equivalence", help="Replay scope (default: equivalence)")
    ap.add_argument("--cases", type=str, default=None, help="Optional comma-separated holdout24 case names for equivalence mode")
    ap.add_argument("--out-dir", type=Path, required=True, help="Output directory for JSON/CSV results")
    return ap


def main(argv: list[str] | None = None) -> None:
    args = build_arg_parser().parse_args(argv)
    cases_filter = tuple(c.strip() for c in args.cases.split(",") if c.strip()) if args.cases else None
    summary = run_side_ball_replay(
        args.manifest,
        expected_manifest_sha256=args.expected_manifest_sha256,
        out_dir=args.out_dir,
        mode=args.mode,
        cases_filter=cases_filter,
        holdout24_lock_path=args.holdout24_lock,
        expected_skeleton_sha256=args.expected_skeleton_sha256,
        expected_wire_stamp=args.expected_wire_stamp,
        bare_parent=args.bare_parent,
        bare_sha256=args.bare_sha256,
        plate_parent=args.plate_parent,
        plate_sha256=args.plate_sha256,
    )
    print(f"SIDE_BALL ({summary['mode']}) complete in {summary['wall_s']} s -> {args.out_dir}")


if __name__ == "__main__":
    main()
