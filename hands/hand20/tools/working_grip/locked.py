"""Self-contained locked recipes, deterministic splits, and prior benchmarks for `working_grip`.

No external JSON files, no host paths, no optimization or controller tuning.
All locked cases (nominal + 32 ball + 16 independent block + controls) are deterministic
REPEATS of the original `grip224` and `grip225` frozen studies for fresh-CAD verification.
"""
from __future__ import annotations

from hashlib import sha256
import json

import numpy as np

from slim.simulation.grasp import Trial, dump
from slim.simulation.search.ball_oblique.search import ObliqueBallSpec
from slim.simulation.search.card_balance.search import BalancedSpec, balanced_fingerprint
from slim.simulation.search.card_oblique.search import ObliqueSpec

SELF_CURL_MIN_MM = 2.2
CMC_RESERVE_MAX_DEG = 60.0
FRICTION_MU_NOMINAL = 0.25
ZERO_FRICTION_MU = 0.001
HALF_STEP_DT_S = 0.0005

BLIND32_BALL_SEED = 20261230224
BLIND32_BALL_BOUND_MM = 2.2
BLIND32_BALL_SHA256 = "9a561aa3208558d210ea1b0703e54634f271d6cc5d42ef62d753b6c2c4cefb56"

BLIND16_BLOCK_SEED = 20261230225
BLIND16_BLOCK_BOUND_MM = 2.0
BLIND16_BLOCK_SHA256 = "bf16832e79cbc3ac2c0fab17b570b6f235e4cc6e149a63d1cbe8b7254aa78f86"

LOCKED_BALL_FINGERPRINT_SHA256 = "f7717174c0ede489bee9e2180574b9c852a773fc4b5c37dd9f47b0f07cbb6617"
LOCKED_BLOCK_FINGERPRINT_SHA256 = "36ba92f3e806b5fcd8d80f4f005b237cb579951e4c91241fe051914a547c5553"

# Locked Option C geometry_id from grip224 / grip225
LOCKED_GEOMETRY_ID = "3e7b1111a0535f3cf3ea1d770d86519e9b2accd2e0aff1cbe5befc954b696e9e"

LOCKED_BALL_DICT = {
    "name": "fixed_dd+1.2_bi55_bm30",
    "family": "fixed",
    "tilt_x_deg": 18.0,
    "early_power": 1.0,
    "th_lead": 0.0,
    "err_cap_deg": None,
    "trial": {
        "name": "sphere",
        "shape": "sphere",
        "size_mm": [20],
        "mass_g": 32,
        "center_mm": [-24.994, 85.707, -78.152],
        "pre": [
            [-11.735, 47.402, 31.507, 10.303],
            [-1.907, 44.254, 43.978, 2.057],
            [-2.633, 5.102, 5.976, 7.772],
            [0.058, 6.567, 16.273, 0.0],
            [10.309, 58.5, 39.524, 0.405],
        ],
        "grip": [
            [-4.464, 57.709, 33.211, 8.677],
            [-4.503, 54.164, 52.254, 1.964],
            [-1.46, 5.102, 5.976, 7.772],
            [0.032, 6.567, 16.273, 0.0],
            [18.498, 54.228, 49.487, 3.248],
        ],
        "digits": ["index", "middle", "thumb"],
        "across": True,
        "stand_mm": 95,
        "geometry_id": LOCKED_GEOMETRY_ID,
    },
}

LOCKED_BLOCK_DICT = {
    "name": "optC_pinch2_c52_i-10_sq34_y10",
    "trial": {
        "name": "block_pinch",
        "shape": "box",
        "size_mm": [5.0, 12.0, 45.0],
        "mass_g": 32.0,
        "center_mm": [0.0, 0.0, 0.0],
        "pre": [
            [-11.735, 47.402, 31.507, 10.303],
            [-1.907, 15.0, 20.0, 10.0],
            [-2.633, 5.102, 5.976, 7.772],
            [0.058, 6.567, 16.273, 0.0],
            [2.298, 57.7, 39.524, 0.0],
        ],
        "grip": [
            [-4.464, 68.233, 43.735, 17.096],
            [-4.503, 15.0, 20.0, 10.0],
            [-1.46, 5.102, 5.976, 7.772],
            [0.032, 6.567, 16.273, 0.0],
            [9.298, 51.2, 49.487, 0.0],
        ],
        "digits": ["index", "thumb"],
        "across": False,
        "stand_mm": 0.0,
        "geometry_id": LOCKED_GEOMETRY_ID,
    },
    "r_world_from_palm": [
        [0.5407022258740813, 0.8277207980623509, -0.1500645973900533],
        [-0.7404040788425498, 0.5529490088535971, 0.3821638308908105],
        [0.3993030214863511, -0.09552839401376681, 0.9118286149101821],
    ],
    "approach_axis_world": [0.0, -0.3420201433256687, 0.9396926207859084],
    "wrist_arrived_world_mm": [-55.04, -44.094, 151.047],
    "tilt_deg": 20.0,
    "z_grab_mm": 58.0,
    "yaw_deg": 10.0,
    "f_finger_touch": 0.8848,
    "f_thumb_touch": 0.9082,
    "sync_u_target": 0.55,
}

# Prior historical benchmark recorded on the earlier 412+4 working study (reference only, NOT fresh results)
PRIOR_HISTORICAL_BENCHMARK = {
    "note": (
        "Historical reference from prior grip224/grip225 412+4 study only; preserved so fresh 416 "
        "replays can compare against the known 2/32 ball drops and 16/16 block baseline without hiding failures."
    ),
    "grip224_ball": {
        "candidate_id": "fixed_dd+1.2_bi55_bm30",
        "blind32_clean": 30,
        "blind32_drops": 2,
        "blind32_total": 32,
        "blind32_safety_contact_failures": 0,
        "powered_max_actual_cmc_deg": 58.716,
        "min_motion_loom_mm": 2.175,
        "min_curl_gap_mm": 32.578,
    },
    "grip225_block": {
        "candidate_id": "optC_pinch2_c52_i-10_sq34_y10",
        "blind16_clean": 16,
        "blind16_drops": 0,
        "blind16_total": 16,
        "blind16_safety_contact_failures": 0,
        "powered_max_actual_cmc_deg": 57.757,
        "min_approach_loom_mm": 17.542,
        "min_motion_loom_mm": 1.223,
        "min_curl_gap_mm": 32.562,
    },
}


def build_blind32_ball(seed: int = BLIND32_BALL_SEED) -> tuple[tuple[str, dict[str, float]], ...]:
    """Exact deterministic `BLIND32_GRIP224` placements (`seed=20261230224`, `[-2.2, +2.2]^3 mm`)."""
    rng = np.random.default_rng(seed)
    octants = [(su, sa, sd) for su in (1, -1) for sa in (1, -1) for sd in (1, -1)]
    out, idx = [], 0
    for _ in range(4):
        for oi, (su, sa, sd) in enumerate(octants):
            u = round(float(np.clip(su * rng.uniform(0.20, 2.15) + rng.normal(0.0, 0.08), -BLIND32_BALL_BOUND_MM, BLIND32_BALL_BOUND_MM)), 2)
            a = round(float(np.clip(sa * rng.uniform(0.20, 2.15) + rng.normal(0.0, 0.08), -BLIND32_BALL_BOUND_MM, BLIND32_BALL_BOUND_MM)), 2)
            d = round(float(np.clip(sd * rng.uniform(0.20, 2.15) + rng.normal(0.0, 0.08), -BLIND32_BALL_BOUND_MM, BLIND32_BALL_BOUND_MM)), 2)
            out.append((f"b32_{idx:02d}_o{oi}", dict(up=u, along=a, depth=d)))
            idx += 1
    return tuple(out)


def build_blind16_block(seed: int = BLIND16_BLOCK_SEED) -> tuple[tuple[str, tuple[float, float, float]], ...]:
    """Exact deterministic `BLIND16_BLOCK_GRIP225` placements (`seed=20261230225`, `[-2.0, +2.0]^3 mm`)."""
    rng = np.random.default_rng(seed)
    octants = [(sx, sy, sz) for sx in (1, -1) for sy in (1, -1) for sz in (1, -1)]
    out, idx = [], 0
    for _ in range(2):
        for oi, (sx, sy, sz) in enumerate(octants):
            x = round(float(np.clip(sx * rng.uniform(0.25, 1.90) + rng.normal(0.0, 0.08), -BLIND16_BLOCK_BOUND_MM, BLIND16_BLOCK_BOUND_MM)), 2)
            y = round(float(np.clip(sy * rng.uniform(0.25, 1.90) + rng.normal(0.0, 0.08), -BLIND16_BLOCK_BOUND_MM, BLIND16_BLOCK_BOUND_MM)), 2)
            z = round(float(np.clip(sz * rng.uniform(0.25, 1.90) + rng.normal(0.0, 0.08), -BLIND16_BLOCK_BOUND_MM, BLIND16_BLOCK_BOUND_MM)), 2)
            out.append((f"blk16_{idx:02d}_o{oi}", (x, y, z)))
            idx += 1
    return tuple(out)


BLIND32_BALL_GRIP224 = build_blind32_ball(BLIND32_BALL_SEED)
BLIND16_BLOCK_GRIP225 = build_blind16_block(BLIND16_BLOCK_SEED)


def _trial_from_locked(d: dict) -> Trial:
    return Trial(
        name=d["name"],
        shape=d["shape"],
        size_mm=tuple(d["size_mm"]),
        mass_g=d["mass_g"],
        center_mm=tuple(d["center_mm"]),
        pre=tuple(tuple(r) for r in d["pre"]),
        grip=tuple(tuple(r) for r in d["grip"]),
        digits=tuple(d["digits"]),
        across=bool(d.get("across", True)),
        stand_mm=d.get("stand_mm", 0.0),
        geometry_id=d["geometry_id"],
    )


def ball_recipe_fingerprint(d: dict = LOCKED_BALL_DICT) -> str:
    tr = _trial_from_locked(d["trial"])
    payload = json.dumps(
        dict(
            name=d["name"],
            family=d["family"],
            trial=dump(tr),
            tilt_x_deg=round(float(d["tilt_x_deg"]), 3),
            early_power=round(float(d["early_power"]), 4),
            th_lead=round(float(d["th_lead"]), 4),
            err_cap_deg=d.get("err_cap_deg"),
        ),
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return sha256(payload).hexdigest()


def build_locked_ball_spec(d: dict = LOCKED_BALL_DICT) -> ObliqueBallSpec:
    fp = ball_recipe_fingerprint(d)
    if fp != LOCKED_BALL_FINGERPRINT_SHA256:
        raise ValueError(f"Locked ball recipe tampered: got {fp}, expected {LOCKED_BALL_FINGERPRINT_SHA256}")
    return ObliqueBallSpec(
        name=d["name"],
        trial=_trial_from_locked(d["trial"]),
        tilt_x_deg=float(d["tilt_x_deg"]),
        early_power=float(d["early_power"]),
        th_lead=float(d["th_lead"]),
    )


def build_locked_block_spec(d: dict = LOCKED_BLOCK_DICT) -> BalancedSpec:
    ob = ObliqueSpec(
        name=d["name"],
        trial=_trial_from_locked(d["trial"]),
        r_world_from_palm=tuple(tuple(float(v) for v in row) for row in d["r_world_from_palm"]),
        approach_axis_world=tuple(float(v) for v in d["approach_axis_world"]),
        wrist_arrived_world_mm=tuple(float(v) for v in d["wrist_arrived_world_mm"]),
        tilt_deg=float(d["tilt_deg"]),
        z_grab_mm=float(d["z_grab_mm"]),
    )
    spec = BalancedSpec(
        oblique=ob,
        yaw_deg=float(d["yaw_deg"]),
        f_finger_touch=float(d["f_finger_touch"]),
        f_thumb_touch=float(d["f_thumb_touch"]),
        sync_u_target=float(d["sync_u_target"]),
    )
    fp = balanced_fingerprint(spec)
    if fp != LOCKED_BLOCK_FINGERPRINT_SHA256:
        raise ValueError(f"Locked block recipe tampered: got {fp}, expected {LOCKED_BLOCK_FINGERPRINT_SHA256}")
    return spec


def verify_locked_integrity() -> dict[str, str]:
    """Fail-closed verification of both locked recipes and both deterministic blind splits."""
    ball_fp = ball_recipe_fingerprint(LOCKED_BALL_DICT)
    if ball_fp != LOCKED_BALL_FINGERPRINT_SHA256:
        raise ValueError(f"Locked ball recipe SHA mismatch: {ball_fp} != {LOCKED_BALL_FINGERPRINT_SHA256}")
    block_spec = build_locked_block_spec(LOCKED_BLOCK_DICT)
    block_fp = balanced_fingerprint(block_spec)

    b32_sha = sha256(
        json.dumps(BLIND32_BALL_GRIP224, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    if b32_sha != BLIND32_BALL_SHA256:
        raise ValueError(f"BLIND32_BALL_GRIP224 SHA mismatch: {b32_sha} != {BLIND32_BALL_SHA256}")

    b16_sha = sha256(
        json.dumps(BLIND16_BLOCK_GRIP225, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    if b16_sha != BLIND16_BLOCK_SHA256:
        raise ValueError(f"BLIND16_BLOCK_GRIP225 SHA mismatch: {b16_sha} != {BLIND16_BLOCK_SHA256}")

    return {
        "ball_recipe_sha256": ball_fp,
        "block_recipe_sha256": block_fp,
        "blind32_ball_sha256": b32_sha,
        "blind16_block_sha256": b16_sha,
    }
