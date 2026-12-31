"""Self-contained deterministic replay of the two locked Option C 416-part working-hand grips.

Analysis-only simulation tool (`analysis_only_simulation: true`, `eligible_or_publishable: false`).
Replays the locked `grip224` ball controller (nominal + 32 deterministic cases) and the locked
`grip225` standing-block precision-pinch controller (nominal + 16 deterministic cases) plus
physics controls (limp/unpowered, zero friction, halved dt) against a verified 416-part
`tools.working_hand` export. Zero optimization, zero controller retuning, zero hardware claims.
"""
from .locked import (
    BLIND16_BLOCK_BOUND_MM,
    BLIND16_BLOCK_GRIP225,
    BLIND16_BLOCK_SEED,
    BLIND16_BLOCK_SHA256,
    BLIND32_BALL_BOUND_MM,
    BLIND32_BALL_GRIP224,
    BLIND32_BALL_SEED,
    BLIND32_BALL_SHA256,
    CMC_RESERVE_MAX_DEG,
    FRICTION_MU_NOMINAL,
    LOCKED_BALL_FINGERPRINT_SHA256,
    LOCKED_BLOCK_FINGERPRINT_SHA256,
    PRIOR_HISTORICAL_BENCHMARK,
    SELF_CURL_MIN_MM,
    build_locked_ball_spec,
    build_locked_block_spec,
    verify_locked_integrity,
)
from .manifest import Working416ManifestError, load_verified_working_416
from .replay import SCHEMA, run_replay

__all__ = [
    "BLIND16_BLOCK_BOUND_MM",
    "BLIND16_BLOCK_GRIP225",
    "BLIND16_BLOCK_SEED",
    "BLIND16_BLOCK_SHA256",
    "BLIND32_BALL_BOUND_MM",
    "BLIND32_BALL_GRIP224",
    "BLIND32_BALL_SEED",
    "BLIND32_BALL_SHA256",
    "CMC_RESERVE_MAX_DEG",
    "FRICTION_MU_NOMINAL",
    "LOCKED_BALL_FINGERPRINT_SHA256",
    "LOCKED_BLOCK_FINGERPRINT_SHA256",
    "PRIOR_HISTORICAL_BENCHMARK",
    "SCHEMA",
    "SELF_CURL_MIN_MM",
    "Working416ManifestError",
    "build_locked_ball_spec",
    "build_locked_block_spec",
    "load_verified_working_416",
    "run_replay",
    "verify_locked_integrity",
]
