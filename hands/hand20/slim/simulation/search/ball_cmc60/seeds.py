"""Portable validated palmar sphere seed recipes for `ball_cmc60`.

Eliminates any dependency on private external `whole_cycle_summary.json` files
when rerunning `ball_cmc60` against a frozen Plate manifest. Each embedded seed
carries its exact SHA-256 `candidate_fingerprint` and is verified on load.
No hardware, material, or torque-rating claims are implied.
"""
from __future__ import annotations

from hashlib import sha256
import json
from pathlib import Path

from ...grasp import Trial, check
from ..whole_cycle.search import _trial_from_dict, candidate_fingerprint

SEEDS: dict[str, dict] = {
    "palmar_p2": {
        "origin": "palmar sphere pocket seed (reproducible from git + frozen Plate manifest)",
        "expected_fingerprint_sha256": "550156236ea4079bc7ea16d044269c5dc5d2f3f2eca2bf82378c7ecadaba4397",
        "trial": {
            "name": "sphere",
            "shape": "sphere",
            "size_mm": [20],
            "mass_g": 32,
            "center_mm": [-24.994, 86.707, -76.952],
            "pre": [
                [-11.735, 47.402, 31.507, 10.303],
                [-1.907, 44.254, 43.978, 2.057],
                [-2.633, 5.102, 5.976, 7.772],
                [0.058, 6.567, 16.273, 0.0],
                [10.309, 61.97, 39.524, 0.405],
            ],
            "grip": [
                [-4.464, 57.709, 38.711, 12.527],
                [-4.503, 54.164, 55.254, 4.064],
                [-1.46, 5.102, 5.976, 7.772],
                [0.032, 6.567, 16.273, 0.0],
                [18.498, 54.228, 49.487, 3.248],
            ],
            "digits": ["index", "middle", "thumb"],
            "across": True,
            "stand_mm": 95,
            "geometry_id": "317bffc4d07710d720f77f6e46e536e359cfd0bef1cf82840a48412fc79f0c79",
        },
    },
    "ball180_cmc59": {
        "origin": "cmc59_u-1.5_a-0.8 <=60 deg thumb_cmc recipe (verify on frozen Plate manifest)",
        "expected_fingerprint_sha256": "be521d450bd1570766f8af10bb1a2f4d1f892c122345dad1e9665cf2ec16f7fb",
        "trial": {
            "name": "sphere",
            "shape": "sphere",
            "size_mm": [20],
            "mass_g": 32,
            "center_mm": [-23.494, 85.907, -76.952],
            "pre": [
                [-11.735, 47.402, 31.507, 10.303],
                [-1.907, 44.254, 43.978, 2.057],
                [-2.633, 5.102, 5.976, 7.772],
                [0.058, 6.567, 16.273, 0.0],
                [10.309, 59.0, 39.524, 0.405],
            ],
            "grip": [
                [-4.464, 57.709, 38.711, 12.527],
                [-4.503, 54.164, 55.254, 4.064],
                [-1.46, 5.102, 5.976, 7.772],
                [0.032, 6.567, 16.273, 0.0],
                [18.498, 54.228, 49.487, 3.248],
            ],
            "digits": ["index", "middle", "thumb"],
            "across": True,
            "stand_mm": 95,
            "geometry_id": "317bffc4d07710d720f77f6e46e536e359cfd0bef1cf82840a48412fc79f0c79",
        },
    },
    "ball183_cmc585": {
        "origin": "ix0_u-2.0_a-1.0_L-15 <=60 deg finger-lead recipe (th_lead=-0.15; verify on frozen Plate manifest)",
        "th_lead": -0.15,
        "expected_fingerprint_sha256": "3690e7e91c0982c0ef477aaba8f012ccf0738eb6d666fefc161fac6218d086a7",
        "trial": {
            "name": "sphere",
            "shape": "sphere",
            "size_mm": [20],
            "mass_g": 32,
            "center_mm": [-22.994, 85.707, -76.952],
            "pre": [
                [-11.735, 47.402, 31.507, 10.303],
                [-1.907, 44.254, 43.978, 2.057],
                [-2.633, 5.102, 5.976, 7.772],
                [0.058, 6.567, 16.273, 0.0],
                [10.309, 58.5, 39.524, 0.405],
            ],
            "grip": [
                [-4.464, 57.709, 38.711, 12.527],
                [-4.503, 54.164, 55.254, 4.064],
                [-1.46, 5.102, 5.976, 7.772],
                [0.032, 6.567, 16.273, 0.0],
                [18.498, 54.228, 49.487, 3.248],
            ],
            "digits": ["index", "middle", "thumb"],
            "across": True,
            "stand_mm": 95,
            "geometry_id": "317bffc4d07710d720f77f6e46e536e359cfd0bef1cf82840a48412fc79f0c79",
        },
    },
}


# The archived three-decimal fingerprints above are required to reproduce
# earlier studies. The R120 source is a different solve. Pin the original
# JSON bytes, including the unrounded joints, wrist tilt and timing.
R120_SEED = "r120_ballstop"
R120_PATH = Path(__file__).with_name("fit_ballstop.json")
R120_SHA256 = "b8bfea7d564ca3ef2ddb81657f4d3c8158ef63470ce14a187cb796e624b46da2"


def load_r120_spec(rig):
    """Load the exact 32 g three-pad recipe. Never rebind it to a new rig."""
    from ..ball_oblique.search import ObliqueBallSpec

    raw = R120_PATH.read_bytes()
    if sha256(raw).hexdigest() != R120_SHA256:
        raise ValueError("R120 ballstop seed fingerprint mismatch")
    spec = json.loads(raw)
    trial = _trial_from_dict(spec.pop("trial"))
    check(rig, trial)
    return ObliqueBallSpec(trial=trial, **spec)


def load_seed(name: str = R120_SEED) -> tuple[Trial, str]:
    """Load a built-in portable seed and verify its exact SHA-256 fingerprint."""
    if name == R120_SEED:
        from ...rig import load
        return load_r120_spec(load()).trial, R120_SHA256
    if name not in SEEDS:
        raise KeyError(f"Unknown ball_cmc60 seed {name!r}; available: {sorted([R120_SEED, *SEEDS])}")
    entry = SEEDS[name]
    trial = _trial_from_dict(entry["trial"])
    if "th_lead" in entry:
        from ...grasp import dump
        fp = sha256(json.dumps(
            dict(trial=dump(trial), th_lead=round(float(entry["th_lead"]), 4)),
            sort_keys=True, separators=(",", ":"),
        ).encode()).hexdigest()
    else:
        fp = candidate_fingerprint(trial)
    want = entry["expected_fingerprint_sha256"]
    if fp != want:
        raise ValueError(f"Seed {name!r} fingerprint mismatch: got {fp}, expected {want}")
    return trial, fp
