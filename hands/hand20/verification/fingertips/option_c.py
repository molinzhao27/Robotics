"""Machine-readable Option C fingertip reference profiles (distinct from historical Panel A).

Loads the verified Option C reference sections for index, middle, ring, and little
fingertips (drive-local mm, origin at true DIP axis Y=0, +Y distal to apex L3,
+Z dorsal) extracted directly from the user-selected Option C study meshes
(`proportion195/c_{index,middle,ring,little}.pkl`, `c_params.json`, `draft.py`).

Historical Panel A (`approved.py`, `data/middle.csv`, `data/hard.csv`) remains
frozen and completely separate. Consumers and viewers should select explicitly
between `approved.load_approved()` (historical s0.2 Panel A, L3=26.187)
and `option_c.load_option_c_reference(digit)` (Option C, middle L3=29.687).
"""
from __future__ import annotations

import csv
from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path
from typing import Any

import numpy as np

DATA_DIR = Path(__file__).resolve().parent / "data"
OPTION_C_DIGITS: tuple[str, ...] = ("index", "middle", "ring", "little")

# Canonical SHA-256 digests of the verified Option C reference data files.
OPTION_C_DIGESTS: dict[str, str] = {
    "option_c_reference.json": "a52f9bbc48f555a496c9ab199486f3c04675c7ee81d16acb1466140be5de5868",
    "option_c_middle.csv": "0351ee13914646653b93136954c8aaaace925e9e6035a03455ca2b530ee3be6a",
}


def _file_sha256(path: Path) -> str:
    return sha256(path.read_bytes()).hexdigest()


def _to_nan_array(stations: list[dict[str, Any]], key: str) -> np.ndarray:
    return np.array([np.nan if st[key] is None else float(st[key]) for st in stations], dtype=float)


def _interp_valid(y_query: np.ndarray, y_src: np.ndarray, val_src: np.ndarray) -> np.ndarray:
    """Interpolate only over contiguous finite domain; return NaN in exposed/open regions."""
    q = np.asarray(y_query, dtype=float)
    valid = np.isfinite(val_src)
    if int(valid.sum()) < 2:
        return np.full_like(q, np.nan, dtype=float)
    yv = y_src[valid]
    vv = val_src[valid]
    return np.interp(q, yv, vv, left=np.nan, right=np.nan)


@dataclass(frozen=True)
class OptionCReference:
    """Immutable Option C fingertip reference for one digit (drive-local mm, Y=0 at DIP)."""

    digit: str
    schema: str
    digests: dict[str, str]
    digest_verified: bool
    provenance: dict[str, Any]
    region_semantics: dict[str, str]
    study_mesh_sha256: str
    c_params_expected: dict[str, Any]
    measured: dict[str, Any]
    # Full station arrays from Y=0.0 (DIP) to Y=L3 (exact apex); NaN where open/exposed
    y: np.ndarray
    regions: tuple[str, ...]
    soft_present: np.ndarray
    mid_z_dorsal: np.ndarray
    mid_z_palmar: np.ndarray
    allx_z_dorsal: np.ndarray
    allx_z_palmar: np.ndarray
    plan_x_min: np.ndarray
    plan_x_max: np.ndarray
    plan_half_width: np.ndarray
    nail_present: np.ndarray
    nail_z_top: np.ndarray
    nail_x_min: np.ndarray
    nail_x_max: np.ndarray
    nail_width: np.ndarray

    @property
    def L3_mm(self) -> float:
        return float(self.measured["L3_apex_y_mm"])

    @property
    def apex_z_mm(self) -> float:
        return float(self.measured["apex_z_mm"])

    @property
    def exposed_openings(self) -> dict[str, Any]:
        return dict(self.measured["exposed_openings"])

    def eval_sagittal(self, y_mm: np.ndarray | float) -> tuple[np.ndarray, np.ndarray]:
        """Interpolate centerline sagittal (z_dorsal, z_palmar) at y_mm; NaN in exposed DIP opening."""
        return (
            _interp_valid(np.asarray(y_mm, dtype=float), self.y, self.mid_z_dorsal),
            _interp_valid(np.asarray(y_mm, dtype=float), self.y, self.mid_z_palmar),
        )

    def eval_envelope_z(self, y_mm: np.ndarray | float) -> tuple[np.ndarray, np.ndarray]:
        """Interpolate full-width (all-X) (z_dorsal, z_palmar) silhouette; NaN in exposed DIP opening."""
        return (
            _interp_valid(np.asarray(y_mm, dtype=float), self.y, self.allx_z_dorsal),
            _interp_valid(np.asarray(y_mm, dtype=float), self.y, self.allx_z_palmar),
        )

    def eval_plan_half_width(self, y_mm: np.ndarray | float) -> np.ndarray:
        """Interpolate plan half-width at y_mm; NaN in exposed DIP opening."""
        return _interp_valid(np.asarray(y_mm, dtype=float), self.y, self.plan_half_width)

    def eval_nail(self, y_mm: np.ndarray | float) -> tuple[np.ndarray, np.ndarray]:
        """Interpolate dorsal nail (z_top, width) at y_mm; NaN outside [nail_root_y, nail_tip_y]."""
        q = np.asarray(y_mm, dtype=float)
        return (
            _interp_valid(q, self.y, self.nail_z_top),
            _interp_valid(q, self.y, self.nail_width),
        )

    def summary_dict(self) -> dict[str, Any]:
        return {
            "schema": self.schema,
            "digit": self.digit,
            "digest_verified": self.digest_verified,
            "digests": dict(self.digests),
            "study_mesh_sha256": self.study_mesh_sha256,
            "L3_apex_y_mm": self.L3_mm,
            "apex_z_mm": self.apex_z_mm,
            "exposed_openings": self.exposed_openings,
            "nail_y_range_mm": list(self.measured["nail_y_range_mm"]),
            "nail_width_fraction_at_mid": self.measured["nail_width_fraction_at_mid"],
            "max_width_mm": self.measured["max_width_mm"],
        }


def load_option_c_reference(
    digit: str = "middle",
    data_dir: Path | None = None,
    verify_digests: bool = True,
) -> OptionCReference:
    """Load the verified Option C reference for one digit ('index', 'middle', 'ring', 'little')."""
    if digit not in OPTION_C_DIGITS:
        raise ValueError(f"Unsupported Option C digit {digit!r}; expected one of {OPTION_C_DIGITS}")

    dd = DATA_DIR if data_dir is None else Path(data_dir)
    json_path = dd / "option_c_reference.json"
    csv_path = dd / "option_c_middle.csv"

    actual_digests = {
        "option_c_reference.json": _file_sha256(json_path),
        "option_c_middle.csv": _file_sha256(csv_path),
    }
    digest_ok = all(actual_digests[k] == v for k, v in OPTION_C_DIGESTS.items())
    if verify_digests and not digest_ok:
        raise ValueError(f"Option C reference digest mismatch: got {actual_digests}, expected {OPTION_C_DIGESTS}")

    doc = json.loads(json_path.read_text(encoding="utf-8"))
    d_doc = doc["digits"][digit]
    stations = d_doc["stations"]

    return OptionCReference(
        digit=digit,
        schema=str(doc["schema"]),
        digests=actual_digests,
        digest_verified=digest_ok,
        provenance=dict(doc["provenance"]),
        region_semantics=dict(doc["region_semantics"]),
        study_mesh_sha256=str(d_doc["study_mesh_sha256"]),
        c_params_expected=dict(d_doc["c_params_expected"]),
        measured=dict(d_doc["measured_from_study_mesh"]),
        y=np.array([float(st["y_mm"]) for st in stations], dtype=float),
        regions=tuple(str(st["region"]) for st in stations),
        soft_present=np.array([bool(st["soft_present"]) for st in stations], dtype=bool),
        mid_z_dorsal=_to_nan_array(stations, "mid_z_dorsal_mm"),
        mid_z_palmar=_to_nan_array(stations, "mid_z_palmar_mm"),
        allx_z_dorsal=_to_nan_array(stations, "allx_z_dorsal_mm"),
        allx_z_palmar=_to_nan_array(stations, "allx_z_palmar_mm"),
        plan_x_min=_to_nan_array(stations, "plan_x_min_mm"),
        plan_x_max=_to_nan_array(stations, "plan_x_max_mm"),
        plan_half_width=_to_nan_array(stations, "plan_half_width_mm"),
        nail_present=np.array([bool(st["nail_present"]) for st in stations], dtype=bool),
        nail_z_top=_to_nan_array(stations, "nail_z_top_mm"),
        nail_x_min=_to_nan_array(stations, "nail_x_min_mm"),
        nail_x_max=_to_nan_array(stations, "nail_x_max_mm"),
        nail_width=_to_nan_array(stations, "nail_width_mm"),
    )


def load_all_option_c_references(
    data_dir: Path | None = None,
    verify_digests: bool = True,
) -> dict[str, OptionCReference]:
    """Load Option C references for all 4 fingers ('index', 'middle', 'ring', 'little')."""
    return {d: load_option_c_reference(d, data_dir=data_dir, verify_digests=verify_digests) for d in OPTION_C_DIGITS}


def load_option_c_middle_csv(data_dir: Path | None = None) -> list[dict[str, str]]:
    """Read raw rows of data/option_c_middle.csv for lightweight viewer/spreadsheet consumers."""
    dd = DATA_DIR if data_dir is None else Path(data_dir)
    with (dd / "option_c_middle.csv").open("r", encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def audit_live_bare_against_option_c(
    digit_metrics: Any,
    ref_c: OptionCReference,
    tip_allowance_mm: float = 2.00,
) -> dict[str, Any]:
    """Compare a live bare CAD hard-tip audit against the independent Option C outer reference.

    Explicitly marks `reference_authority="option_c_live"` and `cover_status="pending_option_c_covers"`
    (never fabricates cover geometry or turns live CAD into its own target).
    """
    ht = digit_metrics.metrics["hard_tip"]
    w3 = digit_metrics.metrics["hard_wall_3d"]
    ext = np.vstack(digit_metrics.traces.hard_exterior_yz)
    inn = np.vstack(digit_metrics.traces.hard_interior_yz)
    tng = np.vstack(digit_metrics.traces.tongue_yz)
    screws = [
        (round(float(xp), 3), round(float(np.vstack(polys)[:, 0].mean()), 3))
        for xp, polys in digit_metrics.traces.screw_yz
    ]

    expected_reach = float(ref_c.L3_mm) - float(tip_allowance_mm)
    reach_mm = float(ht["reach_mm"])
    reach_delta = reach_mm - expected_reach

    # Sagittal cover allowance inside independent Option C outer contour (finite stations only)
    y_lo, y_hi = 12.5, reach_mm - 0.30
    ys = np.linspace(y_lo, y_hi, 80)
    opt_zd, opt_zp = ref_c.eval_sagittal(ys)
    hard_zd = np.full_like(ys, np.nan)
    hard_zp = np.full_like(ys, np.nan)
    for i, y0 in enumerate(ys):
        mask = np.abs(ext[:, 0] - y0) <= 0.25
        if np.any(mask):
            zs = ext[mask, 1]
            hard_zd[i] = float(zs.max())
            hard_zp[i] = float(zs.min())
    ok = np.isfinite(opt_zd) & np.isfinite(hard_zd) & np.isfinite(opt_zp) & np.isfinite(hard_zp)
    dors_allow = opt_zd[ok] - hard_zd[ok]
    palm_allow = hard_zp[ok] - opt_zp[ok]

    return {
        "reference_authority": "option_c_live",
        "cover_status": "pending_option_c_covers",
        "digit": ref_c.digit,
        "option_c_L3_mm": round(ref_c.L3_mm, 4),
        "tip_allowance_mm": round(float(tip_allowance_mm), 4),
        "expected_hard_reach_mm": round(expected_reach, 4),
        "actual_hard_reach_mm": round(reach_mm, 4),
        "reach_delta_mm": round(reach_delta, 4),
        "apex_z_mm": round(float(ht["apex_z_mm"]), 4),
        "dorsal_bias_pct": round(float(ht["dorsal_bias_pct"]), 3),
        "r_lip_mm": round(float(ht["r_lip_mm"]), 4),
        "shoulder_and_metal": {
            "hard_ext_y_range_mm": [round(float(ext[:, 0].min()), 3), round(float(ext[:, 0].max()), 3)],
            "hard_pocket_y_range_mm": [round(float(inn[:, 0].min()), 3), round(float(inn[:, 0].max()), 3)],
            "tongue_y_range_mm": [round(float(tng[:, 0].min()), 3), round(float(tng[:, 0].max()), 3)],
            "screw_xy_mm": screws,
        },
        "silhouette_allowance_vs_option_c_mm": {
            "y_window_mm": [round(y_lo, 3), round(y_hi, 3)],
            "samples": int(ok.sum()),
            "dorsal_min_mm": round(float(dors_allow.min()), 4),
            "dorsal_mean_mm": round(float(dors_allow.mean()), 4),
            "palmar_min_mm": round(float(palm_allow.min()), 4),
            "palmar_mean_mm": round(float(palm_allow.mean()), 4),
        },
        "hard_wall_3d": {
            "tongue_slide_3d_mm": round(float(w3["tongue_to_hard_tip_3d"]["distance_mm"]), 4),
            "palmar_under_tongue_3d_mm": round(float(w3["palmar_under_tongue_3d"]["min_3d_mm"]), 4),
            "overall_pocket_min_3d_mm": round(float(w3["overall_pocket_min_3d"]["min_3d_mm"]), 4),
        },
    }
