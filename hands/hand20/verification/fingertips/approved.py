"""Frozen approved target curves with SHA-256 digest and provenance verification.

Preserves the exact numeric drawing source for Panel A/B/C of the approved
HAND20 Slim (s0.2) middle-finger tip profile (black outer glove, blue dorsal
nail, teal formed hard core) without modifying or re-fitting the target.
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

# Canonical SHA-256 digests of the frozen numeric drawing authority.
APPROVED_DIGESTS: dict[str, str] = {
    "middle.csv": "82349f28c345eb3aefb2ee4217a488be420b436bf83dc7d563213d31b7801a01",
    "hard.csv": "2f9251d3041dc3bdf2fe69dd52f206fabd1873bc3b3f587691af7c1f5cfe7efb",
    "approved_curves.json": "337093e39b7e8f59f3e1023921751a11785c4d9130c859a34d9bed9d96dddd51",
}

PROVENANCE: dict[str, Any] = {
    "schema": "hand20.approved_tip_profile.v1",
    "authority": "User-approved Panel A black outer glove + blue dorsal nail (s0.2)",
    "digit": "middle",
    "frame": "drive-local mm, origin DIP pivot, +X lateral, +Y distal, +Z dorsal (UP)",
    "constants": {
        "L3_mm": 26.187,
        "hard_start_mm": 12.30,
        "hard_end_mm": 24.187,
        "outer_apex_mm": [26.187, 4.0],
        "hard_apex_mm": [24.187, 3.2],
        "nail_y_range_mm": [9.80, 25.50],
        "nail_proud_mm": 0.14,
        "outer_apex_radius_mm": 1.484,
        "hard_apex_radius_mm": 1.304,
    },
    "note": (
        "Approved outer black curve and blue nail are frozen verbatim. "
        "Internal pocket-roof wall caveat (0.55-0.72 mm at Y=20.79-22.34 mm on "
        "approved green hard curve) is evaluated in 3D without altering the target."
    ),
}


def file_sha256(path: Path) -> str:
    return sha256(path.read_bytes()).hexdigest()


@dataclass(frozen=True)
class ApprovedTarget:
    """Immutable frozen approved curves (middle finger, drive-local mm)."""

    source_label: str
    digests: dict[str, str]
    digest_verified: bool
    provenance: dict[str, Any]
    # Outer glove medial (400 samples, Y in [0, 26.187])
    outer_y: np.ndarray
    outer_z_dorsal: np.ndarray
    outer_z_palmar: np.ndarray
    outer_half_width: np.ndarray
    # Dorsal nail medial (Y in [9.80, 25.50])
    nail_y: np.ndarray
    nail_z: np.ndarray
    # Formed hard core medial (250 samples, Y in [12.30, 24.187])
    hard_y: np.ndarray
    hard_z_dorsal: np.ndarray
    hard_z_palmar: np.ndarray
    # Plan squoval nail loop (Y, X)
    nail_plan_y: np.ndarray
    nail_plan_x: np.ndarray
    # Constants from approved_curves.json
    constants: dict[str, Any]

    def eval_outer(self, y_mm: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Interpolate approved outer glove (z_dorsal, z_palmar) at y_mm."""
        y = np.asarray(y_mm, dtype=float)
        zd = np.interp(y, self.outer_y, self.outer_z_dorsal, left=np.nan, right=np.nan)
        zp = np.interp(y, self.outer_y, self.outer_z_palmar, left=np.nan, right=np.nan)
        return zd, zp

    def eval_outer_half_width(self, y_mm: np.ndarray) -> np.ndarray:
        """Interpolate approved dorsal plan half-width at y_mm."""
        y = np.asarray(y_mm, dtype=float)
        return np.interp(y, self.outer_y, self.outer_half_width, left=np.nan, right=np.nan)

    def eval_hard(self, y_mm: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Interpolate approved formed hard core (z_dorsal, z_palmar) at y_mm."""
        y = np.asarray(y_mm, dtype=float)
        zd = np.interp(y, self.hard_y, self.hard_z_dorsal, left=np.nan, right=np.nan)
        zp = np.interp(y, self.hard_y, self.hard_z_palmar, left=np.nan, right=np.nan)
        return zd, zp

    def eval_nail(self, y_mm: np.ndarray) -> np.ndarray:
        """Interpolate approved blue dorsal nail z at y_mm."""
        y = np.asarray(y_mm, dtype=float)
        return np.interp(y, self.nail_y, self.nail_z, left=np.nan, right=np.nan)

    def outer_dip_depth(self) -> tuple[float, float]:
        """Return (z_dorsal_dip, z_palmar_dip) at Y=0."""
        return float(self.outer_z_dorsal[0]), float(self.outer_z_palmar[0])

    def dorsal_bias_pct(self, z_apex: float, z_dorsal_dip: float | None = None,
                        z_palmar_dip: float | None = None) -> float:
        """Position of z_apex as percentage from palmar (0%) to dorsal (100%) DIP depth."""
        zd = float(self.outer_z_dorsal[0]) if z_dorsal_dip is None else z_dorsal_dip
        zp = float(self.outer_z_palmar[0]) if z_palmar_dip is None else z_palmar_dip
        span = zd - zp
        if span <= 1e-9:
            return float("nan")
        return 100.0 * (z_apex - zp) / span

    def summary_dict(self) -> dict[str, Any]:
        return {
            "source_label": self.source_label,
            "digest_verified": self.digest_verified,
            "sha256": dict(self.digests),
            "provenance": dict(self.provenance),
            "constants": dict(self.constants),
        }


def load_approved(approved_dir: Path | None = None, *, verify_digest: bool = True) -> ApprovedTarget:
    """Load frozen approved target curves from package data or an external directory.

    Read-only: never writes to approved_dir.
    """
    src = DATA_DIR if approved_dir is None else Path(approved_dir)
    source_label = "embedded_frozen_v1" if approved_dir is None else f"external:{src.name}"

    digests: dict[str, str] = {}
    for name in ("middle.csv", "hard.csv", "approved_curves.json"):
        p = src / name
        if not p.is_file():
            raise FileNotFoundError(f"Missing frozen approved file: {p}")
        digests[name] = file_sha256(p)

    mismatches = {
        k: (digests[k], APPROVED_DIGESTS[k])
        for k in APPROVED_DIGESTS
        if digests[k] != APPROVED_DIGESTS[k]
    }
    if verify_digest and mismatches:
        raise ValueError(
            "Approved target SHA-256 digest mismatch (target must not be altered): "
            + ", ".join(f"{k}: got {got[:12]} != expected {exp[:12]}" for k, (got, exp) in mismatches.items())
        )

    # Parse middle.csv
    oy, ozd, ozp, ny, nz = [], [], [], [], []
    with (src / "middle.csv").open("r", newline="") as f:
        for row in csv.DictReader(f):
            yv = float(row["y_mm"])
            oy.append(yv)
            ozd.append(float(row["z_dorsal_mm"]))
            ozp.append(float(row["z_palmar_mm"]))
            if row["z_nail_mm"].strip():
                ny.append(yv)
                nz.append(float(row["z_nail_mm"]))

    # Parse hard.csv
    hy, hzd, hzp = [], [], []
    with (src / "hard.csv").open("r", newline="") as f:
        for row in csv.DictReader(f):
            hy.append(float(row["y_mm"]))
            hzd.append(float(row["z_dorsal_mm"]))
            hzp.append(float(row["z_palmar_mm"]))

    # Parse approved_curves.json for plan half-width, nail plan loop, and constants
    payload = json.loads((src / "approved_curves.json").read_text())
    hw = np.asarray(payload["medial"]["outer"]["half_width_mm"], dtype=float)
    npy = np.asarray(payload["plan"]["nail_squoval_loop"]["y_mm"], dtype=float)
    npx = np.asarray(payload["plan"]["nail_squoval_loop"]["x_mm"], dtype=float)

    return ApprovedTarget(
        source_label=source_label,
        digests=digests,
        digest_verified=not mismatches,
        provenance=dict(PROVENANCE),
        outer_y=np.asarray(oy, dtype=float),
        outer_z_dorsal=np.asarray(ozd, dtype=float),
        outer_z_palmar=np.asarray(ozp, dtype=float),
        outer_half_width=hw,
        nail_y=np.asarray(ny, dtype=float),
        nail_z=np.asarray(nz, dtype=float),
        hard_y=np.asarray(hy, dtype=float),
        hard_z_dorsal=np.asarray(hzd, dtype=float),
        hard_z_palmar=np.asarray(hzp, dtype=float),
        nail_plan_y=npy,
        nail_plan_x=npx,
        constants=dict(payload["constants"]),
    )
