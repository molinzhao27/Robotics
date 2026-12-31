#!/usr/bin/env python3
"""Build a portable per-instance manufacturing & Kobra X 3MF crosswalk for HAND20 Slim.

Consumes a Slim bare mechanism `bom.csv` + `manifest.json` (412-part core),
reuses `hands/hand20/hardware/crosswalk.csv` for fastener/insert rules (including
automatic `S8p` M2x8 swap when `plate_shield` is present), verifies every
print-labeled candidate against actual Kobra X `.3mf` objects in a print library
(e.g. `print-library-v26`), and optionally appends per-variant manufacturing delta
tables for Pearl (`organic`), Seam (`balanced`), and Plate (`mechanical`).

When `trimesh`, `numpy`, and `scipy` are available, performs a bidirectional
transformed surface-to-surface distance check (`stl -> 3mf` and `3mf -> stl`)
after rigid principal-inertia alignment. Otherwise falls back to a dimensional
and volume check only without claiming surface equivalence.

Portable generation from dist layout (run from `hands/hand20`):
    python -m hardware.process_map.build_map \\
        --mech-dir dist/slim/mechanism \\
        --print-library dist/print \\
        --variant-dir pearl=dist/slim/organic \\
        --variant-dir seam=dist/slim/balanced \\
        --variant-dir plate=dist/slim/mechanical \\
        --out dist/hardware
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import re
import struct
import xml.etree.ElementTree as ET
import zipfile
from collections import Counter
from pathlib import Path
from typing import Any

try:
    import numpy as np
    from scipy.spatial import cKDTree
    import trimesh

    HAS_SURFACE_CHECK = True
except Exception:
    HAS_SURFACE_CHECK = False

try:
    from delivery.library import FORBIDDEN_PART_DIGESTS as _LIBRARY_FORBIDDEN_DIGESTS
except Exception:
    _LIBRARY_FORBIDDEN_DIGESTS = {}

HW_DIR = Path(__file__).resolve().parent.parent
DEFAULT_CROSSWALK = HW_DIR / "crosswalk.csv"
NS_3MF = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}

# Production/fit-trial Kobra X kits whose `.3mf` meshes correspond to BOM parts (print-library-v32).
# Retired historic kits (`9-plate-cosmetic-nails`, `10-tip-mold-demo`) are excluded and their
# digests (plus retired `print-review172` and failed `cast173` candidates) are rejected via `FORBIDDEN_PART_DIGESTS`.
PRINT_KIT_DIRS = (
    "8-slim-powered-parts",
    "8b-plate-palm-covers",
    "8c-plate-digit-covers",
    "8d-thumb-asymmetric-trial",
    "8e-plate-four-finger-nails",
)

# Conditional canonical tooling/trial crosslinks checked against `--print-library`.
TOOLING_KITS = {
    "palm_insert_coupons": {
        "kit": "8a-palm-insert-coupons",
        "primary_3mf": "8a-palm-insert-coupons/palm165-frame-crop-2blk_PETG_L0.16.3mf",
        "alt_3mf": "8a-palm-insert-coupons/palm165-guard-and-tab-x2_PETG_L0.16_no_sup.3mf",
        "purpose": "Stage 2 palm insert & radial crop pilot coupons (print-review170, unprinted)",
    },
    "thumb_pad_mold": {
        "kit": "10b-thumb-pad-mold",
        "primary_3mf": "10b-thumb-pad-mold/thumbtool150-complete-x5_PETG_L0.12_no_sup.3mf",
        "alt_3mf": "10b-thumb-pad-mold/thumbtool150-slide-shoes-x3_PETG_L0.08_no_sup.3mf",
        "purpose": "PETG casting mold tooling for cast-only Shore A 40 thumb_ip_pad (opt-in lab tooling, unprinted)",
    },
    "wiring_fit": {
        "kit": "4-wiring-fit",
        "primary_3mf": "4-wiring-fit/loom-fit32-plate_PETG_L0.16.3mf",
        "purpose": "Unpowered DF57H cold-fit & wrist-lashing rehearsal fixture (qualification/loom_fit)",
    },
    "thumb_wire_jig": {
        "kit": "4b-thumb-wire-jig",
        "primary_3mf": "4b-thumb-wire-jig/thumbjig144-all-7_PETG_L0.16_no_sup.3mf",
        "purpose": "Thumb CMC wire test jig (7 pieces, opt-in lab-only, unpowered)",
    },
    "thumb_stencil_aid": {
        "kit": "4c-thumb-stencil-aid",
        "primary_3mf": "4c-thumb-stencil-aid/stencil178-thumb-cradle-bridge_PETG_L0.12_stock.3mf",
        "mask_files": (
            "4c-thumb-stencil-aid/thumb_stencil_mask_1to1.pdf",
            "4c-thumb-stencil-aid/thumb_stencil_mask_1to1.dxf",
            "4c-thumb-stencil-aid/thumb_stencil_mask_1to1.svg",
            "4c-thumb-stencil-aid/summary.json",
        ),
        "purpose": (
            "Unpowered lab alignment aid ONLY (NOT a production cover part): C1 thumb hood P4a (8.60x0.85 mm) + "
            "P4b (5.20x0.55 mm) precision-cut trial mask (2 parts: thumb_stencil_cradle_bed, thumb_stencil_pin_bridge_bed; "
            "'Sliced, look first' for single 0.8 mm cradle bridge; HOLD — no adhesive selected, caliper calibration mandatory)"
        ),
    },
    "opposition_wire_jig": {
        "kit": "4d-opposition-wire-jig",
        "primary_3mf": "4d-opposition-wire-jig/opp177-bench-jig-8pcs_PETG_L0.20_stock.3mf",
        "mask_files": (
            "4d-opposition-wire-jig/measurements.csv",
            "4d-opposition-wire-jig/results.json",
        ),
        "purpose": (
            "Unpowered thumb-base opposition wire mock jig ONLY (print-review177 / opp177, 8 pcs, 54.45 g, 2h 45m 26s, "
            "0.20 mm PETG 25% gyroid, route oppfit165; WIRE HEIGHT & ROUTE ON HOLD; distinct from excluded print-review176)"
        ),
    },
    "cast173_specimen_molds": {
        "kit": "10c-cast173-specimen-molds",
        "primary_3mf": "10c-cast173-specimen-molds/cast173-index-unpowered-mold-3pcs_PETG_L0.12_arachne65.3mf",
        "mask_files": (
            "10c-cast173-specimen-molds/cast173-index-unpowered-mold-3pcs_PETG_L0.12_arachne65.3mf",
            "10c-cast173-specimen-molds/cast173-middle-unpowered-mold-3pcs_PETG_L0.08_a60_f15_t25.3mf",
            "10c-cast173-specimen-molds/cast173-ring-unpowered-mold-3pcs_PETG_L0.12_arachne65.3mf",
            "10c-cast173-specimen-molds/cast173-little-unpowered-mold-3pcs_PETG_L0.12_stock.3mf",
            "10c-cast173-specimen-molds/preflight_summary.json",
        ),
        "purpose": (
            "UNPOWERED SPECIMEN MOLD TRIAL ONLY (NOT production cups; 4 sets of 3 = 12 pcs, 105.83 g, 10h 9m 45s: "
            "print-review173 index/ring/little + print-review185 middle 0.08 mm; 4 real production cast dip cups remain ON HOLD)"
        ),
    },
    "bench_jigs": {
        "kit": "3-bench-jigs",
        "primary_3mf": "3-bench-jigs/sorting29-sorting-plate_PETG_L0.16.3mf",
        "purpose": "100% Datum-A fastener sorting & spread setup carriers (hardware/sorting)",
    },
    "play_fixture": {
        "kit": "5-play-fixture",
        "primary_3mf": "5-play-fixture/play33-j1506-fixture-plate_PETG_L0.16.3mf",
        "purpose": "Single-motor J1506 axial-tilt & free-play fixture (qualification/play)",
    },
    "motor_gauges": {
        "kit": "6-motor-gauges",
        "primary_3mf": "6-motor-gauges/slim-one-motor-gauge-r62_PETG_L0.10.3mf",
        "purpose": "Single-motor form & rear-lead fit gauges (qualification/slim)",
    },
    "seam_film_nails": {
        "kit": "2e-seam-film-nails",
        "primary_3mf": "2e-seam-film-nails/seam-nails190-trial-middle-2pcs_PETG_L0.16_a60_f15_t25.3mf",
        "alt_3mf": "2e-seam-film-nails/seam-nails190-remaining-8pcs_PETG_L0.16_arachne65.3mf",
        "purpose": "Alternate Seam satin-white film nail off-hand placement tools (print-review192 / seam-nails190, process trial only)",
    },
    "cold_sleeve_form": {
        "kit": "2b-cold-sleeve-form",
        "primary_3mf": "2b-cold-sleeve-form/form74-dressing-form-middle_PETG_L0.16.3mf",
        "purpose": "Middle finger cold-fit sleeve dressing form (no heat)",
    },
    "open_collar_bench": {
        "kit": "2d-open-collar-bench",
        "primary_3mf": "2d-open-collar-bench/cuff-release93-glove-collar_PETG_L0.16.3mf",
        "purpose": "Unpowered open-collar bench trial (separate from 23-part passive hand)",
    },
    "overtravel_gauge": {
        "kit": "2c-overtravel-gauge",
        "primary_3mf": "2c-overtravel-gauge/rigstock109-overtravel-trial-x8_PETG_L0.12.3mf",
        "purpose": "Standalone unpowered overtravel fit gauge (1x M3x16, engineering/overtravel)",
    },
}

PLATE_PALM_PARTS = {"plate_shield", "plate_palm", "plate_palm_grip"}
RETIRED_PLATE_PIP_CLAMPS: frozenset[str] = frozenset({
    "plate_index_pip_clamp",
    "plate_middle_pip_clamp",
    "plate_ring_pip_clamp",
})
RETIRED_PLATE118_PIP_CLAMP_3MF_SHA256 = (
    "a1fb6ab9957a52e4606e3a0a7cbb84f7b9afe1b460f8416434f55428f686e139"
)
# Digests retired specifically by the Option C migration in delivery.library.FORBIDDEN_PART_DIGESTS.
# ALWAYS rejected under default option_c; exempted ONLY when explicitly auditing a frozen
# historic pre-C archive (`plate_revision="historic_pre_c"`).
_PRE_C_SUPERSEDED_BY_OPTION_C_PREFIXES: frozenset[str] = frozenset({
    "a1fb6ab9957a",  # print-review118 plate118-pip-clamps-x3 (retired under Option C)
    "810efbbc9dc5",  # pre-C print-review170 palm165-frame-crop-2blk (replaced by Option C print-review215)
    "3194a022235f",  # pre-C print-review166 palm165-guard-and-tab-x2 (replaced by Option C print-review215)
    "27e22959a778",  # pre-C print-review30 profile-sample27 (replaced by Option C print-review216)
    "e4f3791c9c3e",  # pre-C print-review83 trial11 palm (replaced by Option C print-review218)
    "213f696d6e40",  # pre-C print-review76 passive74 tips (replaced by Option C print-review218)
})
# Exact surviving 31 Plate cover identities under provisional Option C (443 = 412 core + 31 covers:
# 3 palm + 28 digit parts, keeping all 5 MCP palmar clamps incl. little_mcp_clamp; NO finger PIP clamps).
PLATE_C_COVER_NAMES: frozenset[str] = frozenset({
    "plate_shield", "plate_palm", "plate_palm_grip",
    "plate_index_spread_cap", "plate_middle_spread_cap",
    "plate_ring_spread_cap", "plate_little_spread_cap",
    "plate_index_mcp_back", "plate_middle_mcp_back",
    "plate_ring_mcp_back", "plate_little_mcp_back",
    "plate_index_pip_back", "plate_middle_pip_back",
    "plate_ring_pip_back", "plate_little_pip_back",
    "plate_thumb_mcp_back",
    "plate_index_mcp_clamp", "plate_middle_mcp_clamp",
    "plate_ring_mcp_clamp", "plate_little_mcp_clamp",
    "plate_thumb_mcp_clamp",
    "plate_thumb_ip_shell", "plate_thumb_ip_nail",
    "plate_index_dip_cup", "plate_middle_dip_cup",
    "plate_ring_dip_cup", "plate_little_dip_cup",
    "plate_index_dip_nail", "plate_middle_dip_nail",
    "plate_ring_dip_nail", "plate_little_dip_nail",
})
PLATE_HISTORIC_PRE_C_COVER_NAMES: frozenset[str] = PLATE_C_COVER_NAMES | RETIRED_PLATE_PIP_CLAMPS
WORKING_HAND_416_COVER_NAMES: frozenset[str] = frozenset({
    "plate_index_dip_cup",
    "plate_middle_dip_cup",
    "plate_ring_dip_cup",
    "plate_little_dip_cup",
})  # 416 = 412 bare + 4 cast finger contact cups ONLY (no other panels, bare S8 M2x6, thumb_ip_pad kept)
PLATE_REVISIONS = ("option_c", "historic_pre_c")
PLATE_CAST_CUP_PROPOSAL_PARTS = {
    "plate_index_dip_cup": "index",
    "plate_middle_dip_cup": "middle",
    "plate_ring_dip_cup": "ring",
    "plate_little_dip_cup": "little",
}
FORBIDDEN_3MF_DIGESTS: dict[str, str] = dict(_LIBRARY_FORBIDDEN_DIGESTS)
FORBIDDEN_3MF_DIGESTS.setdefault(
    "77fc2ea4bbaf2451c0ee52e0c518320c939d947683ad197044453abc9288d1ad",
    "superseded print-review5 palm_frame (4-blocker; replaced by print-review170 8-blocker)",
)
FORBIDDEN_3MF_DIGESTS.setdefault(
    "c3443f8ef8a5889032b8e2444a363fd62c57e35f535f72d5de3ca04f2eb41b55",
    "superseded provisional print-review168 palm_frame (replaced by print-review170 1-thread 8-blocker)",
)
FORBIDDEN_3MF_DIGESTS.setdefault(
    "087fb23643af6d12728b0c45d83ae22de5287f2fae00d2ad86d02bc6e4715c1b",
    "superseded print-review172 fillet169 4 PETG nails (replaced by print-review188 thick179 02677d7f8432)",
)
FORBIDDEN_3MF_DIGESTS.setdefault(
    "b5e6e39ca8590af70af3109f3d2da565343d32117137c0d598bc19797994a611",
    "failed print-review173 cast173 middle 0.12 mm stock mold candidate (replaced by print-review185 0.08 mm bdd607a81aae)",
)
FORBIDDEN_3MF_DIGESTS.setdefault(
    "a4ffeeae0b0421cb84ba456074c92bd6d62af3d99864d7ea99497bd19b8ba4a1",
    "failed print-review173 cast173 middle 0.12 mm arachne65 mold candidate (replaced by print-review185 0.08 mm bdd607a81aae)",
)
FORBIDDEN_3MF_DIGESTS.setdefault(
    "17e964769e54695097dcddae8d09c744bfbf8b611b49612694fff0743ef610d7",
    "failed print-review173 cast173 index 0.12 mm stock mold candidate (replaced by arachne65 2cc652d95726)",
)
FORBIDDEN_3MF_DIGESTS.setdefault(
    "2246320b6ad58a18100e39f7b800bc3c6dc25968c050fcdc1d03059ac9b0678a",
    "failed print-review173 cast173 ring 0.12 mm stock mold candidate (replaced by arachne65 6f36414dfc47)",
)
SURFACE_TOL_MM = 0.05


def _load_crosswalk(path: Path, *, is_plate: bool) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as stream:
        all_rows = list(csv.DictReader(stream))
    rules = [r for r in all_rows if r["design"] == "slim"]
    if is_plate:
        swaps = {r["name_regex"]: r for r in all_rows if r["design"] == "slim-plate"}
        rules = [swaps.get(r["name_regex"], r) for r in rules]
    return rules


def _stl_bbox_sorted(stl_path: Path) -> list[float] | None:
    if not stl_path.exists():
        return None
    data = stl_path.read_bytes()
    if len(data) < 84:
        return None
    n_tris = struct.unpack_from("<I", data, 80)[0]
    if len(data) < 84 + n_tris * 50:
        return None
    xs, ys, zs = [], [], []
    off = 84
    for _ in range(n_tris):
        vals = struct.unpack_from("<12f", data, off)
        for k in (3, 6, 9):
            xs.append(vals[k])
            ys.append(vals[k + 1])
            zs.append(vals[k + 2])
        off += 50
    return sorted([
        round(max(xs) - min(xs), 4),
        round(max(ys) - min(ys), 4),
        round(max(zs) - min(zs), 4),
    ])


def bidirectional_surface_distance(
    stl_mesh: Any,
    three_mf_mesh: Any,
    *,
    sample_count: int = 2000,
) -> dict[str, float]:
    """Align two watertight meshes via center_mass + principal inertia and measure bidirectional surface distance."""
    c1 = np.asarray(stl_mesh.center_mass, dtype=np.float64)
    c2 = np.asarray(three_mf_mesh.center_mass, dtype=np.float64)
    v1 = np.asarray(stl_mesh.principal_inertia_vectors, dtype=np.float64).copy()
    v2 = np.asarray(three_mf_mesh.principal_inertia_vectors, dtype=np.float64).copy()
    if np.linalg.det(v1) < 0:
        v1[2] *= -1.0
    if np.linalg.det(v2) < 0:
        v2[2] *= -1.0

    pts1_c = np.asarray(stl_mesh.vertices, dtype=np.float64) - c1
    pts2_c = np.asarray(three_mf_mesh.vertices, dtype=np.float64) - c2
    tree2 = cKDTree(pts2_c)
    step = max(1, len(pts1_c) // 500)

    best_err = float("inf")
    best_rot = np.eye(3)
    for signs in ((1, 1, 1), (1, -1, -1), (-1, 1, -1), (-1, -1, 1)):
        rot = v2.T @ np.diag(signs) @ v1
        if np.linalg.det(rot) < 0:
            continue
        dists, _ = tree2.query(pts1_c[::step] @ rot.T)
        med = float(np.median(dists))
        if med < best_err:
            best_err = med
            best_rot = rot

    transform = np.eye(4)
    transform[:3, :3] = best_rot
    transform[:3, 3] = c2 - best_rot @ c1
    aligned = stl_mesh.copy()
    aligned.apply_transform(transform)

    n1 = min(sample_count, max(500, len(aligned.vertices)))
    n2 = min(sample_count, max(500, len(three_mf_mesh.vertices)))
    s1, _ = trimesh.sample.sample_surface(aligned, n1, seed=0)
    s2, _ = trimesh.sample.sample_surface(three_mf_mesh, n2, seed=1)
    _, d12, _ = trimesh.proximity.closest_point(three_mf_mesh, s1)
    _, d21, _ = trimesh.proximity.closest_point(aligned, s2)
    both = np.concatenate([d12, d21])
    return {
        "stl_to_3mf_max_mm": round(float(np.max(d12)), 4),
        "three_mf_to_stl_max_mm": round(float(np.max(d21)), 4),
        "bidir_max_mm": round(float(np.max(both)), 4),
        "bidir_p99_mm": round(float(np.percentile(both, 99)), 4),
    }


def index_print_library(
    lib_dir: Path | None,
    *,
    plate_revision: str = "option_c",
) -> tuple[dict[str, dict[str, Any]], list[str]]:
    """Index all `.3mf` part meshes in relevant Kobra X kits by canonical part name.

    Rejects any `.3mf` whose SHA-256 appears in `FORBIDDEN_3MF_DIGESTS` (imported from
    `delivery.library.FORBIDDEN_PART_DIGESTS`) so retired/superseded parts can never be mapped.
    In `option_c` mode (default, provisional 443=412+31), also rejects obsolete pre-C
    `plate118-pip-clamps-x3-distal-down_PETG_L0.12_no_sup.3mf` (`a1fb6ab9957a...`) and any
    mesh object belonging to `RETIRED_PLATE_PIP_CLAMPS`.
    """
    if plate_revision not in PLATE_REVISIONS:
        raise ValueError(f"Unsupported plate_revision={plate_revision!r}; expected one of {PLATE_REVISIONS}")
    index: dict[str, dict[str, Any]] = {}
    forbidden_hits: list[str] = []
    if lib_dir is None or not lib_dir.exists():
        return index, forbidden_hits

    active_forbidden = dict(FORBIDDEN_3MF_DIGESTS)
    if plate_revision == "option_c":
        active_forbidden.setdefault(
            RETIRED_PLATE118_PIP_CLAMP_3MF_SHA256,
            "obsolete pre-C print-review118 plate118-pip-clamps-x3 (3 PIP palmar clamps retired under Option C 443=412+31)",
        )
    elif plate_revision == "historic_pre_c":
        active_forbidden = {
            k: v
            for k, v in active_forbidden.items()
            if k[:12] not in _PRE_C_SUPERSEDED_BY_OPTION_C_PREFIXES
        }

    manifest_shas: dict[str, str] = {}
    lib_manifest = lib_dir / "MANIFEST.json"
    if lib_manifest.exists():
        data = json.loads(lib_manifest.read_text(encoding="utf-8"))
        for entry in data.get("files", []):
            p = entry.get("path", "")
            if p.endswith(".3mf") and entry.get("sha256"):
                manifest_shas[p] = entry["sha256"]

    for kit in PRINT_KIT_DIRS:
        kit_dir = lib_dir / kit
        if not kit_dir.exists():
            continue
        for p3mf in sorted(kit_dir.glob("*.3mf")):
            rel = f"{kit}/{p3mf.name}"
            file_sha = hashlib.sha256(p3mf.read_bytes()).hexdigest()
            if file_sha in active_forbidden:
                forbidden_hits.append(
                    f"BLACKLISTED_3MF_DIGEST: {rel} ({file_sha[:12]}) — {active_forbidden[file_sha]}"
                )
                continue
            manifest_sha = manifest_shas.get(rel, "")
            objs = _index_single_3mf(p3mf, rel, file_sha)
            for stem, meta in objs.items():
                if plate_revision == "option_c" and stem in RETIRED_PLATE_PIP_CLAMPS:
                    forbidden_hits.append(
                        f"MIXED_RELEASE_CONFLICT: retired PIP clamp '{stem}' found in {rel} ({file_sha[:12]}) under option_c"
                    )
                    continue
                meta["manifest_sha256_match"] = (not manifest_sha) or (manifest_sha == file_sha)
                index[stem] = meta

    # Also enforce FORBIDDEN_3MF_DIGESTS across tooling/trial kit directories (e.g., 10c-cast173-specimen-molds).
    for spec in TOOLING_KITS.values():
        kit_dir = lib_dir / spec["kit"]
        if not kit_dir.exists():
            continue
        for p3mf in sorted(kit_dir.glob("*.3mf")):
            rel = f"{spec['kit']}/{p3mf.name}"
            file_sha = hashlib.sha256(p3mf.read_bytes()).hexdigest()
            if file_sha in active_forbidden:
                forbidden_hits.append(
                    f"BLACKLISTED_3MF_DIGEST: {rel} ({file_sha[:12]}) — {active_forbidden[file_sha]}"
                )
    return index, forbidden_hits


def probe_tooling_kits(lib_dir: Path | None) -> dict[str, dict[str, Any]]:
    """Conditionally resolve canonical tooling/trial kits in `--print-library`."""
    out: dict[str, dict[str, Any]] = {}
    for key, spec in TOOLING_KITS.items():
        primary_rel = spec["primary_3mf"]
        alt_rel = spec.get("alt_3mf", "")
        present = bool(lib_dir and (lib_dir / primary_rel).exists())
        alt_present = bool(lib_dir and alt_rel and (lib_dir / alt_rel).exists())
        sha = hashlib.sha256((lib_dir / primary_rel).read_bytes()).hexdigest()[:12] if present else ""
        extra_files: dict[str, str] = {}
        for mrel in spec.get("mask_files", ()):
            mp = (lib_dir / mrel) if lib_dir else None
            if mp is not None and mp.exists():
                extra_files[mrel] = hashlib.sha256(mp.read_bytes()).hexdigest()[:12]
        entry: dict[str, Any] = {
            "kit": spec["kit"],
            "primary_3mf": primary_rel,
            "alt_3mf": alt_rel if alt_present else "",
            "present": present,
            "status": "PRESENT_UNPRINTED_HOLD" if present else "MISSING_TOOLING_HOLD",
            "sha256_12": sha,
            "purpose": spec["purpose"],
        }
        if spec.get("mask_files"):
            entry["companion_files_sha256_12"] = extra_files
        out[key] = entry
    return out


def _load_palm_override_review(palm_review_dir: Path | None) -> dict[str, Any] | None:
    """Load validated print-review170 full 8-blocker + radial crop pilot receipts (hash-verified)."""
    if palm_review_dir is None or not palm_review_dir.exists():
        return None
    pj = palm_review_dir / "plates.json"
    if not pj.exists():
        raise FileNotFoundError(f"Missing plates.json in palm override review: {pj}")
    data = json.loads(pj.read_text(encoding="utf-8"))
    full = data.get("full_palm_8blk_clean_separate")
    crop = data.get("radial_crop_pilot_separate")
    if not full or not full.get("project"):
        raise ValueError(f"palm override plates.json lacks full_palm_8blk_clean_separate: {pj}")
    full_3mf = palm_review_dir / full["project"]
    if not full_3mf.exists():
        raise FileNotFoundError(f"Missing palm override 3MF: {full_3mf}")
    actual_sha = hashlib.sha256(full_3mf.read_bytes()).hexdigest()
    expected_sha = str(full.get("project_sha256") or "")
    if expected_sha and actual_sha != expected_sha:
        raise ValueError(f"palm override 3MF SHA mismatch: {actual_sha} != {expected_sha}")
    crop_info = None
    if crop and crop.get("project"):
        crop_3mf = palm_review_dir / crop["project"]
        crop_sha = hashlib.sha256(crop_3mf.read_bytes()).hexdigest() if crop_3mf.exists() else ""
        crop_info = {
            "review_id": data.get("review_id", "print-review170"),
            "project": f"{data.get('review_id', 'print-review170')}/{crop['project']}",
            "project_sha256": crop_sha,
            "stl_sha256": str(crop.get("stl_sha256") or ""),
            "present": crop_3mf.exists(),
            "deterministic_1thread": bool(crop.get("deterministic_reopen_x2_1thread")),
            "grams": crop.get("grams"),
            "time": crop.get("time"),
        }
    return {
        "review_id": data.get("review_id", "print-review170"),
        "full_3mf_path": full_3mf,
        "kit_relpath": f"{data.get('review_id', 'print-review170')}/{full['project']}",
        "project_sha256": actual_sha,
        "stl_sha256": str(full.get("stl_sha256") or ""),
        "deterministic_1thread": bool(full.get("deterministic_reopen_x2_1thread")),
        "nonzero_pockets": full.get("nonzero_pockets", {}),
        "trapped_inaccessible_mm3": (data.get("full_168_enclosed_support_proof") or {}).get("trapped_inaccessible_mm3"),
        "crop_pilot": crop_info,
    }


def _index_single_3mf(p3mf: Path, kit_relpath: str, file_sha: str) -> dict[str, dict[str, Any]]:
    """Parse mesh objects from one `.3mf` archive (reused by library indexer and explicit review overrides)."""
    out: dict[str, dict[str, Any]] = {}
    with zipfile.ZipFile(p3mf) as zf:
        for member in zf.namelist():
            if not member.endswith(".model") or member == "3D/3dmodel.model":
                continue
            stem = Path(member).name.split(".stl")[0]
            root = ET.fromstring(zf.read(member))
            best: dict[str, Any] | None = None
            for obj in root.findall(".//m:object", NS_3MF):
                mesh = obj.find("m:mesh", NS_3MF)
                if mesh is None:
                    continue
                vs = [
                    (float(v.attrib["x"]), float(v.attrib["y"]), float(v.attrib["z"]))
                    for v in mesh.findall("m:vertices/m:vertex", NS_3MF)
                ]
                tris = [
                    (int(t.attrib["v1"]), int(t.attrib["v2"]), int(t.attrib["v3"]))
                    for t in mesh.findall("m:triangles/m:triangle", NS_3MF)
                ]
                if not vs or not tris:
                    continue
                vol6 = 0.0
                for i1, i2, i3 in tris:
                    v1, v2, v3 = vs[i1], vs[i2], vs[i3]
                    vol6 += (
                        v1[0] * (v2[1] * v3[2] - v2[2] * v3[1])
                        - v1[1] * (v2[0] * v3[2] - v2[2] * v3[0])
                        + v1[2] * (v2[0] * v3[1] - v2[1] * v3[0])
                    )
                vol = abs(vol6) / 6.0
                xs = [p[0] for p in vs]
                ys = [p[1] for p in vs]
                zs = [p[2] for p in vs]
                dims = sorted([
                    round(max(xs) - min(xs), 4),
                    round(max(ys) - min(ys), 4),
                    round(max(zs) - min(zs), 4),
                ])
                if best is None or vol > best["volume_mm3"]:
                    tm_obj = (
                        trimesh.Trimesh(
                            vertices=np.asarray(vs, dtype=np.float64),
                            faces=np.asarray(tris, dtype=np.int64),
                            process=False,
                        )
                        if HAS_SURFACE_CHECK
                        else None
                    )
                    best = {
                        "kit_relpath": kit_relpath,
                        "project_sha256": file_sha,
                        "manifest_sha256_match": True,
                        "model_entry": member,
                        "triangles": len(tris),
                        "volume_mm3": round(vol, 4),
                        "dims_sorted_mm": dims,
                        "_trimesh": tm_obj,
                    }
            if best is not None:
                out[stem] = best
    return out


def _load_cast_cups_proposal(manifest_path: Path | None) -> dict[str, Any] | None:
    """Read optional working 4-finger cast DIP cup proposal manifest (e.g. cast164/manifest.json)."""
    if manifest_path is None or not manifest_path.exists():
        return None
    data = json.loads(manifest_path.read_text(encoding="utf-8"))
    return {
        "kit_id": str(data.get("kit_id") or "cast164"),
        "status": str(data.get("status") or "proposal"),
        "publish_allowed": bool(data.get("publish_allowed", False)),
        "all_digits_passed": bool(data.get("all_digits_passed", False)),
        "reference_sha256": str(data.get("reference_sha256") or ""),
        "digits": {
            d: {
                "passed": bool(info.get("passed", False)),
                "under_nail_min_mm": info.get("under_nail_min_mm"),
                "plate_stl_sha256": str(info.get("plate_stl_sha256") or "")[:12],
            }
            for d, info in (data.get("digits") or {}).items()
        },
        "thumb_exclusion_note": str(data.get("thumb_exclusion_note") or ""),
    }


def _load_review_stl_shas(reviews_root: Path | None, palm_override: dict[str, Any] | None = None) -> dict[str, str]:
    """Read optional Linux review `plates.json` files for exact source STL SHA-256 receipts."""
    receipts: dict[str, str] = {}
    if palm_override and palm_override.get("stl_sha256"):
        receipts["palm_frame"] = palm_override["stl_sha256"]
    elif reviews_root is not None and reviews_root.exists():
        pr170 = reviews_root / "print-review170/plates.json"
        if pr170.exists():
            data = json.loads(pr170.read_text(encoding="utf-8"))
            sha = (data.get("full_palm_8blk_clean_separate") or {}).get("stl_sha256")
            if sha:
                receipts["palm_frame"] = sha
    return receipts


def _common_key(row: dict[str, str], cw_rule: dict[str, str] | None, part_meta: dict[str, Any]) -> str:
    name = row["name"]
    proc = row["process"]
    if cw_rule is not None:
        return f"{cw_rule['id']}:{cw_rule['candidate'] or row['sku']}"
    if proc == "buy" and row["sku"] == "Mosrac J1506":
        return "MOTOR:Mosrac J1506"
    if proc == "buy" and name == "wrist_interposer":
        return "PCB:wrist_interposer"
    if name == "wrist_loom_band":
        return "ENVELOPE:open_wrist_lashing"
    if proc == "cast" and name == "thumb_ip_pad":
        return "CAST_ELASTOMER:thumb_ip_pad"
    if proc == "reference":
        role = (part_meta.get("meta") or {}).get("role", "")
        if role == "rotor":
            return "MOTOR_SUBPART:J1506_rotor"
        if role == "contacts":
            return "MOTOR_SUBPART:J1506_contacts"
        if role in ("wrist", "digit"):
            return "ELEC_KEEPOUT:DF57H_header_mate"
        if role == "rear tap":
            return "ELEC_ENVELOPE:motor_rear_tap"
        if role == "loom":
            return "ELEC_ENVELOPE:loose_wire_loom"
    if proc == "machine":
        if name.startswith("palm_board_insulator_"):
            return "SHEET:PET_0.5mm_board_insulator"
        if name.startswith("palm_") and name.endswith("_seat"):
            return "CNC_7075:palm_motor_seat"
        if name.endswith("_spread_yoke"):
            return "CNC_17_4PH:finger_spread_yoke"
        return f"CNC:{name}"
    if proc == "print":
        return f"PRINT_KOBRAX:{name}"
    if proc == "cast":
        return f"CAST_ELASTOMER:{name}"
    return f"OTHER:{name}"


def _evaluate_variant_delta(
    label: str,
    var_dir: Path,
    base_rows_by_name: dict[str, dict[str, str]],
    base_skeleton_sha: str,
    lib_index: dict[str, dict[str, Any]],
    tooling: dict[str, dict[str, Any]],
    *,
    is_rehearsal: bool = False,
    cast_cups_proposal: dict[str, Any] | None = None,
    plate_revision: str = "option_c",
) -> dict[str, Any]:
    """Compute manufacturing delta for Pearl/Seam/Plate from an actual input manifest."""
    bom_path = var_dir / "bom.csv"
    man_path = var_dir / "manifest.json"
    if not bom_path.exists():
        raise FileNotFoundError(f"Missing variant BOM CSV ({label}): {bom_path}")
    if not man_path.exists():
        raise FileNotFoundError(f"Missing variant manifest JSON ({label}): {man_path}")

    with bom_path.open(newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    manifest = json.loads(man_path.read_text(encoding="utf-8"))
    skel = str(manifest.get("skeleton_sha256") or "")
    cur_by_name = {r["name"].strip(): r for r in rows}

    conflicts: list[str] = []
    if base_skeleton_sha and skel and skel != base_skeleton_sha:
        conflicts.append(
            f"STALE_OR_DIFFERENT_BRANCH: variant skeleton_sha256={skel[:12]} != core {base_skeleton_sha[:12]}"
        )
    elif base_skeleton_sha and not skel:
        conflicts.append("STALE_OR_DIFFERENT_BRANCH: variant manifest missing skeleton_sha256")

    has_core = "palm_frame" in cur_by_name
    skin_only_export = not has_core
    effective_rehearsal = is_rehearsal or skin_only_export
    has_plate_shield = "plate_shield" in cur_by_name

    # Verify screw substitution rule: 4x M2x6 -> M2x8 ONLY on Plate with plate_shield.
    guard_screws = [cur_by_name[n] for n in sorted(cur_by_name) if re.match(r"^palm_guard_\d+_screw$", n)]
    screw_sub_note = "None (retains 4x S8 ISO 14581 M2x6)"
    if has_plate_shield:
        screw_sub_note = "4x S8 (ISO 14581 M2x6) -> 4x S8p (ISO 14581 M2x8) ONLY on Plate with plate_shield (replaces S8; never mix)"
        if guard_screws:
            bad = [r["name"] for r in guard_screws if r["sku"].strip() != "ISO 14581 M2x8"]
            if bad:
                conflicts.append(
                    f"SCREW_SWAP_CONFLICT: Plate variant with plate_shield still lists non-M2x8 SKU on {len(bad)} guard screw(s): {bad[0]}"
                )
    else:
        if guard_screws:
            bad = [r["name"] for r in guard_screws if r["sku"].strip() != "ISO 14581 M2x6"]
            if bad:
                conflicts.append(
                    f"SCREW_SWAP_CONFLICT: Non-Plate variant '{label}' must keep ISO 14581 M2x6, found {cur_by_name[bad[0]]['sku']!r}"
                )

    added_names = sorted(n for n in cur_by_name if n not in base_rows_by_name)
    removed_names = sorted(n for n in base_rows_by_name if n not in cur_by_name) if has_core else []

    # Fail-closed revision-aware Plate (443/446) and Working Hand (416 = 412 + 4 cast cups) identity checks.
    is_working_variant = (label == "working") or (manifest.get("variant") == "working")
    is_plate_variant = (not is_working_variant) and (
        (label == "plate") or (manifest.get("variant") == "mechanical") or has_plate_shield
    )
    if is_working_variant:
        added_set = set(added_names)
        missing_ids = sorted(WORKING_HAND_416_COVER_NAMES - added_set)
        unexpected_ids = sorted(added_set - WORKING_HAND_416_COVER_NAMES)
        if missing_ids or unexpected_ids:
            conflicts.append(
                f"WORKING_HAND_IDENTITY_MISMATCH (expected=4 cast cups, actual={len(added_set)}): "
                f"missing={missing_ids}, unexpected={unexpected_ids[:6]}"
            )
        if has_core and "thumb_ip_pad" not in cur_by_name:
            conflicts.append("WORKING_HAND_IDENTITY_MISMATCH: missing bare thumb_ip_pad")
    elif is_plate_variant:
        expected_set = (
            PLATE_C_COVER_NAMES if plate_revision == "option_c" else PLATE_HISTORIC_PRE_C_COVER_NAMES
        )
        added_set = set(added_names)
        retired_present = sorted(added_set & RETIRED_PLATE_PIP_CLAMPS)
        if plate_revision == "option_c" and retired_present:
            conflicts.append(
                f"RETIRED_PIP_CLAMP_PRESENT: Plate option_c (443=412+31) forbids retired PIP clamps {retired_present}; "
                "use --plate-revision historic_pre_c ONLY for archived pre-C 446-part snapshots"
            )
        missing_ids = sorted(expected_set - added_set)
        unexpected_ids = sorted(added_set - expected_set)
        if missing_ids or unexpected_ids:
            conflicts.append(
                f"PLATE_IDENTITY_MISMATCH ({plate_revision}, expected={len(expected_set)}, actual={len(added_set)}): "
                f"missing={missing_ids[:6]}{'...' if len(missing_ids) > 6 else ''}, "
                f"unexpected={unexpected_ids[:6]}{'...' if len(unexpected_ids) > 6 else ''}"
            )

    # Enforce post-fb68e4fc cast-cup truth on Option C Plate and 416 Working Hand (no contradictory TPU95A print label).
    if is_working_variant or (is_plate_variant and plate_revision == "option_c"):
        for cup_name in sorted(WORKING_HAND_416_COVER_NAMES):
            if cup_name in cur_by_name:
                crow = cur_by_name[cup_name]
                cproc = crow["process"].strip().lower()
                cmat = crow["material"].strip().lower()
                if cproc != "cast" or "tpu" in cmat or "elastomer" not in cmat:
                    conflicts.append(
                        f"CUP_PROCESS_MATERIAL_CONFLICT: {cup_name} must be process='cast' elastomer "
                        f"(fb68e4fc), got process={crow['process']!r}, material={crow['material']!r}"
                    )
        if is_plate_variant and "plate_thumb_ip_shell" in cur_by_name:
            trow = cur_by_name["plate_thumb_ip_shell"]
            if trow["process"].strip().lower() != "print" or "tpu" not in trow["material"].strip().lower():
                conflicts.append(
                    f"THUMB_SHELL_PROCESS_MATERIAL_CONFLICT: plate_thumb_ip_shell stays printed TPU 95A, "
                    f"got process={trow['process']!r}, material={trow['material']!r}"
                )

    if is_plate_variant and plate_revision == "historic_pre_c":
        release_state = (
            "HISTORIC_PRE_C_ARCHIVE_REHEARSAL_446" if effective_rehearsal else "HISTORIC_PRE_C_ARCHIVE_446"
        )
    elif is_working_variant:
        release_state = "WORKING_HAND_416_HOLD"
    else:
        release_state = "NONRELEASE_REHEARSAL" if effective_rehearsal else "INTEGRATED_CANDIDATE_HOLD"

    counts = Counter()
    nails: list[str] = []
    liner_parts: list[str] = []
    delta_rows: list[dict[str, Any]] = []
    sliced_count = 0
    unsliced_print_parts: list[str] = []

    for name in added_names:
        r = cur_by_name[name]
        proc = r["process"].strip()
        mat = r["material"].strip()
        sku = r["sku"].strip()
        is_nail = "nail" in name
        if is_nail:
            nails.append(name)
        if any(k in name for k in ("glove", "skin", "palm_grip", "dip_cup", "ip_shell")):
            liner_parts.append(f"{name} ({mat})")

        if proc == "print":
            counts["printed"] += 1
            m = lib_index.get(name)
            if m is not None:
                sliced_count += 1
                lib_loc = m["kit_relpath"]
                lib_stat = "SLICED_3MF_UNPRINTED_HOLD"
                req_mode = "simultaneously_required"
                if name == "plate_thumb_ip_shell":
                    sa = tooling["thumb_stencil_aid"]
                    aid_note = (
                        f"lab alignment aid {sa['primary_3mf']} ('Sliced, look first' 0.8 mm bridge)"
                        if sa["present"]
                        else "4c-thumb-stencil-aid missing"
                    )
                    req_mode = (
                        f"simultaneously_required (HOLD: no adhesive selected; E4 P4a 8.60x0.85 + P4b 5.20x0.55 "
                        f"precision-cut trial mask only; {aid_note})"
                    )
            elif name in PLATE_CAST_CUP_PROPOSAL_PARTS:
                unsliced_print_parts.append(name)
                digit = PLATE_CAST_CUP_PROPOSAL_PARTS[name]
                if cast_cups_proposal and digit in cast_cups_proposal["digits"]:
                    dinfo = cast_cups_proposal["digits"][digit]
                    lib_loc = (
                        f"PENDING CAST MOLD TOOLING (proposal {cast_cups_proposal['kit_id']}: "
                        f"publish_allowed={cast_cups_proposal['publish_allowed']}, "
                        f"mold_stl={dinfo['plate_stl_sha256']}; awaiting staged cast173)"
                    )
                    lib_stat = "PENDING_CAST_MOLD_HOLD"
                else:
                    sm_note = (
                        "; separate unpowered specimen mold trial in 10c-cast173-specimen-molds (NOT production cups)"
                        if tooling.get("cast173_specimen_molds", {}).get("present")
                        else ""
                    )
                    lib_loc = (
                        "(TPU 95A unslicable on Kobra X; 4 real production cast dip cups remain ON HOLD"
                        f"{sm_note}; BOM still lists process=print)"
                    )
                    lib_stat = "PENDING_CAST_MOLD_HOLD"
                req_mode = (
                    "process_mismatch_pending_cast_mold (BOM process=print TPU 95A cannot slice; "
                    "4 real production cast dip cups ON HOLD — distinct from unpowered 10c-cast173-specimen-molds)"
                )
            else:
                unsliced_print_parts.append(name)
                lib_loc = "(no Kobra X 3MF in library)"
                lib_stat = "UNSLICED_HOLD"
                req_mode = "simultaneously_required"
            if label == "seam" and is_nail:
                alt_kit = tooling["seam_film_nails"]["primary_3mf"] if tooling["seam_film_nails"]["present"] else "2e-seam-film-nails (missing)"
                req_mode = f"alternate_process_available (printed satin PETG vs film-nail placement trial {alt_kit})"
        elif proc == "cast":
            counts["soft_cast"] += 1
            if name in PLATE_CAST_CUP_PROPOSAL_PARTS:
                stl_loc = r.get("stl", "").strip() or f"reference/{name}.stl"
                lib_loc = (
                    f"{stl_loc} (Cast elastomer, nominal Shore A 40 soft warm white; reviewed mold study "
                    "qualification/production_tip + 4 clean .3mf mold plates in print-review225 [cast224], unvalidated physically)"
                )
                lib_stat = "CAST_MOLD_REVIEWED_UNVALIDATED_HOLD"
                req_mode = (
                    "simultaneously_required (HOLD: real tactile cast elastomer geometry; "
                    "polymer selection, first-article mold, bead stretch, fit & retention physically unvalidated)"
                )
            else:
                lib_loc = "(cast/applied; no Kobra X part 3MF)"
                lib_stat = "CAST_OR_APPLIED_HOLD"
                if label == "pearl" and is_nail:
                    req_mode = "alternate_material_process (thin bonded TPU/PC OR in-mold satin zone)"
                else:
                    req_mode = "simultaneously_required"
        elif proc == "textile":
            counts["textile_liner"] += 1
            form = tooling["cold_sleeve_form"]["primary_3mf"] if tooling["cold_sleeve_form"]["present"] else "2b-cold-sleeve-form (missing)"
            lib_loc = f"textile liner (cold-fit rehearsal form: {form})"
            lib_stat = "TEXTILE_UNVERIFIED_HOLD"
            req_mode = "simultaneously_required"
        elif proc == "buy":
            counts["bought"] += 1
            lib_loc = "hardware/crosswalk.csv"
            lib_stat = "BUY_HOLD"
            req_mode = "simultaneously_required"
        elif proc == "reference":
            counts["reference"] += 1
            lib_loc = "envelope/reference"
            lib_stat = "REFERENCE_ONLY"
            req_mode = "reference_only"
        else:
            counts["assembly_other"] += 1
            lib_loc = "(unclassified)"
            lib_stat = "UNCLASSIFIED_HOLD"
            req_mode = "hold"

        delta_rows.append({
            "variant": label,
            "release_state": release_state,
            "instance_id": name,
            "bom_process": proc,
            "material": mat,
            "sku_or_candidate": sku or mat,
            "requirement_mode": req_mode,
            "kit_or_3mf_location": lib_loc,
            "library_status": lib_stat,
            "no_double_buy_note": "Reuses core 412 tips/motors/terminations verbatim",
        })

    if label == "pearl":
        liner_summary = "Seamless knit liner dipped in Shore 10A white silicone (`organic_skin`, soft/cast); no Kobra X 3MF"
    elif label == "seam":
        liner_summary = "White nylon/elastane engineered knit glove (`balanced_glove`, textile) + 7 silicone-ink dot zones + 5 TPU 95A pads"
    elif is_working_variant:
        liner_summary = (
            "Exposed working hand (`416 = 412` bare + `4` cast finger contact cups ONLY; no other panels, "
            "retains bare `S8` `M2x6` guard screws & `thumb_ip_pad`; reviewed mold study `qualification/production_tip` + "
            "`print-review225` `cast224`, physically unvalidated)"
        )
    elif label == "plate":
        if plate_revision == "option_c":
            liner_summary = (
                "No textile liner; Option C target 31 Plate covers (3 palm + 28 digit = 443 total: 27 printed incl. "
                "5 MCP palmar clamps + TPU 95A `plate_thumb_ip_shell` & `plate_palm_grip`, plus 4 cast elastomer Shore A 40 "
                "finger `dip_cup`s in `reference/` with reviewed mold study `qualification/production_tip` / `print-review225` "
                "`cast224` — physically unvalidated; 3 cosmetic PIP clamps retired; 8c = 18 rigid over 7 plates)"
            )
        else:
            liner_summary = (
                "HISTORIC PRE-C ARCHIVE (446 = 412 + 34 incl. retired 3 PIP clamps); rigid PETG dorsal shells/clamps + soft TPU 95A "
                "`plate_palm_grip` (`8b`) & `plate_thumb_ip_shell` (`8d`, C1 .925 hood) + 5 PETG nails (`8d` thumb + `8e` 4-finger `thick179`) "
                "+ 4x finger `dip_cup` real production cast cups ON HOLD"
            )
    else:
        liner_summary = ", ".join(liner_parts[:4]) or "none"

    return {
        "variant": label,
        "plate_revision": plate_revision if is_plate_variant else "n/a",
        "manifest_variant_field": manifest.get("variant", ""),
        "release_state": release_state,
        "skin_only_export": skin_only_export,
        "skeleton_sha256": skel,
        "total_manifest_rows": len(rows),
        "added_over_412_core": len(added_names),
        "removed_from_412_core": len(removed_names),
        "delta_counts": {
            "bought": counts["bought"],
            "printed": counts["printed"],
            "soft_cast": counts["soft_cast"],
            "textile_liner": counts["textile_liner"],
            "assembly_other": counts["assembly_other"],
            "reference": counts["reference"],
        },
        "printed_sliced_in_library": sliced_count,
        "printed_unsliced_names": unsliced_print_parts,
        "nail_positions_count": len(nails),
        "nail_positions": nails,
        "liner_summary": liner_summary,
        "screw_substitutions": screw_sub_note,
        "no_double_buy": "Reuses core 412 tips, 20 motors, and 20 rear terminations (zero duplicate purchases)",
        "conflicts": conflicts,
        "delta_rows": delta_rows,
    }


def build_process_map(
    mech_dir: Path,
    print_library_dir: Path | None = None,
    *,
    crosswalk_path: Path = DEFAULT_CROSSWALK,
    reviews_root: Path | None = None,
    enable_surface_check: bool = True,
    variant_dirs: dict[str, Path] | None = None,
    rehearsal_variants: set[str] | None = None,
    palm_override_review: Path | None = None,
    require_final_palm: bool = False,
    cast_cups_manifest: Path | None = None,
    plate_revision: str = "option_c",
) -> dict[str, Any]:
    if plate_revision not in PLATE_REVISIONS:
        raise ValueError(f"Unsupported plate_revision={plate_revision!r}; expected one of {PLATE_REVISIONS}")
    bom_path = mech_dir / "bom.csv"
    man_path = mech_dir / "manifest.json"
    if not bom_path.exists():
        raise FileNotFoundError(f"Missing BOM CSV: {bom_path}")
    if not man_path.exists():
        raise FileNotFoundError(f"Missing manifest JSON: {man_path}")

    with bom_path.open(newline="", encoding="utf-8-sig") as stream:
        bom_rows = list(csv.DictReader(stream))
    manifest = json.loads(man_path.read_text(encoding="utf-8"))
    parts_by_name = {p["name"]: p for p in manifest.get("parts", [])}
    base_rows_by_name = {r["name"].strip(): r for r in bom_rows}

    is_plate = any((r["name"] or "").strip() == "plate_shield" for r in bom_rows)
    cw_rules = _load_crosswalk(crosswalk_path, is_plate=is_plate)
    lib_index, forbidden_lib_hits = index_print_library(print_library_dir, plate_revision=plate_revision)
    palm_override = _load_palm_override_review(palm_override_review)
    if palm_override is not None:
        override_objs = _index_single_3mf(
            palm_override["full_3mf_path"],
            palm_override["kit_relpath"],
            palm_override["project_sha256"],
        )
        if "palm_frame" in override_objs:
            lib_index["palm_frame"] = override_objs["palm_frame"]
    tooling = probe_tooling_kits(print_library_dir)
    review_shas = _load_review_stl_shas(reviews_root, palm_override=palm_override)
    cast_cups_proposal = _load_cast_cups_proposal(cast_cups_manifest)

    matched_cw: dict[str, dict[str, str] | None] = {}
    keys_by_name: dict[str, str] = {}
    for row in bom_rows:
        name = row["name"].strip()
        cw = None
        if row["process"] == "buy":
            hits = [r for r in cw_rules if r["name_regex"] and re.search(r["name_regex"], name)]
            if len(hits) == 1:
                cw = hits[0]
        matched_cw[name] = cw
        keys_by_name[name] = _common_key(row, cw, parts_by_name.get(name, {}))

    key_counts = Counter(keys_by_name.values())

    records: list[dict[str, Any]] = []
    print_checks: list[dict[str, Any]] = []
    category_counts: Counter[str] = Counter()
    unmapped_rows: list[str] = []
    core_conflicts: list[str] = list(forbidden_lib_hits)

    for row in bom_rows:
        name = row["name"].strip()
        proc = row["process"].strip()
        mat = row["material"].strip()
        sku = row["sku"].strip()
        stl_rel = row["stl"].strip()
        part_meta = parts_by_name.get(name, {})
        stl_sha = str(part_meta.get("stl_sha256") or "")
        cw = matched_cw[name]
        ckey = keys_by_name[name]
        rep = key_counts[ckey]

        method_cat = ""
        sku_or_cand = sku
        cw_id = ""
        location = stl_rel
        lib_status = "n/a"
        hold_status = "HOLD"
        hold_reason = ""

        if proc == "print":
            method_cat = "print_kobrax_3mf"
            m = lib_index.get(name)
            stl_path = (mech_dir / stl_rel) if stl_rel else None
            stl_dims = _stl_bbox_sorted(stl_path) if stl_path else None
            if m is None:
                lib_status = "MISSING_3MF"
                location = f"{stl_rel} (NO 3MF in library)"
                hold_reason = "No Kobra X 3MF in print library; unprinted"
                print_checks.append({
                    "name": name,
                    "material": mat,
                    "bom_process": proc,
                    "stl_sha256": stl_sha,
                    "stl_triangles": int(part_meta.get("triangles") or 0),
                    "stl_volume_mm3": round(float(part_meta.get("volume_mm3") or 0.0), 3),
                    "kit_relpath": "",
                    "project_sha256": "",
                    "manifest_sha256_match": False,
                    "three_mf_triangles": None,
                    "three_mf_volume_mm3": None,
                    "vol_delta_pct": None,
                    "max_bbox_delta_mm": None,
                    "surface_check_mode": "none",
                    "bidir_surface_max_mm": None,
                    "bidir_surface_p99_mm": None,
                    "status": lib_status,
                })
            else:
                location = m["kit_relpath"]
                vol_stl = float(part_meta.get("volume_mm3") or 0.0)
                vol_3mf = float(m["volume_mm3"])
                pct_vol = ((vol_3mf - vol_stl) / vol_stl * 100.0) if vol_stl > 0 else 0.0
                max_ddim = (
                    max(abs(a - b) for a, b in zip(stl_dims, m["dims_sorted_mm"]))
                    if stl_dims
                    else None
                )
                exact_sha = (name in review_shas) and (review_shas[name] == stl_sha)
                exact_tris = int(part_meta.get("triangles") or 0) == int(m["triangles"])
                dim_ok = (abs(pct_vol) <= 1.0) and (max_ddim is None or max_ddim <= 0.05)

                surf_mode = "dimensional_only"
                bidir_max = None
                bidir_p99 = None
                if (
                    enable_surface_check
                    and HAS_SURFACE_CHECK
                    and stl_path is not None
                    and stl_path.exists()
                    and m.get("_trimesh") is not None
                ):
                    m_stl = trimesh.load(stl_path, force="mesh", process=False)
                    surf = bidirectional_surface_distance(m_stl, m["_trimesh"])
                    surf_mode = "bidirectional_transformed_surface"
                    bidir_max = surf["bidir_max_mm"]
                    bidir_p99 = surf["bidir_p99_mm"]
                    surf_ok = bidir_max <= SURFACE_TOL_MM
                    if exact_sha and surf_ok and dim_ok:
                        lib_status = "EXACT_SHA_AND_SURFACE_MATCH"
                    elif exact_tris and surf_ok and dim_ok:
                        lib_status = "EXACT_MESH_AND_SURFACE_MATCH"
                    elif surf_ok and dim_ok:
                        lib_status = "SURFACE_VERIFIED_DIFF_MESH"
                    else:
                        lib_status = "SURFACE_MISMATCH"
                else:
                    if exact_sha and dim_ok:
                        lib_status = "EXACT_SHA_AND_DIM_MATCH"
                    elif dim_ok:
                        lib_status = "DIMENSIONAL_ONLY_UNVERIFIED_SURFACE"
                    else:
                        lib_status = "DIMENSIONAL_MISMATCH"

                if name.endswith("_tip"):
                    hold_reason = "Sliced nominal only (unprinted); first-article Ø2.50 T4 + M1.6 drop-through gate"
                elif name.endswith("_cheek"):
                    hold_reason = "Sliced nominal only (unprinted); verify Ø2.50 T4 throat & 1.80 mm floor"
                elif name == "palm_frame":
                    sup_reason = FORBIDDEN_3MF_DIGESTS.get(m["project_sha256"])
                    if sup_reason:
                        lib_status = "SUPERSEDED_PALM_3MF"
                        hold_reason = f"SUPERSEDED PALM 3MF ({sup_reason}); require print-review170 8-blocker (99e8b631...) in final"
                        if require_final_palm:
                            core_conflicts.append(f"SUPERSEDED_PALM_FRAME: {m['kit_relpath']} ({m['project_sha256'][:12]}) is {sup_reason}")
                    else:
                        hold_reason = "Validated 1-thread 8-blocker (print-review170, 0.000 mm3 in 24/24 insert pockets; unprinted); wait Stage 2 insert coupons"
                elif name == "palm_guard":
                    hold_reason = "Sliced nominal only (unprinted); guard-OFF service rule; S8 M2x6 (S8p M2x8 Plate w/shield)"
                elif name in PLATE_PALM_PARTS:
                    hold_reason = "Sliced support-free (unprinted); unpowered fit trial on real palm + 6 inserts only"
                else:
                    hold_reason = "Sliced nominal only; physical print unverified"

                print_checks.append({
                    "name": name,
                    "material": mat,
                    "bom_process": proc,
                    "stl_sha256": stl_sha,
                    "stl_triangles": int(part_meta.get("triangles") or 0),
                    "stl_volume_mm3": round(vol_stl, 3),
                    "kit_relpath": m["kit_relpath"],
                    "project_sha256": m["project_sha256"],
                    "manifest_sha256_match": m["manifest_sha256_match"],
                    "three_mf_triangles": m["triangles"],
                    "three_mf_volume_mm3": round(vol_3mf, 3),
                    "vol_delta_pct": round(pct_vol, 4),
                    "max_bbox_delta_mm": round(max_ddim, 4) if max_ddim is not None else None,
                    "surface_check_mode": surf_mode,
                    "bidir_surface_max_mm": bidir_max,
                    "bidir_surface_p99_mm": bidir_p99,
                    "status": lib_status,
                })
            sku_or_cand = f"Kobra X {mat}"

        elif name == "wrist_loom_band":
            # Open 2.5x1 mm lashing closed loosely in place AFTER all 10 plugs mate (D8);
            # NEVER a cast closed loop (interlinked with solid palm tie slot).
            method_cat = "open_lashing_envelope"
            wf = tooling["wiring_fit"]
            lib_status = "ENVELOPE_WITH_REHEARSAL_FIXTURE" if wf["present"] else "ENVELOPE_ONLY_NO_FIXTURE"
            fixture_note = f"; rehearsal fixture {wf['primary_3mf']}" if wf["present"] else "; rehearsal fixture 4-wiring-fit missing"
            location = f"verification/assembly/SEQUENCE.md (D8) + slim/docs/wiring.md{fixture_note}"
            sku_or_cand = "Open 2.5x1 mm lashing/tie (closed loosely in place at D8; NO cast closed ring; SKU open)"
            hold_reason = (
                "ENVELOPE ONLY (BOM process='cast' is legacy export label): open 2.5x1 mm lashing fitted and closed loosely "
                "after all 10 plugs mate (D8) and removed before unplugging; never a cast closed ring (slot runs through solid palm); "
                "closure, commercial tie/buckle SKU, and strain relief remain open/unverified"
            )

        elif proc == "cast":
            method_cat = "cast_elastomer_thumb_pad" if name == "thumb_ip_pad" else "cast_elastomer_other"
            mold = tooling["thumb_pad_mold"]
            if name == "thumb_ip_pad" and mold["present"]:
                lib_status = "CAST_ONLY_PETG_MOLD_IN_LIB"
                alt_note = f" + {mold['alt_3mf']}" if mold["alt_3mf"] else ""
                location = f"{mold['primary_3mf']}{alt_note} (PETG casting mold only)"
                hold_reason = (
                    "CAST-ONLY Shore A 40 PU elastomer pad; PETG casting mold tooling in 10b-thumb-pad-mold "
                    "(opt-in lab tooling, unprinted; physical casting, release, and pad-fit hold active)"
                )
            else:
                lib_status = "MISSING_TOOLING_HOLD"
                location = f"{stl_rel} (no 10b-thumb-pad-mold tooling in library)"
                hold_reason = "CAST-ONLY elastomer part; PETG casting mold tooling missing or unverified (physical hold)"
            sku_or_cand = mat
            print_checks.append({
                "name": name,
                "material": mat,
                "bom_process": proc,
                "stl_sha256": stl_sha,
                "stl_triangles": int(part_meta.get("triangles") or 0),
                "stl_volume_mm3": round(float(part_meta.get("volume_mm3") or 0.0), 3),
                "kit_relpath": mold["primary_3mf"] if (name == "thumb_ip_pad" and mold["present"]) else "",
                "project_sha256": mold["sha256_12"] if (name == "thumb_ip_pad" and mold["present"]) else "",
                "manifest_sha256_match": mold["present"] if name == "thumb_ip_pad" else False,
                "three_mf_triangles": None,
                "three_mf_volume_mm3": None,
                "vol_delta_pct": None,
                "max_bbox_delta_mm": None,
                "surface_check_mode": "cast_tooling_only",
                "bidir_surface_max_mm": None,
                "bidir_surface_p99_mm": None,
                "status": lib_status,
            })

        elif proc == "machine":
            if mat == "PET sheet":
                method_cat = "sheet_cut_insulator"
                sku_or_cand = "0.5 mm PET sheet (punched/cut)"
                location = "drawings/sheets/slim/ (H20S) + assembly.step"
                hold_reason = "Die-punched or cut 0.5 mm PET sheet; not Kobra X printed"
            elif "17-4PH" in mat:
                method_cat = "machine_cnc_17_4ph"
                sku_or_cand = "CNC 17-4PH H900"
                location = "drawings/sheets/slim/ (H20S-FG01..03 Rev P4; 5-part middle RFQ sample) + engineering/small_taps/"
                hold_reason = (
                    "Gate 5-7 BUILD HOLD (engineering/small_taps PROPOSED): 17-4PH H900 blind M1.6 holes require cutting tap "
                    "rated for actual H900 hardness (or stainless thread mill, shop to propose; NO form taps; drop Yamawa SP / OSG OTT for H900); "
                    "heat-treatment order & full-hand CNC unquoted"
                )
            else:
                method_cat = "machine_cnc_7075_t6"
                sku_or_cand = "CNC 7075-T6"
                location = "drawings/sheets/slim/ (H20S-FG01..03 Rev P4; 5-part middle RFQ sample) + engineering/small_taps/"
                if name == "little_pip_link":
                    hold_reason = (
                        "Gate 5-7 BUILD HOLD (engineering/small_taps PROPOSED): 7075-T6 blind 1.5P spiral-flute tap (Yamawa SP or equal, "
                        "NO form taps, drill 1.25-1.30 x 3.50-4.10 full-dia depth, mask before anodise); 0.958 +/-0.05 to distal face, "
                        "tap before finishing distal face (0.158 CAD / 0.078 6H sharp-root wall); no backwards stop (yields 0.49 N*m < 0.90 peak)"
                    )
                elif name == "little_dip_link":
                    hold_reason = (
                        "Gate 5-7 BUILD HOLD (engineering/small_taps PROPOSED): 7075-T6 thru M1.6 tap before bevels (0.455 CAD / 0.374 6H exit edge, "
                        "dorsal CSK <=2.00, palmar exit deburr <=0.10 no CSK, mask before anodise); no backwards stop (yields 0.46 N*m < 0.90 peak)"
                    )
                elif name == "thumb_ip_blade":
                    hold_reason = (
                        "Gate 5-7 BUILD HOLD (engineering/small_taps PROPOSED): 7075-T6 thru M2x0.4 tap (drill 1.60-1.65, 0.400 CAD / 0.312 6H exit edge, "
                        "dorsal chamfer <=0.20, palmar deburr <=0.10 no CSK, mask before anodise)"
                    )
                else:
                    hold_reason = (
                        "Gate 5-7 BUILD HOLD (engineering/small_taps PROPOSED): 7075-T6 blind holes use 1.5P spiral-flute cutting tap "
                        "(Yamawa SP or equal, NO form taps, drill 1.25-1.30 x 3.50-4.10 or thread mill 3.20-3.40, mask before anodise); "
                        "no backwards stop (7075-T6 yields <0.90 N*m peak)"
                    )

        elif proc == "buy" and cw is not None:
            cw_id = cw["id"]
            sku_or_cand = cw["candidate"] or sku
            bj = tooling["bench_jigs"]
            sort_note = f" + {bj['primary_3mf']}" if (bj["present"] and cw_id not in ("S10", "S11")) else ""
            location = f"hardware/crosswalk.csv ({cw_id}){sort_note}"
            if cw_id in ("S10", "S11"):
                method_cat = "buy_insert"
                hold_reason = "Stage 2 palm heat-set coupon gate; <=3.7 mm setting tip for seat inserts"
            else:
                method_cat = "buy_fastener"
                screen = cw.get("screen_mm", "")
                hold_reason = f"{cw.get('qualification', 'measured-only')}; screen {screen} mm (hardware/sorting)" if screen else cw.get("qualification", "provisional-standard")

        elif proc == "buy" and sku == "Mosrac J1506":
            method_cat = "buy_motor_unit"
            sku_or_cand = "Mosrac J1506 (1 complete unit per stator row = 20 motors total)"
            mg = tooling["motor_gauges"]
            pf = tooling["play_fixture"]
            g_note = f" + {mg['primary_3mf']}" if mg["present"] else ""
            p_note = f" + {pf['primary_3mf']}" if pf["present"] else ""
            location = f"docs/evidence/research/motor.md (Gate 4-5){g_note}{p_note}"
            hold_reason = "BUILD HOLD: written OEM answers + 1-sample bench check before buying remaining 19 (DQ1508 never transfers)"

        elif proc == "buy" and name == "wrist_interposer":
            method_cat = "electrical_pcb_fab_solder"
            sku_or_cand = "46x30x1.2 mm 2-layer FR-4 PCB + 10x DF57H-4P-1.2V(21) SMT (KiCad 9 routed P0 candidate)"
            location = "electronics/interposer-prototype/interposer/ (provisional P0); parent electronics/interposer.kicad_pcb is unrouted placement study"
            hold_reason = (
                "ELECTRICAL HOLD: provisional routed KiCad 9 P0 candidate exists (distinct from unrouted parent study mock), "
                "but NOT released for fabrication/assembly/power (no Gerbers/drills; no current/voltage/thermal/safety rating claimed; "
                "0.1 mm stencil, <=0.02 mm warp, 250 C max / 2 reflow cycles)"
            )

        elif proc == "reference":
            role = (part_meta.get("meta") or {}).get("role", "")
            if role in ("rotor", "contacts"):
                method_cat = "ref_motor_subpart_included"
                sku_or_cand = f"Included in Mosrac J1506 ({role}; NOT bought separately)"
                location = f"Included in {part_meta.get('meta', {}).get('included_in', 'drive_*_stator')}"
                hold_status = "INCLUDED_IN_MOTOR"
                hold_reason = "Sub-geometry of bought Mosrac J1506 unit (do not double-count in procurement)"
            elif role in ("wrist", "digit"):
                method_cat = "electrical_ref_connector_keepout"
                sku_or_cand = "DF57H-4P-1.2V(21) header + DF57H-4S-1.2C plug + 4x DF57-2830SCF"
                location = "electronics/bom.csv (J1-J10) + electronics/interposer-prototype/README.md"
                hold_reason = "ELECTRICAL ENVELOPE: UL 29 V / +75 C cap, 30 cycles, no live mating; contract crimp AP105-DF57-2830S"
            elif role == "rear tap":
                method_cat = "electrical_ref_rear_tap_solder"
                sku_or_cand = "4-conductor motor rear termination (<=1.70 mm axial, R<=7.95 mm)"
                location = "electronics/wiring_schedule.md + verification/lead_exit/ (provisional bench tap in electronics/interposer-prototype/tap/)"
                hold_reason = "ELECTRICAL/SOLDER HOLD: rear pads/pinout unknown until 1 unpowered J1506 sample measured (never copy board pin order to motor)"
            elif role == "loom":
                method_cat = "electrical_ref_wire_loom"
                sku_or_cand = "4x 28-30 AWG thin-wall flex wire (<=0.63 mm OD) + contract crimps"
                tj = tooling["thumb_wire_jig"]
                tj_note = f" + {tj['primary_3mf']}" if (tj["present"] and "thumb" in name) else ""
                location = f"electronics/bom.csv + slim/docs/wiring.md{tj_note}"
                hold_reason = "POWERED HOLD: static 4x0.63 OD does not guarantee 0.40 mm curl gap (X-stack); 2.58 mm wrist bend; FPC not drop-in; CMC overtravel"
            else:
                method_cat = "unmapped"
                unmapped_rows.append(name)
        else:
            method_cat = "unmapped"
            unmapped_rows.append(name)

        category_counts[method_cat] += 1
        records.append({
            "instance_id": name,
            "common_key": ckey,
            "repeated_count": rep,
            "bom_process": proc,
            "method_category": method_cat,
            "material": mat,
            "sku_or_candidate": sku_or_cand,
            "crosswalk_id": cw_id,
            "file_or_kit_location": location,
            "library_3mf_status": lib_status,
            "stl_sha256_12": stl_sha[:12],
            "hold_status": hold_status,
            "hold_reason": hold_reason,
        })

    variant_deltas: list[dict[str, Any]] = []
    variant_conflicts: list[str] = []
    rehearsal_set = rehearsal_variants or set()
    if variant_dirs:
        base_skel = str(manifest.get("skeleton_sha256") or "")
        for label, vdir in variant_dirs.items():
            vd = _evaluate_variant_delta(
                label,
                vdir,
                base_rows_by_name,
                base_skel,
                lib_index,
                tooling,
                is_rehearsal=(label in rehearsal_set),
                cast_cups_proposal=cast_cups_proposal,
                plate_revision=plate_revision,
            )
            variant_deltas.append(vd)
            variant_conflicts.extend(f"[{label}] {c}" for c in vd["conflicts"])

    # Post-assembly hash-matched print receipt table (actual stl_sha256 + 3mf project_sha256 only).
    hash_matched_prints = [
        {
            "name": pc["name"],
            "stl_sha256": pc["stl_sha256"],
            "kit_relpath": pc["kit_relpath"],
            "project_sha256": pc["project_sha256"],
            "status": pc["status"],
        }
        for pc in print_checks
        if pc["bom_process"] == "print" and pc["stl_sha256"] and pc["project_sha256"]
    ]

    return {
        "schema": "hand20.hardware.process_map.v6",
        "variant": "slim-plate" if is_plate else "slim-mechanism-bare",
        "total_bom_instances": len(records),
        "profile_sha256": manifest.get("profile", ""),
        "skeleton_sha256": manifest.get("skeleton_sha256", ""),
        "surface_check_enabled": bool(enable_surface_check and HAS_SURFACE_CHECK),
        "palm_override_receipt": {
            "review_id": palm_override["review_id"],
            "kit_relpath": palm_override["kit_relpath"],
            "project_sha256": palm_override["project_sha256"],
            "stl_sha256": palm_override["stl_sha256"],
            "deterministic_1thread": palm_override["deterministic_1thread"],
            "crop_pilot": palm_override["crop_pilot"],
        } if palm_override else None,
        "cast_cups_proposal": cast_cups_proposal,
        "hash_matched_prints": hash_matched_prints,
        "category_counts": dict(sorted(category_counts.items())),
        "unambiguous_splits": {
            "kobrax_printable_petg_instances": category_counts["print_kobrax_3mf"],
            "cast_elastomer_thumb_pad": category_counts["cast_elastomer_thumb_pad"],
            "cast_elastomer_other": category_counts["cast_elastomer_other"],
            "open_lashing_envelopes": category_counts["open_lashing_envelope"],
            "machined_metal_cnc_instances": category_counts["machine_cnc_17_4ph"] + category_counts["machine_cnc_7075_t6"],
            "machined_cnc_17_4ph": category_counts["machine_cnc_17_4ph"],
            "machined_cnc_7075_t6": category_counts["machine_cnc_7075_t6"],
            "sheet_cut_insulators": category_counts["sheet_cut_insulator"],
            "motors_units_to_buy": category_counts["buy_motor_unit"],
            "motors_included_reference_subparts": category_counts["ref_motor_subpart_included"],
            "motors_total_bom_rows": category_counts["buy_motor_unit"] + category_counts["ref_motor_subpart_included"],
            "fasteners_to_buy": category_counts["buy_fastener"],
            "heat_set_inserts_to_buy": category_counts["buy_insert"],
            "electrical_pcb_fab_solder": category_counts["electrical_pcb_fab_solder"],
            "electrical_reference_envelopes": (
                category_counts["electrical_ref_connector_keepout"]
                + category_counts["electrical_ref_rear_tap_solder"]
                + category_counts["electrical_ref_wire_loom"]
            ),
            "unmapped_rows": len(unmapped_rows),
        },
        "unmapped_names": unmapped_rows,
        "core_conflicts": core_conflicts,
        "tooling_crosslinks": tooling,
        "print_and_cast_checks": print_checks,
        "variant_deltas": variant_deltas,
        "variant_conflicts": variant_conflicts,
        "records": records,
    }


def write_outputs(result: dict[str, Any], out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "process_map.csv"
    fieldnames = [
        "instance_id", "common_key", "repeated_count", "bom_process",
        "method_category", "material", "sku_or_candidate", "crosswalk_id",
        "file_or_kit_location", "library_3mf_status", "stl_sha256_12",
        "hold_status", "hold_reason",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for rec in result["records"]:
            writer.writerow(rec)

    if result.get("variant_deltas"):
        vd_path = out_dir / "variant_deltas.csv"
        vd_fields = [
            "variant", "release_state", "instance_id", "bom_process", "material",
            "sku_or_candidate", "requirement_mode", "kit_or_3mf_location",
            "library_status", "no_double_buy_note",
        ]
        with vd_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=vd_fields)
            writer.writeheader()
            for vd in result["variant_deltas"]:
                for dr in vd["delta_rows"]:
                    writer.writerow(dr)

    summary = {k: v for k, v in result.items() if k != "records"}
    if "variant_deltas" in summary:
        summary["variant_deltas"] = [
            {k: v for k, v in vd.items() if k != "delta_rows"}
            for vd in summary["variant_deltas"]
        ]
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    sp = result["unambiguous_splits"]
    md = [
        f"# HAND20 Slim Manufacturing Process & Kobra X 3MF Crosswalk ({result['variant']})",
        "",
        f"- **Schema:** `{result['schema']}` | **Total core BOM instances:** `{result['total_bom_instances']}` (`unmapped = {sp['unmapped_rows']}`)",
        f"- **Skeleton SHA-256:** `{result['skeleton_sha256']}`",
        f"- **Surface verification mode:** `{'bidirectional_transformed_surface' if result['surface_check_enabled'] else 'dimensional_only'}`",
        "- **Scope & honesty:** Bare powered Slim mechanism manufacturing map plus optional per-skin delta tables (no remodelling, orders, print/fit approval, or performance/safety claims; all software-only fits and powered **BUILD HOLDS** remain active).",
        "- **Portable tables:** `process_map.csv` (412 core rows), `variant_deltas.csv` (when skin manifests supplied), `summary.json`.",
        "",
        "## 1. Unambiguous 412-Part Core Manufacturing Tally",
        "",
        "| Bucket | BOM Rows | Actual Units / Action | Method | Status / Hold |",
        "|---|---:|---|---|---|",
        f"| **Kobra X Printable (PETG)** | `{sp['kobrax_printable_petg_instances']}` | `15` parts across 4 `.3mf` plates (`76.04 g`, `4h 34m` nominal) | Kobra X FDM (`0.16 mm` PETG) | Sliced nominal only (**unprinted**); first-article `Ø2.50` T4 / `M1.6` & Stage 2 insert gates |",
        f"| **Cast-Only Elastomer (`thumb_ip_pad`)** | `{sp['cast_elastomer_thumb_pad']}` | `1` part (`thumb_ip_pad`) | Cast PU Shore A 40 elastomer via PETG mold | **PHYSICAL HOLD** — PETG casting mold in `10b-thumb-pad-mold/` (opt-in lab tooling, unprinted; casting & pad-fit unverified) |",
        f"| **Open Wrist Lashing Envelope (`wrist_loom_band`)** | `{sp['open_lashing_envelopes']}` | `1` envelope (BOM `process=cast` is legacy export label) | Open `2.5×1 mm` lashing closed loosely in place at `D8` after all 10 plugs mate; removed before unplugging | **ENVELOPE ONLY — NEVER a cast closed ring** (slot runs through solid palm); rehearsal fixture `4-wiring-fit/`; closure, SKU & strain relief open |",
        f"| **CNC Machined Metal** | `{sp['machined_metal_cnc_instances']}` | `{sp['machined_cnc_17_4ph']}` × `17-4PH H900` + `{sp['machined_cnc_7075_t6']}` × `7075-T6` | Split per `engineering/small_taps/`: `7075-T6` blind `1.5P` spiral-flute tap (`3.50–4.10` drill, mask before anodise); `17-4PH H900` shop-proposed H900-rated cutting tap/thread mill (NO form taps; drop `Yamawa SP`/`OSG OTT` on H900) | **Gate 5–7 BUILD HOLD** (`H20S` Rev P4 RFQ covers 5-part middle sample only; no backwards stops; proposed tap allowances unverified) |",
        f"| **Sheet-Cut Insulators** | `{sp['sheet_cut_insulators']}` | `4` × `0.5 mm` PET (`palm_board_insulator_1..4`) | Die-punch / laser / CNC sheet | Not Kobra X printed |",
        f"| **Bought Motors (stators)** | `{sp['motors_units_to_buy']}` | **Buy `20` × `Mosrac J1506`** | OTS actuator assembly | **Gate 4–5 HOLD** (written OEM answers + 1-sample bench check first; `DQ1508` never transfers) |",
        f"| **Motor Subparts (`reference`)** | `{sp['motors_included_reference_subparts']}` | `0` extra buys (`20` rotors + `20` contacts inside the 20 motors) | Included inside bought J1506 | `INCLUDED_IN_MOTOR` — do not double-count |",
        f"| **Bought Fasteners** | `{sp['fasteners_to_buy']}` | `226` screws (`S1r..S9`; `4× M2×6→M2×8` `S8p` **only** on Plate) | OTS (`hardware/crosswalk.csv`) | **100% Datum-A lot sort** (`hardware/sorting`); never `-ALK`; never mix M1.6×3/×4 |",
        f"| **Bought Heat-Set Inserts** | `{sp['heat_set_inserts_to_buy']}` | `20` × `RX-M2x4` + `4` × `RX-M3x5,7` (`S10`, `S11`) | OTS brass inserts | Stage 2 coupon gate; setting tip `≤ Ø3.7 mm` |",
        f"| **Electrical: Custom PCB (`wrist_interposer`)** | `{sp['electrical_pcb_fab_solder']}` | `1` × `46×30×1.2 mm` 2-layer FR-4 PCB + `10× DF57H-4P-1.2V(21)` SMT | PCB fab + SMT reflow | **ELECTRICAL HOLD** — real KiCad 9 routed P0 candidate (`electronics/interposer-prototype/interposer/`, distinct from unrouted parent mock `electronics/interposer.kicad_pcb`), **on hold / unreleased** (no Gerbers/drills; no rating claimed) |",
        f"| **Electrical: Reference Envelopes** | `{sp['electrical_reference_envelopes']}` | `10` header keepouts + `20` rear taps + `25` loose-wire looms | Contract crimp (`AP105-DF57-2830S`) + rear termination | **POWERED/SOLDER HOLD** (rear pads unknown until 1-sample J1506; loose-wire X-stacking; `2.58 mm` wrist bend; FPC not drop-in; CMC overtravel; `UL 29 V` / `+75 °C` cap) |",
        "",
        "## 2. 100% Core Print & Cast Comparison vs Print Library",
        "",
        "| Part | Process | STL / 3MF Tris | Vol Δ | Max BBox Δ | Bidir Surface Max / p99 | Kit `.3mf` | Match Status |",
        "|---|---|---:|---:|---:|---:|---|---|",
    ]
    for pc in result["print_and_cast_checks"]:
        t_str = f"{pc['stl_triangles']} / {pc['three_mf_triangles'] if pc['three_mf_triangles'] is not None else '-'}"
        dv = f"{pc['vol_delta_pct']:+.3f}%" if pc["vol_delta_pct"] is not None else "-"
        db = f"{pc['max_bbox_delta_mm']:.3f} mm" if pc["max_bbox_delta_mm"] is not None else "-"
        if pc["bidir_surface_max_mm"] is not None:
            sf = f"{pc['bidir_surface_max_mm']:.4f} / {pc['bidir_surface_p99_mm']:.4f} mm"
        else:
            sf = f"*({pc['surface_check_mode']})*"
        kit = f"`{pc['kit_relpath']}`" if pc["kit_relpath"] else "*(missing)*"
        md.append(f"| `{pc['name']}` | `{pc['bom_process']}` | {t_str} | {dv} | {db} | {sf} | {kit} | **{pc['status']}** |")

    if result.get("variant_deltas"):
        md += [
            "",
            "## 3. Per-Variant Skin Manufacturing Deltas (Over 412 Core — Zero Double-Buying)",
            "",
            "> All three white skins reuse the core 412 tips, 20 motors, and 20 rear terminations verbatim. Only **Plate** substitutes `4× S8 (ISO 14581 M2×6)` → `4× S8p (ISO 14581 M2×8)` when `plate_shield` is fitted. Snapshots marked `NONRELEASE_REHEARSAL` are pre-release / skin-only rehearsal inputs and are NOT production releases.",
            "",
            "| Skin | Release State | Added Rows | Printed / Soft-Cast / Textile / Bought / Ref | Library 3MFs | 5 Nail Positions & Process Mode | Liner Details | Screw Swap |",
            "|---|---|---:|---|---|---|---|---|",
        ]
        for vd in result["variant_deltas"]:
            dc = vd["delta_counts"]
            cnt_s = f"`{dc['printed']}` / `{dc['soft_cast']}` / `{dc['textile_liner']}` / `{dc['bought']}` / `{dc['reference']}`"
            mf_s = f"`{vd['printed_sliced_in_library']}/{dc['printed']}` sliced" if dc["printed"] else "`0/0`"
            if vd["printed_unsliced_names"]:
                mf_s += f" (`{len(vd['printed_unsliced_names'])}` unsliced hold)"
            nail_s = f"`{vd['nail_positions_count']}` ({', '.join(vd['nail_positions'][:2])}...)" if vd["nail_positions"] else "`0`"
            md.append(
                f"| **{vd['variant']}** (`{vd['manifest_variant_field']}`) | `{vd['release_state']}` | `+{vd['added_over_412_core']}` | {cnt_s} | {mf_s} | {nail_s} | {vd['liner_summary']} | {vd['screw_substitutions']} |"
            )
        if result["variant_conflicts"]:
            md += ["", "### Variant Conflicts / Holds"]
            for c in result["variant_conflicts"]:
                md.append(f"- **CONFLICT:** {c}")

    md += [
        "",
        "## 4. Conditional Tooling & Trial Kit Crosslinks",
        "",
        "| Tooling Key | Canonical Kit Path | Status | Purpose |",
        "|---|---|---|---|",
    ]
    for key, tk in result["tooling_crosslinks"].items():
        path_s = f"`{tk['primary_3mf']}`" + (f" + `{tk['alt_3mf']}`" if tk["alt_3mf"] else "")
        md.append(f"| `{key}` | {path_s} | **{tk['status']}** | {tk['purpose']} |")

    md += [
        "",
        "## 5. Portable Generation Commands (`dist/slim` + `dist/print` → `dist/hardware`)",
        "",
        "```sh",
        "cd hands/hand20",
        "python -m hardware.process_map.build_map \\",
        "    --mech-dir dist/slim/mechanism \\",
        "    --print-library dist/print \\",
        "    --variant-dir pearl=dist/slim/organic \\",
        "    --variant-dir seam=dist/slim/balanced \\",
        "    --variant-dir plate=dist/slim/mechanical \\",
        "    --out dist/hardware",
        "```",
    ]
    (out_dir / "REPORT.md").write_text("\n".join(md) + "\n", encoding="utf-8")


def _parse_variant_dirs(items: list[str] | None) -> dict[str, Path]:
    out: dict[str, Path] = {}
    for item in items or []:
        if "=" not in item:
            raise ValueError(f"--variant-dir must be NAME=PATH, got: {item}")
        k, v = item.split("=", 1)
        out[k.strip()] = Path(v.strip())
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mech-dir", type=Path, required=True, help="Directory with core 412 bom.csv and manifest.json")
    ap.add_argument("--print-library", type=Path, default=None, help="Path to print-library directory (e.g. dist/print)")
    ap.add_argument("--crosswalk", type=Path, default=DEFAULT_CROSSWALK, help="Path to hardware/crosswalk.csv")
    ap.add_argument("--reviews-root", type=Path, default=None, help="Optional cache root for review plates.json receipts")
    ap.add_argument("--variant-dir", action="append", default=[], help="Optional skin variant manifest dir as NAME=PATH (repeatable)")
    ap.add_argument("--rehearsal-variant", action="append", default=[], help="Mark named variant as NONRELEASE_REHEARSAL")
    ap.add_argument("--palm-override-review", type=Path, default=None, help="Explicit print-review170 dir replacing superseded palm_frame until v28")
    ap.add_argument("--require-final-palm", action="store_true", help="Fail if palm_frame resolves to a superseded print-review5 or print-review168 3MF")
    ap.add_argument("--cast-cups-manifest", type=Path, default=None, help="Optional cast164/manifest.json for Plate 4-finger DIP cup cast-vs-print proposal tracking")
    ap.add_argument("--plate-revision", default="option_c", choices=PLATE_REVISIONS, help="Plate revision: 'option_c' (default, provisional 443=412+31, 5 MCP clamps) or 'historic_pre_c' (archived 446=412+34)")
    ap.add_argument("--no-surface-check", action="store_true", help="Disable bidirectional surface check (dimensional-only)")
    ap.add_argument("--out", type=Path, required=True, help="Output directory for process_map.csv, variant_deltas.csv, summary.json, REPORT.md")
    args = ap.parse_args(argv)
    result = build_process_map(
        args.mech_dir,
        args.print_library,
        crosswalk_path=args.crosswalk,
        reviews_root=args.reviews_root,
        enable_surface_check=not args.no_surface_check,
        variant_dirs=_parse_variant_dirs(args.variant_dir),
        rehearsal_variants=set(args.rehearsal_variant or []),
        palm_override_review=args.palm_override_review,
        require_final_palm=args.require_final_palm,
        cast_cups_manifest=args.cast_cups_manifest,
        plate_revision=args.plate_revision,
    )
    write_outputs(result, args.out)
    sp = result["unambiguous_splits"]
    all_conflicts = len(result["core_conflicts"]) + len(result["variant_conflicts"])
    print(
        f"process_map ({result['variant']}): {result['total_bom_instances']} rows "
        f"[print={sp['kobrax_printable_petg_instances']}, cast_pad={sp['cast_elastomer_thumb_pad']}, "
        f"lashing_env={sp['open_lashing_envelopes']}, cnc={sp['machined_metal_cnc_instances']}, "
        f"sheet={sp['sheet_cut_insulators']}, motors={sp['motors_units_to_buy']}+{sp['motors_included_reference_subparts']}ref, "
        f"hw={sp['fasteners_to_buy']}+{sp['heat_set_inserts_to_buy']}, "
        f"pcb={sp['electrical_pcb_fab_solder']}, elec_ref={sp['electrical_reference_envelopes']}, "
        f"unmapped={sp['unmapped_rows']}, variants={len(result['variant_deltas'])}, "
        f"conflicts={all_conflicts}] -> {args.out}"
    )
    return 1 if (sp["unmapped_rows"] > 0 or all_conflicts > 0) else 0


if __name__ == "__main__":
    raise SystemExit(main())
