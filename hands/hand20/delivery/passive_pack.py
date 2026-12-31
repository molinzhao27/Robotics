"""Build and verify the self-contained Hand20 unpowered 23-part Kobra X ZIP pack.

    python3 delivery/passive_pack.py create --cache X --out X/Hand20-unpowered-v24.zip
    python3 delivery/passive_pack.py verify X/Hand20-unpowered-v24.zip

Standard library only. Copies ONLY the usable unpowered kits:
- 7 required Kobra X 3MF plates (23 hand parts + 1 Plate 0 gauge, 206.33 g, 9h 59m 49s)
- 2 isolated optional plates (wrist clearance coupon + standalone stand)
- Updated 3-sheet A4 & US Letter assembly cards (passive-guide125)
- Optional A4 & US Letter hand-size reference sheets (docs/size-check — motor design reference only; p4 outdated per sizereview132 until regenerated)
- Optional middle-finger-only cold sleeve pattern (passive_middle_p58)
- Clean 23 hand STLs + 23 hand STEPs + separate gauge STL/STEP + 23-body & 82-body assembly STEPs + authoritative 82-solid manifest (passbuild125/assets)
- Self-contained README.md, MANIFEST.json, and SHA256SUMS (zero external links/paths, no G-code).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
import tempfile
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check  # noqa: E402
from common import HERE, sha256  # noqa: E402

SCHEMA = "hand20.unpowered-pack.v1"
ROOT_NAME = "Hand20-unpowered-v25"
FIXED_TIME = (2026, 1, 1, 0, 0, 0)

# Outdated fbb333dc and provisional size-check PDFs (blocked from public/final releases until final frozen-neutral sheets land).
OUTDATED_SIZE_CHECK_P4_SHA256 = {
    "8dcec47f16694ccfa3ad0383d4dfba8cea161cf4eabae14bdf108dd9cee39181": "outdated fbb333dc A4 size sheet (page 4 widths outdated per sizereview132)",
    "028b641a82c7d90db92a43a10d9cc83fc3cd8d8c3c3227851a391c34c15dc93d": "outdated fbb333dc Letter size sheet (page 4 widths outdated per sizereview132)",
    "11b48271e28dbadb487eb78813eea0cf721be9c306254208b62c61cfca0bb305": "provisional A4 size sheet (internal review only until final frozen-neutral sheets)",
    "fc3c2ddd0e2b981dfc8ebbfbb6cdd00258d24244a26032255b2673d1bbd222c8": "provisional Letter size sheet (internal review only until final frozen-neutral sheets)",
}

REQUIRED_PLATES = (
    {
        "step": 1,
        "review": "print-review83",
        "rel": "print-review83/plates/trial11-nowaste-plate0-test_PETG_L0.20.3mf",
        "sha256": "7e2d4b6ba01cd967b2fce8273440ecb91eafd34d26860bc03b076671547002e0",
        "parts": ["gauge", "index_3_middle"],
        "hand_parts": 1,
        "layer_mm": 0.20,
        "brim": "3 mm outer",
        "supports": "none",
        "grams": 16.27,
        "time": "46m 2s",
        "seconds": 2762,
        "note": "PRINT FIRST: fit gauge + index_3_middle. Gauge from dot: slots 6.6/6.8/7.0 mm (6.8=hand), nut pockets 5.6/5.7/5.8 mm, holes 3.3/3.4/3.5 mm (3.4=hand); stop if only larger fits. Try DIN 433 washer ONLY in index_3_middle (I3) — gauge has no washer recess.",
    },
    {
        "step": 2,
        "review": "print-review76",
        "rel": "print-review76/plates/passive74-tips-x5_PETG_L0.16.3mf",
        "sha256": "213f696d6e40cd333ffb2423c4dcaaffdc79fb30eacaaa050e0c4ccf80d91cb6",
        "parts": ["passive_index_tip", "passive_middle_tip", "passive_ring_tip", "passive_little_tip", "passive_thumb_tip"],
        "hand_parts": 5,
        "layer_mm": 0.16,
        "brim": "6 mm outer",
        "supports": "none",
        "grams": 14.70,
        "time": "1h 3m 46s",
        "seconds": 3826,
        "note": "All 5 swept fingertips (0.16 mm, CAD 3.40 mm M3 hole, ~3.24 mm sliced bore estimate). Combine with Plate 0 (30.97 g, ~1 h 50 min) to trial ONE real joint before buying spares.",
    },
    {
        "step": 3,
        "review": "print-review83",
        "rel": "print-review83/plates/trial11-nowaste-plate1-palm_PETG_L0.20.3mf",
        "sha256": "e4f3791c9c3e75fad5a2dfa1c6f19a1efe3c9bfc3e6092b2d058d8ead1ba2ff5",
        "parts": ["palm"],
        "hand_parts": 1,
        "layer_mm": 0.20,
        "brim": "3 mm outer",
        "supports": "none",
        "grams": 42.37,
        "time": "1h 39m 30s",
        "seconds": 5970,
        "note": "Cleaned palm only (obsolete 1-piece wrist removed).",
    },
    {
        "step": 4,
        "review": "print-review83",
        "rel": "print-review83/plates/trial11-nowaste-plate2-index-middle_PETG_L0.20.3mf",
        "sha256": "24023c908f81774b316129b917f9fdccc2e86af92bb1309e6085ae079d6bdb28",
        "parts": ["index_1_knuckle", "index_2_proximal", "middle_1_knuckle", "middle_2_proximal", "middle_3_middle"],
        "hand_parts": 5,
        "layer_mm": 0.20,
        "brim": "3 mm outer",
        "supports": "none",
        "grams": 41.25,
        "time": "1h 53m 44s",
        "seconds": 6824,
        "note": "Index + middle links.",
    },
    {
        "step": 5,
        "review": "print-review83",
        "rel": "print-review83/plates/trial11-nowaste-plate3-ring-little_PETG_L0.20.3mf",
        "sha256": "b5636b18ff9ed2b96110370dc4fe303540b8f4e1e44a3cdcfc4d0da29f928153",
        "parts": ["ring_1_knuckle", "ring_2_proximal", "ring_3_middle", "little_1_knuckle", "little_2_proximal", "little_3_middle"],
        "hand_parts": 6,
        "layer_mm": 0.20,
        "brim": "3 mm outer",
        "supports": "none",
        "grams": 44.51,
        "time": "2h 5m 49s",
        "seconds": 7549,
        "note": "Ring + little links.",
    },
    {
        "step": 6,
        "review": "print-review83",
        "rel": "print-review83/plates/trial11-nowaste-plate4-thumb_PETG_L0.20.3mf",
        "sha256": "51becab1c521c8573a348ad92d99bf5449aeec952d9c46ce95f0642ae5b59c11",
        "parts": ["thumb_1_base", "thumb_2_cross", "thumb_3_proximal"],
        "hand_parts": 3,
        "layer_mm": 0.20,
        "brim": "3 mm outer (6 mm per-object brim on thumb_2_cross)",
        "supports": "none",
        "grams": 22.91,
        "time": "1h 17m 3s",
        "seconds": 4623,
        "note": "Thumb links (keep 6 mm brim on tall thumb_2_cross).",
    },
    {
        "step": 7,
        "review": "print-review84",
        "rel": "print-review84/plates/true-cuff80-wrist-pair_PETG_L0.16.3mf",
        "sha256": "40720098178f90a0d0e089cb7b8d73de351c0cba32a5d29557fbe38e0d97be96",
        "parts": ["true_cuff_wrist_proximal", "true_cuff_wrist_distal"],
        "hand_parts": 2,
        "layer_mm": 0.16,
        "brim": "none",
        "supports": "none",
        "grams": 24.32,
        "time": "1h 13m 55s",
        "seconds": 4435,
        "note": "2-piece split wrist (uses 2x M3x18 from -Y, no washers, 18 mm deep).",
    },
)

OPTIONAL_PLATES = (
    {
        "review": "print-review84",
        "rel": "print-review84/plates/true-cuff80-coupons_PETG_L0.16.3mf",
        "sha256": "7467e548c368e211890feb8c2ee4ab0e7f12c602023d904e65b0e4466ff565cb",
        "parts": ["true_cuff_coupon_base", "true_cuff_coupon_plug"],
        "layer_mm": 0.16,
        "brim": "none",
        "supports": "none",
        "grams": 9.45,
        "time": "27m 47s",
        "seconds": 1667,
        "note": "Optional wrist clearance coupon (+0.15 / +0.20 / +0.25 mm spigot sockets, M3 bore, 1.60 mm bead slot).",
    },
    {
        "review": "print-review85",
        "rel": "print-review85/plates/trial11-nowaste-plate5-stand-only_PETG_L0.20.3mf",
        "sha256": "c1d8f538b87d0f4302f2128b3bea7d40d41c8352acbc4fe90c254150699bade8",
        "parts": ["stand"],
        "layer_mm": 0.20,
        "brim": "3 mm outer",
        "supports": "none",
        "grams": 33.30,
        "time": "1h 9m 49s",
        "seconds": 4189,
        "note": "Optional separate stand ONLY (excluded from 23-part / 82-solid default hand; uses 4x M3x12 stand-only screws + 4x DIN 985 M3 locknuts, NOT M3x14).",
    },
)

GUIDE_PDFS = (
    {
        "title": "3-sheet right-hand assembly card (A4)",
        "rel": "passive-guide125/out/hand20-passive-guide-p58-poses62-A4.pdf",
        "sha256": "8565b14937f4ae83f1f79a9d68b4f6f82fcd9a8b552c83da0d9f5e28c9cf5720",
    },
    {
        "title": "3-sheet right-hand assembly card (US Letter)",
        "rel": "passive-guide125/out/hand20-passive-guide-p58-poses62-Letter.pdf",
        "sha256": "0427991a9f7541ba3c69c1146df965aa5267a344e104b58a7fd11d374d1ca0fe",
    },
)

SIZE_CHECK_PDFS = (
    {
        "title": "1:1 right-hand paper size check (A4 — provisional)",
        "rel": "docs/size-check/hand20-size-check-A4.pdf",
        "sha256": "11b48271e28dbadb487eb78813eea0cf721be9c306254208b62c61cfca0bb305",
    },
    {
        "title": "1:1 right-hand paper size check (US Letter — provisional)",
        "rel": "docs/size-check/hand20-size-check-Letter.pdf",
        "sha256": "fc3c2ddd0e2b981dfc8ebbfbb6cdd00258d24244a26032255b2673d1bbd222c8",
    },
)

OPTIONAL_SLEEVE_FILES = (
    {
        "title": "Optional middle-finger sleeve pattern (A4, 1:1, passive hand only)",
        "rel": "knit90/passive_true_cuff80/passive_middle_p58_A4.pdf",
        "sha256": "87f8f4d1a1146af59eac446c81a4ff905316a7ce1df60231e620c316d0092ce0",
    },
    {
        "title": "Optional middle-finger sleeve pattern (US Letter, 1:1, passive hand only)",
        "rel": "knit90/passive_true_cuff80/passive_middle_p58_LETTER.pdf",
        "sha256": "f4f0d7ef6fb22d130918c25ea34589383d574e05c728c36dbb4079ea5f92da2f",
    },
    {
        "title": "Optional middle-finger sleeve pattern (1:1 SVG, passive hand only)",
        "rel": "knit90/passive_true_cuff80/passive_middle_p58_1to1.svg",
        "sha256": "dbf93f5f3b2e75da18bc6e1b944f32ff4bd81b64ef707d56d52acf1d0c61844c",
    },
)

PASSBUILD_MANIFEST_SHA256 = "2c48b4b0d9c245cda08eebef676cfd83d8d0d73f44271b0d1ca76830a2779003"

FORBIDDEN_SWAPPED_SHA256 = {
    "da2d3c79d479eae743f86da0d59ba5b46c75ff2200fb6b9e84f6ff36fa302360": "swapped form74 middle_trial_p58_A4.pdf",
    "97b45fd175ec3f839bbab56bf998ee5e72a3f6b79419fd4325b189c0038bd06b": "swapped form74 middle_trial_p58_LETTER.pdf",
    "e38c8b0f356192c6b055652bfe8ba51c0bf94b82e0939b2714d0b316675e1e20": "swapped form74 middle_trial_p58_1to1.svg",
    "8e7e71836477b41fea4c3a366b2dd0f327978d971c239f5dd4ba756c5034baa0": "stale passive-guide85 A4 PDF",
    "77c3da5f2edfa91d5495f60a4aac9e55beeff3039687d1bfada49883535954f1": "stale passive-guide85 Letter PDF",
    "9ba267d788d4570f2fef6aa537a5fca64ff46f25495ccf37ae40c306b3b4ba42": "stale passive-guide117 A4 PDF",
    "421b09cdeb9a422e089111fc641d568ccc49ea0f8962192884b07373f0e134e3": "stale passive-guide117 Letter PDF",
    "73bd7dcd2320c419f1180d3aef36b1cab58a97f51038f48a4018506471a5de11": "stale pre-fbb333dc size-check A4 PDF",
    "52acfe593300118292a7d0fab4e5308f577e06fecd3649026214639a658187f9": "stale pre-fbb333dc size-check Letter PDF",
    "ea83f19e0fb0a3da58760644c0b2b202f279cd5d0332f02afe0e15707cd379b6": "stale 75-body slim-mockup-output manifest",
    "5a645d29a0e87e973cbf287e41eb6a538e95e068cc6a0112442ac98335f5ac1b": "stale passbuild117 manifest with v15 title",
}

APPROVED_SHA256 = {
    Path(p["rel"]).name: p["sha256"]
    for p in (*REQUIRED_PLATES, *OPTIONAL_PLATES, *GUIDE_PDFS, *SIZE_CHECK_PDFS, *OPTIONAL_SLEEVE_FILES)
}
FORBIDDEN_LINKS = re.compile(r"(https?://|file://|/Users/|/mnt/|/tmp/|\.\./)", re.I)


def fmt_seconds(total: int) -> str:
    hours, rem = divmod(total, 3600)
    minutes, secs = divmod(rem, 60)
    return f"{hours}h {minutes}m {secs}s" if hours else f"{minutes}m {secs}s"


def render_readme(req_grams: float, req_time: str, req_parts: int, opt_rows: list[dict]) -> str:
    lines = [
        "# HAND20 Unpowered Right-Hand Model — Self-Contained Kobra X Print Pack (v24 — Internal Review Only)",
        "",
        "> **Scope & Status:** Cold, unpowered 23-part articulated PETG right hand (23 prints + 59 hardware = **82 solids** excluding optional stand and separate gauge). No motors, no electronics, no glue, no heat. **Nothing here has been physically printed or bench-tested.** Unpowered prints are **never load-approved** and make no torque or final-fit claims. **Internal review notice (`sizereview132`):** page 4 of `size-check/` is outdated until `docs/size-check` is regenerated after freeze.",
        "",
        "## Quick Start (Trial ONE Joint First — Before Buying Spares)",
        "> **First-print dry-joint sticker:** Before buying spares or printing Plates 1–4, test **ONE dry joint** (`index_3_middle` + `passive_index_tip`) with **`1x M3x18` screw + `1x DIN 433` M3 washer (under socket HEAD only) + `1x DIN 985 M3` locknut**.",
        "",
        "1. **Optional paper reference (compare your hand with the motor design — NOT a check of the printed passive test pieces; page 4 outdated per `sizereview132`):**",
        "   - [A4 hand-size reference (`size-check/hand20-size-check-A4.pdf`)](size-check/hand20-size-check-A4.pdf)",
        "   - [US Letter hand-size reference (`size-check/hand20-size-check-Letter.pdf`)](size-check/hand20-size-check-Letter.pdf)",
        "2. **Open the 3-sheet illustrated assembly card (Sheet 3 covers the wrist):**",
        "   - [A4 assembly card (`guides/hand20-passive-guide-p58-poses62-A4.pdf`)](guides/hand20-passive-guide-p58-poses62-A4.pdf)",
        "   - [US Letter assembly card (`guides/hand20-passive-guide-p58-poses62-Letter.pdf`)](guides/hand20-passive-guide-p58-poses62-Letter.pdf)",
        "3. **Print Plate 0 + 5 swept tips first (`30.97 g`, ~`1 h 50 min` total, reusable):**",
        "   - Plate 0 (`required/trial11-nowaste-plate0-test_PETG_L0.20.3mf`, `16.27 g`, `46m 2s`) prints `gauge` + `index_3_middle`.",
        "   - **How to read the gauge:** From the dot, the slots are `6.6 / 6.8 / 7.0 mm` (`6.8` matches the hand), nut pockets `5.6 / 5.7 / 5.8 mm`, and holes `3.3 / 3.4 / 3.5 mm` (`3.4` matches the hand). Try the washer only in link `index_3_middle` (I3) — the gauge has no washer recess. **If only a larger size fits, stop before printing more.**",
        "   - Drop one loose `DIN 433` M3 small washer into the round `Ø6.20 mm` counterbore on **`index_3_middle`** (I3). It must drop freely and seat flat under the socket head (the ISO 4762 fillet may ride up); otherwise stop and do not force. Regular `DIN 125` (`OD 7.0 mm`) will NOT fit.",
        "   - Print the 5 swept tips (`required/passive74-tips-x5_PETG_L0.16.3mf`, `14.70 g`, `1h 3m 46s`, `0.16 mm`, `6 mm` brim; CAD `3.40 mm` M3 hole, ~`3.24 mm` sliced bore estimate) and assemble `passive_index_tip` onto `index_3_middle` with `1x M3x18` + `1x DIN 433` washer under the socket HEAD + `1x DIN 985 M3` locknut.",
        "   - Verify full nut engagement, prevailing nylon drag, smooth hand motion, and measure tail protrusion before buying spares or printing the remaining plates.",
        "",
        "## Recomputed Totals",
        f"- **Required hand alone (7 plates, {req_parts} hand parts + 1 Plate 0 gauge):** **`{req_grams:.2f} g`**, **`{req_time}`**",
        f"- **Hand + optional standalone stand (`optional/trial11-nowaste-plate5-stand-only_PETG_L0.20.3mf`, `+33.30 g`, `+1h 9m 49s`):** **`{req_grams + 33.30:.2f} g`**, **`11h 9m 38s`**",
        f"- **Hand + stand + optional wrist clearance coupon (`optional/true-cuff80-coupons_PETG_L0.16.3mf`, `+9.45 g`, `+27m 47s`):** **`{req_grams + 33.30 + 9.45:.2f} g`**, **`11h 37m 25s`**",
        "",
        "## Hardware List (`revised-18-14-washer` — Buy 1 Sample Set First, Then Spares)",
        "",
        "| Hardware Item | Hand Only (82 solids) | With Optional Stand | Placement & Notes |",
        "|---|---:|---:|---|",
        "| **`M3 x 18`** full-thread ISO 4762 / DIN 912 socket cap | **17** | **17** | `15` finger/thumb flexion + `2` split wrist (18 mm deep) |",
        "| **`M3 x 14`** full-thread ISO 4762 / DIN 912 socket cap | **5** | **5** | `5` dorsal spread / opposition base pivots (no washers) |",
        "| **`M3 x 12`** full-thread ISO 4762 / DIN 912 socket cap *(optional stand only)* | **0** | **4** | No M3x12 on the hand except the optional stand (no washers; never conflate with M3x14) |",
        "| **`DIN 985 M3`** nylon-insert locknut | **22** | **26** | Every screw (`+4` for optional stand); verify prevailing nylon drag |",
        "| **`DIN 433 / ISO 7092 M3`** small washer (`3.2 x 6.0 x 0.50`) | **15** | **15** | ID `3.20-3.38`, OD `5.70-6.00`, t `0.45-0.55`; ONE under each of 15 flexion socket HEADS only (never under nut, none on wrist/spread/stand) |",
        "| `2.5 mm` hex key (long arm) & small file | 1 | 1 | Long arm needed for 18 mm deep wrist screws |",
        "",
        "## Print Order & Project-Specific Slicer Settings (Anycubic Kobra X, 0.4 mm Nozzle, PETG)",
        "",
        "Every `.3mf` here is a **geometry-only Kobra X project** checked offline in Anycubic Slicer Next 2.0.0.7 (repeated reopen check, blank `plater_name`, zero G-code). **Do not rotate, rescale, or enable supports.**",
        "",
        "**Check settings after opening each project:** Because the `.3mf` projects do not record their values as changes from the stock preset, verify these settings in Anycubic Slicer Next before slicing: **first-layer line width `0.42 mm` (stock is `0.50`), `0.20 mm` initial layer, `4` classic walls, `15%` infill, `100%` scale, no supports.**",
        "- **Plates 0–4 and optional stand:** `0.20 mm` layers, `5` top / `5` bottom shell layers, `grid` infill, brims as listed in the table (`3 mm` outer; Plate 4 keeps `6 mm` per-object brim on `thumb_2_cross`).",
        "- **Tips, wrist pair, and optional coupon:** `0.16 mm` layers, `6` top / `4` bottom shell layers, `gyroid` infill, brims as listed in the table (`6 mm` outer on tips; no brim on wrist pair and coupon).",
        "",
        "**Vendor PETG temperature caution:** Stock Kobra X PETG preset uses `230 C` nozzle and `75 C` bed (Anycubic PETG spec is `60-70 C`). Consider lowering the bed to `70 C` on your first print.",
        "",
        "### Required Plates (`required/`)",
        "",
        "| Order | File | Parts | Layer | Brim / Supports | Mass | Time | Notes |",
        "|---:|---|---|---:|---|---:|---:|---|",
    ]
    for p in REQUIRED_PLATES:
        name = Path(p["rel"]).name
        lines.append(
            f"| {p['step']} | [`required/{name}`](required/{name}) | {', '.join(p['parts'])} | "
            f"`{p['layer_mm']:.2f} mm` | {p['brim']} / {p['supports']} | {p['grams']:.2f} g | {p['time']} | {p['note']} |"
        )
    lines += [
        "",
        "### Optional Isolated Plates (`optional/`)",
        "",
        "| File | Parts | Layer | Brim / Supports | Mass | Time | Notes |",
        "|---|---|---:|---|---:|---:|---|",
    ]
    for p in opt_rows:
        name = Path(p["rel"]).name
        lines.append(
            f"| [`optional/{name}`](optional/{name}) | {', '.join(p['parts'])} | "
            f"`{p['layer_mm']:.2f} mm` | {p['brim']} / {p['supports']} | {p['grams']:.2f} g | {p['time']} | {p['note']} |"
        )
    lines += [
        "",
        "## Assembly Order & Protrusion Limits",
        "1. **Pre-assemble all 15 off-palm flexion screws + DIN 433 washers under HEADS** across all 5 digit chains first.",
        "2. **Bring digit chains down to `palm` via the palmar normal (`-Z`)** and install the `5x M3x14` dorsal spread/opposition screws (no washers).",
        "3. **Install the 2 split wrist halves from `-Y`** using `2x M3x18` screws + locknuts (no washers, 18 mm deep).",
        "4. **Measure tails before moving:** nominal washer stack sits `-0.30 mm` recessed at the tail (`-1.10 mm` at the head), but worst-case tolerances can still stand proud. Tail must be **`<= +0.25 mm`** proud on bare flex joints and **MUST be flush or recessed (`<= 0.00 mm`)** on any fabric sleeve / covered joint; if over, swap for a shorter measured screw or reject. **No tape substitute; no improvised trimming as default.**",
        "5. **Conditional bare-fit fallback:** washer-free `18/14` (`67` solids) is for bare fit only with the same strict caliper/drag checks (no generic washer-free `16/12`).",
        "",
        "## Optional Middle-Finger Sleeve Pattern (Passive Hand Only — Not a Full-Hand Glove)",
        "- **Files (`optional/middle-sleeve/`):**",
        "  - [A4 1:1 pattern (`optional/middle-sleeve/passive_middle_p58_A4.pdf`)](optional/middle-sleeve/passive_middle_p58_A4.pdf)",
        "  - [US Letter 1:1 pattern (`optional/middle-sleeve/passive_middle_p58_LETTER.pdf`)](optional/middle-sleeve/passive_middle_p58_LETTER.pdf)",
        "  - [1:1 SVG (`optional/middle-sleeve/passive_middle_p58_1to1.svg`)](optional/middle-sleeve/passive_middle_p58_1to1.svg)",
        "- **Scale check first:** Print A4 or US Letter at 100 % and measure the `100.00 x 50.00 mm` scale box before cutting.",
        "- **Cold fitting only:** Close the 9h curved seam (`3.0 mm` right lap, `2.0 mm` cap margin, `3.0 mm` bottom hem, eased `+6.0 %` palmar tuck) and slip cold onto the passive middle finger (flexion tails MUST be `<= 0.00 mm` flush/recessed). **Never heat-press on PETG.**",
        "- **Do NOT swap with `form74`:** The separate dressing-form pattern leaves **8-60 % tip slack** on this passive hand. Middle finger only — full-hand glove is not qualified.",
        "",
        "## Clean Loose CAD (STLs & STEPs) & Integrity",
        "- `cad/stl/` holds all **23** active PETG hand STLs; `cad/step/` holds all **23** matching individual part STEPs.",
        "- `cad/gauge/gauge.stl` and `cad/gauge/gauge.step` hold the separate fit gauge.",
        "- [`cad/assembly.step`](cad/assembly.step) (23-body neutral hand) and [`cad/assembly_with_hardware.step`](cad/assembly_with_hardware.step) (82-body neutral hand + hardware) match [`cad/manifest.json`](cad/manifest.json) with relative paths intact.",
        "- **Integrity:** See [`MANIFEST.json`](MANIFEST.json) and [`SHA256SUMS`](SHA256SUMS) in this archive.",
        "",
    ]
    return "\n".join(lines)


def write_zip_member(zf: zipfile.ZipFile, arcname: str, data: bytes) -> None:
    info = zipfile.ZipInfo(arcname, date_time=FIXED_TIME)
    info.compress_type = zipfile.ZIP_DEFLATED
    info.external_attr = 0o644 << 16
    zf.writestr(info, data)


def create_pack(
    cache: Path,
    out_zip: Path,
    hand: Path | None = None,
    *,
    allow_outdated_size_check: bool = False,
) -> dict:
    cache = cache.resolve()
    hand = (hand or HERE.parent).resolve()
    out_zip = out_zip.resolve()
    members: dict[str, bytes] = {}
    manifest_req = []
    req_grams = 0.0
    req_secs = 0
    req_parts = 0

    for spec in REQUIRED_PLATES:
        src = cache / spec["rel"]
        if not src.is_file() or src.is_symlink():
            raise SystemExit(f"required source missing or symlink: {spec['rel']}")
        got = sha256(src)
        if got != spec["sha256"]:
            raise SystemExit(f"SHA-256 mismatch for {spec['rel']}: {got} != {spec['sha256']}")
        errors, _ = check.check_contents(src.parent, [src])
        if errors:
            raise SystemExit(f"safety check failed for {spec['rel']}: {errors}")
        rel_in_pack = f"required/{src.name}"
        members[rel_in_pack] = src.read_bytes()
        req_grams = round(req_grams + spec["grams"], 2)
        req_secs += spec["seconds"]
        req_parts += spec["hand_parts"]
        manifest_req.append({k: v for k, v in spec.items() if k != "rel"} | {"file": rel_in_pack})

    manifest_opt = []
    for spec in OPTIONAL_PLATES:
        src = cache / spec["rel"]
        if not src.is_file() or src.is_symlink():
            raise SystemExit(f"optional source missing or symlink: {spec['rel']}")
        got = sha256(src)
        if got != spec["sha256"]:
            raise SystemExit(f"SHA-256 mismatch for {spec['rel']}: {got} != {spec['sha256']}")
        errors, _ = check.check_contents(src.parent, [src])
        if errors:
            raise SystemExit(f"safety check failed for {spec['rel']}: {errors}")
        rel_in_pack = f"optional/{src.name}"
        members[rel_in_pack] = src.read_bytes()
        manifest_opt.append({k: v for k, v in spec.items() if k != "rel"} | {"file": rel_in_pack})

    manifest_guides = []
    for spec in GUIDE_PDFS:
        src = cache / spec["rel"]
        if not src.is_file() or src.is_symlink():
            raise SystemExit(f"guide PDF missing or symlink: {spec['rel']}")
        got = sha256(src)
        if got != spec["sha256"]:
            raise SystemExit(f"SHA-256 mismatch for {spec['rel']}: {got} != {spec['sha256']}")
        errors, _ = check.check_contents(src.parent, [src])
        if errors:
            raise SystemExit(f"safety check failed for {spec['rel']}: {errors}")
        rel_in_pack = f"guides/{src.name}"
        members[rel_in_pack] = src.read_bytes()
        manifest_guides.append({"title": spec["title"], "file": rel_in_pack, "sha256": spec["sha256"]})

    manifest_size = []
    outdated_size_sheets: list[str] = []
    for spec in SIZE_CHECK_PDFS:
        src = hand / spec["rel"]
        if not src.is_file() or src.is_symlink():
            raise SystemExit(f"size-check PDF missing or symlink: {spec['rel']}")
        got = sha256(src)
        if got != spec["sha256"]:
            raise SystemExit(f"SHA-256 mismatch for {spec['rel']}: {got} != {spec['sha256']}")
        if got in OUTDATED_SIZE_CHECK_P4_SHA256:
            if not allow_outdated_size_check:
                raise SystemExit(
                    f"refusing final pack with {OUTDATED_SIZE_CHECK_P4_SHA256[got]} "
                    f"(pass --allow-internal-review only for internal review)"
                )
            outdated_size_sheets.append(spec["rel"])
        errors, _ = check.check_contents(src.parent, [src])
        if errors:
            raise SystemExit(f"safety check failed for {spec['rel']}: {errors}")
        rel_in_pack = f"size-check/{src.name}"
        members[rel_in_pack] = src.read_bytes()
        manifest_size.append({"title": spec["title"], "file": rel_in_pack, "sha256": spec["sha256"]})

    manifest_sleeve = []
    for spec in OPTIONAL_SLEEVE_FILES:
        src = cache / spec["rel"]
        if not src.is_file() or src.is_symlink():
            raise SystemExit(f"optional sleeve file missing or symlink: {spec['rel']}")
        got = sha256(src)
        if got != spec["sha256"]:
            raise SystemExit(f"SHA-256 mismatch for {spec['rel']}: {got} != {spec['sha256']}")
        errors, _ = check.check_contents(src.parent, [src])
        if errors:
            raise SystemExit(f"safety check failed for {spec['rel']}: {errors}")
        rel_in_pack = f"optional/middle-sleeve/{src.name}"
        members[rel_in_pack] = src.read_bytes()
        manifest_sleeve.append({"title": spec["title"], "file": rel_in_pack, "sha256": spec["sha256"]})

    # Clean 23 hand STLs + 23 hand STEPs + separate gauge STL/STEP + 23/82 assembly STEPs + manifest from passbuild125/assets
    pb_root = cache / "passbuild125/assets"
    pb_manifest = pb_root / "manifest.json"
    if not pb_manifest.is_file() or sha256(pb_manifest) != PASSBUILD_MANIFEST_SHA256:
        raise SystemExit("passbuild125/assets/manifest.json missing or hash mismatch")
    members["cad/manifest.json"] = pb_manifest.read_bytes()
    pb_stls = sorted((pb_root / "stl").glob("*.stl"), key=lambda p: p.name)
    if len(pb_stls) != 23:
        raise SystemExit(f"expected 23 STLs in passbuild125/assets/stl, got {len(pb_stls)}")
    for stl in pb_stls:
        members[f"cad/stl/{stl.name}"] = stl.read_bytes()
    pb_steps = sorted((pb_root / "step").glob("*.step"), key=lambda p: p.name)
    if len(pb_steps) != 23:
        raise SystemExit(f"expected 23 STEPs in passbuild125/assets/step, got {len(pb_steps)}")
    for step in pb_steps:
        members[f"cad/step/{step.name}"] = step.read_bytes()
    for rel_cad in ("gauge/gauge.stl", "gauge/gauge.step", "assembly.step", "assembly_with_hardware.step"):
        src_cad = pb_root / rel_cad
        if not src_cad.is_file() or src_cad.is_symlink():
            raise SystemExit(f"passbuild125/assets/{rel_cad} missing or symlink")
        members[f"cad/{rel_cad}"] = src_cad.read_bytes()

    req_time = fmt_seconds(req_secs)
    readme = render_readme(req_grams, req_time, req_parts, list(OPTIONAL_PLATES))
    members["README.md"] = readme.encode("utf-8")

    manifest = {
        "schema": SCHEMA,
        "edition": "v25 — p58 (poses62) — INTERNAL REVIEW ONLY" if outdated_size_sheets else "v25 — p58 (poses62)",
        "root": ROOT_NAME,
        "internal_review_only": bool(outdated_size_sheets),
        "release_ready": not outdated_size_sheets,
        "outdated_size_check_sheets": outdated_size_sheets,
        "required_plates_count": len(manifest_req),
        "required_hand_parts": req_parts,
        "required_gauges": 1,
        "required_hardware_solids": 59,
        "required_total_solids": req_parts + 59,
        "required_total_grams": req_grams,
        "required_total_time": req_time,
        "required_total_seconds": req_secs,
        "optional_plates_count": len(manifest_opt),
        "guides_count": len(manifest_guides),
        "size_check_count": len(manifest_size),
        "optional_sleeve_count": len(manifest_sleeve),
        "cad_stl_count": len(pb_stls),
        "cad_step_count": len(pb_steps),
        "cad_gauge_count": 1,
        "cad_gauge_step_count": 1,
        "cad_assembly_step_count": 2,
        "cad_manifest_sha256": PASSBUILD_MANIFEST_SHA256,
        "stand_included": True,
        "with_stand_total_grams": round(req_grams + 33.30, 2),
        "with_stand_total_time": fmt_seconds(req_secs + 4189),
        "with_stand_and_coupons_total_grams": round(req_grams + 33.30 + 9.45, 2),
        "with_stand_and_coupons_total_time": fmt_seconds(req_secs + 4189 + 1667),
        "hardware_bom": {
            "hardware_set": "revised-18-14-washer",
            "M3x18_socket_cap_screw": {"hand": 17, "with_stand": 17},
            "M3x14_socket_cap_screw": {"hand": 5, "with_stand": 5},
            "M3x12_socket_cap_screw_stand_only": {"hand": 0, "with_stand": 4},
            "DIN985_M3_nylon_locknut": {"hand": 22, "with_stand": 26},
            "DIN433_M3_small_washer_under_flex_heads": {"hand": 15, "with_stand": 15},
            "hex_key_2p5mm_long_arm": 1,
        },
        "size_check": manifest_size,
        "guides": manifest_guides,
        "optional_sleeve": manifest_sleeve,
        "required": manifest_req,
        "optional": manifest_opt,
    }
    members["MANIFEST.json"] = (json.dumps(manifest, indent=2) + "\n").encode("utf-8")

    sum_lines = []
    for rel in sorted(members):
        digest = hashlib.sha256(members[rel]).hexdigest()
        sum_lines.append(f"{digest}  {rel}")
    members["SHA256SUMS"] = ("\n".join(sum_lines) + "\n").encode("utf-8")

    out_zip.parent.mkdir(parents=True, exist_ok=True)
    tmp = out_zip.with_suffix(".zip.tmp")
    with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for rel in sorted(members):
            write_zip_member(zf, f"{ROOT_NAME}/{rel}", members[rel])
    tmp.replace(out_zip)
    return manifest


def verify_pack(zip_path: Path) -> list[str]:
    errors: list[str] = []
    zip_path = zip_path.resolve()
    if not zip_path.is_file():
        return [f"archive missing: {zip_path}"]

    with zipfile.ZipFile(zip_path, "r") as zf:
        infos = zf.infolist()
        for info in infos:
            name = info.filename
            if name.startswith("/") or ".." in Path(name).parts:
                errors.append(f"unsafe path in archive: {name}")
            if (info.external_attr >> 16) & 0o170000 == 0o120000:
                errors.append(f"symlink in archive: {name}")
            if not name.startswith(ROOT_NAME + "/"):
                errors.append(f"member outside {ROOT_NAME}/ root: {name}")
            if Path(name).suffix.lower() in (".gcode", ".gco", ".bgcode", ".nc"):
                errors.append(f"G-code in archive: {name}")
        if errors:
            return errors

        with tempfile.TemporaryDirectory() as td:
            root = Path(td) / ROOT_NAME
            zf.extractall(td)
            manifest_path = root / "MANIFEST.json"
            sums_path = root / "SHA256SUMS"
            readme_path = root / "README.md"
            for req_f in (manifest_path, sums_path, readme_path):
                if not req_f.is_file():
                    errors.append(f"missing {req_f.name}")
            if errors:
                return errors

            manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            if manifest.get("schema") != SCHEMA:
                errors.append(f"unexpected schema: {manifest.get('schema')}")

            # Verify SHA256SUMS
            listed: set[str] = set()
            for line in sums_path.read_text(encoding="utf-8").splitlines():
                if not line.strip():
                    continue
                expected, rel = line.split("  ", 1)
                listed.add(rel)
                target = root / rel
                if not target.is_file():
                    errors.append(f"missing file in SHA256SUMS: {rel}")
                elif sha256(target) != expected:
                    errors.append(f"checksum mismatch: {rel}")
            actual = {p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file() and p.name != "SHA256SUMS"}
            for extra in sorted(actual - listed):
                errors.append(f"file not listed in SHA256SUMS: {extra}")

            # Reject any swapped form74 or stale pre-v20 assets by name or digest anywhere in archive
            for p in root.rglob("*"):
                if not p.is_file():
                    continue
                if "middle_trial_p58" in p.name:
                    errors.append(f"swapped form74 pattern forbidden in passive pack: {p.name}")
                swapped = FORBIDDEN_SWAPPED_SHA256.get(sha256(p))
                if swapped:
                    errors.append(f"stale or swapped asset detected ({swapped}) in {p.relative_to(root).as_posix()}")

            # Verify every 3MF, guide PDF, size-check PDF, and optional sleeve file matches approved hash
            seen_3mfs: set[str] = set()
            for group in ("required", "optional", "guides", "size_check", "optional_sleeve"):
                for item in manifest.get(group, []):
                    rel = item["file"]
                    target = root / rel
                    if rel.endswith(".3mf"):
                        seen_3mfs.add(rel)
                    if not target.is_file():
                        errors.append(f"manifest file missing: {rel}")
                        continue
                    got = sha256(target)
                    if got != item["sha256"]:
                        errors.append(f"manifest hash mismatch for {rel}")
                    approved = APPROVED_SHA256.get(target.name)
                    if approved and got != approved:
                        errors.append(f"unapproved hash for {target.name}")
            for p in root.rglob("*.3mf"):
                rel = p.relative_to(root).as_posix()
                if rel not in seen_3mfs:
                    errors.append(f"unexpected 3MF not in manifest: {rel}")

            # Verify every CAD file referenced in cad/manifest.json resolves inside cad/ with matching SHA-256
            cad_mf_path = root / "cad/manifest.json"
            if cad_mf_path.is_file():
                cad_mf = json.loads(cad_mf_path.read_text(encoding="utf-8"))
                for part in cad_mf.get("parts", []):
                    for key, sha_key in (("stl", "stl_sha256"), ("step", "step_sha256")):
                        rel_cad = part.get(key)
                        if rel_cad:
                            target = root / "cad" / rel_cad
                            if not target.is_file():
                                errors.append(f"cad/manifest.json missing file: cad/{rel_cad}")
                            elif part.get(sha_key) and sha256(target) != part[sha_key]:
                                errors.append(f"cad/manifest.json hash mismatch: cad/{rel_cad}")
                for asm in (cad_mf.get("assemblies") or {}).values():
                    if isinstance(asm, dict) and asm.get("file"):
                        target = root / "cad" / asm["file"]
                        if not target.is_file():
                            errors.append(f"cad/manifest.json missing assembly: cad/{asm['file']}")
                        elif asm.get("sha256") and sha256(target) != asm["sha256"]:
                            errors.append(f"cad/manifest.json assembly hash mismatch: cad/{asm['file']}")

            # Verify README has zero external links and all local links resolve inside root
            readme = readme_path.read_text(encoding="utf-8")
            if FORBIDDEN_LINKS.search(readme):
                errors.append("README.md contains external URL or outside-zip path")
            if "sew108" in readme.lower():
                errors.append("README.md must not mention sew108")
            if "2-page" in readme.lower():
                errors.append("README.md still says 2-page instead of 3-sheet")
            for m in re.finditer(r"\[[^\]]+\]\(([^)]+)\)", readme):
                target_str = m.group(1).split("#")[0]
                if not target_str:
                    continue
                resolved = (root / target_str).resolve()
                if root.resolve() not in resolved.parents or not resolved.is_file():
                    errors.append(f"broken or external link in README.md: {target_str}")

            # Static safety scan (plater_name, private paths, G-code inside 3MFs)
            all_files = [p for p in root.rglob("*") if p.is_file()]
            c_errors, _ = check.check_contents(root, all_files)
            errors.extend(c_errors)
    return errors


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Create or verify Hand20-unpowered-v24.zip")
    sub = parser.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("create")
    c.add_argument("--cache", type=Path, required=True)
    c.add_argument("--hand", type=Path, default=HERE.parent)
    c.add_argument("--out", type=Path, required=True)
    c.add_argument("--allow-internal-review", action="store_true",
                   help="Allow outdated size-check p4 sheets for internal review builds only")
    v = sub.add_parser("verify")
    v.add_argument("zip_path", type=Path)
    args = parser.parse_args(argv)
    if args.cmd == "create":
        manifest = create_pack(
            args.cache,
            args.out,
            args.hand,
            allow_outdated_size_check=args.allow_internal_review,
        )
        print(
            f"created {args.out.name}: {manifest['required_plates_count']} required "
            f"({manifest['required_hand_parts']} parts + {manifest['required_hardware_solids']} hw = "
            f"{manifest['required_total_solids']} solids, {manifest['required_total_grams']:.2f} g, "
            f"{manifest['required_total_time']}), {manifest['optional_plates_count']} optional, "
            f"zip_sha256={sha256(args.out)}"
        )
        return 0
    errors = verify_pack(args.zip_path)
    if errors:
        for e in errors:
            print(f"ERROR: {e}")
        return 1
    print(f"verified OK: {args.zip_path.name} (sha256={sha256(args.zip_path)})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
