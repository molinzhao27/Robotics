# `verification/skin_material` — Slim Cover Shell-Volume & Material-Burden Audit (v3)

First-party, fail-closed arithmetic and manifest/CAD verification for HAND20 Slim exterior covers (`slim.balanced`, `slim.organic`, `slim.mechanical`) and future/Opus cover releases.

> **Scope & Honesty Notice:** Previous `material76` outputs are obsolete pending geometry freeze. **No physical print, cast, peel, stretch, or `ASTM D1894` friction validation is claimed.** Do not mix obsolete Plate volumes with current Pearl/Seam strict manifests.

---

## 1. Strict Separation from Bare Hand & Harness

- **Bare wired mechanism (`slim/loads/README.md`):** **`844.5035 g`** (357 massed parts; 55 omitted reference envelopes).
- **Unmodeled wire harness:** **`+9–16 g`** (100 wires, `4.196 m` drawn length).
- **Cover incremental burden:** Strictly cover parts + incremental consumables + **incremental fastener delta only**:
  - **Plate:** `4 × ISO 14581 M2×8` **replace** bare `4 × M2×6` (`+0.20 g` delta); `2 × M2×6` palmar screws are reused unchanged (`+0.00 g`).
  - **Seam & Pearl:** `2 × M2×6` cuff screws are reused unchanged (`+0.00 g`).

---

## 2. Three Distinct Thickness Metrics (Do Not Conflate)

1. **Equivalent thickness (`2V/A`):** Geometric mean wall proxy of a closed solid (`equiv_thickness_2v_over_a_mm`). On thin double-sided sheets/nails, edge/rim area increases `A`, so `2V/A` slightly understates true normal face-to-face thickness.
2. **Actual geometric thickness:** Normal face-to-face thickness in CAD (Seam `0.60/0.40 mm` knit wall; Pearl `0.35–0.95 mm` skin; `0.14 mm` proud nail crown).
3. **Supplied film thickness:** Commercial sheet/film gauge (`0.14 mm` film spec on Seam; nominal thin-film nails on Seam/Pearl are designed as **formed film from `hand20` qualified templates over Kobra-printed forms, NOT `0.4 mm` FDM prints**).

---

## 3. Authoritative Material Classifications (Fail-Closed by Released Material + Section)

| Cover / Component | Authoritative Material & Process | Accounting Rule (Zero Double-Count) | Primary Internal Source |
|---|---|---|---|
| `organic_cuff` / `balanced_cuff` (`slim.assembly`) | **Openable `White PETG` collar** | Volume × `1.23 g/cm³` (`0.85–1.00` fill) + unmodeled `1 mm` cord & inner skirt (`0.30–0.65 g`). **Fails closed** on unfamiliar/missing material. | `qualification/cuff_release`, `gloves/{balanced,organic}/README.md` |
| `organic_cuff` / `balanced_cuff` (historical direct `build()`) | **Closed `TPU 95A` fit-up ring** | Volume × `1.15–1.21 g/cm³` (`0.85–1.00` fill), flagged as historical fit-up ring. | `gloves/{balanced,organic}/README.md` |
| `plate_thumb_ip_shell` | **TPU 95A** (soft cap, **NOT PETG**) | Volume × `1.15–1.21 g/cm³` (`0.85–1.00` fill); **fails closed** if PETG. | `slim/mechanical_digits.py:L759`, `slim/docs/mechanical_digits.md` |
| `plate_*_dip_cup` (×4) | **Cast 40–60A elastomer** (primary); **TPU 95A alternative unqualified** | Volume × `1.07–1.15 g/cm³`; flags TPU 95A as unqualified. | `slim/mechanical_digits.py:L587`, `slim/docs/mechanical_digits.md` |
| `plate_*_nail` (×5) | **Satin warm-white PETG** + `0.14 mm` undernail PSA | Volume × `1.23 g/cm³` + `3M 9731` undernail area. | `slim/mechanical_shell.py`, `glove.md:S12` |
| `organic_nail_*` / `balanced_*_nail` (×5) | **Formed thin satin film** (`PC/PETG/PET` `1.20–1.38 g/cm³`) | Formed from qualified templates over Kobra-printed forms (not `0.4 mm` FDM). | `masses.py`, `gloves/{balanced,organic}/README.md` |
| `balanced_glove` (Seam) | **Uncoated vapor-permeable PA/EA knit** (`164–213 g/m²`) + `0.14 mm` film spec | One-sided area × ease (`0.94 × 0.97`) × GSM; **never** bulk-fill `30.96 mL`. | `glove.md:S15,S16,S12`, `gloves/balanced/patterns.py` |
| `organic_skin` (Pearl) | **Shore 10A Pt-silicone dip on `≤0.25 mm` seamless knit liner** | Liner shares hollow shell volume (`20–40%` displacement); **never** double-count. | `glove.md:S04,S06`, `gloves/organic/README.md` |

---

## 4. Portable CLI & Negative-Control Tests

```bash
# Fast fail-closed unit & negative-control tests (no heavy CAD)
pytest -q verification/skin_material/test_skin_material.py

# Exact calculation from strict validated final release manifests (hand20.export.v1, errors==[])
PYTHONPATH="<fcl-overlay>:." nice -n 15 python -B <one_thread.py> \
    verification/skin_material/audit.py --out-dir <staging_dir> --prefix p58 \
    --expected-skeleton-sha256 7961ee5f7b875663d47a39857923bca81b5372099cf9186e1db341f5da328f18 \
    --manifest pearl=/path/to/organic/manifest.json \
    --manifest seam=/path/to/balanced/manifest.json
```
