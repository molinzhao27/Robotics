# Thumb C1 Twin-Strip Adhesive Alignment Aid (`qualification/thumb_stencil`)

> **HOLD — UNPOWERED PRECISION-CUT LAB TRIAL ONLY. No adhesives selected, no hardware/retention claims. Never trim or place by eye.**

## Selected Trial Strip Dimensions (Replacing `8.60×1.05` & `6.00×0.75`)
- **`P4a` (proximal):** **`8.60 × 0.85 mm`** (`7.31 mm²` nom / `6.84 mm²` min at `-0.05 mm` cut) centered at `(+0.40, 13.625)` → `Y ∈ [13.200, 14.050]`.
- **`P4b` (distal):** **`5.20 × 0.55 mm`** (`2.86 mm²` nom / `2.58 mm²` min at `-0.05 mm` cut) centered at `(+0.40, 21.100)` → `Y ∈ [20.825, 21.375]`.
- **Combined:** `10.17 mm²` nominal (`9.42 mm²` min undersize), **`6.775 mm`** edge-to-edge dry screw band (`Y ∈ [14.35, 20.55]` completely clear in 2D).
- **2D Geometric Evidence (`stack181`):** Under calibrated `±0.15 mm XY`, `±1.0°` about common peg/distal datums, and `+0.05 mm` overall cut growth, continuous minimum both-edges margin is **`+0.0481 mm`** (`P4a`, BRep `100.0%` in-band, `gap_max = 0.147 mm`) and **`+0.0536 mm`** (`P4b`, BRep `94.5%` in-band, `gap_max = 0.144 mm`).

## Architecture (Exact Printable Fixture Preserved Unchanged vs `stencil178`)
1. **`thumb_stencil_cradle_bed.stl`** (Kobra X `0.4 mm` PETG, upright, support-free; Linux-sliced in `print-review178` — inspect the single `0.8 mm` bridge before dry fit).
2. **`thumb_stencil_pin_bridge_bed.stl`** (Kobra X `0.4 mm` PETG, flat top on bed, `0.0 mm²` overhang `> 50°`; pre-screw mode only).
3. **`thumb_stencil_mask_1to1.{svg,pdf,dxf}`** (replaceable `0.10–0.20 mm` 2D mask insert with `100.00 mm X` + `50.00 mm Y` fiducials, `100% SCALE — NO FIT-TO-PAGE`).

## Reconciled Caliper Calibration Checks (Peg Center `Y = 17.00 mm`)
- **Peg pitch:** `19.00 ± 0.10 mm` (`(-9.10, 17.00)` to `(+9.90, 17.00)`).
- **Peg center to flat inner distal window wall (`Y = 21.75`):** **`4.75 ± 0.10 mm`**.
- **Peg center to flat outer distal cradle face (`Y = 25.40`):** **`8.40 ± 0.10 mm`** *(easiest caliper feature)*.
- **Peg center to curved inner nose-pocket edge (`Z = 3.42`):** `5.14 mm` (`Y = 22.14`).
- **Peg center to bare `thumb_ip_tip` nose apex (`Z ≈ 0`, `Y = 23.40`):** `6.40 mm`. *(Reconciles earlier `6.55 mm` nominal paper value at `Z ≈ 0`.)*

## Unproven Secondary Factors & Mandatory Gate
- **Uncalibrated FAILS** (`±0.40 mm / ±1.64°`). Always inspect bare printed parts and dry fit on `thumb_ip_tip` before any material.
- **Untested / HOLD:** adhesive cold-flow & squeeze-out under pressure, mask compliance, liner transfer stretch, `0.55 mm` sub-mm cutting repeatability, and empirical peel/shear strength.

## Usage
```bash
PYTHONPATH=".:$FCL_OVERLAY" python -m qualification.thumb_stencil.jig --out /path/to/out
pytest -q qualification/thumb_stencil/test_thumb_stencil.py
```
