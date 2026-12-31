# HAND20 Contour Digit Metal & V3 Anatomical Half-Pointy Hard Tips — Engineering Report (v4.2: D2 Spread-Deflection Fan Relief)

**Date:** 2026-12-30  
**Scope:** Scoped v4.2 delivery resolving `combined26` defect `D2` (`c03` `ss045` `Ø0.45` strands vs. `carrier_body` AND `bridge_dorsal`/`bridge_palmar` behind the spread eyelet during spread deflection across all 4 digits). Preserves `delivery/`, `delivery_v3/`, `delivery_v4/`, and `delivery_v41/` untouched; zero hardcoded machine/user paths; zero tip styling changes pre-Opus. All results are CAD / B-Rep / FCL verified; **no hardware has been machined, printed, assembled, or load-tested**.

### v4.1 → v4.2 Resolution (`D2` Spread-Deflection Audit & Local Fan Relief)
1. **Independent B-Rep reproduction on v4.1 (`audit-v42/d2_repro_v41.json`):**
   - Confirmed `D2` is a **100% real solid interference** (NOT an FCL mesh artifact) behind the spread eyelet (`y < -25.9 mm`), affecting **all 4 digits** across spread ROM on both `carrier_body` and `bridge_dorsal`/`bridge_palmar`:
     - `index` (`spread = -16°..-7.5°`, incl. `graceful`, `fist`, `pinch_index`, `spread`): `carrier_body|strand_D` up to `0.0836 mm³` (`x ∈ [-5.84, -3.64], y ∈ [-32.2, -26.5], z ∈ [8.44, 8.60]`); `bridge_dorsal|strand_D` up to `0.1468 mm³` at `-16°`.
     - `middle` (`spread = -9°..+9°`, incl. `neutral` slope dip `z = 8.339 < 8.375`): `carrier_body|strand_D` up to `0.1249 mm³` at `-4.5°` (`0.1062 mm³` in `fist`); `bridge_dorsal|strand_D` `0.0050 mm³` at `-9°`.
     - `ring` (`spread = -6°`): `carrier_body|strand_D` `0.0142 mm³`.
     - `little` (`spread = -3°..+18°`, incl. `graceful`, `fist`, `spread`): `carrier_body|strand_P` up to `0.1991 mm³` at `+18°` (`0.1316 mm³` in `spread`); `bridge_dorsal|strand_D` `0.4649 mm³` and `bridge_palmar|strand_P` `0.1016 mm³` at `+18°`.
2. **Constrained local relief (`_spread_fan_cut` in `metal.py`):**
   - Transforms the actual `LAYOUT['wires_palm']` dorsal/palmar segments into the native carrier frame across each digit's full spread ROM `[lo, hi]` (buffered by `0.58 mm` = `0.225` wire radius + `0.355` air), clipped strictly behind the spread eyelet (`y <= -25.85 mm`).
   - On `carrier_body`: shallow `|Z| >= 8.10 mm` fan pocket (`3.3–13.8 mm³` removed), preserving full motor barrel wall, ear shoulder, eyelet pocket, and bridge key slot.
   - On `bridge_dorsal`/`bridge_palmar`: constrained `|Z| ∈ [7.60, 9.65]` fan pocket (`1.0–5.0 mm³` removed), staying strictly below `cap_blk` (`|Z| >= 9.9 mm`), leaving the `Ø6` spread journal, both M1.6 foot screws, and the dorsal rod pin 100% uncut.
3. **Exact B-Rep verification on v4.2 (`audit-v42/d2_verified_v42.json`):**
   - **`clashes(>1e-4 mm³) = {}`** across **ALL 4 digits** × **5 named poses** (`neutral`, `graceful`, `fist`, `pinch_index`, `spread`) × **complete spread ROM extremes** (`-16°..+6°` index, `-9°..+9°` middle, `-6°..+12°` ring, `-3°..+18°` little) for `carrier_body`, `bridge_dorsal`, AND `bridge_palmar`!
   - All modified parts remain single watertight valid B-Rep solids (`valid = True, solids = 1`) with zero thin webs or dangling hardware.

### v4 → v4.1 Resolution (Exact Root Cause & Fix)
1. **Root cause of `0.0606 mm³` graze:** The legacy rectangular `back` anchor shelf in `shoes()` (`y = sh - 3.2..sh = 13.57..16.77 mm`, flat top `|Z| = 8.05 mm`) protruded into the sloping `ss045` wire (`|Z_bottom| = 7.862 mm` at `y = 13.57 mm`, entering tangentially at `y = 16.507 mm`).
2. **Tangent blend & machining fit:** Shortened `yb` to `sh - 1.6` (`15.17 mm`) and clipped `back` and `tang_join` strictly inside the analytical `R = 5.275` shoe cylinder (`|Z| = 8.425` crest). The entire shoe top is now ONE continuous `R5.275` cylindrical tangent ramp (`y = 15.17..18.32 mm`), directly side-millable or 3-axis profiled with a standard `Ø2–Ø3` end/ball mill while staying anchored into both the ear shoulder and `-X` side tang (`solids = 1`).
3. **Exact swept-arc wire verification (nominal & `0.05 mm` worn groove):**
   - Nominal `Ø0.45` wire (`R5.5` centre): **`0.000000 mm³`** overlap with `proximal_body`; clearances: `pip_ear_screw_2 = 0.130 mm`, `pip_ear_screw_3 = 0.139 mm`, `pip_cap = 0.282 mm`.
   - Worn `0.05 mm` groove (`R5.45` centre, matching T2 wear gate): **`0.089 mm`** to `pip_ear_screw_2`, **`0.098 mm`** to `pip_ear_screw_3`, **`0.239 mm`** to `pip_cap` — clear through full wear life.
4. **Zero static overlaps across ALL 4 fingers (`index`, `middle`, `ring`, `little`: `overlaps = {}`):** Moved `tip_screw` `+0.55 mm` distally to `Y_SPLIT + 1.55 = 17.75 mm` (tenon `16.0..18.6 mm`), clearing the `Y_SPLIT = 16.20 mm` fork face completely.
5. **All prior v4 checks carried & passed:** `invalid = []` on all 64 parts × 4 fingers + `thumb_ip_tip_v3`; `glove-v3` `palmar_block = 0.00 mm`; `cable26` c0.3 `overlaps = {}` and `r = 1.80 mm` `+X` hex driver `0.000 mm³`; dynamic sweeps (`MCP 1.678/0.519`, `PIP 0.452/0.446`, `DIP 0.300 mm`); 9 named poses incl. `curl` (`1.643 mm`) and `graceful` (`3.299 mm`).

---

## 1. V3 Anatomical Half-Pointy Hard Tip Architecture & Manufacturing Split

- **Material & Manufacturing Split:**
  - **`distal_fork` (7075-T6 CNC, `y = 0..16.2 mm`):** Carries the DIP axle (`Ø3 g6`), `-X` anchor wheel (`X = -7.6..-5.7 mm, R = 7.2 mm`, dorsal exit `36°`, palmar stop `120°`), internal `R = 4.0 mm` 90° grooved guide post, transverse tension slider tunnel (`3.2 mm` stroke), recessed `+X` side retainer plate seat (`X = 4.5..5.7 mm, Y = 8.55..16.10 mm, Z = -3.41..3.30 mm`, two `M1.2` taps, `M1.6` draw screw `X_max = 6.95 mm`), and a dorsal-biased keyed tenon (`x = -1.8..1.8, y = 16.0..18.2, z = -0.4..+2.8`). Keeping all cable loads (`54 N` rated / `120 N` stall) inside 7075-T6 eliminates plastic creep and thread pull-out.
  - **`distal_tip` (PA12-MJF or PETG-CF, `y = 16.2..L3 - 0.65 mm`):** `C1`-continuous anatomical half-pointy distal cap (`~0.6–0.9 g`) retained by one recessed `+X` `M1.6` countersunk side screw at `(y = 17.2, z = +1.2)` — leaving both dorsal nail bed and palmar tactile pulp 100% unbroken and removable without disturbing the c0.2 tensioner.
  - **`thumb_ip_tip_v3` (PA12-MJF or PETG-CF, `y = 12.9..27.75 mm`):** Single watertight half-pointy anatomical thumb tip (`1452 mm³`, `1.47 g`) sliding directly onto the unchanged s0.2 `thumb_ip_blade` (`_BLADE_X = (-4.3, 5.1)`, `_BLADE_Z = (-2.4, 0.8)`, `y <= 19.8`) with the existing `2× M2×5` top screws (`(-2.4, 17.0)` and `(3.2, 17.0)`, `Z_seat = 2.60`).
- **Profile Geometry (Reference-Guided):**
  - **Side elevation:** Near-straight subtly arched flattened dorsal nail bed (`n_d = 2.35 → 2.0`) sweeping forward to a thin smooth radiused distal lip biased near the dorsal nail (`z_apex = +2.80 mm` index/middle/ring, `+2.30 mm` little, `+2.60 mm` thumb); full proximal palmar pulp peeling smoothly upward in an asymmetric convex arc.
  - **Plan silhouette:** Gently tapered softly rounded oval with subtle anatomical lateral lean per digit (`index -0.25`, `middle 0.0`, `ring +0.25`, `little -0.30`, `thumb +0.35 mm` local), zero rectangular ends or cones.

---

## 2. Verification Summary

### 2.1 Solid Validity & Static B-Rep Check (All 4 Fingers + Thumb)
- All 64 parts per finger + `thumb_ip_tip_v3` are valid single watertight solids (`invalid_or_split = []`).
- Total metal mass per finger: `index 43.80 g`, `middle 45.26 g`, `ring 43.89 g`, `little 39.91 g`; `thumb_ip_tip_v3` = `1.47 g` (PA12-MJF).
- Little `proximal_body|wire_proximal` shoe graze reduced from `0.0031 → 0.0013 mm³` (analytical R5.5 shoe tangent); `0.24 mm³` on `distal_fork|tip_screw` is nominal M1.6 thread engagement inside the tenon tap.

### 2.2 Released Glove V3 Hard-Tip Profile Limits (`hard_tip_profile_limits.json`)
Zero palmar blocking (`block = 0.000 mm`) across every station on all digits:

| Digit | `L3` (mm) | V3 Hard Apex `(y, z)` | Min Palmar Margin | Max Palmar Block | Min Dorsal Margin | Min Width Margin |
|---|---:|---|---:|---:|---:|---:|
| `index` | 24.61 | `(23.96, +2.80)` | **+1.38 mm** | **0.00 mm** | **+1.43 mm** | **+0.12 mm** |
| `little` | 21.45 | `(20.80, +2.30)` | **+1.67 mm** | **0.00 mm** | **+1.55 mm** | **+0.23 mm** |
| `thumb` | 28.40 | `(27.75, +2.60)` | **+2.82 mm** | **0.00 mm** | **+3.11 mm** | **+0.72 mm** |

### 2.3 Quantitative Comparison vs. Frozen Slim `approved_curves.json` (Scaled per Digit)
Preserved V3 hard-tip profile compared against uniformly scaled `precision25/approved/approved_curves.json` (`middle L3 = 26.187 mm`, `hard_apex = (24.19, +3.20)`, `outer_apex = (26.19, +4.00)`):

| Digit | Scale (`L3/26.187`) | V3 Hard Apex | Scaled Approved Hard Apex | RMS `Δz_dorsal` vs Hard | RMS `Δz_palmar` vs Hard | Min Clear to Scaled Approved Outer (Dorsal / Palmar) |
|---|---:|---|---|---:|---:|---|
| `index` | 0.940 | `(23.96, +2.80)` | `(22.73, +3.01)` | 0.88 mm | 0.72 mm | **+0.75 / +0.47 mm** |
| `middle` | 1.000 | `(25.54, +2.80)` | `(24.19, +3.20)` | 0.61 mm | 0.89 mm | **+1.10 / +0.30 mm** |
| `ring` | 0.911 | `(23.21, +2.80)` | `(22.04, +2.92)` | 1.02 mm | 0.65 mm | **+0.58 / +0.55 mm** |
| `little` | 0.819 | `(20.80, +2.30)` | `(19.81, +2.62)` | 1.33 mm | 0.90 mm | **+0.09 / +0.17 mm** |

*Note for final sculpt:* V3 stays strictly inside the scaled approved outer envelope on all 4 digits. Because Contour's `R = 7.2 mm` DIP anchor wheel and c0.2 side bay have fixed height on `little`, uniform `0.819×` Z scaling of `approved_curves.json` leaves only `+0.09 mm` dorsal margin on `little` — Contour `little` should scale length (`Y`) by `0.819×` while keeping proximal `Z` matched to the DIP fork (`±5.8 mm`).

### 2.4 Peer Cable c0.2 Interface, Dynamic Sweeps & Whole-Hand Poses
- **Cable c0.2 (`lip_mcp`, `keeper_pip`, `eyelet_D/P`, `side_plate`, `slider`, `tension_screw`):** **Zero overlaps (`{}`)** on both `index` and `little`; `mcp_cap` dorsal lip ear updated to `y = -4.0..0, z_top = r + 2.15` with exact `M1.6` clearance bore at `lip_hole` (`(-2.49, 10.35)` index/middle/ring; `(-1.65, 6.85)` little); `+X` hex driver access unobstructed (`0.000 mm³`) for both c0.2 tension screw and tip retention screw.
- **Dynamic flexion sweeps (FCL, moving vs. fixed):** `index/middle/ring` `MCP 1.678 mm`, `PIP 0.452 mm`, `DIP 0.300 mm`; `little` `MCP 0.519 mm`, `PIP 0.446 mm`, `DIP 0.300 mm`.
- **Whole-hand named poses (min inter-digit clearance):** `neutral 2.500`, `rest 2.105`, `open 3.235`, `spread 2.793`, **`curl 1.643`**, **`graceful 3.299`**, `fist 1.354`, `pinch_index 2.500`, `pinch_little 1.565 mm`.

---

## 3. Explicit Peer Interface Datums (Published for Layout, Cable & Glove Owners)
- `distal_fork` / `distal_tip` split plane: `Y_SPLIT = 16.20 mm` (DIP frame); tenon `X ∈ [-1.8, +1.8]`, `Y ∈ [16.0, 18.2]`, `Z ∈ [-0.4, +2.8]`; tip retention screw `+X` M1.6 csk at `(Y = 17.20, Z = +1.20)`.
- `mcp_cap` dorsal lip mounting hole (c0.2): `Ø1.70` through wire-side cheek ear (`X = -9.5..-8.3`) at `(Y = -2.49, Z = +10.35)` (`index/middle/ring`) and `(Y = -1.65, Z = +6.85)` (`little`); strictly dorsal-only, zero palmar exit protrusion.
- `pip_cap` dorsal keeper hole (c0.2): `Ø1.02` at `(Y = -1.00, Z = +(r_pip + 0.95))`.
- `thumb_ip_tip_v3`: unchanged s0.2 blade slot `X ∈ [-4.5, +5.3], Y ∈ [12.9, 20.0], Z ∈ [-2.55, +0.85]`, existing `2× M2×5` screws at `(-2.4, 17.0)` and `(3.2, 17.0)`, `Z_seat = 2.60`.

---

## 4. Portable Usage (No Hardcoded Paths)

```bash
export CONTOUR_ROOT=/path/to/contour
export PYTHON_BIN=/path/to/venv/bin/python
export ONE_THREAD_PY=/path/to/one_thread.py
export METAL_CACHE=/path/to/cache
export METAL_BULK=/path/to/output_dir

./fast_check.sh verify /path/to/verification_v3_summary.json
./fast_check.sh export
```
