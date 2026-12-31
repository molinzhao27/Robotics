# HAND20 Slim Option-C — Exact Production-Cup Split-Mold Tooling

**Status:** Unvalidated unpowered cold bench casting trial only. No motor contact, curing, bonding, mechanical retention, or hardware approval claims.

## Current R120 L8 scope

The working hand takes 412 unchanged bare parts and four cast cups directly from the 443-part Plate export. This bench tooling is separate from the hand assembler. The lifted right thumb has −120° roll and +8° seat cant. Its pad comes from the bare hand. The tooling covers only the four fingers.

Run this check from the HAND20 directory with the complete neutral exports. It reads the real STL bounds in each DIP frame, replays the assembler’s parent and working checks, and reports the analytical mold wall limits.

```sh
python -m qualification.production_tip.lineage \
  --bare "$BARE_NEUTRAL" --plate "$PLATE_NEUTRAL" --working "$WORKING_NEUTRAL"
```

The check requires the exact export identities in [lineage.py](lineage.py), including the working proof, meshes, STEP and GLB files. It verifies the live Plate source table and solved wire stamp `0ba8aacb2a20a409`. It also checks the motion guard, waypoints and contact inputs. These checks confer no motion clearance, material qualification or physical approval.

| Active input | Required value |
|---|---|
| Profile file SHA-256 | `065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5` |
| Canonical skeleton SHA-256 | `f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e` |
| L3 in mm | index 28.110, middle 29.687, ring 27.607, little 25.455 |

The archived `cast224` and `cast235` reviews retain their original identities. The earlier profile `ece28c7a…` and skeleton `f9616ce1…` are stale inputs here. The recipe identifier ending in `224` records its origin. New runs carry an independent R120 L8 method and source record. No command below updates kit 10c or any approved print project.

## Bench tooling

The live seat comes from `slim/mechanical_digits.py` with 0.15 mm slip, 0.25 mm capture bead and the closed nail bed. The shared block has four M3 clamps, four locating cones and a keyed mandrel. The neutral check above does not perform the independent mold checks below.

```sh
# Use separate, empty staging directories for each run.
python qualification/production_tip/run_collection.py --out "$NEW_BENCH" --digits middle,index,ring
python qualification/production_tip/run_collection.py --out "$NEW_CHECK" --digits little --no-transfer
```

Nominal little geometry remains part of the hand. Its superseded mold is blocked from transfer. The separate right-little A2 experiment cuts a relief into the casting. A match to the working manifest identifies the unrelieved starting cup only. Each transfer needs current source and build records, matching STEP and STL digests, and every verification gate to pass.

## Verification Gates (Per Digit)
- Fail-closed Option-C profile, skeleton, and `LONG_L3` length checks
- Void-to-void PETG wall `>= 1.25 mm` everywhere
- Independent STEP BRep valid + watertight STL + `vol_diff < 0.8%` + `zmin = 0`
- Exact cast-void vs live nominal cup BRep parity: `genus = 0`, `vol_diff <= 1.0%`, `sym_p99 <= 0.025 mm`, `sym_max <= 0.045 mm`
- FCL zero-interference assembled registration (`>= 0.08 mm` mandrel clearance on both halves, `0.02 mm` cone check)
- Projected powered seat floor `>= 0.50 mm`, exact mandrel floor `>= 0.40 mm`, cuticle bridge `>= 1.00 mm`
- Support-free Kobra X `0.40 mm` PETG orientation (`non_bead_oh <= 2.0 mm²`, `bead_oh <= 15.0 mm²`, `mold_halves <= 10.0 mm²`, `3` watertight plate components with `>= 7.5 mm` gaps)
- Independent `0.40 mm` nozzle morphological thin-wall audit across all `z_bed` slices (`0` knife-edge hits `< 0.36 mm` wide / `>= 0.06 mm²` on both mold halves)

## Additive Option-C Right Little Cup A2 Relief Tooling (`little_relief.py`)

Preserves all four stock Option-C molds, pins, and `prod_c_little_mandrel` unchanged while adding a dedicated net-shaped split-mold pair for the removable A2 radial-cheek crescent relief (`R = 9.65 mm`, `X ∈ [-12.0, -3.5]`, `Z ∈ [-10.0, +6.2]`, `1.4 mm` blend fillet) on the **right-hand little digit only**.

The optional `--working-manifest` must point into a complete, pinned working-hand export. An optional `--ref-a2-step` adds a comparison against the separate A2 sample.

```sh
python qualification/production_tip/little_relief.py \
  --out "$NEW_A2" --working-manifest "$WORKING_NEUTRAL/manifest.json"
```

### Historical A2 trial notes

The following nominal dimensions and slicer results are attributed to the archived A2 study. They do not qualify the current hand or authorize a cast.

- **Exact pair choice & mixing clarification (`print-review236`):**
  - **Original test sequence:** The study specified the matched **3-piece A2 kit first** (`prod_c_R_little_A2_{mandrel,mold_pos,mold_neg}`; `prod_c_L_little_A2_*` is reserved separately).
  - **Optional negative-only spare:** Because `print-review236` verified `0.0000 mm` mandrel parity and `0.0104 mm` `mold_pos` parity against `cast224` stock little, owners who already have specifically verified `cast224` little `mold_pos` + `mandrel` may print ONLY **`prod_c_R_little_A2_mold_neg`** after verifying genuine physical fit. **Old stock `mold_neg` is NEVER OK with A2** (retire/mark out old stock `mold_neg`; never mix left/right).
- **Unchanged mandrel:** `prod_c_R_little_A2_mandrel` (`2966.91 mm³`) is geometrically identical (`0.00 mm³` diff) to stock `prod_c_little_mandrel` and is directly reusable without modification.
- **Elastomer, allowance & trim (`Shore A40`, `±0.20 mm`):** Intended for **Shore A40** (`40–60A` primary) cast elastomer only (TPU 95A unqualified). Trim palmar gate stub (`Y = 12.8 mm`, runner `z = -12.2 mm`) and dorsal cuticle bleeder cleanly within **`±0.20 mm`**; keep the `0.25 mm` capture bead groove (`Y = 12.85..13.65`) and dorsal proximal lip (`Z = +5.85 mm`) completely flash-free.
- **Thin-lip & flexible-release limitations:**
  - The A2 cylindrical boss (`R = 9.65 mm`) has `0°` draft and withdraws cleanly along `-X`, whereas the inherited stock palmar-cheek wrap reaches `n_x = -0.684` and relies on **Shore A40 elastic flex** for demolding.
  - Dorsal proximal lip clearance to `little_pip_link` at `DIP = 75°` is `0.510 mm` nominal (`0.310 mm` net after `±0.20 mm` flash allowance).
  - Modified `mold_neg` has `0` thin-wall hits; actual Kobra X `0.12 mm` toolpaths in `print-review236` cleared stock `mold_pos` with `miss = 0`, `fl = 0`, `sup = 0`.
- **Physical retention/peel gate — full product NOT approved:** Cold bench casting tooling only (`research_only: true`, `no_certification: true`, `physical_casting_on_hold: true`). Physical casting, demold force, elastomer tear/retention/peel strength, and full product approval remain on **HOLD** pending physical bench trials.

## Companion `+0.10 mm` Bead Mandrel & Hard Fit Surrogate (`little_bead_mandrel.py`, `fittool237`)

The optional companion accepts a newly verified R120 L8 A2 directory. The legacy option name records the recipe origin. Do not feed it archived build records.

```sh
python qualification/production_tip/little_bead_mandrel.py --out "$NEW_GAUGE" --cast235-out "$NEW_A2"
```

### Historical fittool237 trial conditions

- **Stock A2 3-piece kit FIRST:** Always cast and measure with the nominal `0.25 mm` baseline mandrel (`prod_c_R_little_A2_mandrel`) first. Deploy companion **`prod_c_R_little_A2_mandrel_bead0p35`** (`0.35 mm` total bead depth = `+0.10 mm` radial engagement) **ONLY for confirmed loose/oversized casts after physical measurement** (never on tight/shrunk casts).
- **Zero nominal clearance vs groove floor:** Carves the mandrel `0.100 mm` smaller in radius (`X = ±6.130 mm`), putting the cast elastomer bead **line-to-line (`0.000 mm` nominal radial clearance)** on the `0.350 mm` hard `little_dip_tip` groove floor (`+0.100 mm` axial clearance per side; fail-closed guard rejects `bead_depth > 0.350 mm`). Inspect the `15.983 mm²` bead-band overhang in the Kobra X slicer at `0.12 mm` layer height.
- **Hard unpowered test surrogate (`prod_c_R_little_A2_hard_core_surrogate`):** Optional bare-prototype bench fixture with exact `0.350 mm` groove and clamp tang for unpowered cold bench fit/pull-off checks (enable build-plate-only supports under the `Y = 12.3 mm` tang step or print on its side).
- **Superseding fit note & holds:** `fittool237/out/WITHDRAW236_REPORT.md` supersedes prior unvalidated peel-threshold and guaranteed-remedy overstatements. **No retaining-force claims and no full production approval.**
