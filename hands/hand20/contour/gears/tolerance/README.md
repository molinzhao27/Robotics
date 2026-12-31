# `hand20/contour/gears/tolerance` — 3D Contact-Onset, Stackup & Metrology Sensitivity

Additive analysis of the lean Contour `m0.5 z20` miter pair's `~0.010 mm` nominal STEP tooth gap. **Read-only on gear geometry (zero CAD edits). No blind Gaussian/RSS assumptions. No guarantees on bearing endplay, adhesive seat, safe load, fatigue, or manufacturability.**

Builds directly on prior evidence in `../results/{mesh_summary,errors,brep,loads}.json` without repeating prior sweeps.

---

## 1. Dimensional & Sign Definitions (For Future Builders)
- **Frame:** Joint-local (mm, deg): origin = common apex, `+X` = joint axis toward gear-side cheek (`side = +1` native `little`; X-mirrored for `side = -1`), motor on `-Y`.
- **`ds_p` (pinion axial shift):** `> 0` pushes pinion **toward** apex (closes mesh); `< 0` pulls pinion **away** from apex (opens mesh — direction of bevel thrust `F_a`).
- **`ds_g` (gear axial shift):** `> 0` pushes gear **toward** apex (closes mesh); `< 0` pulls gear **away** from apex (opens mesh — direction of `F_a`).
- **`dz` (hypoid offset):** Perpendicular shaft-axis offset along `Z`; shifts contact toward heel/toe and causes one-flank phase shift before double-flank binding.
- **`ΔΣ` (shaft angle error):** `> 0` closes shaft angle below `90°` (reduces backlash); `< 0` opens above `90°`.
- **Toe taper (`~0.010 mm` B-Rep gap):** Nominal `0.030 mm` heel normal backlash (`±0.015 mm` centred per flank at `R_heel = 7.071 mm`) tapers linearly to **`±0.00984 mm`** at the toe (`R_toe = 4.639 mm`), so exact B-Rep `min_distance` reads `0.00984–0.01003 mm` at the toe.

## 2. Neutral-Centred First-Flank Contact vs. Complete Loss of Backlash (Double-Flank Bind)
**Important distinction:** Holding the gear fixed at its nominal centred angle (`q`, zero rock) finds **first-flank contact**, which does **not** by itself mean inability to rotate! Complete loss of backlash (double-flank bind/jam) occurs only when free play reaches `0.0 mm` across **both** flanks:
- **Symmetric axial closing (`ds_p = ds_g > 0`):** Closes both flanks simultaneously, so neutral-centred touch (`0.0222 mm` each) coincides with complete loss of backlash at the toe (`../results/errors.json` confirms `0.020 mm` each leaves `0.0027–0.0035 mm` play, and `0.030 mm` each jams).
- **Asymmetric errors (`ds_p` alone, `ds_g` alone, or hypoid `dz`):** Touch one flank at neutral before double-flank bind — the gear can still rock into remaining play (`../results/errors.json` shows `dz = 0.020 mm` still leaves `0.0215–0.0227 mm` play and `dz = 0.050 mm` still leaves `0.0070–0.0101 mm` play, shifted to the heel).

All **8/8 joints** (`index/middle/ring/little` × `mcp/pip`) stay clear (`0.000 mm³` overlap, `0.0101–0.0107 mm` centred gap) across active limits (`-5..95°`, `0..110°`, `-5..87°`). Neutral-centred first-contact thresholds at `q = 45°` (identical on mirrored `index_mcp` and native `little_mcp`, `little_pip`):
| Error mode | Neutral-centred first-flank touch | Complete loss of backlash (double-flank bind) | Exact B-Rep spot check (`index_mcp` / `little_mcp`) |
|---|---:|---:|---|
| Pinion toward apex (`+ds_p` alone) | `0.0319 mm` | `~0.0620 mm` heel (`~0.041 mm` toe) | — |
| Gear toward apex (`+ds_g` alone) | `0.0385 mm` | `~0.0620 mm` heel (`~0.041 mm` toe) | — |
| **Both toward apex (`+ds_p = +ds_g`)** | **`0.0222 mm` each** | **`~0.022–0.030 mm` each** (`errors.json`: `0.030` jams) | `0.0000 -> 0.01003 mm`; `0.0166 -> 0.00201 mm`; `0.0289 -> 0.000 mm` (`0.0003–0.0029 mm³` overlap) |
| Hypoid offset (`dz`) | `0.0115 mm` (one flank) | `> 0.050 mm` (`errors.json`: `0.050` still has `0.007 mm` play) | — |
| Closing shaft angle (`+ΔΣ`) | `0.3662°` | `> 0.36°` | — |

## 3. Deterministic Backlash Sensitivity (Known vs. Unmeasured; No Blind RSS)
| Source | Evidence status | Input bound (if closing) | Heel normal backlash shift (mm) | Bounded assessment vs `0.030 mm` heel |
|---|---|---|---:|---|
| Unshimmed housing/motor/hub stack (`loads.json`) | Estimated bound (to be measured) | `0.110 mm` if all tolerances stack closing | `up to 0.0532` | **Can exhaust `0.030 mm`** if stacked closing (cancelling/opening stacks will not bind); shimming needed |
| `MR106` `MC3` unpreloaded axial play (`HANDOFF.md`) | Handbook estimate (unmeasured) | `0.050–0.100 mm` bidirectional | `0.0242–0.0484` | Lower bound (`0.0242`) is **below `0.030 mm`**; upper bound (`>0.062 mm` closing) can exhaust `0.030 mm`. Note `F_a` pushes pinion **away** (opening); axial location still recommended and must be bench-verified |
| External motor rotor endplay (Mosrac) | **Unmeasured** (sensitivity range) | `0.020–0.050 mm` if `MR106` slides | `0.0097–0.0242` | Measure actual `J1506` axial play on bench before shimming |
| Standard `DIN 988` `3×6×0.20` (`-0.04/0`) | Catalog tolerance | `0.040 mm` (1 shim) | `0.0193` | Consumes ~64% of `0.030 mm` on 1 shim alone -> use micrometer-sorted `±0.005 mm` shims |
| Selective precision shims (`±0.005 mm`, both) | Specified target (unquoted) | `0.010 mm` combined | `0.0048` | Conditional on sorted precision shims |
| `CT-GR01` matched-pair rolled play variation | Requested drawing spec (unquoted) | `<= 0.010 mm` rolled | `0.0100` | Vendor inspection gate |
| Residual thermal / elastic / retained-bearing play | Assumed placeholder (**to be measured**) | `~0.004 mm` | `0.0040` | Bench-cassette verification required |
| **Conditional post-shim deterministic total** | Conditional on above measurements | — | **`0.0188 mm`** | **`+0.0112 mm` nominal margin vs `0.030 mm` heel** (`+0.0012 mm` vs `0.020 mm` min band) |

* **Zero-CAD-edit adjustment:** Adding `+0.010 mm` thicker shims on **both** gears opens assembled heel backlash from `0.030` to `0.040 mm` (`0.37° -> 0.49°` play; index fingertip play `0.61 -> 0.82 mm`) without modifying any CAD geometry.

## 4. Independent FEA `middle_mcp_cap` Deflection (`contour-strength62/results.json`)
`contour-strength62` reports global scalar peak displacement `max_disp_mm = 0.0187 mm` (`0.35 N·m`), `0.0277 mm` (`5 N` press + `0.517 N·m`), and `0.0482 mm` (`0.90 N·m`) in `17-4PH H900` (`h = 0.13 mm`, `bonded_legs`).
- **Do NOT blindly subtract scalar `0.019–0.028 mm` from `0.030 mm` backlash or claim confirmed binding:** `results.json` stores scalar global `|u|` only (no nodal `(u_x, u_y, u_z)` vectors at the `MR106` bore vs `Ø4.5` cheek bores), so the split between harmless common-mode cap motion, opening bevel separation (`F_r`, `F_a`), and mesh-tightening differential `Δz` / closing tilt is **unmeasured** in the current FEA record. Keep `17-4PH H900` (`7075-T651` deflects `2.68×` more: `0.050–0.074 mm`), extract relative nose-vs-cheek nodal vectors in FEA, and verify loaded play on the `45 mm` bench cassette.

## 5. Prioritized Machining & Assembly Metrology Plan
1. **Housing datum inspection:** Gauge pins / optical CMM on `Ø10 H6` bearing bore vs `Ø4.5 H7` cheek bores (`Δz <= 0.02 mm`, squareness `<= 0.02 mm`).
2. **Motor & bearing bench check:** Measure actual Mosrac `J1506` rotor axial endplay and `MR106` axial play with a `0.001 mm` DTI; verify axial retention (lip or retaining compound) under load rather than assuming zero float.
3. **Matched-pair shimming on `45 mm` bench cassette (`0.001 mm` lever DTI):** `0.010 mm` heel backlash = `0.122°` = **`0.0958 mm` tangential play at `45 mm` arm** (`100×` above `0.001 mm` DTI resolution). Step **both** gears equally with micrometer-sorted shims to `0.287 mm` nominal (`0.192–0.383 mm` accept band) across the full arc and verify Prussian-blue contact (`40–70%` face).

## Reproducing
```bash
python3 -B hands/hand20/contour/gears/tolerance/analyze.py
python3 -B -m pytest -v hands/hand20/contour/gears/tolerance/test_tolerance.py
```
