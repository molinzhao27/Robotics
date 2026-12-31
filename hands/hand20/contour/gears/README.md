# Contour miter drive (m0.5, 20/20, 90°)
Custom straight-bevel miter drive turning a lengthwise J1506 into a finger joint at MCP and PIP for longitudinal narrow HAND20 Contour. CAD and static calculation only. **Nothing has been made, loaded, or measured. No fatigue or wear-life proof is claimed.**

**Feasible for a one-joint bench build (capped at 0.35 N·m).** All four distinct drive variants (`index_mcp`, `index_pip`, `little_mcp`, `little_pip`; middle and ring share index) fit the Contour v0.1 axes, motor positions, and flexion limits, and pass independent STEP contact-mesh and mount verification. Not ready for a full-hand production order until open bearing, thrust, bushing, and vendor-quote risks are closed.

## Changes A1 needs, with evidence
| A1 | Problem | Now |
|---|---|---|
| One-piece pinion and motor flange | Ø10.7 teeth and Ø13.2 flange trap the Ø6 journal, so the bearing cannot go on. The teeth block all five rotor screws | Hub plus pinion, joined by a 12-tooth 60° face coupling and one `M2×6` from the front |
| One-piece housing | Rotor screws are unreachable once it is on | Hub first, then a separate front cap (metal worker) |
| Ø13.2 flange | Touches the cheek root at `X = 6.60` | Hub and shim `Ø12.8` (`0.20 mm` gap); hub stem `Ø7.0` (`R3.5`) clears Ø3 rotor driver on all joints including `little_mcp`. Cap opens pocket to `Ø14` |
| Shaft Ø5.6 through the toe | Tooth root there is only `2.75 mm` radius, leaving no cutter run-out | Neck `Ø4.6` for `0.83 mm` (`x = 2.45..3.28`) |
| Integral Ø3 journals | Cannot enter closed cheek holes | `Ø3` pins with `M2` tails screwed into shaft ends (`Ø3 H7` register), turning in `Ø4.5 H7` cheek bushes (`METAL.md` reconciled) |
| Child on a plain shaft | Nothing carries torque | `Ø2` through-dowel at `x = -1.60` (`M2.5` grub on top, reconciles `CONTOUR.md` Ø1.5) |
| Little PIP, 3 mm bearing | No room (`d = 10.4`) | Open `2.5 mm` `MR106` (`face = 8.75`, `0.15 mm` hub-to-bearing clearance) |
| `bevel()` envelope | Cuts off real tooth tips at the toe | Real spherical-involute teeth extend slightly outside A1 placeholder (`5.33 mm³` pinion, `2.13–2.43 mm³` gear); running gaps verified `>= 0.20 mm` |

Housing, pin, dowel, and PC assembly import datums: [DATUMS.md](DATUMS.md). Index, middle, and ring need the **mirrored** joint gear (`side = -1`). Files here use native (`little`, `side = +1`) handing. Pinion, shims, and bearing are common across seven of eight joints; `little_pip` uses a shorter pinion (`face = 8.75`) for its `2.5 mm` open bearing, and the hub changes with motor distance `d`.

## Teeth
Exact spherical involutes, `20°` pressure angle, standard full-depth taper (`ha = 1.0 m`, `hf = 1.25 m` at heel), face `2.432 mm` (`toe = 3.28`), theoretical contact ratio `1.64`. Every flank is a cone through the shared apex. Normal backlash is cut in as thinner teeth (`0.030 mm` at the heel, `0.020 mm` at the toe). The joint gear has whole teeth only: 7 for MCP (`-18°..108°`) and 8 for PIP (`-18°..126°`), leaving `2.6°` (MCP) and `5.6°` (PIP) past limits before load sharing drops, so hard stops must act before that.

**Not modelled:** length crowning, tip relief, tooth bending deflection, threads. Root fillets are plain arcs (`R0.10` at heel). Drawing `CT-GR01.pdf` requests `0.003–0.006 mm` length crown from the gear maker.

## Checked (independent STEP mesh + mount verification, `gate.py`: 32/32 passed)
| Joint | Range (deg) | Poses / Pitches | Normal backlash heel (mm) | Joint play (deg) | TE (arcmin) | Centre overlap (mm³) | Free running gap (mm) | Drop-in overlap (mm³) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `index_mcp` | `-5..95` | 67 / 5.56 | `0.0303–0.0304` | `0.369–0.371` | `0.098 / 0.084` | `0.0` | `0.200` (`hub\|carrier`) | `0.0` at `0°` |
| `index_pip` | `0..110` | 75 / 6.11 | `0.0303–0.0304` | `0.369–0.371` | `0.098 / 0.098` | `0.0` | `0.200` (`hub\|proximal_body`) | `0.0` at `0°` |
| `little_mcp` | `-5..87` | 63 / 5.11 | `0.0302–0.0304` | `0.369–0.371` | `0.098 / 0.084` | `0.0` | `0.200` (`hub\|carrier`) | `0.0` at `0°` |
| `little_pip` | `0..110` | 75 / 6.11 | `0.0303–0.0304` | `0.369–0.371` | `0.098 / 0.098` | `0.0` | `0.200` (`hub\|proximal_body`) | `0.0` at `0°` |

* **Exact B-rep agreement (no triangles):** `min_distance = 0.01003, 0.01003, 0.00984 mm` and `common_volume = 0.0` at `q = 0°, 45°, 49.5°` on both standard (`index_mcp`) and short-bearing (`little_pip`) pinions.
* **Independent flank form check:** 40 flanks on both `index_mcp` and `little_pip` pinions, max geodesic involute form error `0.001 µm` at heel.
* **Stack variants (`variants.json`):** `little_mcp`, `little_pip`, `middle_mcp`, `middle_pip` all valid solids with zero overlaps (`hub_front_to_bearing`: `3.25`, `0.15`, `0.65`, `0.25 mm`; `M2` thread engagement `1.07 mm`).

The mesh check reads only the exported STEP and contains no involute formula; it rocks the gear solid against the pinion solid until overlap.

### Assembly error sensitivity (one tooth pitch, `results/errors.json`)
| Case | Normal play heel (mm) | Drive-side TE (arcmin) | Contact cone dist `R` (mm) |
|---|---:|---:|---:|
| Nominal | `0.0303–0.0304` | `0.00` | `4.64–7.08` |
| Pinion `+0.02` toward apex | `0.0115–0.0154` | `2.14` | `4.62–6.92` |
| Pinion `-0.05` away | `0.0441–0.0519` | `4.11` | `5.51–7.09` |
| Both `0.02` toward apex | `0.0027–0.0035` | `0.34` | `4.61–5.73` |
| Both `0.03` toward apex | **jams** | — | — |
| Axis offset `0.02` | `0.0215–0.0227` | `0.06` | `6.41–7.08` |
| Axis offset `0.05` | `0.0070–0.0101` | `0.37` | `6.77–7.09` |
| Shaft angle `+0.2°` | `0.0136–0.0136` | `0.00` | `4.63–7.08` |
| Shaft angle `-0.2°` | `0.0473–0.0474` | `0.06` | `4.65–7.08` |

Closing up is the dangerous direction because the toe closes first. **Start with thick shims; never move both gears more than `0.01 mm` closer than nominal.**

## Stock gear non-substitutability & custom load assessment (statics only, NO fatigue proof)
**Stock KG `M50S 20-1103` cannot be substituted:** KG's stocked `m0.5 z20` steel miter gear (`S45C` unhardened, `b = 2.5 mm`, `Ø3 H8` bore, `Ø8` hub, `A = 11.0 mm` mounting distance, full 360° ring) is rated for only **`0.143–0.148 N·m` continuous bending** (JGMA reference, `100–1000 rpm`) with **no published surface durability rating** — `3.7×` below Contour's `0.55 N·m` goal (`2.4×` below the `0.35 N·m` bench cap) and physically incompatible in bore, mounting distance, hardness, and sector envelope. Even KHK's `2×`-larger `m1.0 z20` `SM1-20` (`b = 5.0 mm`, `S45C`) is rated only `0.89 N·m` bending and `0.084 N·m` unhardened / `0.37 N·m` hardened surface durability (`100 cSt @ 50°C` oil). **Contour's pair is 100% custom hardened steel manufacture.**

Static bounding estimates for our custom `m0.5 z20` pair (`b = 2.432 mm`, `r_m = 4.140 mm`, one tooth pair carrying full load, `results/loads.json`):

| Torque (N·m) | `F_t` / `F_ax` (N) | Hertz `σ_H` / `K_Hβ=1.5` (MPa) | Root `σ_F` (MPa) | `MR106` `P_0` (N) | `f_s` NSK (`C_0=218`) / NMB (`194`) | Coupling preload (N) | Dowel shear / 7075 PIP brg (MPa) | Pin M2-tail bend* (MPa) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `0.15` (KG limit) | `36.2 / 9.3` | `755 / 925` | `172` | `37–54` | `4.00–5.83` / `3.56–5.19` | `168` | `17 / 22` | `187` |
| `0.21` | `50.7 / 13.1` | `894 / 1094` | `240` | `52–76` | `2.86–4.16` / `2.55–3.70` | `236` | `24 / 31` | `262` |
| **`0.35` (bench cap)** | `84.5 / 21.8` | `1154 / 1413` | `401` | `87–127` | `1.72–2.50` / `1.53–2.22` | `393` | `40 / 52` | `437` |
| `0.55` (v0.1 goal) | `132.9 / 34.2` | `1446 / 1771` | `630` | `137–200` | `1.09–1.59` / `0.97–1.41` | `617` | `63 / 82` | `686` |
| `0.90` (motor peak) | `217.4 / 55.9` | `1850 / 2266` | `1030` | `224–327` | `0.67–0.97` / `0.59–0.86` | `1010` | `102 / 134` | `1123` |

*\*Pin M2-tail bending assumes `70%` of gear radial load carried across `2.7 mm` lever if the `Ø3 H7` register does not share shear; tight register fit is mandatory.*

* **No fatigue proof:** Base numbers omit dynamic, shock, reversing, notch (`Y_S`), and grease-boundary derating. ISO 10300 / AGMA 2003 contact/pitting and bending life at `0.55 N·m` remain unverified.
* **Bearing (`MR106`):** NSK E126h lists `C_r = 495 N`, `C_0r = 218 N` (SUJ2); NMB `DDL-1060` stainless is `457 / 194 N`. At `0.55 N·m`, `f_s` drops below NSK's `1.5` precision guideline; at `0.90 N·m`, `P_0 > C_0r` (`f_s < 1.0`, brinelling risk).
* **M2 centre screw:** NBK `SNZCXS-M2-6` gives `550–688 N` preload at its `0.22 N·m` supplier torque limit vs. `617 N` needed at `0.55 N·m` (near zero margin).
* **Suggested bench cap: `0.35 N·m`**, not `0.55 N·m`, until teeth, bearing, and M2 screw are bench-tested.

## Shimming
1. Mount both gears with thick shims. Measure free play on the test arm with the motor held: `0.366°` is nominal (`0.030 mm`), accept `0.244°` to `0.488°` (`0.020–0.040 mm`).
2. Remove **equal** steps from both gears (`0.0103 mm` on each changes normal backlash by `0.010 mm`).
3. Use **selective precision-ground shims (`±0.005 mm`)**, NOT standard `DIN 988` (`-0.04/0 mm` tolerance alone shifts normal backlash by `0.0193 mm`).
4. Without shims, ordinary part tolerances consume `0.053 mm` of backlash — more than the `0.030 mm` available.

Nominal play equals `0.61 mm` at the index fingertip from MCP (`0.32 mm` from PIP) and `0.48 mm` at the little fingertip from MCP.

## Making it
* Custom hardened steel, `>= 58 HRC` at the tooth surface (e.g. case-hardened `20MnCr5`/`SCM415` or through-hardened tool/alloy steel). **Printed teeth at `m0.5` are not functional.**
* No ISO grade is claimed: ISO 17485 tolerances start at normal module `1.0`. Drawing [exports/CT-GR01.pdf](exports/CT-GR01.pdf) specifies explicit inspection numbers.

## Import API for PC assembly
Portable source (no personal paths, no `manifold3d` required for import):
```python
from gears import JOINTS, Part, drive, gear_spec, motor, cassette, pinion_sweep
parts = drive("index_mcp")                # native digit frame (+X gear, -X wire)
parts_m = drive("index_mcp", mirror=True) # X-mirrored for side=-1 digits
```
See [DATUMS.md](DATUMS.md) for full API details.

## Files
| File | Content |
|---|---|
| `__init__.py`, `miter.py` | Portable parametric source and PC assembly API for all eight joints |
| `onecpu.py`, `run1.sh`, `verify.sh` | Single-CPU bounded runner and full verification pipeline |
| `build.py`, `drawing.py`, `loads.py` | STEP/JSON exporter, A3 inspection sheet generator, static load calculator |
| `check_mesh.py`, `check_mount.py`, `gate.py` | Independent STEP contact mesh, A1 mount/sweep/assembly, and pass/fail gate |
| `exports/CT-GR01.pdf`, `exports/build.json` | A3 inspection sheet (`58 KB`) and solid validity/bbox manifest |
| `exports/*_stack.step`, `exports/bench_cassette_index_mcp.step` | Small standalone stack and bench cassette STEP outputs (`172–208 KB` each) |
| `results/*.json` | Recorded verification outputs for all four distinct joints |

`check_mount.py` requires `CONTOUR_DIR` pointing to the `contour-v01` directory (`digit/src/digit.py`).

## Integrated v4.2 audit (Metal v4.2 + Cable c0.3 `ss045` + Layout38/Dedup50 GLBs & STEPs, `check_v42.py`)
* **Preserved negative baseline (`results/v42_glb_audit.json`, pre-fix 407-part `layout38`):** Retained untouched as labeled negative evidence showing the old `assemble.py` sign inversion (`8/8` clashes in `graceful`/`pinch_index`, `7/8` in `fist`, up to `1.78 mm³`) and `8` duplicate `gear_*_dowel` parts.
* **Post-fix verified exports (`gears48` + independent Mac recipient audit of `contour-dedup50`):**
  * **All 5 emitted GLBs (`neutral`, `rest`, `graceful`, `fist`, `pinch_index`):** Exact `399` parts (`1-to-1` with `BOM.csv` / `bom_399_verified.json`), `8` `metal_*_dowel`, `0` `gear_*_dowel`, **`0/40` misaligned joint-poses**, `0` unintended contacts (`min_wire = 0.726–1.079 mm`, `min_carrier = 1.750–1.751 mm`).
  * **Re-imported mechanical STEPs (`contour_v42_neutral.step`, `contour_v42_graceful.step`):** Exact **`383` B-Rep solids** (`399 - 16` GLB-only electronics envelopes: `pcb`, `plug_J1..plug_J10`, `loom_0..loom_4`), `0` duplicates, `8` `metal_*_dowel`, `0` `gear_*_dowel`; exact B-Rep tooth clearance **`0.01003 mm`** (`neutral`) and **`0.00985–0.00998 mm`** (`graceful`) across all 8 joints (nominal CAD half-backlash only — not a tolerance or fatigue proof).
  * **Reversed negative control (`22.5°`):** Flipping `pinion_angle()` reliably detects `1.893–1.894 mm³` tooth-on-tooth clash on all 8/8 joints.
* **Live CAD v4.2 mount & clearance audit (`results/v42_mount_audit.json`, all 8 joints × `neutral`/`graceful`/`fist`/`pinch_index` with `pinion_angle()`):**
  * **Zero** unintended physical interferences between any gear drive part and Metal v4.2, Cable c0.3 `ss045` (`0.45 mm` SS), or Palm/linkage (outside the 8 duplicate dowels when `exclude=('dowel',)` is not passed).
  * **Clearances:** `c0.3 ss045` strands `>= 0.763 mm` (`pinch_index` `ring_mcp_rotor_screws|c03_ring_strand_P`; `0.949–1.079 mm` in `neutral`/`graceful`/`fist`); `c0.3` cable wheels `>= 0.336 mm` (rotor screws) / `0.396 mm` (pinion); `c0.3` keepers `>= 6.008 mm`; Metal v4.2 `carrier_body >= 1.75 mm`, `bridge_dorsal/palmar > 2.0 mm`, tightest non-seat axial gap `0.150 mm` (`little_pip_rotor_screws|metal_little_pip_cap`).

## Open risks (distinguishing nominal motion, manufacturing limits, and physical risk)
* **Nominal tooth motion (verified in CAD):** Spherical involute flanks (`0.001 µm` form error), `0.030 mm` heel backlash, `<0.10` arcmin TE, `0.0 mm³` overlap across all 8 joints when driven with `pinion_angle()`.
* **Manufacturing limits (unquoted / tight tolerances):**
  1. Custom hardened steel (`>=58 HRC`) `m0.5 z20` with integral shaft/Hirth coupling and `0.006 mm` single pitch error has not been quoted.
  2. `METAL.md`'s `Ø4.5 H7 / Ø3` cheek bushes (`1.2` and `2.2 mm` long) are shorter than stocked ISO 3547 minimum (`3.0 mm`).
  3. Standard `DIN 988` `3×6×0.20` shims (`-0.04/0`) shift backlash `0.019 mm`; selective precision shims (`±0.005 mm`) are required.
* **Design vs. physical risk (untested hardware):**
  1. **Floating `MR106` axial thrust & `MC3` end play:** Without a rear lip, retaining ring, or retaining compound, `34–56 N` axial thrust dumps into the unqualified Mosrac motor bearing, and `MC3` radial clearance (`5–10 µm`) adds ~`0.05–0.10 mm` unpreloaded axial play.
  2. **Little PIP tight axial stack (`0.15 mm` screw-to-cap) & open `2.5 mm` `MR106`:** No shields against gear grease/wear debris.
  3. **Journal pin `M2` tail bending:** Tight `Ø3 H7` register fit in the shaft is mandatory so radial load does not bend the `M2` minor diameter (`1.567 mm`).
  4. **No fatigue/wear-life proof & unknown Mosrac bearing limits:** Bench cap `0.35 N·m` until teeth, `MR106`, `M2` centre screw, and thrust-washer wear are physically tested.

## Sources
KHK gear technical reference (`miter-tech.pdf`, `gear_guide1.pdf`), KG Stock Gears (`M50S 20-1103`, `KG3001_web_0009.pdf`), NSK Miniature Bearings (`E126h` p. 9, 12, 13, 18), NMB `DDL-1060` datasheet, SKF `PCM 030403 E/VB055` catalog, `DIN 988` shim spec, NBK `SNZCXS` low-head screws, ISO 17485 scope, Croccolo et al. (2018) face-coupling force, and HAND20 `actuator.json` (Mosrac J01506-00000 V1.0).
