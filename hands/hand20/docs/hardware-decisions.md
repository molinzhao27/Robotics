# Hardware decisions

Buy only for the current [build step](build-sequence.md). The sole active design is **HAND20 R120 L8** (**416-part working hand** primary). Start with one white PETG spool ([kobra-filament.md](kobra-filament.md)), hand tools, and a small M3 starter pack for one unpowered passive joint. **No physical hardware is available, and this documentation does not authorize ordering 20 actuators, machined metal, speculative harnesses, or electronics.**

## Shopping priorities

| Priority | When | What to buy |
| ---: | --- | --- |
| **1. Cold-fit starter** | Now (after spool/process check) | **One** `eSUN PETG+ White` (`1.75 mm × 1 kg` wound spool, White `#F6F6F6`; see [kobra-filament.md](kobra-filament.md)), calipers, `2.5 mm` hex key, small M3 starter pack for **one** passive flexion joint (`M3×18`, `DIN 433` small washer, `DIN 985` locknut) |
| **2. Full passive hand hardware** | After single-joint dry-fit passes | Remaining fasteners for the 23-part unpowered passive hand (table below) |
| **3. One evaluation motor sample** | After written Q1–Q10 supplier replies | **One** real Mosrac J1506 sample **with mating harness** prior to any bulk buy ([English draft](evidence/research/j1506_leaded_sample_request_en.txt), [Chinese draft](evidence/research/j1506_leaded_sample_request_zh.txt), [10-item questionnaire](evidence/research/motor-supplier-questions.md)). **Do not order a default extra magnetic encoder** unless the physical sample proves it is needed |
| **4. Powered hand (HELD)** | Only after 1-motor intake, bench qualification, and wiring holds clear | Remaining 19 motors, machined metal (incl. canted `17-4PH H900` `thumb_cmc_yoke`), interposer PCB, harness wire, and connectors ([factory-leads.md](../electronics/factory-leads.md)). **Do not cut a speculative harness** |

### Unpowered 23-part passive fit hand hardware (distinct from powered hand)

The unpowered 23-part passive hand (`dist/print/2-passive-hand/` or `HAND20-R120-L8-unpowered-fit.zip`, 7 approved `.3mf` projects, **82 solids** = `23` printed parts + `59` hardware; fit gauge separate) uses:

* **`17 × M3×18`** fully threaded ISO 4762 / DIN 912 socket head cap screws (`15` finger/thumb flexion + `2` split wrist)
* **`5 × M3×14`** fully threaded ISO 4762 / DIN 912 socket head cap screws (`5` spread/opposition)
* **`22 × DIN 985 M3`** nylon-insert locknuts
* **Default `15 × DIN 433 / ISO 7092 M3` small washers** (`3.2 × 6 × 0.50 mm`; ID `3.20–3.38`, OD `5.70–6.00`, thickness `0.45–0.55 mm`) — **one under each of the 15 flexion socket HEADS only**, never under the nut, none on wrist or spread. Regular DIN 125 (`OD 7 mm`) washers will **not** fit the `6.20 mm` counterbore.
* **`1 × 2.5 mm` hex key** and calipers. Optional desk stand adds `4 × M3×12` and `4 × DIN 985 M3` locknuts.

**Mandatory fit-first rules (unpowered passive hand only):**

* **Single-joint dry-fit gate:** trial **one** flexion joint (`I3` + full index tip) first. The loose `DIN 433` washer must drop freely into the `6.20 mm` counterbore and seat flat under the head; if it wedges or tilts, stop. Confirm prevailing nylon drag and smooth hand motion.
* **Protrusion limits (measure before moving):** tail must be **`<= 0.25 mm` proud** on bare flexion joints and **flush or recessed (`<= 0 mm`)** if any sleeve or cover will be fitted. If over, swap for a shorter measured screw or reject — no tape substitute and no default trimming.
* **Conditional washer-free fallback:** `M3×18 / M3×14` without washers is permitted for **bare fit only** under the exact same caliper (`<= 0.25 mm` proud) and nylon-drag checks.
* **Keep kits separate:** `2c-overtravel-gauge`, `2d-open-collar-bench`, and archived baseline practice kits are separate benches. Head and nut limits are in the [shopping crosswalk](../hardware/README.md).

Dimensions are in mm. No motor, bearing, bore, lead, or screw has been measured; no torque, final fit, or physical test is claimed.

## 1. Appearance, size, and variants

All active **HAND20 R120 L8** variants share the exact same compact Slim finger layout (knuckle pitch `23.8 / 24.2 / 22.9 mm`, hard knuckle width `93.8 mm`, `17.8 mm` stator seats, `16.1 mm` nominal bore, `1.70 mm` gross rear wire reserve) and `-120°` / `+8°` lifted thumb carrier (`thumb_cmc_yoke`). See the [silhouette study](../engineering/silhouette/README.md) and [Slim interface](../slim/architecture/contract.md).

| Variant | Role | Note |
| --- | --- | --- |
| **Working hand (`416`, primary)** | Exposed warm-white `#E6E5E0` structure + 4 cast finger cups + thumb pad (`631` STEP solids; `849.01 g` dense total) | Primary build target; 40 named structures + 5 pads in warm white; working cups and full-hand covers/gloves are **physically non-interchangeable**; separate A2 (`working_little_relief`) trial is nominal only and must never replace production |
| Bare reference (`412`) | Exposed pivots, roots, screws, and wire looms (`627` STEP solids) | Reference core without the 4 finger cups |
| Plate (`443`) | Slim white segmented shells (`658` STEP solids) | Secondary cover option; original `8b` panel (right-lip clash `0.001125 mm³`) and `8d` PETG nail/TPU cap (`0.01390653 mm³` distal lip overlap + `1.9833 mm²` coincident shoulder wall; absent from 416 Working hand) are **held**; external relieved `8b`/`8d` trials (`8d` `12.7 µm` dry gap) stay detached dry-fit only |
| Seam (`431`) / Pearl (`419`) | Precision-knit glove / smooth cast skin concepts | Secondary glove studies; none fabricated or fitted; cover print molds (`10c-cast224-pad-molds`) do **not** substitute for a matching sleeve |

For the flexible bend strip, [Anycubic lists TPU 95A for single-material printing](https://store.anycubic.com/products/kobra-x). Feed and [dry it](https://store.anycubic.com/products/tpu-filament) as the maker directs. No skin-contact safety is claimed.

## 2. Parts, fasteners, driver size, and machined metal (R120 L8 CAD)

* **Metal yoke vs PETG fit surrogate:** Only **`thumb_cmc_yoke`** changes structurally under R120 L8 — into one canted, re-clocked **`17-4PH H900` steel** machined carrier (`+8°` lift, `-120°` roll, `0.65 mm` rear web setback, `5.95 mm` `+Z` corner). Machining STEP: `dist/machining/R120_L8_CMC_yoke_17-4PH_H900_mm.step`. The separate `dist/fit-only/R120_L8_CMC_yoke_UNPOWERED_mm.stl` PETG surrogate is **strictly unpowered/unloaded fit practice only** (excluded from Kit 8; never load or power). All 15 PETG printed mechanism parts keep their same local meshes.
* **Driver tool requirement (verified on R120 L8 neutral STEP):**
  * **CMC output counterbores (all five):** a full `Ø3 mm` bit-holder shoulder starting at the seated crown intersects by `0.07766 mm³` each. Use a **measured `Ø2.50 mm` plain T4 blade** (`0.075 mm` radial clearance) and **reject oversize bit holders at the crown**.
  * **Thumb opposition ear assembly order:** `thumb_opposition_ear_screw_2` is the only straight-access blocker among 36 thumb fasteners (`Ø2.5 mm` T4 blade hits `palm_guard` by `3.739 mm³`). Fit opposition ears off palm before installing `palm_guard`, and remove `palm_guard` for service.
* **Powered-hand fastener summary (CAD nominal, not an order list):** `20` Mosrac J1506 drives, `20` one-piece metal roots, `100 × M1.6×3` output screws, `80 × M1.6×4` ear screws, `16 × M1.6×4` cheek screws, `8 × M1.6×4` finger tip screws, `2 × M2×5` thumb tip screws, palm M2 screws (`4 × M2×5` board, `10 × M2×6` digits, `4 × M2×6` countersunk guard [swapped to `M2×8` on Plate; four shield screw seats verified zero common volume], `2 × M2×6` cuff), and palm heat-set inserts (`20 × M2`, `4 × M3`). Check any eventual order against the R120 L8 `bom.csv` and [shopping crosswalk](../hardware/README.md).

### The output joints do not mix

| Revision | Stack on the motor output | Screw |
| --- | --- | --- |
| **HAND20 R120 L8 (active)** | One-piece metal root, head recessed `0.55 mm` | [NBK SNZCXS-M1.6-3](https://www.nbk1560.com/images/en/product/hexalobularscrew/SNZCXS/SNZCXS_1.pdf), nominal `1.90 mm` into motor (accept `2.80–3.10 mm` measured length) |
| Archived Baseline v1.x | `1.5 mm` adapter + `1.6 mm` arm | [NBK SNZCXS-M1.6-5](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/miniaturescrew/SNZCXS/SNZCXS-M1.6/SNZCXS-M1.6-5/) |
| Passive practice | Printed rotor/arm | M3 fasteners, no motor |

> [!WARNING]
> A `5 mm` screw in a Slim/R120 L8 one-piece root reaches ~`3.9 mm` into the motor. The drawing calls out `2.20 MAX`; treat it only as a conservative maximum engagement design limit pending written Q9. The vendor STEP shows through-holes with no floor, not proof of usable thread depth. No insertion into an unknown sample until Q9 and a supplier-approved capped procedure.

Ear screws are [SNZCXS-M1.6-4](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/miniaturescrew/SNZCXS/SNZCXS-M1.6/). Mosrac publishes no tightening torque for the drive.

### Load-bearing parts are metal

Roots, stator seats, palm seat plates, `thumb_cmc_yoke` (`17-4PH H900`), and compact finger yokes (`17-4PH H900` for spread yokes and finger MCPs; lighter `7075-T6` option noted in [slim/docs/fingers.md](../slim/docs/fingers.md)) must be machined metal. Nominal FEA screens (`137.2 / 137.9 MPa` at `350 N·mm` adverse-gravity; sharp `5 N` peak `161 → 168 → 212 MPa`; flexible contact predicts opening even at hypothetical `150 N/head`; see [verification.md](verification.md#3-structural-and-thermal-screens-nominal-fea-rigid-step-and-thermal)) and the [thermal study](../engineering/thermal/README.md) (`14.4–71.8 K` peak across motor-loss assumptions) are **not** a load, machining, thermal, or tightening approval, and the J1506 bearing has no published radial, axial, or tipping load rating. Motors alone weigh `520 g` by catalogue; support the hand on a fixture.

## 3. Motor (one sample with mating harness before any bulk buy)

The candidate drive is the [Mosrac J1506](https://www.mosrac.com/products/dexterous-hand-modules/j15-series-cycloidal-module.html) ([drawing J01506-00000 V1.0](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf); its [STEP archive](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.zip) carries internal model name `DQ1508`).

Order **one** sample with its mating harness only after written supplier answers using the [English inquiry](evidence/research/j1506_leaded_sample_request_en.txt), [Chinese inquiry](evidence/research/j1506_leaded_sample_request_zh.txt), and [10-item questionnaire](evidence/research/motor-supplier-questions.md):

* Exact shipping model, revision, outline, bore/seat tolerances, usable M1.6 screw depth, and tightening limit.
* Factory lead hoop/pigtail/plug options, whether a clockable low-profile inward side-exit 4-core lead is available, rear-view drawing relative to a mounting ear, exit envelope, pinout, and minimum bend radius.
* Allowed radial, axial, and tipping loads with reference plane.
* RS485 protocol, addressing, closed-loop position readback **without a default extra magnetic encoder** (do not order separate encoders unless the physical sample requires them), sensing location (motor vs output), power-off absolute recovery vs homing, resolution, update rate, and temperature reporting.
* Unpowered, startup, stop, and backdrive behavior, plus approved manual turning method.

See [actuator evidence](evidence/actuator.md) and [factory-leads.md](../electronics/factory-leads.md).

## 4. Wiring, electronics, and calibration

**Unresolved — active physical hold (5 rear-zone spans, 10 assumed terminals, independent thumb jogs). Do not cut a speculative harness or connect/power a motor from these files.**

* Fail-closed rear-zone holds apply on all five spread/opposition spans (`index_spread -0.3355`, `middle_spread -0.0600`, `ring_spread -0.0944`, `little_spread -0.3022`, `thumb_opposition -0.4661 mm` past `OUTER_X=-10.85 mm`), with positive CAD common volume at all **10 assumed terminals** and within each of the 5 bundles (no closure on these holds). Independent thumb jogs (`B1-S3`) collide in **both** negative CMC (`-11°/0°`, `-15°/0°`, `-8.5°/0°`) and positive CMC + bent MCP (`+1°/75°` `-0.152985 mm`, `+5.171875°/75°` Plate clamp; [cmc_interference](../verification/cmc_interference/README.md)). First fit is supported, stationary, and disconnected only. See [verification.md](verification.md#4-wiring-and-terminal-physical-holds-5-spans-10-terminals-cmc-only-counterexample).
* Motor pinout is unknown; pin order on the interposer board does not describe motor contacts. All `55` electrical `process="reference"` bodies remain unverified space claims.

The study splits the hand into five digit lanes from a tethered controller box ([Teensy 4.1](https://www.pjrc.com/teensy/td_uart.html), [TI ISO1430](https://www.ti.com/product/ISO1430), [Hirose DF57](https://www.hirose.com/en/product/series/DF57/documents?path=%2Fapi%2Fv1%2Fseries%2FDF57%2Fdocuments%2Fproduct_series_catalog%2Fcontent%3Flang%3DEN) — `DF57H-4S-1.2C` plugs and `DF57-2830SCF` contacts paired with `28 AWG`, `0.50–0.63 mm` OD wire). Read [electronics/README.md](../electronics/README.md), [electronics/bom.csv](../electronics/bom.csv), and [interposer-prototype](../electronics/interposer-prototype/README.md). None is released for fabrication or power.

Calibration is open: zero positions, joint signs, travel limits, and RS485 addresses must be established joint by joint against each motor's serial number. Named CAD poses are kinematic targets only — route fist moves through `fold` (direct shortcuts collide at `75%`), keep viewer-only **`round_ok`** (`81.305°`, staged via `ready_ok`, no shortcut) separate from physical contact, and never find zero by driving into a hard stop.

## Print orientation, support, and friction

| Parts | Orientation and support | Watch |
| --- | --- | --- |
| Coupons and gauges | Flat down, no support | First-layer bulge, closed holes |
| Unpowered 23-part passive hand (7 approved `.3mf` projects) | As supplied, no support (Plate 4 uses Arachne; `3/6/3 mm` brims on Plate 4, `6 mm` on tips, none on wrist) | Hinge forks, nut pockets, `T2` roof/ledges/`3.42 mm` overhang at `Z 15.8 mm`, inclined bore exits ([settings](../slim/mockup/README.md), [kobra-filament.md](kobra-filament.md)) |
| Optional archived baseline practice | Supplied faces (`links_support` bed-only tree) | Rubbing faces, locknut pocket, thrust-face scars |

Friction in a printed joint does not predict friction with a real drive, wires, and covers. Measure each added layer on the same joint in both directions.
