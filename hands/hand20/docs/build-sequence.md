# Build sequence

The goal is a slender white 20-axis right hand (**HAND20 R120 L8**, **416-part working hand** primary) with a visible mechanism. Proceed in gated steps: paper size check, filament/process verification ([kobra-filament.md](kobra-filament.md)), first fit coupon and unpowered 23-part passive hand on Kobra X, then **one** real Mosrac J1506 sample with mating harness, one powered finger, and only later the whole hand. **No physical hardware is available and nothing has been printed, bought, measured, or powered yet.**

This page is the physical build order. For source CAD rebuilds see [reproduce.md](reproduce.md) and [Slim export guide](../slim/docs/build.md); for nominal digital checks and active holds see [verification.md](verification.md).

## Know which revision you hold

All active variants share the exact same **HAND20 R120 L8** thumb mount (`-120°` MCP seat roll, `+8°` CMC lift, canted `17-4PH H900` `thumb_cmc_yoke`).

| Revision | What it is | Digital evidence so far (nominal only) | Still open / physical holds |
| --- | --- | --- | --- |
| Fit coupons & gauges | Ladder (`01_ladder`), fingertip sample, motor gauges (`6-motor-gauges`, `dist/print/MANIFEST.json`) | Verified in `v40` print library | Physical print hold & measured fit |
| Unpowered 23-part passive hand (`2-passive-hand`) | 7 approved `.3mf` projects (`23` PETG parts + `59` M3 hardware = **82 solids**; gauge separate) ([first-print.md](first-print.md)) | Independent digital 3MF review complete (`0` neutral overlaps `> 0.001 mm³`) | Physical print hold ([kobra-filament.md](kobra-filament.md)), printed fit, torque, strength, covers |
| **HAND20 R120 L8 (sole active main)** | **`416` working hand (primary, `631` solids)** (`412` bare `627` solids + 4 cast finger cups + thumb pad), `443` Plate (`658` solids), `431` Seam (`1,930` solids), `419` Pearl (`634` solids) | Neutral exports for all 5 looks, sealed `416` working program (`56` paths, [working-program.md](working-program.md)), sealed `443` Plate clearance (`44` native paths), offline `416` working viewer (warnings on sampled angles only, sliders not interlocked), `380`-frame working motion film & warm-white `.blend` rig, articulated `416` FreeCAD in `dist/` (three static `.FCStd` optional adjacent downloads; legacy volume hold retired), 4-look static visual viewer, `v40` print library (`19/48` full, `14/34` unpowered), drawings, size-check PDFs, 3 URDFs, nominal FEA/tool-lane, [thermal study](../engineering/thermal/README.md), pickup & drive-effort-cut studies | Fail-closed rear-zone holds (`5/15`, worst `-0.4661 mm`), **10 assumed terminals**, independent thumb-jog wire collisions in both negative and positive CMC ([cmc_interference](../verification/cmc_interference/README.md)), thermal assumption spread (`14.4–71.8 K`), drive-effort-cut loss within `8 ms`, unpowered/release pickup hazards, `8b`/`8d` & sleeve holds, `55` unverified electrical reference bodies, plus all physical fit, screw depth, strength, heat, wire flex life, stops, encoders, and covers |
| Historical archives (isolated) | Superseded thumb mounts, earlier Slim s0.2, Baseline v1.x (`handcad/`), Contour | Archived reference only | Never mix with HAND20 R120 L8 parts |

Kits `4b` and `4d` are withdrawn; `4c-thumb-stencil-aid` is an independent `thumb_ip_tip` alignment aid & `P4a+P4b` 1:1 mask only (no adhesive selected). Original `8b` panel (right-lip clash `0.001125 mm³`) and `8d` Plate pair (`0.01390653 mm³` distal lip overlap + `1.9833 mm²` coincident shoulder wall; absent from 416 Working hand) remain held; external relieved `8b`/`8d` trials stay detached dry-fit only and never silently replace production. Cover print molds (`10c-cast224-pad-molds`) do not substitute for a matching sleeve.

## Before rebuilding CAD

Use Python 3.12 from `hands/hand20` and install the pinned packages.

```sh
python -m pip install -r requirements.txt
python -m tools.passive_kit --out dist/passive_kit
python3 -B -m tools.working_program validate --proof verification/working416
```

This builds the unpowered [passive hand STEP and STL files](../tools/passive_kit/README.md) (no slicer projects) and validates the offline 416 working motion program ([working-program.md](working-program.md)). For full R120 L8 CAD exports, drawings, and URDFs, see [reproduce.md](reproduce.md).

## Gates

| Step | Do | Go on when | If not |
| --- | --- | --- | --- |
| 1 | [Filament check](kobra-filament.md), [size sheet, ladder coupon, and optional Plate 0 copy trial](first-print.md) | Spool and speed/fan settings verified on a Plate 0 copy (not a released profile), size acceptable, hole fit repeats | Correct print process or stop |
| 2 | [23-part unpowered passive hand](first-print.md#checkpoint-b-one-passive-joint-trial-one-first) (`82` solids incl. `15× DIN 433` under-head flexion washers): trial **one** flexion joint first, then assemble in sequence (`15` off-palm flex → palmar normal + `5` dorsal `M3×14` → `2` wrist `M3×18`) | Washer drops freely into `6.20 mm` bore & seats flat, nylon drag holds, tail `<= 0.25 mm` proud bare (`<= 0 mm` if covered), all 20 joints move freely | Stop, record measurements; swap shorter measured screw/reject if over limit |
| 3 | Settle [appearance and size](hardware-decisions.md#1-appearance-size-and-variants) | You accept the knuckle and finger thickness | Do not order metal or motors |
| 4 | Print the [G1 gauge](../qualification/GAUGES.md) and [Slim coupons](../qualification/slim/README.md), send the [supplier inquiry](evidence/research/j1506_leaded_sample_request_en.txt) and [full questions](evidence/research/motor-supplier-questions.md), then order **one** J1506 sample with mating harness | Written supplier answers (Q1–Q10) in hand | Wait, or choose another drive |
| 5 | Measure that single sample unpowered using the [3-page intake sheet](../qualification/motor_intake/README.md) and [factory-leads guide](../electronics/factory-leads.md) | Dimensions, bore fit, screw depth, clocking, factory lead hoop/exit, and sensing answers agree (no default extra magnetic encoder unless sample needs it) | Revise CAD before cutting metal |
| 6 | Machine one metal root and seat on that motor | Screws seat without bottoming, output runs true, tilt and backdrive acceptable within supplier limits | Change the mechanism |
| 7 | Test one motor on a protected electrical bench | Staged [qualification plan](../electronics/qualification.md) passes | Stop. Do not add motors |
| 8 | Buy three more, build the index finger | Travel, wires, stopping, and temperature checked on one finger | Stay at one finger |
| 9 | Index plus thumb (with machined `17-4PH H900` `thumb_cmc_yoke`), then remaining digits | Each added digit repeats the checks | Do not scale a known fault |

Steps 6 and 7 require metalwork and electrical skill; get qualified help for both. **No step here authorizes live/powered hand operation.**

## Active holds before powered assembly

* **Wiring rear-zone (`5/15`), 10 assumed terminals, and independent thumb jogs — do not cut a speculative harness:** fail-closed rear-zone holds apply across all five spread/opposition spans (`index_spread -0.3355`, `middle_spread -0.0600`, `ring_spread -0.0944`, `little_spread -0.3022`, `thumb_opposition -0.4661 mm` past `OUTER_X=-10.85 mm`), with positive CAD common volume at all **10 assumed terminals** and within each of the 5 bundles (no closure on these holds). Independent thumb jogs (`B1-S3`) collide in **both** negative CMC (`-11°/0°`, `-15°/0°`, `-8.5°/0°`) and positive CMC + bent MCP (`+1°/75°` `-0.152985 mm`; `+5.171875°/75°` Plate clamp; [cmc_interference](../verification/cmc_interference/README.md)) — use staged paired paths only; first fit is supported, stationary, and disconnected only. See [verification.md](verification.md#4-wiring-and-terminal-physical-holds-5-spans-10-terminals-cmc-only-counterexample).
* **Thermal, drive-effort-cut, & pickup hazards (no live duty, power-loss, or load-capacity promise):** [thermal study](../engineering/thermal/README.md) shows `23.5–27.3 K` steady rises at assumed `0.40 W/drive` (`14.4–71.8 K` peak across motor-loss assumptions). Cutting all 20 hand drives during an established lift loses opposing contact within `8 ms` (`75 g` block `8 ms`, `32 g` cylinder `6 ms`; passive damping/friction unmeasured). No finger has a backward-bend hard stop ([travel limiters](../engineering/overtravel/README.md) are outside released CAD). Simulated unpowered `95 g`/`105 g` block approaches strike drive/yoke hardware and overlap `tap_index_dip` (`0.485 / 0.501 mm`), original parked `32 g` release jams at `1.82 N`, and `32 g`/`40 g` cylinder wraps lack native controls.
* **Distinct motion rules:** manual passive dry-fit moves **thumb first with fingers straight, then curls fingers, stopping at touch**. Named nominal CAD paths must route via **`fold` (`via_fold`)** (all seven sampled direct fist shortcuts in Working 416 and all six in Plate 443 collide at `75%`). **`round_ok`** (`81.305°`) is viewer-only display staged through `ready_ok` (no shortcut, not physical contact).

## Step 5, one motor, unpowered

Support the body. Do not clamp the ears or force the output.

1. Photograph the label and confirm the exact shipping model and revision.
2. Fill [measurements.csv](../qualification/measurements.csv) and the [motor intake sheet](../qualification/motor_intake/README.md) with barrel, length, ears (`7.20` fixed-shoulder datum on `J01506-00000 V1.0`), hole positions, output projection, visual rear contacts, and measurement uncertainty. Keep the `2.20 MAX` screw engagement limit pending `Q9` and keep electrical probing of unknown motor pads on **STOP/HOLD** until written supplier constraints are received.
3. Compare with G1. Check seating, clocking, driver access, and the real factory lead hoop/exit room behind the motor. Do not order a default extra magnetic encoder unless the sample proves it is needed.
4. Measure every output screw against the [output stack table](hardware-decisions.md#the-output-joints-do-not-mix); do not insert any screw or pin into the real drive until written Q9 and an approved capped procedure are in hand.

## Assembling the motor hand (R120 L8 rigid CAD findings, not build approval)

Nominal CAD assembly sequence lives in [verification/assembly/SEQUENCE.md](../verification/assembly/SEQUENCE.md). Rigid neutral STEP and FEA screens confirmed **zero hard clashes** at all nine new-carrier stations and across `40 mm` module strokes, with two mandatory fastener-access rules:

* **Opposition ears off palm before `palm_guard`:** among all `36` thumb fasteners, the **only** assembled T4 straight-access blocker is `thumb_opposition_ear_screw_2` against `palm_guard` (`Ø2.5 mm` blade intersects by `3.739 mm³`). **Fit opposition ears on the loose seat before installing `palm_guard`, and remove `palm_guard` for service.**
* **Plain `Ø2.50 mm` T4 blade on all five CMC output counterbores:** a full `Ø3 mm` shoulder at the seated crown intersects by `0.07766 mm³` at every CMC output counterbore. **Use a measured `Ø2.50 mm` plain T4 blade** (`0.075 mm` radial clearance) and **reject any oversize holder at the crown**.
* **Shield screw seats:** the four `M2×8` shield screw seats have zero exact common volume.

### Still to prove by hand

* Real motor leads, factory lead hoop, plug width (`> 16 mm` blocks seat insertion), and wrist duct passage (bare wire ends outward; plugs do not pass through the duct).
* Centering, runout, safe screw engagement on one-piece metal roots, and wire flex life (`PHYSICAL HOLD 5/15`).
* Covers, cast cups, and experimental thermal / little-seat (`A2`) studies (all nominal/untested; never hide a screw you still need).

## Test record

For each physical test, log the date, revision (passive or R120 L8), file name, material, settings, measurement, pass or fail, and a photo. CAD checks, FEA screens, and slicer previews never count as physical results.
