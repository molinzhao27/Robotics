# G1 form gauge and wide-baseline G2 centring cup

All print packages remain on physical hold until actual spool/process verification (see [Kobra filament](../docs/kobra-filament.md)). The following conditional unpowered plan is not a release.

**Print these after the clearance ladder and before buying metal parts. Neither gauge is powered, threaded or strong enough to carry load.** They follow the published Mosrac J1506 outline. No drive has been measured, so a good fit on G1 shows that your parts match the drawing. It says nothing yet about a delivered drive.

**G2 is for the wider baseline adapter and arm only.** In nominal CAD the old cup overlaps the Slim s0.2 root by 35 mm³. Use the [Slim coupon kit](slim/README.md) for the Slim root and rear lead space. Printed cups are for fit practice only.

![G1 end view and a section with G2 fitted](gauges.svg)

| File in [gauges/](gauges/) | Use |
| --- | --- |
| `g1_front`, `g1_rear` STL | Print and join. True ear outline, all nine hole positions, blank station, output face |
| `g1_reserve` STL | Loose Ø12.9 × 3.15 disc for baseline rear wiring space |
| `g2_trial` STL | Baseline fit, tool access and removal practice only |
| `g1_master`, `g2_master` STEP | Exact nominals for machining. G2 fits only the wider baseline |

The older dummy, 02 and 03, checks the printed seat and the Ø16 envelope. Its square ears and missing holes cannot show whether a mounting pattern is right. For a hinge that turns, use the separate passive joint in `prototype/`.

## Print

Kobra X, 0.4 nozzle, PETG, first layer 0.20 high and 0.42 wide, four classic walls, 40% infill, outer brim 3, no supports. Keep the orientation supplied. **Use 0.10 layers for G1**, because its output projection is only 0.10.

| G1 height above the ear seat | CAD | 0.10 layers | 0.16 layers |
| --- | ---: | ---: | ---: |
| Ear thickness | 1.50 | 1.50 | 1.48 |
| Output hole floor | 6.60 | 6.60 | 6.60 |
| Fixed rim | 8.70 | 8.70 | 8.68 |
| Output face | 8.80 | 8.80 | 8.84 |

These are ideal layer heights. Measure the print.

1. Trim the brim and first-layer bulge from the ear seat of `g1_front`. That face locates everything else.
2. Record two barrel diameters and the front height. Aim for 15.90 to 16.05. An undersize gauge can pass a bore that is too small, so correct the outside size and reprint.
3. Clear strings by hand. Output holes are Ø1.80 so an M1.6 screw drops in freely. Ear holes are Ø1.40 because a larger hole would leave less than one 0.42 line outside it. Probe them with a smooth Ø1.2 pin.
4. Push the halves together dry. Lay them in a square corner so both barrels and two ears touch each face. Glue only when no step can be felt, then keep the glue off the ear seat.

## Use G1

* **Seat.** Drop G1 into the actual seat from the output side. All four ears should sit flat. Look through each Ø1.90 seat hole for an even ring around the ear hole. A Ø1.2 pin should pass all four without pushing G1 sideways.
* **Clocking.** Put the station without a hole at +Z. Fit the adapter and arm. All five screws should drop through and turn freely between finger and thumb. If one lands on solid plastic, the part is rotated or mirrored.
* **Screw reach.** With the real adapter and arm clamped flat by hand, drop in each actual screw. Its head must touch the arm before its tip reaches the 2.2 floor. The floor exists only in this gauge. Measure each hole floor first.
* **Rear.** Tape on `g1_reserve` and check the pocket, cover and lead path.

Never screw threads into the plastic or drive the gauge with a motor.

### Limits for the output screw

The drawing says **M1.6 × 0.35, thread depth 2.2 MAX**. It gives no minimum. In the vendor STEP the five holes run straight through a 2.40 flange with nothing to stop a long screw, so treat 2.2 as an insertion limit and ask Mosrac for usable depth.

Reach = under-head length − measured adapter − measured arm. A 5.00 screw through 1.50 + 1.60 reaches **1.90**. NBK's published table gives SNZCXS-M1.6-5 a Ø2.4 × 0.5 head, No. 4 drive and 0.1 N·m maximum torque. We found no length tolerance, so measure every screw. For our 0.15 margin, the largest acceptable length is measured stack + 2.05, or 5.15 at nominal.

**NBK's 0.1 N·m is a limit for the screw. Mosrac publishes no tightening torque for the drive, so this guide gives none.** The same applies to its 1.50 thick ears. A nominal SNZCXS-M1.6-4 through the 2.50 seat ends level with the far ear face. Check that a long one stays clear of G2, which starts 0.50 beyond.

## When G2 helps

Screw holes of Ø1.90 let the adapter and arm shift. G2 slides over the fixed Ø16 barrel and holds both Ø13.2 edges while the five screws are started. It stops on the fixed rim and stays 0.30 or more from the turning face. A straight Ø3 driver path stays open at all five screws, and the cup pulls off along +X past the arm.

| Estimated axis shift, mm | 95% of joints | Worst sampled |
| --- | ---: | ---: |
| Screw holes only | 0.31 | 0.41 |
| Machined G2, ears still loose | 0.23 | 0.29 |
| Machined G2 with the ear side also held to 0.05 | 0.11 | 0.13 |
| Trial print as drawn | no gain | reject |

G2 fixes the output side only. The seat needs its own locating feature, owned by the seat design. The estimate also leaves out runout between the Ø16 barrel and the true output axis, which Mosrac does not publish.

Proposed limits for a machined G2: barrel bore 16.04 to 16.06, land 13.24 to 13.26, both cut in one setting, total runout 0.03 or less. The adapter and arm roots must be round and at least Ø13.17. Then check the actual parts:

```sh
python centring.py --cup 16.05 --barrel 15.99 --land 13.25 --root 13.18 --coax 0.015
```

Enter measured values. `coax` is half the total runout. The command rejects anything over 0.10 on the output side. To adjust a printed practice cup, compare its bores with the CAD and rebuild with `python gauges.py --barrel-bore … --land-bore … --out trial2`.

Fit the machined G2 only with the drive disconnected. It should slide on with light finger pressure. Start all five screws, remove the cup, then check the arm with an indicator. **Take G2 off before anything turns.**

## First real drive

Keep it disconnected and unpowered, and keep practice pilots on printed `G1`/dummy parts and off-board continuity checks on empty cables/PCB strictly distinct from an unknown motor. Support the fixed body and never clamp the ears or force the output. Obtain written technical answers to `Q1–Q9` ([motor-supplier-questions.md](../docs/evidence/research/motor-supplier-questions.md); `Q10` is commercial) before probing or inserting pins/threads. Fill in [measurements.csv](measurements.csv), including your measuring uncertainty.

1. Photograph the label and confirm the revision (`SUS304` housing, `100:1` ratio on `J01506-00000 V1.0`). The vendor STEP is named DQ1508 inside.
2. Barrel OD at three stations (`Ø16.00 +0/-0.01` requires a `0.001 mm` micrometer — `0.01 mm` calipers cannot settle it), overall reference length `(19.10)`, both ear faces, and ear spans. Note `J01506-00000 V1.0` dimensions `7.20` (untoleranced) from the **fixed front housing shoulder** (`7.30`/`8.80` are derived from the rotating output extremity `+0.10 +0.005/-0.040`) and publishes only two toleranced axial dimensions: **`5 +0/-0.07`** (front section) and **`14.8 ±0.1`** (fixed shoulder to rear seam).
3. Ear and output hole positions. The `±0.01` circles (`Ø19.2 ±0.01`, `Ø10.20 ±0.01`) need an optical method while Q9 is held; pins require written Q9 and a supplier-approved capped procedure. Calipers cannot settle them.
4. Output face OD (`Ø13.40 +0/-0.005` requires a `0.001 mm` micrometer), projection in four places (`0.10 +0.005/-0.040`), and any proud insert at the blank station.
5. **Max screw engagement limit (`2.20 MAX`, unknown minimum — HOLD pending `Q9`):** `J01506-00000 V1.0` calls out `5×M1.6×0.35 螺纹深度2.2MAX` with **no published minimum**, and the vendor STEP runs open-through `2.40 mm` with no floor — never treat `2.20 MAX` as a confirmed bore floor or minimum usable depth. Hold pin/thread insertion on an unknown drive until written OEM clarification (`Q9`) and a supplier-approved capped procedure.
6. Visual rear-contact inspection (`J01506-00000 V1.0` uses **First-Angle Projection**, rear view looking `-X → +X`) and lead exit/bend against the `3.15` reserve (or `1.70` Slim tail budget). **STOP / HOLD on DMM continuity, diode, ohms, or HV insulation probing** of unknown motor pads until written supplier pinout/ESD constraints (`Q6`) and a supplier-approved unpowered test method are in hand (no energization; never rely on an inferred threshold to permit probing).
7. Output runout and clocking (rear-pad clocking vs `+Z` blank is unverified on hardware), only with the supplier's approved way to turn it.

```sh
python oem.py --log measurements.csv
```

Use one log per motor. Enter the same nonblank `sample_id` on every `sample` row with readings. Mixed or missing IDs stop the check before it reports any dimensions.

`ok` needs the whole uncertainty range inside the limit. Blank readings, missing uncertainty or coarse tools leave the result **incomplete**. Limits marked *our screen* cover dimensions with no published tolerance. A dimensional mismatch exits with code 1. Even if all other dimensions pass, Q9 stays on hold and the calculator exits with code 2.

## Rebuild and check

From this directory, then from `hands/hand20`:

```sh
python gauges.py --out trial_gauges
python -m pytest -q verification/interface
```

The [checks](../verification/interface/) measure the exported STL and STEP files against a second reading of the drawing. Ten wrong forms must fail, including a Ø15 barrel, moved or square ears, mirrored output holes and holes that are too deep. The original dummy must fail as an OEM form too. Set `J1506_STEP` to your own downloaded vendor STEP for a direct comparison. That file is not stored here.

Sources: [Mosrac J01506-00000 V1.0](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf), [NBK SNZCXS-M1.6](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/miniaturescrew/SNZCXS/SNZCXS-M1.6/). The NBK values were read from search excerpts of its pages because its PDF refused the download. Confirm them when ordering.

The outline checker also includes the published front-section and shoulder-to-rear-seam bands. The output screw engagement cap is a separate Q9 hold, not a measured thread-depth acceptance band; `--log` remains incomplete until the hold has separate evidence. Do not probe a motor to complete this row.
