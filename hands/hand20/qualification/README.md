# HAND20 • First print and one-drive fit check

All print packages remain on physical hold until actual [spool and process verification](../docs/kobra-filament.md). The following conditional unpowered bench plan is not a release.

**Start with [01_ladder.stl](exports/01_ladder.stl) alone. No actuator needed.** Use the other four parts to rehearse assembly and removal, check packaging and learn how to measure a passive hinge. All lengths and diameters are in mm. The kit has passed CAD and mesh checks. Physical fit is unknown.

**These five parts are only checked against each other.** The dummy has square ears and no screw holes, so a good dry fit cannot show that a mounting pattern suits a real J1506. Use [G1 and G2](GAUGES.md) for ear shape, hole positions, clocking and screw reach.

[STEP and STL files](exports/) · [Nominal dimensions](guide.svg) · [Blank measurement log](measurements.csv) · [CAD checks](exports/report.json) · [Drawing comparison](exports/compatibility.json) · [Form and centring gauges](GAUGES.md)

## 1 • Pick a printed clearance

Kobra X, PETG, 0.4 nozzle, 0.16 layers, four classic walls, 40% infill, 3 outer brim, no supports. **First layer 0.20 high, line width 0.42.** Keep the flat faces down as exported, 100% scale, labels up. Use the same spool, settings and hole compensation for trial and repeat. Keep openings free of brim.

The HAND20 slicer check found the stock 0.50 first-layer width missed the midpoint of each 0.45 web beside the seat bore on layer one. At 0.42, all four midpoints had nominal bead coverage on all 25 layers. All 20 ladder holes and five slot centres stayed open. The smallest predicted witness opening was about Ø1.87. Check the actual first layer, gaps, strings and detached webs before using the plate. Toolpaths cannot establish strength or hole size.

1. Cool, remove the brim and check the **50 × 41 × 4** plate with calipers away from corner radii. Leave holes as printed for the first reading. Record filament, profile, compensation, actual dimensions and gauge sizes.
2. With slots up, read **left row number + bottom column number**. For example, 1.6 and .3 means Ø1.9, with 0.3 added across the diameter. Rows are 1.0, 1.6, 2.0 and 3.0. Columns add 0 through 0.4 in steps of 0.1. Start at the largest hole and work smaller. Use actual hardware or measured smooth gauges, never turn a thread into the plastic. Check both faces. Pick the smallest repeatable free pass for clearance screws and a smooth, low-play turning fit for pins. Record jams and fall-through. Repeat the selected fit on a second print. Vertical holes only.
3. The **six-deep edge slots** are labelled directly, 0.6 / 0.8 / 1.0 / 1.5 / 2.0. Compare an offcut of the intended cover, seam and pad separately. Record which slots slide freely and which compress, snag or scuff. Also try scrap cord through the 1.0 row if useful. A slot screen says little about stretch over a bent knuckle.
4. Stop for cracks, whitening, fused holes, missing walls, unreadable labels or inconsistent repeats. Correct the process or regenerate the affected part. Keep the original uncompensated result. Do not transfer a small-hole offset blindly to the large seat.

![Plan and section of the nominal fit kit](guide.svg)

## 2 • Rehearse seating and removal

Print one each of [02_front](exports/02_front.stl), [03_rear](exports/03_rear.stl) and [04_seat](exports/04_seat.stl). Have a small padded bench clamp, calipers and a catch tray. There are **no motor screws** in this kit.

* Measure both Ø16 barrels across two directions and near each end. Check the two ear spans, thickness, peg and socket. With the square band down on 02, insert the Ø7 × 4 peg of 03 from below into the Ø7.4 through hole until the shoulders touch. The peg overlaps the front part. Assembled length is **8.8 + 10.3 = 19.1**. Hold the loose halves together. A loop of scrap line through the dummy can prevent loss during handling. Remove the loop for length checks. Only the dummy has a through passage.
* Clamp **04 only** between its two grooves, marked face up, right groove at the bench edge. Keep both the large bore and its underside clear. Support the rear half from below. Lower the assembled dummy rear first into the Ø16.4 opening. Align ear flats with the plate. Check for rocking, corner contact, drag and a nominal **6.3** rear protrusion below the 4 thick plate. Check clearance in the candidate hand pocket with the assembled dummy as well. Rotate the square in the pocket to check sensitivity to clocking. Allow an extra 3.15 behind the rear face as a preliminary wiring reserve, 22.25 total. Add a separate scrap lead or connector mock-up and check its actual bend and removal path.
* Lift from below while holding both halves. If the peg sticks, use a blunt tool narrower than Ø7 but wider than Ø3 from the front of **the dummy only**. Reprint any binding part. Keep glue, drivers and press fits away from this trial.
* For one disconnected sample, first measure the complete stack, ear locations from the output extremity, barrel OD, plug, exit and retrieval path. Only try the seat if the measured sample clears the bore and the ears overlap the land. Support it continuously by its stationary body. Leave the leads free. Use the four Ø1.9 holes on the Ø19.2 pitch circle as **visual witnesses only**. Do not insert fasteners into the drive, twist the output or clamp the housing. Lift the body straight back out. If the wiring obstructs insertion or removal, revise the fixture before proceeding.

## 3 • Practise the measurement on a loose hinge

Remove the dummy or sample. Print [05_arm](exports/05_arm.stl). Use a smooth Ø2 × 12 pin, a short loose cord and optionally a small force gauge. The pin end rests on the bench through the plate. Set the arm on top with its labelled Ø2.3 hole over the matching left hole. Drop in the pin from above, leave its top accessible, point the arm left and check a gentle ±45° sweep. Pull the pin straight up for removal. No threaded shank, nut or retainer is needed for this horizontal tabletop exercise.

At the Ø2 eye, pull gently in plane perpendicular to the arm. Record first motion in both directions, three repeats each at several starting angles. Measure the actual perpendicular distance from pin axis to the taut line. Torque in N·m = force in N × distance in mm / 1000. At 50 mm, 0.40 N would mean 0.020 N·m. This illustrates the units. Pin play, sliding on the plate and line position affect the result. Stop for binding, tipping or lifted pins. **This arm measures fixture friction only.** It cannot attach to or qualify an actuator output.

Before ordering a set, verify the supplier revision, fit, leads, driver, protocol and allowable bearing loads. Actual breakaway requires a separately supported and secured output adapter and the supplier's approved torque-disabled procedure. Compare bare, wired and covered motion on that fixture, then confirm thermal limits and reversibility on one finger. A free dummy fit alone leaves these questions open.

## Rebuild or substitute measurements

Use Python 3.12 with CadQuery 2.8, NumPy, Shapely 2, Trimesh and NetworkX. Run here. The builder compares every profile with the [published outline](oem.json) and stops before writing files if they disagree. No printer, slicer or network access is used.

```sh
python build.py --out trial
python checks.py trial
python build.py --actuator ../config/actuator-evidence.json --printer ../config/printer.json --out drawing
python build.py --actuator ../config/actuator-evidence.json --sensitivity --out larger
python checks.py larger
```

* Copy [profile.json](profile.json), edit the values and basis, then run `python build.py --profile measured.json --out measured` and `python checks.py measured`. If the measured drive disagrees with the drawing, resolve its revision first, then add `--non-oem "reason"` to build for it. Keep variants separate. The guide above shows defaults. For each new kit use its report and part engravings. The seat and pivot labels support 0.01 increments. Fit options are **diametral**. A 0.4 addition leaves a nominal 0.2 per side when centred.
* Ear stations are distances toward the rear from the outermost output face. The square envelope covers the station interval. Use measured enclosing spans, including any offset from the axis. The rear reserve changes the reported stack only. For unknown mounting patterns set `stator_witness_pcd_mm` to null. The script rejects a witness web below 0.4. This geometric limit cannot guarantee extrusion. Only the four diagonal witnesses are supported.
* Enter absolute ± bounds for measured dimensions and printed bore error, including instrument and repeat uncertainty. Unknowns stay null. The report adds worst-case bounds for the seat gap, ear thickness, rear length, stack with fixed reserve and maximum ear sweep. A lower gap bound at or below zero indicates possible interference. The gap model compares the real body to the printed seat. Include dummy print error separately when checking the surrogate.
* `--actuator` overrides OD, length, ear stations and basis with [the drawing reference](../config/actuator-evidence.json). `--sensitivity` selects only its explicitly invented Ø18 × 22 case, retains the assumed ear band and drops the witness pattern. Conflicting catalogue labels and the swept diameter are never treated as barrel measurements. [HAND20 interface](../config/skeleton.json) gives the nominal seat, witnesses and rear reserve. [Kobra X settings](../config/printer.json) supply the default 260 mm bed size.

### Evidence and limits

The [Mosrac drawing](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf) and provisional STEP support the reference envelope. The archive has a DQ1508 naming conflict. The dummy extends the full barrel to the output plane and uses solid square corners. Its 22.63 diagonal exceeds the provisional rounded ear sweep of 21.49. A corner clash calls for a sample check. No output pilot, bolt depth, ear thread engagement, connector, mass or bearing behaviour is reproduced. The 19.1 length is a reference dimension. The actual toleranced stack, seating faces, runout, clocking and moving lead envelope remain unresolved.

The builder checks one valid solid per STEP before and after import, mesh winding, connectedness, volume, bed contact and absence of downward faces above the bed. It tests the seated dummy and the independent hinge at three positions. The separate mesh check sections all five STLs at Z = 0.71 and compares hole locations and sizes and open slot widths. The nominal kit passed with **30 bores and five slots**, the larger case with 26 bores and five slots. These results apply to exported geometry. `compatibility.json` separately records whether the profile agrees with the drawing and lists what the dummy leaves out. A nominal match is never a hardware pass. No parts were physically tested.
