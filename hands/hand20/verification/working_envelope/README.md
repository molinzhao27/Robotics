# Working envelope for HAND20 R120 L8

**Physical release remains on hold.** Five moving spans exceed the 10.85 mm rear plane. The 416-part hand has 44 digitally cleared native moves and 12 additional display routes in the sealed digital program. A clear route does not resolve the packaging, terminal or jacket findings below. There is no permission to cut a harness, install a guard, run motors or apply a load.

## What was checked

`results.json` belongs to the production working hand with four cast fingertip cups. Its inputs identify the neutral manifest, parent receipts, STEP, GLB, skeleton, G1 motion guard, registered contacts, waypoints, program, source files and wire bank. The working assembly excludes the optional metal CMC guard and any covers. The two parent manifests identify its provenance. Neither parent's motion results apply here.

`binding.py` uses the unchanged sealed reader in `tools/working_program`. It reconciles the 20 hinge records, 44 native measurements and 88 recorded native readbacks with the exact registered vectors and leg permissions. It checks the receipt and hashes for the working STEP, GLB, 416 STLs and their neutral placement. The 631-solid count comes from the production STEP readback. No STEP rebuild or native collision sweep is performed.

`current.py` reads all 56 routes in both directions at synchronized timing and the two registered 10% offsets. It checks 2,870 ordered knots across 336 cases. Reversal flips the timing sign. Each of the six selected spans is evaluated at its own unique joint angles using the registered free-span G1 curve, with 0.0005 mm chord sag and at most 0.4 mm subdivision. The stored witness includes the route, signed stress, zero-based knot, lane and centre in world millimetres. These are knot samples. They give no continuous motion or tracking guarantee.

## Rear plane

Values are signed jacket excess in mm, measured in the first motor's drive frame. Positive values extend past the plane. The first column uses the sealed full-travel samples. The other columns use program knots and may miss intervening extrema.

| Crossing | Full travel | Native knots | Display knots |
|---|---:|---:|---:|
| Index spread | +0.333789 | +0.333789 | +0.138913 |
| Middle spread | +0.059306 | +0.029626 | +0.004518 |
| Ring spread | +0.093660 | −0.009676 | −0.014403 |
| Little spread | +0.300965 | +0.221196 | +0.002125 |
| Thumb opposition | +0.464077 | +0.421058 | +0.261746 |
| Thumb CMC | −0.170000 | −0.170000 | −0.170000 |

The bank has 15 moving spans. Five of the six crossings selected for this rear-plane check fail. The full-travel receipt samples a 0.25° grid plus named, staged and inspection commands. The strict test retains the original 0.0001 mm numerical allowance. A packaging excursion alone does not imply interference with another part. In the independent rear study, the original sections beyond the plane had at least 0.6177 mm to other rigid bodies and 1.3011 mm to other looms after allowances at its samples. That study also found nominal CAD intersections with both assumed terminations of all five spans and within each of the five bundles. The motion guard excludes own terminals and does not check within a bundle.

At 85° opposition the bank leaves 0.8333 mm to the palm frame. The rejected guide trial instead interferes by 0.0374 mm. This is an isolated witness. No guide or travel change is included. The nominal CMC jacket with doubled growth allowance is tangent to the rear plane. A 0.020 mm lift can fail it even when the nominal jacket stays inside. Of the 34 CMC study cases in the former cut window, all met bend and reach requirements, only 4 fit the fixed caps, 30 showed jacket separation and 9 failed the enlarged pocket. **Cutting remains on hold.**

## Program limits

Round OK is for display only. From neutral, open, personal or rest the approved display staging goes through `ready_ok` with the thumb settled before closure. The thumb pitch is 81.305° against an 80° contact ceiling. The original `near_ok>round_ok` leg remains blocked at −10% thumb timing, stage 2. The index pinch is a different endpoint. See the [tip audit](../../tools/thumbaudit/README.md).

## Offline verification

From the HAND20 root in the project Python environment, set `HAND20_WORKING_EXPORT` to the production neutral directory. The default command verifies exact sources, export bytes, report and both fixtures without editing them.

```sh
python -B -m verification.working_envelope.current --working-export "$HAND20_WORKING_EXPORT"
python -B -m pytest -q -p no:cacheprovider verification/working_envelope/test_current.py
```

Add `--out DIR` to stage newly derived report and fixture files under that directory. For optional parent-export refusal tests supply `HAND20_CORE_EXPORT` and `HAND20_PLATE_EXPORT`.

`wire_evidence.json` is a compact extract of five sealed wiring receipts and two rear-clearance receipts. Its byte hash is pinned in `current.py`. To match the extract directly against the original evidence, add both `--wire-results DIR` (containing the wiring study's nominal, neighbours, terminals, tolerance and sections JSON) and `--rear-proof DIR` (containing the rear study's summary and opposition contact JSON). `receipts.py` checks every original digest before extraction. No wire solve, cover, optional guard or FCL path campaign is repeated.

The separate v2 `check.py` and `tolerance.py` study tools remain available for research. Their historical optional-guard, build-error and cutting conclusions are excluded here. Keep any study output in its own directory. `HAND20_GUARD_STUDY` accepts only a separately matched optional-guard study for the corresponding deflection test. For full source regeneration and its separate source-key requirements see [the reproduction guide](../../docs/reproduce.md).
