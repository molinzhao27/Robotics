# Thumb wire jig (CMC joint)

A small printed fixture for watching the four wires that cross the thumb CMC joint. It copies where the wires leave one motor, where they reach the next, and how the two motors turn. No motor and no power.

**CAD only. Nothing has been sliced, printed or tested.** The J1506 lead exit and pinout are still unknown, so the wire ends are the ones assumed in the hand CAD (0.50 mm termination). If a real motor differs, this jig is wrong until `slim/wiring/routes.py` is updated. A good result here does not lift the wiring hold.

`slim/wiring/coupon.py` covers joints with parallel motors and refuses this one, because its motors sit 70° apart.

## Print

Kobra X, 0.4 mm nozzle, PETG, 0.20 mm layers, 4 walls, 15 % infill. The STLs are already the right way up. They are drawn to print without supports. The longest bridge is about 6 mm, over the nut slot in the fixed post.

| Print | Count |
|---|---:|
| `plate`, `fixed_post`, `arm`, `moving_post`, `cutter` | 1 each |
| `cap` | 2 |

Hardware, all sizes from the passive hand: 4 × M3×14, 3 × M3×18, 6 × M3 locknut (DIN 985).

Smooth the round rims of both motor faces and the front edges of the clamps. The wires rest on them.

## Assemble

1. Bolt `moving_post` to `arm` with two M3×14. The nuts go in the underside of the arm.
2. Slide the arm up onto the round neck of `fixed_post` **from below**.
3. Bolt `fixed_post` to `plate` with two M3×14, nuts underneath. The arm should swing freely and not lift off.
4. Push one locknut into the slot at the back of `fixed_post` and one into the front of `moving_post`. Fit the caps loosely with M3×18.
5. Drop the last M3×18 through the arm into a numbered hole. It is only a pin. Use the inner arm hole for 0, 9, 29 and 57, the outer one for 25, 33 and 65.

## Fit the wires

Use insulated wire of 0.50 to 0.63 mm outside diameter and measure it. Other sizes, and solid-core wire, behave differently.

1. Cut four wires on `cutter`, one to four bars marking each. Lengths are **40.10, 40.25, 40.41 and 40.60 mm**, of which 3.2 mm at each end is clamped.
2. Set the arm at 29°. Lay the wires side by side, wire 1 on the side with the small dimple at both clamps.
3. Push each end to its stop and check it through the slit in the cap. Tighten just enough to hold.

The clamp holds the row as a group. A 0.4 mm nozzle cannot print walls between wires at 0.75 mm pitch, so single wires can sit up to about 0.25 mm off, more with thinner wire.

## Look and photograph

Go 0 → 65 and back, pausing at 9, 25, 29, 33, 57 and 65. At each stop take two photos from at least 50 cm, zoomed in:

* **Top.** Straight down. The blue motor face should look round.
* **Square.** Facing the orange motor face, camera tilted down about 20°. That face should look round.

Each round face is 16.0 mm across, so it sets the scale. Measure the print first. The marks on the blue wall are 5 mm apart, but it stands behind the wires, so use it for height only.

Note in [measurements.csv](measurements.csv):

* whether the wires rise above the two small fins beside each cap. The fins end at the limit of the motor's rear zone, 1.20 mm above the face.
* wires that cross, rub on a rim, kink or stay bent.

## What the model expects

The wire model used for the hand holds the wires behind a flat limit at each motor face. That limit is not a part. The table drops it, as the jig does. "Out" is how far the wires stand off the fixed / moving face, **limit 1.20 mm**.

| Stop | Smallest radius, hand CAD | Smallest radius, jig | Out, fixed / moving |
|---:|---:|---:|---:|
| 9° | 7.05 | 9.18 | 1.82 / 1.04 |
| 25° | 5.65 | 7.92 | 1.47 / 0.85 |
| 29° | 5.66 | 7.56 | 1.43 / 0.88 |
| 33° | 5.64 | 7.22 | 1.44 / 0.89 |
| 57° | 5.90 | 6.21 | 1.68 / 1.12 |
| 65° | 5.36 | 5.86 | 1.74 / 1.21 |

Radii are to the wire centre, in mm, moving from 0° to 65°, and repeat runs differ by up to about 0.15. So the model says loose wires leave the rear zone at the fixed motor at every stop. **That is the main thing to check.** The model has no friction, twist, set or gravity.

## Do not read a radius off a photo

The bend is not flat, and a photo flattens it. At 9° the model's tightest spot has a 9.2 mm radius and would look like 45 mm from above. At 65° a 5.9 mm bend looks like 13 mm in the square photo. Other places look tighter than they are. Two photos show where to look. They cannot approve a radius, and a few slow moves by hand say nothing about flex life.

## Not covered

* Thumb opposition at 85°. It needs its own two posts, a wider plate and a printed copy of the palm brace, which the wires touch from about 70°.
* Neighbouring wires on the same motors, covers, connectors, heat and current.
* CMC below 0°. Pin and hole play is worth about ±0.5°.

## Rebuild and check

From `hands/hand20`, each line under a minute on one core:

```sh
python -m qualification.thumb_wire_jig.export --out OUT
python -m qualification.thumb_wire_jig.predict --out OUT
python -m qualification.thumb_wire_jig.check endpoints --snapshot SNAPSHOT/out --out OUT
python -m qualification.thumb_wire_jig.check motion --out OUT
python -m qualification.thumb_wire_jig.check wires --predicted OUT/predicted.npz --out OUT
python -m qualification.thumb_wire_jig.check views --predicted OUT/predicted.npz --out OUT
python -m qualification.thumb_wire_jig.check collect --out OUT
python -m qualification.thumb_wire_jig.proof --predicted OUT/predicted.npz --out OUT
python -m pytest qualification/thumb_wire_jig
```

`SNAPSHOT` is the frozen 412-part export. The clamps match its wire ends within 0.02 mm in the neutral and hero poses. Results are in [results.json](results.json).
