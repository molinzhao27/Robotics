# Opposition wire jig (thumb base)

A small printed fixture for watching the four wires that cross the thumb opposition joint, over its whole travel from −20° to 85°. It copies where the wires leave one motor, where they reach the next, how the two motors turn, and the palm brace the wires pass near the end. No motor and no power.

**CAD only. Nothing has been sliced, printed or tested. The wiring and safety holds stay, whatever this jig shows.** The J1506 lead exit and pinout are still unknown, so the wire ends are the ones assumed in the hand CAD (0.50 mm solder height). If a real motor differs, this jig is wrong.

It is built for the **candidate route** (oppfit165), which `slim/wiring` has used since `2b2f8fd9`:

`Route(5.85, 3.93, -0.09, -3.92, 4.78, -67.77, 4.00, -0.02)`

The clamps of **both** motors belong to this route. Look for **6** on the foot of `fixed_post`, **68** on the foot of `moving_post` and **C** on `cutter`.

The exit height is still undecided (see the 1.20 mm limit below). The jig does not depend on that decision: the clamps hold wire from 0.50 to 0.63 mm, and the steps only show the height.

## Print

Use the single STLs, or `stl/plate_all_8.stl` for all eight at once. A slicer check of the combined file sees eight separate bodies. That is intended.

**Kobra X, 0.4 mm nozzle, PETG, 0.20 mm layers, 4 walls, 25 % gyroid, no supports, no brim.** Use 25 %, not 15 %: the closed skins inside the parts then have no gap wider than 1 mm to cross. All STLs lie the right way. `arm` is meant to be **upside down**. Do not print `review_assembly_85deg.stl` or anything in `legacy_hold`.

| Print | Count |
|---|---:|
| `plate`, `fixed_post`, `brace`, `arm`, `moving_post`, `cutter` | 1 each |
| `cap` | 2 |

Hardware, all sizes from the passive hand: 6 × M3×14, 3 × M3×18, 8 × M3 locknut (DIN 985).

Smooth the round rims of both motor faces and the front edges of the clamps. Leave the long edge of `brace` as printed and remove only strings and blobs.

### What changed for printing

print-review176 rejected the earlier kit. The motor backs, clamps, height steps, caps and brace are unchanged, and so are all angles and hole positions. The pin holes only gained a 0.4 mm countersink. The rest was redrawn:

| Rejected for | Now |
|---|---|
| nut roofs hanging 2.85 mm | 45° roofs in both posts and the plate. The arm prints upside down, so its nut pockets open upward |
| thin walls, up to 4.0 mm² without plastic | wider brace lips with a level top, level notches where the leaning seat met holes, wider ribs on the cutting board |
| three closed holes, all in the engraved marks | block digits with 0.8 mm strokes, only on faces that print upward |

`printcheck.py` lays imitation toolpaths and runs the repo's own print audit on them. On the rejected kit it finds the same three closed holes, the same 4.016 mm² wall and the same 2.85 mm overhang as the real slice. On this kit it finds nothing. **It is not a slice.** The kit still has to pass a real one, and a real print.

## Assemble

1. Bolt `moving_post` to `arm` with two M3×14. The nuts go in the hex pockets of the arm, which face **down**.
2. Slide the arm up onto the round neck of `fixed_post` **from below**.
3. Bolt `fixed_post` to `plate` with two M3×14, nuts underneath. The arm should swing freely and not lift off.
4. Slide two locknuts into the slots on the outer side of the tall pillar, tilted like the slots. Lay `brace` on the sloped seat, push it against both lips, and fix it with two M3×14.
5. Push one locknut into the slot at the back of `fixed_post` and one into the front of `moving_post`. Fit the caps loosely with M3×18.
6. Drop the last M3×18 through the arm into a numbered hole. It is only a pin. Use the outer arm hole for 50, 70 and 80, the inner one for the rest.

In the posts and the plate, the nuts sit against sloped roofs, not flat ones. They centre themselves. Tighten until snug and no further.

## Fit the wires, at neutral

Use insulated wire and **measure its outside diameter first**. It decides the main result (see below). The model uses 0.63 mm. Solid-core wire behaves differently.

1. Cut four wires on `cutter`, one to four bars marking each. Lengths are **40.77, 41.01, 41.36 and 41.86 mm**, of which 3.2 mm at each end is clamped. Aim for ±0.2 mm.
2. Pin the arm at **0°**, the neutral pose. Lay the wires side by side, wire 1 on the side with the small dimple at both clamps.
3. Push each end to its stop and check it through the slit in the cap. Tighten just enough to hold.
4. At 0° the wires should make one smooth, slightly S-shaped sweep, clear of the brace. If not, refit before moving the arm.

## Look and photograph

1. From 0° go up slowly: 25, 50, 65, 70, 75, 80, 85.
2. Come back the same way through 0° to −20°, then return to 0°.
3. Compare the last 0° photo with the first. If the wires do not come back to the same shape, note it.
4. Do it all twice.

At each stop take two photos from at least 50 cm, zoomed in:

* **Top.** Straight down. From 80° the brace hides part of the wires.
* **Square.** Camera level with the plate, facing the round orange face. This is the one to trust near 85°.

Each round motor face is 16.0 mm across and sets the scale. Measure the print first.

| Look at | Mark on the jig | Meaning |
|---|---|---|
| height above each motor face | three steps beside each cap: **1.20**, 1.60 and 2.00 mm | above the first step, the wires are outside the rear space the hand allows |
| gap to the red brace | two small tabs on its edge, **0.55** mm | closer than the tabs, the wires are inside the gap the hand CAD keeps |
| any touch on the brace | the angle, also between stops | not expected on this route |

A strip of paper between wire and brace shows a touch better than a photo. Note everything in [measurements.csv](measurements.csv), with crossed wires, rubbing on a rim, kinks and wires that stay bent.

## What the model expects

In mm, going up, for 0.63 mm wire. Radius is to the wire centre.

| Stop | Smallest radius | Height, fixed / moving | Gap to brace |
|---:|---:|---:|---:|
| −20° | 8.0 | **1.33** / 0.63 | 15.7 |
| 0° | 12.0 | 1.13 / 0.63 | 15.7 |
| 25° | 13.0 | 0.98 / 0.63 | 15.3 |
| 50° | 11.8 | 1.07 / 0.63 | 8.8 |
| 65° | 9.3 | **1.22** / 0.65 | 4.6 |
| 70° | 8.6 | **1.28** / 0.67 | 3.4 |
| 75° | 8.1 | **1.31** / 0.68 | 2.4 |
| 80° | 7.6 | **1.34** / 0.71 | 1.4 |
| 85° | 7.2 | **1.35** / 0.91 | 0.76 |

Going up, this agrees with the wires stored for the route within 0.001 mm. Coming back, the model finds a second resting shape between 82.5 and 77.5°, up to 0.40 mm away, so look twice there. The model has no friction, twist, set or gravity.

### The 1.20 mm limit is not met with 0.63 mm wire

Bold heights are over the limit: below about −7° and above about 63°, at the fixed motor. The solver also lets the wire cut the motor's rim slightly between its 44 points. With finer points the worst cases get a little worse:

| Case, 87 points | Height at −20° | Height at 85° | Radius at 85° |
|---|---:|---:|---:|
| candidate, 0.63 mm wire | 1.38 | 1.37 | 6.8 |
| 0.55 mm wire | 1.20 | 1.24 | 7.0 |
| **0.50 mm wire** | **1.11** | **1.16** | 7.1 |
| 0.5 mm less slack | 1.33 | 1.45 | 5.0 |
| 0.5 mm more slack | 1.44 | 1.44 | 7.7 |
| exit turned 5° more | 1.44 | 1.34 | 7.2 |
| exit turned 10° more | 1.49 | 1.36 | 7.6 |

So of the cases tried, only wire of about 0.50 mm outside diameter stays under 1.20 mm, with just 0.04 mm to spare. That is less than this jig can measure. More or less slack, or turning the exit further, did not solve it. With 0.63 mm wire, the hand needs about 0.2 mm more room there or a lower solder joint.

## If the wires do something else

| Seen | Likely cause | Try |
|---|---|---|
| higher than 1.60 at the fixed face | too much slack or an end not on its stop | reseat, check through the slit |
| touches the brace at 85° | wire row turned or too long | check for the marks 6 and 68, measure the wires |
| tight or pulled at −20° or 85° | cut too short | cut again, do not stretch |
| one wire bows out alone | uneven length | replace that wire |
| different shape going up and coming back | friction, set, or the second resting shape | repeat with fresh wire, keep both readings |
| wires cross | swapped order or twist | check the dimple side, relay without twist |

Change one thing at a time. Any other length also fits the clamps and can be cut with a ruler. Another angle at either motor needs new posts, see below.

## Do not read a radius off a photo

The bend is not flat, and a photo flattens it. At 85° the tightest spot has a 7.2 mm radius but looks like 16 mm from the top. In the square photo it looks like 6.2 mm. Two photos cannot approve a radius, and slow moves by hand say nothing about flex life.

## Tolerances and limits

* **Measure the print before use.** Motor faces 16.0 mm across, brace 4.0 mm thick, first step 1.20 mm. If the step is off by more than 0.1 mm, write down its real height and use that. Read the steps as ±0.1 mm at best, so the jig cannot tell 1.16 from 1.24.
* Pin and hole play is worth about ±0.5°.
* The clamp holds the row as a group. Single wires can sit up to about 0.25 mm off, more with thinner wire.
* Do not trust a brace gap reading finer than about 0.3 mm.
* A physical reading always wins over the tables.
* Not covered: other wires on the same motors, covers, connectors, the rest of the palm, heat and current.

## New pin or cut data

Put what changed in a JSON file, for example `{"trim_mm": 0.5, "pin_hole_mm": 3.2, "note": "where it comes from"}`. `route` takes the eight numbers of a new route. Then:

```sh
python -m qualification.opposition_wire_jig.export --out OTHER --variant new.json
python -m qualification.opposition_wire_jig.printcheck --stl OTHER/stl --out OTHER/printcheck.json
```

The kit, its manifest and a note in the folder say **not approved**, whatever the numbers are. The wire model and the other checks are not run for it.

## Old route, on hold

`legacy_hold/` has the two posts and the cutting board for the route of commit `dddd930d` (heading −97.77°, slack 8.97). It is a reference only and is **not to be printed**. In the model those wires touch the brace from about 73° and stand up to 2.8 / 4.0 mm off the motors. The clamps are those of commit `4db1592f`, on the new bodies, marked 4 and 98.

## Rebuild and check

From `hands/hand20`, one at a time, each about two minutes or less on one core. `OLD` is the `slim/wiring` folder of `dddd930d`, `SNAPSHOT` the frozen 412-part export.

```sh
J=qualification.opposition_wire_jig
python -m $J.export --out OUT
python -m $J.printcheck --stl OUT/stl --out OUT/printcheck.json
python -m $J.predict --dress candidate --out OUT
python -m $J.predict --dress legacy --out OUT
python -m $J.check frames --snapshot SNAPSHOT/out --predicted OUT --out OUT
python -m $J.check frames --dress legacy --snapshot SNAPSHOT/out --wires OLD --predicted OUT --out OUT
python -m $J.check motion --out OUT
python -m $J.check motion --dress legacy --out OUT
python -m $J.check access --out OUT
python -m $J.check wires --predicted OUT --out OUT
python -m $J.check views --predicted OUT --out OUT
python -m $J.check limit --predicted OUT --out OUT
python -m $J.check collect --out OUT
python -m $J.proof --predicted OUT --out OUT
python -m pytest qualification/opposition_wire_jig
```

The clamps match the position and direction of the candidate's straight wire ends within 0.001 mm and 0.01°. The straight part of the brace edge matches the exported palm. Results are in [results.json](results.json).
