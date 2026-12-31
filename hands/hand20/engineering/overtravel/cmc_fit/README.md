# Second pair of thumb CMC clips

**A study, not a release. Verdict: no-go as wire protection at full travel, and no-go under motor power.** It is a better trial pair than [the first one](../cmc/README.md), to be turned by hand only. Nothing here has been made, fitted or loaded. Travel, poses, motor, wiring, covers and the 412 released parts are unchanged.

| The three open points | Result |
| --- | --- |
| Bend clip stood 0.17 mm into the Pearl cover at rest | **Solved.** Every solved cover clears both clips by at least 0.38 mm |
| Bend clip let the joint go about 5° too far | **Better, not solved.** 3.4° at worst instead of about 7° in the same, stricter sum |
| Loads on the yoke, ears and bearing unchecked | **Checked. Not good enough at peak torque** |

## Why no clip can finish the job

- **The wire bends tighter past 65° than at 65°.** So every stop outside the travel costs bend radius, however good it is.
- **The two released yokes give 1.1° by themselves** at 0.90 N·m. The seat ring is only 0.85 mm thick beside the motor bore.
- **The stop arm cannot exceed 7.0 mm.** That is where the flat end of the CMC yoke stops. So the motor bearing takes at least about 129 N extra at 0.90 N·m, and 50 N at 0.35 N·m. No rating is published.

**A lower bend limit is the only change found that would keep the wires inside today's 65° shape.** An earlier version of this page suggested 61.5 to 62.5°. That was too generous: it left out the error in finding the angle by hand, and it looked only at the named poses. [TRAVEL.md](TRAVEL.md) has the full sum. 60° leaves a small reserve, but refuses the opening pose of both clean pickups. It is the owner's decision and is not made here. Peak torque would still need a stiffer opposition yoke, a rated bearing and a released ear screw torque.

## How far it can go

Degrees past the limit, worst case. Motor bearing play is **not** included because nobody has measured it: each 0.01 mm adds 0.09°. The error in finding the limit by hand is not included either, and adds degree for degree.

| | Back | Bend |
| --- | ---: | ---: |
| Set by hand to a 0.05 to 0.15 mm gap at the limit | 0.4 to 1.3 | 0.4 to 1.3 |
| Worst with 0.35 N·m on it | 2.1 | 2.4 |
| **Worst with 0.90 N·m on it** | **3.0** | **3.4** |

Wire radius in bending, from the project's rod solver (centre line, not CAD tubes):

| | At 65° | Worst, 0.35 N·m | Worst, 0.90 N·m |
| --- | ---: | ---: | ---: |
| Released wire solution | 5.36 mm | 5.15 mm | 5.05 mm |
| Same wires without two solver walls that are not real parts | 5.81 mm | 5.61 mm | 5.53 mm |

The released solution leans on two flat walls behind the motors. No part is there. Without them the wires stand 0.94 mm further out at 65°. Nothing holds the wires in either shape, and no flex life is known.

## Loads at 0.90 N·m

| | Back | Bend |
| --- | ---: | ---: |
| Opposition yoke, 7075-T6, highest stress | 511 MPa | 353 MPa |
| Clip, 17-4PH H900, highest stress | 742 MPa | 707 to 1008 MPa |
| Worst ear screw, sideways | 54 N | 55 N |
| Ear screw preload to hold by friction, 0.20 / 0.12 | 281 / 460 N | 285 / 468 N |

- **The back stop takes the 7075 yoke to its typical yield, 503 MPa.** At 0.35 N·m it sees 207 MPa.
- **The ears may slip.** No tightening torque is released for them, and the thread in the motor is not rated.
- Local peaks change with mesh size. The bend clip reads 1008 MPa on a 0.65 mm mesh and 707 MPa at 0.5 mm. The turn changes by 7%.
- **Not a crash stop.** With the links alone, 0.90 N·m is reached at about 125 rpm. With an assumed rotor it is about 57 rpm. The motor can do 200 rpm.
- Linear and static. No friction, impact, fatigue or contact stress.

## What changed in the shape

- The outside follows the square seat plate, then a turned nose. Both clips use one outline, 2.7 g and 2.5 g.
- Each clip wraps the plate corner around the motor ear. The screw hole moved to an unloaded end.
- Only the outer 0.8 mm of the yoke face is met.
- The groove is cut to the measured plate, 0.015 mm loose per side, 0.025 at most.
- The end face leaves the machine 0.15 mm long. In that state it stops the joint 0.4° **inside** its travel, so a skipped fitting shows at once.

## Checked on the released STEP

- No overlap with any part in the 12 named poses and 144 thumb poses, Plate covers included.
- Ten solved covers: Pearl in neutral, personal, spread, open, hero and rest, Seam in neutral, open, hero and rest. Other poses are not checked. The Pearl skins were solved from the integrated source and stay provisional until its final export.
- The first pair also clears all ten covers, by 0.40 mm or more. Its Pearl clash was with an earlier skin. In the stricter load sum it touches the motor at 0.90 N·m, this pair keeps 0.13 mm.
- Fitted, the clips stay at least 3 mm from the CMC wires, in both wire shapes.

## Fitting

Take the cover off. The CMC yoke, motor and looms stay on.

1. Measure the plate. Cut both grooves to it. Break all edges 0.2 mm.
2. **Back clip:** thumb at 45 to 65°. Remove `thumb_cmc_ear_screw_2`, slide the clip on from the back of the hand. **Hold the wires aside.** They pass 0.12 mm from its path in the released model, so check this again with the final wire export.
3. **Bend clip:** thumb between -15 and 0°. Remove `thumb_cmc_ear_screw_3`, slide it on from the palm side. At 20° the CMC yoke is in the way.
4. Push the clip home on both plate edges and hold it there. At the joint limit, stone the end face until a 0.05 mm feeler passes and a 0.15 mm feeler does not.
5. Fit one M1.6x5 per clip in place of the M1.6x4. It only keeps the clip on. Hold the clip home while tightening.
6. Turn the joint by hand through its whole range and feel both stops.

A clip that creeps out to its screw can brush the yoke up to 1.3° before the limit. The yoke pushes it home again, lightly. Look for rub marks there.

## Files

Run from `hands/hand20`. `RELEASE` is the folder of the 412-part STEP and `manifest.json`. `YOKES` holds the two released yokes as BREP, `COVERS` one folder per solved cover.

```sh
M=engineering.overtravel.cmc_fit
python -m $M.check RELEASE/assembly.step --part bench --out OUT/bench.json      # also rest, poses, fit (--plate STEP)
python -m $M.covers COVERS --out OUT/covers.json                                # final recheck when covers change
python -m $M.wires --walls no --out OUT/wires_free.json --shapes OUT/wires_free.npz    # and --walls yes, wires_walls
python -m $M.check RELEASE/assembly.step --part wires --free OUT/wires_free.npz --out OUT/wire_room.json
python -m $M.strength YOKES --side bend --out OUT/strength_bend.json            # and back, about 6 GB
python -m $M.budget OUT --out OUT/budget.json
python -m $M.export RELEASE/assembly.step --out TRIAL --full
python -m $M.proof TRIAL RELEASE/assembly.step COVERS --out IMAGES
python -m pytest engineering/overtravel/cmc_fit
```

[TRAVEL.md](TRAVEL.md) covers a lower bend limit and a way to see the angle. [clip.py](clip.py) holds the shapes. [results.json](results.json) holds the numbers above with source and input hashes, also the finer mesh (`mesh`) and the first pair in the same load model (`first_pair`).
