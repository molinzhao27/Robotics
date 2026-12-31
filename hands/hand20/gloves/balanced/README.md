# HAND20 A Seam (`balanced`), white knit glove

A taut, plain white knit over the unmodified Slim mechanism, with five flush nails.
Source: `handcad/balanced*.py` (shape and solids), `slim/balanced.py` (Slim numbers),
`gloves/balanced/fit_check.py` (fit), `tests/test_balanced.py`.

## Build and check

Run from `hands/hand20`.

```sh
python -m slim.build --variant balanced --module balanced --pose neutral --final --out OUT   # also hero, rest, open
python gloves/balanced/fit_check.py neutral,hero,rest,open --package slim --json fit.json
python gloves/balanced/fit_check.py neutral,hero,rest,open --package slim --contacts          # after the parts change
python -m pytest -q tests/test_balanced.py
```

`--final` checks for closed volumes. It does not see a surface that passes through
itself, `_crossings` in the tests does, on the same mesh the exporter writes.

## Shape

- One closed surface per glove. Walls .60 mm, .40 mm on the finger sides.
- The long fingertips follow shape C, which is approved Panel A
  (`verification/fingertips/data/middle.csv`) stretched. The middle one is within .30 mm of
  it from y 14 to 28 mm. The back corners are fuller, they run out from the square motor.
- Nails follow the skin, .14 mm proud, long squared ovals with a shallow cuticle.
- Straight fingers stay even. A bent one rises to a crown over the motor frame, whose
  corners swing outward, and rounds off everywhere no part needs the room.
- `contacts_slim.npz` holds the hard points the solver keeps covered. Wire looms move
  with the pose, so theirs are stored per pose as `link@pose`.

## Supported poses

Six named poses are checked: `neutral`, `personal`, `spread`, `rest`, `hero`, `open`. The check
covers those six skins against 412 Slim parts and the wire211 looms. It does not cover:

- **Any other pose.** `build()` also takes joint angles, and only refuses a fold it can detect
  or more than 27 degrees of thumb opposition. A custom pose that builds is not a checked pose.
- **The way between two poses.** Nothing here looks at motion.
- **Deep curls.** See below. `slim.profile.motion_warnings` and the Plate move guard look at hard
  parts only, so neither one clears the Seam.

### Deep curl

A scratch study of single poses with the thumb held open, not a limit in the code. The skins are
draped one by one and do not push on each other, so a crossing means cloth that would have to
move aside.

- Bent like `fist`, the fingertip skin stays 11 mm or more off the palm skin. With about 15
  degrees more on every joint the middle and ring tips cross it.
- Close to the curl gap of `motion_warnings` the index, middle and ring tips cross the palm skin
  by 2 to 7 mm. A gap of .7 or .9 mm there does not prevent it.
- What counts is the MCP, PIP and DIP bend together. Proposed for the Seam and **not applied**:
  curl gaps of 5, 7, 5 and 3 mm (index to little) and at most 200 degrees of MCP plus PIP. Two
  poses near that limit touch without crossing. The rest of its edge has not been checked.

## Measured

Posed skin against all 412 Slim parts. Rows marked * are from before shape C, not repeated.

| Check | Result |
|---|---|
| Glove and nail meshes | closed, no self crossings, neutral, hero, rest, open |
| Pads and grip dots | closed, within the .5% volume limit of the export. 1291 dots in 7 parts, each its own body |
| Middle apex against Panel A * | -.05 mm in length, +.04 mm in height |
| Underside against Panel A, y > 9 mm * | within .29 mm, rms .11 |
| Back against Panel A, y > 12 mm * | within .30 mm. Up to 1.24 mm at y 9, where the skin comes off the seat |
| Back over the motor seat, y < 9 mm * | up to 1.0 mm proud straight, 1.9 mm bent |
| Nail width at its mid length * | 81 to 82% of the finger there, 1.7 to 1.8 mm of knit each side. Thumb 81%, 2.1 mm |
| Parts through the whole wall | none in the six poses, nothing covered by folded skin |
| Parts more than .05 mm into the wall | 20 to 24 by pose |
| Deepest, of .60 mm | .39 middle PIP link (hero), .35 thumb yoke (personal), .31 ring MCP link, .28 thumb pad |
| Air between fingers, neutral | 1.18, 1.81, .28 mm (index to little) |
| Air between fingers, rest | .87, 1.62, .32 mm |
| Curl toward `fist` * | clean at .50, the thumb web crosses itself by .08 mm at .60 |
| Wrist * | 171.5 mm round inside at the narrowest, 27% stretch to pass the 217.5 mm palm |
| Cuff screw heads * | .49 mm or more from the knit |
| Wrist collar * | clear of the knit, .08 mm or more |

## Limits

- **Knit compression is assumed.** Link corners, the thumb yoke and some looms sit inside
  the wall by up to the amount above, .39 of .60 mm at the worst. That is geometry: how far
  this knit gives, and what it does to grip, wires or joint drag, is unknown. No textile,
  stretch or wear test has been made.
- **The hinges set the width behind the nail.** The rotor link corner (11.2, +/-7.3 mm) and
  the loom (-10.8, -8.8 mm) are real, so a finger cannot be narrower or rounder there.
- **Beside the nail the fingers follow Panel A as one taper.** At y 14.5 mm the middle finger
  is 9.2 and 9.9 mm wide either side, Panel A 9.1. The +X side comes in later because the rotor
  corner reaches y 10.4, following the plan at once leaves a square shoulder. The corner now
  sits up to .17 mm into the .42 mm wall on index and middle, .29 mm on ring and little, so
  back the knit there. The thumb keeps its width, its cast pad fills +X and slimming one side
  alone puts the nail off centre.
- **The back corner on the wire side is square, like the other three.** The loose wires cross
  there, on the middle bone and on the first bone. Rounding it off lets them through the knit.
  The side is up to .5 mm wider at mid bone, so it runs straight from hinge to hinge. In
  every offered pose the wire211 wires press into the wall by .20 mm or less. The thumb's
  last wire has its own shallow room on the first thumb bone, up to 1.6 mm further out, and
  .14 mm of air or more.
- **The thumb pad keeps a trace of a groove** along its middle, under .2 mm deep over 7 mm,
  where the flat nose of the cast pad pushes the skin out on both sides.
- **Panel A does not fit over the DIP motor seat.** Behind y = 9 mm the parts stand above it,
  and the nail root (y 9.8 to 12) is up to .63 mm high straight, .83 mm bent.
- **`fist` and every pinch are refused** (`slim.balanced.NO_DRAPE`). One sheet cannot fold that
  far without crossing itself. The thumb web is clean to 26.5 degrees of opposition and folds
  from 28, the pinches need 42 to 75. They need a web with a gusset or a real bunched fold.
- **Nails** are too thin for a .4 mm nozzle as modelled. Resin or formed film is untried.

## Cuff interface

The knit bonds to no rigid ring. A closed ring cannot pass the wrist, so the cuff is a
separate, side-entry collar owned elsewhere. This cover expects from it:

- a 1 mm elastic cord in the palm groove, Y -3.45 to -1.75;
- a hem that folds back past Y 6 through two side openings. Both are required, stretch alone is
  not relied on. Their length is not settled yet, it belongs to the sewing work;
- openings over both cuff screws, (+/-16, 2.5), and the thumb side key.

`slim.assembly` puts that collar in every Slim build as `balanced_cuff`, PETG, see
`qualification/cuff_release`. `slim.balanced.build()` called directly still returns the
closed fit-up ring `palm.cuff_tongue()`. The openings and cord are not modelled. The
earlier sewn inner skirt is superseded.
