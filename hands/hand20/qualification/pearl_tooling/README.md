# Sectional former for the Pearl skin (experimental)

Tooling for the inside of the neutral Pearl skin on the powered Slim hand. The former comes apart inside the cured skin, so the
wrist lip does not have to stretch over a rigid palm. A small wrist trial and a stretch gauge come first.

**CAD and arithmetic only. Nothing has been sliced, printed, coated, cured or released. The Pearl skin it was cut from is still
provisional, so do not print the full former yet.**

## What was wrong with the old former
`handcad/organic_tooling.py::former` is unchanged and still there. It does not make the current skin:

| | Old former | This one |
|---|---|---|
| Wrist lip | None | Groove cut from the exported skin |
| Pose | `open` unless told otherwise | `neutral` |
| Next to the hem | Up to 0.40 mm off the finished skin | Same surface, 0.06 mm or better in the STL |
| Getting the skin off | One rigid piece, about 347 mm round, against a 162 mm lip: 114 % stretch | Largest piece 151 mm round, no lip stretch needed |

## Print first
Kobra X, PETG, 0.4 mm nozzle, 0.16 mm layers. The files are already turned. Slice them on the Linux machine, not on macOS.

| Plate | Holds | Why |
|---|---|---|
| `1_trial` | Three short wrist pieces, foot, two short keys | Shows whether the lip groove prints, fills and lets go |
| `2_gauge` | Tapered plug with six lines | Shows how far the cured lip really stretches |
| `3_strips` | Core, two sides, two long keys | Only after the trial works and the skin is final |
| `4_blocks` | Four fingers and the thumb | Same. Tall and narrow, so use a brim |

No support is planned. The only mould face steeper than 45 degrees is about 74 mm2 on `side_thumb`. The roofs of the screw lanes,
key grooves and sockets are bridges inside the parts.

Hardware, nothing ordered. Trial: 3 M3 heat-set inserts and 3 M3x10 screws. Full former: 5 more inserts, 5 M3x20 and a hex driver
that reaches 100 mm down a 6 mm hole. Insert pockets are 4.0 mm wide and 8 mm deep. Check that against your inserts.

## Wrist trial
1. Fit the inserts. Put core, sides and keys together, stand them in the foot and screw it on from below.
2. Test your material and release agent on a scrap of the same print first.
3. Fill the lip groove, wipe it level, then coat the band from below the lower line to above the upper line.
4. After the cure, cut at the **upper edge** of both lines. The lower cut is the finished hem.
5. Take off the foot, pull the keys and the core toward the arm, then move each side inward and out.
6. Look at the lip all round. Note gaps, tears and how much it shrank.
7. Slide the band onto the gauge from the narrow end, one line at a time. Hold, take it off, wait and measure the lip again.

| Line | Girth, mm | Lip stretch | Meaning |
|---|---|---|---|
| 1 | 161.7 | 0 % | Lip at rest |
| 2 | 175 | 8 % | |
| 3 | 190 | 18 % | |
| 4 | 217.5 | 35 % | Palm alone |
| 5 | 240 | 48 % | |
| 6 | 263.38 | 63 % | Palm and thumb on the real hand, 3 % allowance included |

Reaching line 6 undamaged is what a closed wrist would need to go over **the hand**. The sectional former does not change that. If
the band fails earlier, the wrist needs an opening, which is separate work.

## Full former
**Together:** screw the thumb to `side_thumb` and each finger block to its strip (index on `side_thumb`, middle and ring on `core`,
little on `side_little`). Add keys and foot. Seal the seams with something your material cures against.

**Apart, in this order:** foot, keys and the four finger screws from the arm side. Then `core`, the thumb screw through the wrist,
`side_thumb`, `side_little`, thumb, index, middle, ring, little. Another order jams: sides are trapped by the core and
the finger blocks are slightly wedge shaped.

`tape_measurements.csv` gives the girth of the bare former and the girth to reach when coated, at eight places. The CAD wall is
about 0.5 mm on the fingers and 0.7 mm at the wrist.

## Results for the provisional skin

| Check | Result |
|---|---|
| Skin inside to former, as meshed | 0.01 mm typical, 0.06 mm at worst. Lip groove 0.004 mm |
| Pieces passing the lip (162.3 mm at mould scale) | 88 to 151 mm round, so they need it to change shape, not length |
| Finger blocks leaving their own fingers | the skin stretches 2 to 8 % at the narrow places |
| Removal paths, piece against piece | no overlap in the order above |
| Plastic round the screw lanes | 1.3 mm or more |
| STEP and STL | each file comes back as one closed solid of the right volume |
| Skin and lip volume | 33.8 ml, no waste included |

## Limits
- **The lip is very shallow in places.** It stands in 0.4 to 0.7 mm on average and only 0.08 to 0.15 mm at the wrist corners. About a
  third of its arm-side edge is under 0.3 mm. A 0.4 mm nozzle will not form that part, so expect the lip to fade out there.
- **It shapes the inside only.** The outside, its finish and the nail seats depend on how the coats build up. Even coats will not
  give the CAD's walls of 0.35 to 0.95 mm. This is no replacement for a closed mould.
- Girths ignore friction, suction and tearing. The checks do not include the skin itself, only the rigid pieces.
- Sliding faces have 0.2 mm between them and the foot 0.15 mm, so expect small steps and thin flash on the inside.
- The 1.004 scale is an assumed shrinkage. Measure the trial band and change `SHRINK` in `cavity.py`.
- No material, cure, release agent, skin contact or safety claim is made.

## When the skin changes
Use the exported neutral `organic_skin` (STEP or BREP) with its lip. Nothing is copied by hand. From `hand20`, one CPU
thread, about a minute:

```sh
python -m qualification.pearl_tooling.export --skin organic_skin.step --out OUT --final
python -m qualification.pearl_tooling.proof --out OUT
PEARL_SKIN=organic_skin.step PEARL_TOOLS=OUT python -m pytest qualification/pearl_tooling
```

`export` stops with `NOT USABLE` and the reason if a split, path, wall or file no longer works. It refuses a skin without a lip.
Leave out `--final` while the skin is provisional. `manifest.json` records the skin's checksum, all sizes, print turns and file
checksums. Needs `python-fcl`.
