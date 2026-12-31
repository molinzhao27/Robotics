# Seam glove sewing pattern (right hand, experimental)

Full-size sewing pattern for the removable white Seam glove, made from the exported outer skin itself.

**Revision 7. HOLD: do not cut a full glove until an independent review clears it.** Only the scrap tests on pages 1 and 5 are open.
Shape and lengths are checked by computer in the neutral pose. Nothing has been sewn, worn, pulled or approved. Fabric, thread,
glue, cord and lacing are not chosen or tried.

What changed:
- **7:** both wrist slits are longer, so the relaxed hand goes in without the cloth above them stretching. The hidden overlap runs all the way up.
- **6:** new skin with the option C fingertips and the present wires. The seams end 6 to 8 mm short of the longer tips.
- **5:** the seam on the outer side of the thumb root lies further toward the back of the hand (`ASIDE` in `seams.py`), off the loose thumb wires.
- **4:** narrower flaps above the collar, where 8 mm of cloth would lie in the moving thumb yoke.
- **3:** split skirt, cord put in after the glove is on, web laps without tabs, DXF, corner crosses and kit number.

## The pieces

| Piece | What it is | Lap |
|---|---|---|
| Strips 1 to 6 | one for each finger side that faces another finger | bottom layer: 3 mm under `BACK` and `PALM`, 2 mm at the fingertips, none beside a nail |
| Strips 7 and 8 | short pair in the thumb web | bottom layer, 3 mm |
| `BACK` | whole back, four fingers and half the thumb | middle: cut on the stitch line in the finger slits, 3 mm at the outer seams, 2 mm at the tips, flaps at the wrist |
| `PALM` | whole palm side, four fingers and half the thumb | top: cut on the stitch line, 6 mm hem |
| `SKIRT_BACK`, `SKIRT_PALM` | the collar skirt from `cuff_release` in two halves, without its fold | bonded inside |
| `FIT_COUPON` | fabric test, cut three | none |

25 sewn seams and two wrist openings. No seam crosses a nail or the middle of a fingertip pad. Every piece is whole on one A4 or
Letter page.

- **Beside the nails** the layers change over at the green diamonds X1 to X6. From there to the tip the `BACK` lap goes under the strip,
  so no strip lap can lie under a nail.
- **Relief cuts.** A lap edge that is too long gets V notches. One that is too short gets snips. They stop 0.8 mm before the stitch line.
- **Web laps** W1 to W4 are 2 mm wide and sit on the even strip only. At least 2.5 mm of cloth stays between two cuts at the edge.
- **Black is cut. Green is never cut.** Marks, gauge lines, junctions, corner crosses and easing numbers are green.
- **Kit number.** Ten characters worked out from every cut, relief cut, stitch line and cord seam. It is on every page, the SVG and the DXF. Never
  mix sheets with different numbers. It does not cover the words, so use the newest pages.

## Wrist, skirt and cord
A closed wrist would have to stretch 78 % to pass the thumb. So both outer seams stay open from the hem up: E2 at the thumb to Y 73 (124 mm
long), E3 at the little finger to Y 62 (89 mm long). They open flat. When shut, `BACK` lies hidden under `PALM` by 8 mm at the hem, 6.4 mm above the
collar and 3 mm beside the thumb wires. Small thread loops every 5 mm take a 0.5 mm elastic lacing, put in with a blunt hook. No needle comes near
the hand, and a smooth card lies between cloth and wires while lacing.

**The loop to pass** is measured on the parts of the assembled bare hand. It goes round the widest place, the palm with the whole thumb:

| Pose, unpowered | Hand | With 3 % | Pattern made for | Cloth above the slits | If the slits spread to only 60 degrees |
|---|---|---|---|---|---|
| Relaxed (`rest`) | 273 mm, 285 by an older method, 289 for the CAD skin | 281 to 298 mm | **300 mm** | 7 % to spare | 3 % to spare |
| Thumb straight out (`neutral`) | 333 mm, 338 by the older method | 343 to 348 mm | **350 mm** | stretches 9 % | stretches 22 % |

- **300 mm is the requirement** and must pass without any stretch. The checker now fails otherwise.
- **350 mm is no arbitrary number.** It is the same hand with a straight thumb. It matters only if the unpowered thumb already stands that way.
  Do not bend or force it. The checker holds this pose to the older limits, 15 % above the slits and 25 % at 60 degrees.
- A gap does not stretch, only the cloth beside it does. Both numbers count that way and run round the thumb web on the cloth. The cuff owner's
  `cuff_release/retention/opening.py` gives the same results. 2.5 mm at the top of each slit counts as lost to the bar.
- **Not with the thumb folded** at its base joint. Swinging it across the palm is fine.
- **The skirt edge is the tightest line for the straight thumb.** For 350 mm it must stretch 30 % at 60 degrees, 14 % at 70 and nothing at 90. For
  300 mm it need not stretch even at 60. Spread both slits to about a right angle.
- **Skirt:** one layer, split at both openings. The `PALM` half is cut back at the thumb to leave room for the cord ends.
- **Cord** (numbers from the cuff owner): one 0.8 mm elastic, cut 285 mm. It stays out until the glove is seated, is then drawn through the two
  halves from thumb side to thumb side, and is laid in the groove before the PETG collar goes on. After tying, both tails are trimmed to 15 mm and
  lie toward the arm. The cord comes out again before the glove comes off.
- **Pull threads:** one in each half, never one through both, which would close the loop again. The zigzag is sewn over a 1.0 mm line, so that the
  cord and its joint to the thread have room. Not tried yet.

## How it is made
1. `surface.py` takes the outer wall from the STL.
2. `seams.py` cuts it along lines drawn on the hand. Each seam is one 3D line shared by its two pieces.
3. `flatten.py` lays each piece flat at 94.5 % size round the digit and 97 % along it. Seam edges keep their length first, and
   strain is spread out instead of being hidden in one spot. The palm side of the thumb seam is held three times as firmly.
4. `pattern.py` adds laps, relief cuts, marks, easing numbers, wrist slits, nails, grip dots and the skirt. A mark with the same
   number on two pieces is the same point of the hand.
5. `render.py` draws the SVG, DXF and PDFs from one list of shapes.
6. `verify.py` measures the exported files again against the STL. It shares no code with steps 1 to 5.

## Run
From `hands/hand20`, about half a minute (the tests two minutes) and up to 2 GB of memory on one CPU:

```sh
python -m qualification.seam_pattern.cli --glove-stl .../reference/balanced_glove.stl --nail-dir .../stl --out OUT --proofs
python -m qualification.seam_pattern.verify OUT --glove-stl .../reference/balanced_glove.stl --nail-dir .../stl --rest-stl REST/reference/balanced_glove.stl
HAND20_SEAM_TEST_STL=.../reference/balanced_glove.stl HAND20_SEAM_TEST_REST_STL=REST/reference/balanced_glove.stl python -m pytest qualification/seam_pattern
```

`--nail-dir` holds the nails and grip dots, each in the frame of its own end bone. Exports in hand coordinates must be moved there first.
`--rest-stl` is the same glove in the `rest` pose. With it the checker measures the string loop again. Without it 300 mm is taken as given.

**After a change of the tips or the wiring** give the new skins. Relief cuts, marks, openings and the kit number are worked out again, and the skin's
SHA-256 is recorded in every file. Two things are set by hand and must be looked at: where the seams run round the tips (`LIP`, `TAPER` in `seams.py`)
and the loop to pass (`PASS_GIRTHS` in `pattern.py`). The checker fails if either no longer suits. A third, `ASIDE`, belongs to the route of the thumb wires. The
checker reads the solved wires from `slim/wiring` and fails if a thumb or side lap comes within 1 mm of one, measured from the outside of the cloth. PDFs and DXF need `requirements-drawings.txt`.
Without it use `--papers none`.

## Results
Neutral and rest skins exported from base `e9386a1d`, neutral SHA-256 `c6015973f71a…`, kit `3213521a2a`. Computer checks only.

| Check, by `verify.py` unless noted | Result | Limit |
|---|---|---|
| Skin point farthest from a piece | 0.03 mm | 0.05 |
| Skin area without a piece | 0.003 % | 0.1 |
| Folded or doubled cloth in any piece | none | none |
| Piece area against its eased skin | -2.7 to +2.5 % | 5 % |
| Same mark on two pieces, distance on the hand | 0.17 mm | 2 mm |
| Both edges of every seam walked together, largest distance on the hand | 0.72 mm | 2 mm |
| Sewn edges, difference in length, **sewn part alone** | 2.5 % (B7), thumb S2 1.7 % | 3 % |
| Sewn edge longer than the hand under it when worn | 1.4 % (`PALM`, S2.2 to S2.3) | 2 % |
| Most easing between two marks | 5.1 %, 0.8 mm on strip 7, printed on the piece | 8 % |
| Least lap on a sewn seam | 1.99 mm at webs, tips and outer seams, 3 mm slits | 1.5 mm |
| Strip lap edge to nail | 0.52 mm | 0.3 mm |
| Lap edge too long or too short after relief cuts | 19.2 % | 20 % |
| Stretch of the uncut 0.8 mm band at the webs | 24 % | 30 % |
| Relief cut to stitch line, and widest opening of one snip | 0.79 mm, 3.0 mm (just inside) | 0.6 mm, 3 mm |
| Cloth between two relief cuts at the edge | 2.7 mm | 2.5 mm |
| Flap width away from the corners, least | 6.1 mm | 6 mm |
| Flap width above the collar, most | 6.4 mm | 7 mm |
| Narrow overlap beside the thumb, least | 2.9 mm | 2.5 mm |
| Outside of the cloth to the nearest loose wire, over the inner layer | 5 mm or more at S2, S3 and E3, 1.12 mm at the thumb slit E2 (neutral pose) | 1 mm |
| Loop over the whole thumb at rest, plus 3 % | 298 mm (CAD skin) | 300 mm designed |
| Stretch to pass 300 mm, relaxed hand | none: 7 % to spare above the slits, 3 % if they spread to only 60 degrees | 0 % |
| Stretch to pass 350 mm, thumb straight | 9 % above the slits, 22 % if they spread to only 60 degrees | 15 %, 25 % at 60 |
| Cord left to tie at each end | 59 mm | 55 mm |
| Any ink to the edge of the paper | 6.4 mm | 6.35 mm |
| Black lines that are not cuts, text on a cut line or on other text | none | none |
| Nail to nearest stitch | 1.4 to 2.3 mm | 0.5 mm |
| Outlines read back from SVG, DXF and PDFs | within 0.001 mm of the data | 0.05 mm |
| Every cut and relief cut in the DXF against both PDFs | 0.000 mm | 0.05 mm |
| Four corner crosses and the kit number on every page | yes | required |
| Stretch on the hand, averaged over 3 mm (`pattern.py`) | 5 to 8 % typical, 33 % most (`PALM`) | none set |
| Cloth looser than 3 % (`pattern.py`) | about 890 mm2 | none set |
| Skirt stretch while bonding (`pattern.py`) | 20 % `BACK`, 28 % `PALM` | fabric test |
| Grip dots left off | 5 of 1,291 | none set |

The tests plant 30 faults in the data, and more in the pages and the DXF: another kit's page, a page printed with "fit to page", a lost page, a DXF that is 0.2 %
too large, mirrored, or has one relief cut moved by 0.3 mm. All are caught, most of them tied to the check meant for them.

Checks that changed. No limit was raised:
- 7: 300 mm must pass with no stretch at all (it was 15 % and 25 %). The straight thumb is now held to 15 % and 25 % instead of only being told.
  The narrow overlap beside the thumb has its own limit.
- 3: the 3 % limit holds for the sewn part of S2 and S3 alone, and for the whole line as before. The cord goes in after the hand, so it is checked for
  going round the wrist and leaving enough to tie.

## Limits
- **Neutral pose only.** Bending is not covered. The CAD knit is clean to 50 % curl and its webs cross at 60 %, so no full fist.
- **Stretch is geometry, not a force.** It says how much longer the cloth must get, not how hard it pulls on the fingers.
- **The fabric limits are starting guesses:** 50 mm to 85 mm by hand, back to 52 mm or less.
- **Thickness.** The knit model is 0.60 mm, 0.40 mm between fingers. Lapped seams are two layers, so the finger slits may feel tight.
- **Entry is an estimate.** The loop length assumes a rigid hand and the openings an angle. Whether the unpowered hand can be held in this pose is not known.
  Try the string loop first, before any sewing.
- **Weak spots to sew and look at first:** the change-overs X1 to X6, the ends of both openings and the small V notches (1.1 to 1.4 mm wide).
- **Loose cloth.** About 830 mm2 of `PALM` is not taut and may wrinkle, among other places at the thumb heel.
- **Knot.** The thumb motor is about 1.3 mm from the skin just above the skirt line. Keep the knot and both tails below that line. By the cuff owner's
  CAD, flap, knot and tails fit with about 0.5 mm to spare. Above the collar a 7 mm flap leaves 0.07 mm or more, so a flap that slips is squeezed.
- **Bare mechanism only.** The glove does not fit over the Plate fingertip cups of the working hand: the CAD overlaps there by 0.7 to 1.0 mm.
- **Printed bones touch the inside of the glove.** In the neutral pose the middle finger bone beside the last motor reaches 0.28 mm past the inner wall
  of the glove (hand point -5.7, 175.3, 10.4). About 0.34 mm of cloth is left outside it. The thumb pad reaches 0.28 mm, the palm frame 0.26, the little
  finger bones 0.24 (0.15 mm of cloth left) and the ring finger bone 0.22. The motors are clear by 0.59 mm or more. Real cloth would be pushed out or pressed
  there. That is a matter of the glove skin, not of the pattern, and is still open.
- **Loose wires.** The thumb overlap clears them by 1.12 mm (neutral), 1.76 (rest), 1.28 (personal), 1.76 (hero), 1.46 (open) and 1.46 (spread). The bare
  glove still touches wires by 0.05 to 0.13 mm in those poses. The seam S1 on the index finger is only 0.43 mm from one, and no limit holds it.
- **Room under the overlaps** to the nearest part, neutral pose, for two 0.5 mm layers: 1.13 mm at the thumb, 1.66 mm at the little finger. Thicker
  cloth, seams or lacing there will press.
- **Needle room.** The two needle rows are 1.2 mm apart. A machine needle would touch the cord, so sew this zigzag by hand.
- **Thumb tip.** Nail and top grip dots are only 1.5 mm apart there. The seam goes between them and a few dots are left off, shown as red crosses.
- **Skirt.** Both halves are shorter than the glove line they join and must be stretched evenly while bonding, using marks Q0 to Q4.
- The collar stays removable. Never bond glove, skirt or collar to the hand.
