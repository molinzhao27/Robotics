# Openable wrist collar (experimental)

One small printed part that lets the Seam and Pearl gloves come on and off the powered Slim hand. The palm, its screws and
the outside shape do not change. `slim.assembly` puts it in every Slim Seam and Pearl build, under the names
`balanced_cuff` and `organic_cuff`.

**CAD, arithmetic and slicing only. Nothing here has been printed, worn or pulled, so it is not ready to hold a glove on a
moving hand.**

## Why it is needed
The wrist has to pass the whole hand, thumb tip included. With the hand at rest that is 284 mm round, 293 mm with 3 % spare, so plan for a
**300 mm** loop. With fingers and thumb straight it is 337 mm, 348 mm with 3 % spare. No closed loop at the wrist can be expected to pass that:

| Closed loop | Length | Must stretch to 300 mm |
|---|---|---|
| Old rigid ring | 146 mm | cannot |
| Skirt, sewn shut | 144 mm | 108 % |
| Cord, tied | 141 mm | 113 % |
| Seam hem, no opening | 171.5 mm | 75 % |
| Pearl lip, no opening | 162 mm | 86 % |

Do not use the earlier figures of 217.5, 256 or 263 mm, or the 27 % and 35 % that came from them. They left out the thumb or its tip. All of
these are lengths from CAD, not fabric or donning tests.

The ring cannot come from the arm side either, because the glove's fingers are closed. The split wrist of the unpowered model
does not show that the powered hand works: there the wrist itself comes apart.

## How it works
- **Collar.** One PETG part, the same for both gloves. It is open at the thumb side, inside the old ring's outline.
- **Skirt and cord.** The collar covers the groove the palm already has. A stretch skirt inside the glove ends in an elastic cord that
  lies in that groove. The check uses a 1.5 mm hemmed cord, which cannot leave through the 0.55 mm slot.
- **Thumb-side slot.** The end of the collar drops into the palm's key slot. The other arm covers it, and the two existing screws
  hold that arm. A stiffening rib crosses the back of the wrist in empty space above the guard.
- **Never bond the collar to the glove or the hand.**

## On and off
**One procedure for the Seam glove, a proposal until a sample is sewn.** Pearl has no way on yet. Power off, hand supported, one 1.3 mm hex key.
Before any sewing, pass a 300 mm loop of string over the real hand the same way. If it catches, stop.

**If the unpowered hand stays straight, do not put the glove on.** Do not bend fingers or thumb by hand to make it fit. Whether an unpowered hand
can be brought into `rest` without forcing its gears is not known. See [straight hand](retention/README.md#straight-hand).

1. The sewing line is out of the cord's channel, only a pull thread is in each skirt half. Hand already in the relaxed `rest` position. Both wrist openings and both skirt halves open. **The cord is out.**
2. Start the four fingers in their sleeves, then pass the wrist over the thumb. Leave the thumb relaxed. Swinging it across the palm is fine,
   folding it in at its base makes the hand larger. Never force it.
3. Pull the glove down. Fold the hem back past Y 8. Thread the 0.8 mm cord, cut to 285 mm, through both skirt edges, from the thumb side
   round to the thumb side.
4. Ease the edge into the palm groove all round. Line up the openings with the thumb-side slot and the two screw lands. Lay both cord ends
   in the slot, forward past Y 3.2, then toward the palm. Straight forward they hit the metal thumb seat.
5. Open the collar about 40 mm and slide it on from the little-finger side.
6. Lower the back arm. Push its end outward about 1.3 mm so it passes the edge, then let it drop into the slot.
7. Close the palmar arm over it. Check that no cord is pinched and that nothing but the 0.8 mm cord is in the groove, no pull thread and no
   1.0 mm sewing line. Fit the two M2x6 screws from the palm side, snug by hand only.
8. Take up the slack from both ends and tie a flat knot just past the collar. Trim both tails to 15 mm and lay them back **toward the arm**,
   flat on the outside of the collar. Pick up the offcuts.
9. Fold the hem down and close both openings, so the thumb-side flap holds the tails.

To remove: open the flaps, untie or cut the knot, take out both screws, lift the palmar arm and then the back arm, slide the collar off, draw the
cord **out**, spread both openings, then take the glove off the same way it went on. Use a new cord if it was cut. No glue is undone. If the hand has
stopped with the thumb straight, do not pull: after the cord is out, unpick the thumb-side seam from its opening toward the thumb tip and give up that glove.

## What the gloves still need
The CAD has the collar and, on Pearl, the lip. The skirt, cord and openings are **not in the glove models**. Without them the gloves cannot
be put on over the thumb and nothing holds them.

- **Both:** a wrist that opens, a skirt in two halves, and a cord that goes in once the glove is seated. The skirt is bonded inside the
  glove about Y 7 to 8 and leaves room for the two screws and the thumb-side key. `pattern/skirt_openings_reference.svg` shows where. It is
  not a cutting pattern. Cord sizes and gaps are in [retention](retention/README.md).
- **Seam:** both outer seams must open at the wrist, to Y 45. At Y 40 the cloth above them has to
  stretch about 18 %, more than the sewing pattern allows. The pattern is on hold.
- **Pearl:** the lip is part of `organic_skin`, cast with it as a **closed** ring, Y -2.5 to -0.5, 60 x 29 mm inside. It needs a split in line
  with the skin's own wrist opening. **Nobody has designed that split, so there is no way yet to put Pearl on the powered hand.**
- Openings, laps, cord size and knot are proposals until a sample is sewn. This page and its report do not check them.

## In the build
- `slim.assembly` calls `production.with_collar(parts)` for the ring names in its `COLLARED` table. Name, count, link and group
  stay the same. Material is PETG and `deformable` is False.
- `slim.organic.build()` and `slim.balanced.build()` called directly still return the closed fit-up ring. Use `slim.assembly`.
- The lip uses the neutral wrist in every pose. Its rim is buried 0.3 mm in the 0.65 mm wall, which takes up the 0.2 mm the wrist
  moves. A pose where it misses or cuts through is refused.

## Results

| Check | Result |
|---|---|
| Overlap with the palm, guard, inserts and screws, exact solids | none. The pads rest on the palm's lands |
| Going on, against the whole 412-part hand | clears by 0.46 mm or more; about 0.45 N at each end, 0.9 % peak strain |
| Closing | about 1 N sideways push, clears hard parts by about 0.04 mm at the tightest point. Expect a light rub on the edge |
| Moving parts, 12 named poses | 10.6 mm away or more |
| Outside shape | inside the old ring everywhere |
| Pearl skin with lip, six poses | **waiting for the final skin.** `check` refuses overlap, a missing lip or less than 0.10 mm to a screw head |
| Seam knit, six poses | clear of the collar and both screws, see below |
| Printing | arm side down, no support. Longest step past the layer below is 0.40 mm. About 1.9 g |
| Estimated pull before the cord slips | about 6 to 11 N in PETG, under 0.5 N in TPU 95A |

Seam, least air in the CAD in mm. The knit is soft and will touch in use.

| Pose | Knit to collar | Knit to screw head, thumb side | Knit to screw head, little-finger side |
|---|---|---|---|
| neutral | 0.23 | 0.54 | 0.54 |
| hero | 0.10 | 0.49 | 0.54 |
| personal | 0.07 | 0.49 | 0.55 |
| spread | 0.07 | 0.53 | 0.53 |
| open | 0.26 | 0.53 | 0.53 |
| rest | 0.08 | 0.50 | 0.55 |

`pinch` and `pinch_index` were clear in an earlier check. Contact is left only in three pinches that are not exported: one
back corner of the collar presses 0.12 mm (`pinch_middle`), 0.25 mm (`pinch_ring`) and 0.30 mm (`pinch_little`) into the 0.60 mm
knit.

- **PETG only.** TPU 95A has 37 times less stiffness or worse and lifts off the back of the wrist.
- **The pull figure is a guess to plan a test, not a rating.** It assumes the cord thins by 30 %, printed PETG has 70 % of its data-sheet
  stiffness, and half to all of the pull turns into outward push.
- Wrong versions are caught: collar turned round, moved 1 mm, tongue too long, not opened enough, no rib, TPU.

## Try it without a hand
All three slice without support at 0.16 mm in PETG, about 23 g and 1 h 25 min together (4 walls, 20 % gyroid for the stub).

1. Print `groove_gauge` (3.3 g). Slide the hemmed cord in from the end and pull the skirt. It should enter freely in the middle channel
   and not pull out. If only the tallest channel accepts it, use thinner cord or fabric.
2. Print `glove_collar` (2.0 g) and `wrist_stub` (17.8 g), a filled copy of the palm's wrist. Set the same two M2 inserts in the stub.
   Their holes are drawn 3.2 mm and slice to about 3.05 mm.
   The roof of its cord groove is a 1.1 mm ledge printed in air. Before anything else, check that a 1.5 mm rod
   still slides round the groove, in case the ledge sagged.
3. Fit skirt and collar on the stub. Pull toward the fingers with a luggage scale in 1 N steps to 10 N. Watch the back of the wrist.
4. Open and close it 20 times. Look for white marks at the little-finger side, where it bends most.

## Still open
- Cord and skirt materials, stretch, sewing and bond strength are untested. So are creep of a loaded collar and repeated opening.
- The cord has no groove wall for 6 mm at the thumb-side slot. It is weakest there.
- Printed error of 0.1 mm can make the collar press the cord. That is what the gauge is for.
- Pearl's lip meets the collar without a gap in the CAD, and its hem comes within 0.01 mm at the little-finger palm corner (x 28.8, Y -3.1,
  z -9.7). A real cast will press or gape there by its shrinkage and wall error. Look for rubbing.
- Pearl's wrist has a 0.25 mm line at the thumb side where the collar opens. The hem covers it.
- Sleeves are not checked here. Slim finger sleeves are tight round the joints, and a nail or strip edge can catch while the glove goes on.
- `slim.organic` refuses `pinch`, so Pearl has no checked closure in that pose.

## Powered hand and models
- This is for the powered Slim palm. It is **not** for the unpowered model, whose wrist comes apart instead and has no cord groove.
- The powered glove pattern does not fit that model.
- `wrist_stub` tests cord grip, closing and screws. It has no thumb wall or tray, so it does not show that the collar slides past
  the rest of the hand.

## Run
From `hand20`, one CPU thread. `CACHE` keeps the meshed hand and both gloves in six poses. Pearl takes a few minutes per pose.

```sh
python -m qualification.cuff_release.check --cache CACHE --solve pearl rest      # optional: one glove and pose at a time
python -m qualification.cuff_release.check --cache CACHE --out OUT/report.json
python -m qualification.cuff_release.export --cache CACHE --out OUT
CUFF_REPORT=OUT/report.json python -m pytest qualification/cuff_release
```

`check` needs `python-fcl`. If the Pearl wrist changes, `test_pearl_opening_is_current` fails. Run
`python -m qualification.cuff_release.renew`, then check every pose. Finger edits do not need this.
