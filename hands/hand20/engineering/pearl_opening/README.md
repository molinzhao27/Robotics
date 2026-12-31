# Opening the Pearl wrist (experiment)

How to put the cast Pearl skin on the real hand, and take it off again, without changing how it looks.

**HOLD. CAD and arithmetic only.** Nothing has been cast, cut, glued, pulled or worn. No build imports this folder. Pearl, the palm, the
collar, its screws and `qualification/pearl_tooling/` are unchanged. No statement here is a strength or material approval.

## Answer
**Two cuts, one on each side, from the wrist edge to a round 5 mm hole that ends at Y 40.** A thin flap inside covers each cut. The collar goes on
last, with the same two screws. The skin is cast closed and cut afterward, so the mould does not change.

| | Stretch for a 300 mm loop |
|---|---|
| Closed wrist | 86 %. Not credible without a bench test, and the skirt cannot be closed either |
| One cut, thumb side, opened flat | 18.5 % |
| Two cuts to Y 28 | 23.4 % at best |
| **Two cuts to Y 40** | **8.3 % at best, 11.8 % with a 90 degree V** |
| Thumb Y 40, little finger Y 45 | 6.9 % at best |
| Two cuts to Y 45 | 0 % at best, but the thumb flap has only 0.13 mm of room. Not usable |

**The skin just above the holes decides, not the wrist edge.** It is 277.0 mm round. Opening the cuts wider cannot help it. "At best" is that limit.

### Two cuts to Y 40, by loop
| Loop | Skin above the holes | Anywhere, 90 degree V |
|---|---|---|
| 284.5 mm, relaxed hand in CAD | 2.7 % | 4.5 % |
| 293.0 mm, with 3 % spare | 5.8 % | 8.5 % |
| **300 mm, string test** | 8.3 % | 11.8 % |
| 350 mm, thumb straight out | 26.3 % | 36.2 % |

**350 mm does not pass.** No V angle changes that, because the skin above the holes must stretch 26 %. Never pull the glove over a hand whose
thumb is out straight and cannot be moved in. At 70 degrees the 300 mm loop already needs 18.7 %, so open the cuts to 90 degrees or more.

### A second tight place that no wrist cut opens
Between the thumb web and the finger webs the skin is a closed tube, 222.6 mm at its narrowest (Y 60). The four fingers in the relaxed pose are 233 mm
round at the best tilt and 238 mm square on, so they need 5 to 7 % there. Straight fingers (221 mm) just pass. Guide the fingers in nearly
straight, one after the other. Do not force a joint.

## The cuts
| | Thumb side | Little-finger side |
|---|---|---|
| Length from the wrist edge to the hole's centre, along the skin | 58.1 mm | 45.2 mm |
| Leaves the wrist at | z -1.1 | z -0.4 |
| Ends of the skirt strips there | z +3.65 and -4.2 | z +2 and -2 |
| Skin corner with no strip behind it | 4.8 and 3.1 mm | 2.4 and 1.6 mm |
| Lip depth at the cut | 1.8 mm | 1.5 mm |
| Least room under the flap, six poses | 0.54 mm | 1.40 mm |

- **Hidden:** both run along the outline of the hand, so neither the back nor the palm faces them. From the side a fine line shows.
- **Hole:** 5 mm, so the cut does not end in a point. Glue the punched-out disc onto the flap, not to the rim, and the hole is filled flush.
- **Flap:** 0.35 mm sheet of the same cured material. Glued to the back half and all round beyond the hole, loose for about 6 mm under the
  palm half. It starts 12.5 mm above the hem, clear of the skirt bond.
- **What holds it shut:** the two bonded skirt strips and the cord, under the same collar and screws. The flap only covers. The last 10 mm at
  the wrist is a plain butt joint, and its corners may curl. If they do on the trial, stop and report it.
- **Lip:** it is deepest at the sides, so the cuts miss its thin corners (0.16 mm here).

## Order
**On:** power off. Relaxed pose. Loop unthreaded and collar off. Open both sides. Fingers first, thumb gently in. Fold the back and palm halves down. Lay
the cord and its ends in the groove. Check that both flaps lie flat under the palm half. Collar, then its two screws.
**Off:** screws, collar, cord, open both sides, thumb out, then the fingers. Nothing is unglued.
The 300 mm is the opening, not the cord length. The cuff owner sets the cord length.

## Trials, in this order. All unpowered
1. **String.** Tie a string round the 300 mm pegs of `loop_bar`. Pass it over the relaxed hand from the fingertips to the wrist. It must go without
   force. If the hand does not reach that pose by itself, stop. The 350 mm pegs show the straight thumb for comparison only.
2. **Scrap sheet.** 140 x 60 mm, same material and thickness (0.65 mm). Cut one with `flat_guide`, one more with flap and disc glued on. Mark 100 mm, pull
   to 105, 110 and 120 mm, ten times each. Look at the hole with a lens. Any tear, or a flap that lifts, ends the trial.
3. **Wrist band** from `qualification/pearl_tooling` with both cuts, skirt strips, cord and collar on the wrist stub. Look for lifted corners and a pinched cord.
4. **Spare skin.** Cut only to Y 28 first and try the flap and collar. Then go to Y 40. A cut cannot be undone.

Cutting: put the block inside, its groove in the lip. Put the guide outside, its ledge against the hem. Clip them. Punch the hole first, then draw a new blade from the hole
to the hem.

## Files
`export` writes six printed helpers (STEP and STL), a reference cut skin, the A4 flap template and `results.json`. `proof` draws the pictures. PETG, 0.4 mm nozzle,
turned as printed. About 400 mm2 of each thumb part leans past 45 degrees, so look at the preview before printing. Slice on the Linux machine.

    python -m engineering.pearl_opening.room solve POSE --cages CAGES          # neutral rest hero open spread personal, one at a time
    python -m engineering.pearl_opening.room measure --cages CAGES --mechanism mechanism.pkl --out room.json
    python -m engineering.pearl_opening.export --skin organic_skin.step --mechanism mechanism.pkl --room room.json --out OUT
    python -m engineering.pearl_opening.proof --skin organic_skin.step --mechanism mechanism.pkl --out OUT

`mechanism.pkl` comes from `qualification.cuff_release.check`. `--steps measure,rest`, `thumb` or `little` does a part. A new skin or wrist plan needs no manual change, and a line that
no longer fits is refused.

## Checked against
- **Skin:** p58 (poses62), SHA-256 `c3f46d61ddb1…`, provisional.
- **Revised Pearl wrist** (Pearl commit `82afe60d`, solved here on the integrated base, SHA-256 `c96590a234a1…`): every loop figure for Y 40 is within 0.5 points. Lip at the
  cuts 1.6 mm on both sides, thinnest lip 0.30 mm instead of 0.16. The room under the flap was not repeated on it.
- **Loops:** `verification/knit_fit/donning`, study donning159. This module's own section of the bare mechanism gives 280.1 mm instead of 284.5, as that study uses thicker slices.
- **Poses:** the girth of the skin at the cuts grows by 0.7 % at most and shrinks by up to 2.6 %. Beside the thumb cut a 12 mm strip grows by up to 9 % (about 1 mm, in `open`), which the flap covers. Beside the little-finger cut the skin shortens by up to 22 % in `spread`, so the edges may bulge.

## Differences that need a decision
- **donning159 counts the opening too large.** It adds the gap at the wrist edge to the girth at the top of the cut. Those are two different heights, so its 339.6 mm at 60 degrees
  is not a loop the glove has. For Pearl at the wrist edge the true figure at 60 degrees is 261 mm, not 376.
- **Seam has the same limit.** The pattern owner's working revision 3 has 258.7 mm of flat cloth above cuts to Y 40 and 269.0 mm above Y 45: 16.0 % and 11.5 % for 300 mm. The 0.945
  estimate shows a margin there instead of a stretch.

## Open
- Material, tear life, glue and cure are not chosen or tested. The lengths assume the cast shrinks to the CAD size.
- A round hole lowers the stress at the end of a cut but does not remove it. Only trial 2 can show whether it holds.
- The 0.54 mm at the thumb flap leaves 0.04 mm over sheet and glue in CAD. That is less than casting scatter. Check for rubbing in `rest`.
- Convex outlines ignore friction and snagging on screws and wires.
- Rerun after the final Pearl skin, wire path and wrist plan are frozen.
