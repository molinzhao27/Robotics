# White film nails for the Seam glove

Five satin white nails for the right hand, cut from thin self-adhesive film and stuck to the
knit with the glove **off the robot hand**. The printer makes the tools, not the nails.

**PROVISIONAL.** Calculated and checked on the computer from the Seam export `final-seam232` (option C, longer fingers).
Nothing here has been printed, cut or stuck yet. Do the one-nail trial below before touching the real glove.

**UNPOWERED USE ONLY.** The glove is off the robot hand for every step. No power is involved.

Do not mix kits. The finger nails are 2.2 to 4.6 mm narrower than in the kit before (glove `66a881cf...`), and the middle
nail is longer. Paper, forms, gauges and sliced plates from any older kit do not belong to this glove.

## Why film

The designed nail is a film already: its top stands 0.14 mm above the knit. A 0.4 mm nozzle
cannot print that shape. A flat printed nail does not work either, because the middle of
each nail bows 0.9 to 1.4 mm from cuticle to tip and stiff plastic would stand off the front edge.
Wrap film is about the right thickness, bends both ways a little, and can be peeled off again.

## What you need

- White satin or matte **cast wrap film**, about 0.1 mm thick with its adhesive. For scale, 3M lists its
  [Wrap Film 2080-M12](https://multimedia.3m.com/mws/media/1711255O/product-bulletin-wrap-film-series-2080.pdf&fn=Product%20Bulletin_2080_EN-US_2020_9_R3.pdf)
  at 0.09 mm, 0.11 mm with adhesive. A softer trial option is
  [ORACAL 631](https://www.orafol.com/en/australia/products/oracal-631-exhibition-cal), 0.08 mm, matte, removable adhesive.
  **Neither maker promises a bond to stretch knit.** The trial decides. Check shade and finish on a sample.
- The printed page `nails_a4.pdf` or `nails_letter.pdf`, small sharp scissors, tweezers, cotton buds, a soft pencil.
- A 6 mm wooden dowel, about 300 mm long.
- Printed in PETG, any colour but white: five **forms** (fill the fingertip from inside) and five **gauges**
  (show where the nail goes). For the trial you only need the two marked **M**.

No heat at any step. Do not use iron-on film, a hair dryer or a heat gun on the glove, forms or hand.

## Trial: one nail on scrap

1. Print the page at 100%. The square must measure 20.0 mm and the bar 100.0 mm, within 0.2 mm.
   If not, turn off "fit to page" and print again.
2. Tape the page over the film, backing still on. Cut out the **middle** nail through both.
   It should measure what is printed under it, within 0.3 mm. Copy the two centre ticks onto the film's edge.
3. Push the dowel into form M. The letter sits on the side of the hole that is the **back** of the finger. Stretch a 60 x 60 mm scrap of the glove's own knit smoothly over the tip,
   gather it underneath and hold it with a rubber band.
4. Lower gauge M onto the back of the fingertip, letter up. Press it down, then slide it back towards the
   knuckle until its front bar touches the tip. If it rocks or will not go down, stop: the knit is thicker
   than the assumed 0.6 mm.
5. Peel back a third of the backing at the cuticle (the end at the bottom of the page). Bend the nail slightly along its
   middle with tweezers, line its ticks up with the two notches and touch the cuticle end down.
6. Pull the rest of the backing out while pressing along the middle with a cotton bud, cuticle to tip.
   Then press outward to the sides.
7. Lift the gauge straight up. Press the **front edge last**, in small strokes from the middle outward.
8. Leave it for 24 hours. Then bend and stretch the knit around it ten times.

Go on to the glove only if all of these are true:

| Look for | Good | If not |
|---|---|---|
| Front edge | no pucker you can see at arm's length | try a softer or thinner film |
| Lifted edge | none longer than 0.5 mm | try another film or adhesive on a new scrap |
| Position | strip of knit beside the nail 1 to 3 mm wide on both sides at mid nail (design 2.0 for the middle finger, others in `READY.md`) | repeat, practise steps 4 and 5 |
| Removal | peels off without glue left behind or pulled threads | do not use it on the glove |

The front edge is the likeliest thing to fail. See the numbers below.

## The glove

Glove off the hand, power not involved. For each finger: slide its form in from the cuff, letter side towards the
**back** of the glove, seat it in the tip, then repeat steps 4 to 7. Hold neighbouring fingers aside.
**Match the letters: T thumb, I index, M middle, R ring, L little.** A gauge can sit down well on a wrong finger,
so its fit will not warn you. Keep the finger straight on its form: with a bent joint the gauge does not sit down.
When all five have rested 24 hours, draw the forms out by the dowel.

Never use a gauge on the assembled hand. The index and little gauges would press into the next finger.
To take a nail off, lift the cuticle edge with a fingernail and peel slowly, with the form inside.

## Sizes

The kit's own `READY.md` lists every size. It is written by the build, so it always belongs to the tools beside it.
Cut size is larger than the view from above because the film wraps around the finger.

## Checked, on the computer

- Source files are locked to one glove (`18e7a160...`), its five nails and the matching hero export. Any other file is refused.
- Cut size agrees with lengths measured directly on the CAD nails within 0.13 mm.
- The line in the cut file follows the edge of the exported film within 0.10 mm, in the straight and in the hero pose. That includes
  smoothing, which drops small ripples in the CAD edge. The CAD is unchanged. One set of nails serves both poses.
- The film lies on the knit within 0.05 mm and has the same curve in both poses, within 0.03 mm.
- It is a right hand: thumb on the left seen from the back, nails on the back, nothing mirrored on the page or in the tools.
- To slide a form out, the knit must stretch by up to 10% on its way over the finger. Whether that is easy depends on the fabric.
- Both pages were measured from the finished PDF at 600 dpi: true size within 0.04 mm, every nail
  and centre tick in its place within 0.02 mm, nothing clipped, 9.8 mm margins or more.
- The paper ticks are drawn from the same two points as the gauge notches.
- All ten tools are closed single solids, flat on the bed, no support needed. Gauges lift off without catching.
- With a gauge held within 0.2 mm of fully down it can sit 0.25 mm sideways or 1.3 degrees turned. With the air around
  the nail in the window, the errors could add up to about 1 mm.
- Nineteen wrong inputs were tried and caught, including a page printed at 97%, ticks half a mm off, a swapped nail file, a shifted gauge
  and a gauge that would drag the nail.

## Not known

- Whether this film holds on this knit, for how long, or through washing. Whether the front edge puckers.
- Whether 0.6 mm is right for the real fabric. Gauge and form both assume it.
- The film does not stretch like knit, so the nail area will be stiffer when the glove is pulled on.
- Printed tool sizes, and how easily a form slides past the knuckles of the real glove.

## Build and check

From `hands/hand20`. NEUTRAL and HERO are full Seam export folders (`--variant balanced`) of the same glove.

```sh
python -m qualification.seam_nails.transfer --export NEUTRAL --hero HERO --out EMPTY_FOLDER
python -m pytest -q qualification/seam_nails
```

The first line builds the kit, runs every check and writes the finished package for the slicing computer, in a few minutes.
Add `--blender PROGRAM` for the two proof pictures. `build` and `verify` also run on their own. `verify --part NAME` runs one
part, `--collect` joins and judges them.

### When to make the kit again

After any change to the glove or its nails, also a small one in the fabric wall:

```sh
python -m qualification.seam_nails.source NEUTRAL
```

- `SAME`: the kit still belongs to that glove.
- `CHANGED`: move the lock to the new pair, then build into an **empty** folder:

```sh
python -m qualification.seam_nails.source NEUTRAL --hero HERO --lock NAME
python -m qualification.seam_nails.transfer --export NEUTRAL --hero HERO --out EMPTY_FOLDER --previous OLD_PACKAGE
```

`--previous` names the tools that came out identical and need no new slicing. All others do. Throw away the old paper and changed tools.
The skeleton hash does not show such a change. A file can also differ with the shape unchanged, for example after a CAD library update.

**For the slicing worker:** see `PRINT_GUIDE.md`. There is no STEP file: the tool surfaces come straight from the locked
glove mesh, and a STEP of those triangles would add nothing. `nails_cut_only.svg` is for a vinyl cutter, in mm.
