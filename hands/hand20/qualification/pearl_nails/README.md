# White film nails for the Pearl glove

True size cut pages and small printed tools for the five Pearl nails, right hand. The printer makes the
tools, never the nails. Shape, cuticle line, length, width and place come straight from the exported Pearl skin.

**Status: calculated and checked on the computer. Nothing has been printed, cut, stuck or worn.
Trial first (page 3). No nail goes on the glove before every row of that page passes.**

## Method

A loose nail cut from **white satin TPU film, 0.10 mm**, on **silicone transfer tape, 0.05 mm**. Together 0.15 mm;
the CAD nail is 0.16 mm. It is placed through a printed gauge while a printed form fills the fingertip.
This is the "thin bonded TPU" option the CAD names. No heat.

| Part | What a maker states | What nobody states |
|---|---|---|
| Tape, [3M 91022](https://static.findtape.com/specifications/3M-96042-DCT-Data-Sheet.pdf) | 9.7 N per 25 mm on silicone, 90° peel, 24 h, aluminium backing | grip on TPU, on Dragon Skin, on pigmented or matte silicone |
| Film, [Covestro Platilon U 4251 white](https://solutions.covestro.com/en/products/platilon/platilon-u-4201-au_000000000000805921) | 87 Shore A, 5 to 7 MPa at 50 % strain | satin finish, supply in 0.10 mm. Ask for both |

Not used:
- **Polycarbonate or other stiff film.** On a curled finger it could pull harder than the tape's listed peel.
- **Sil-Poxy under the film.** [Smooth-On](https://www.smooth-on.com/products/sil-poxy/) names urethane plastics but
  gives no peel value for them. Its silicone figure is not evidence for TPU, PETG or knit.
- **3M 9731.** Its data sheet does not list cured silicone.
- **A printed PETG nail.** A 0.4 mm nozzle cannot make a 0.14 mm curved plate.

Page 4 is a separate **flat scrap study** of painting the nail in silicone through a stencil. It is another finish
with another edge. It does not replace the film nail and has no tool for the curved finger.

## What to print and buy

- `pearl_nails_a4.pdf` or `pearl_nails_letter.pdf` at 100 %: 1 cut, 2 place, 3 trial, 4 side study.
- For the trial only **two** small parts: `pearl_middle_form.stl` and `pearl_middle_gauge.stl`.
- After a pass: the other four gauges, and the other four forms unless the glove is still on its own former.
  Its fingertips must then match the glove maker's drawing, ask first.
- 6 mm dowel, masking tape 6 mm wide, sharp knife, isopropyl alcohol, lint-free cloth.

Every tool carries a **P** for Pearl and the finger's letter: on a form left and right of the dowel hole, upright when
the nail side is up. **Go by the letters, a wrong gauge can feel right.** The ring gauge sits down on the index and
middle finger, the index gauge on the middle, the little gauge on index, middle and ring. There they hide 3 to 22 % of
the nail, so little may look wrong. Every Pearl gauge also sits down on a Seam finger, some hiding nothing. A left-hand
gauge rides 2 mm or more high.

## Hazards of the tools

- Glove off the robot. On the assembled hand the index, ring and little gauges would cut into the next finger.
- Gauges lift straight up, clear of skin and nail. A form has to stretch the skin to come out: middle 6.4 %, index 5.5,
  thumb and ring 2.6, little 0.9. Pull it by its dowel, slowly. Never turn the glove inside out with nails on.
- Count the forms out: one after the trial, five after a full set. Nothing may stay in the glove.

## Measured, from Pearl 31dbbd6c

`lock.json` names the exact files. That commit alone cannot export the neutral cover, its wrist lip cuts the skin.
`b6514e3e` renews one data file, `cuff_release/data/pearl_opening.json`, and both poses then export without errors. It
changes the skin only within 19 mm of the wrist. The nails are the same to the byte.

| | Flat width x length, mm | Skin beside, in front |
|---|---|---|
| Thumb | 19.65 x 18.14 | 2.3, 1.0 |
| Index | 16.89 x 16.13 | 1.9, 0.7 |
| Middle | 16.59 x 16.32 | 1.8, 0.7 |
| Ring | 16.66 x 15.57 | 1.9, 0.7 |
| Little | 16.71 x 13.83 | 1.9, 0.6 |

- On a straight finger the film stretches by up to 1.6 %. Near the edge it is squeezed by up to 4.3 %, so puckers are likeliest there.
- **When the finger curls, the drawn skin under the nail gets longer: 0.25 mm index, 0.35 middle, 0.56 ring, 0.64 little, none on the thumb.**
  Near the little cuticle that is 13 %. Film that follows it pulls with up to 0.74 N per 25 mm, polycarbonate with 63.
  This is the least certain part. The CAD skin is drawn, not a stress result, and 25 MPa for TPU is our assumption.
- The trial weight, 250 g on 25 mm, is three times that pull.
- Gauge play is 0.25 mm sideways and 1.2 degrees. Notches are within 0.01 mm of the middle of each nail end.
- The nail side edges stay 4.4 mm or more above the finger's widest line, away from the pad. Grip dots are not modelled.
- Closest other finger: 4.5 mm in neutral, 19 mm in hero.
- Cut line smoothed by 0.09 mm at most. Pages true within 0.02 mm in the file. A home printer adds its own error, so measure the bars.

## Not known

Bond to this skin, its life, washing, puckers at the front edge, clean removal, how the stiffer nail area feels
when the glove goes on, real skin thickness, printed tool size. The nail is not a structural or sealing part.
All existing holds on Pearl stay in force.

## When to make the kit again

**After any Pearl change, and before printing or cutting.** The skeleton hash does not help: it stayed the same from
f44586da to 31dbbd6c while the nails grew by up to 1 mm and the fingertips moved by up to 0.8 mm.
From `hands/hand20`, with X any empty folder:

```sh
python -c "from slim.export import export; export('X/neutral', variant='organic', modules=('organic',), pose='neutral', diagnostic=False)"
python -c "from slim.export import export; export('X/hero', variant='organic', modules=('organic',), pose='hero', diagnostic=False)"
python -m qualification.pearl_nails.current --kit KIT --export X/neutral --hero X/hero
```

- `SAME FILES` or `SAME SHAPE`: keep the kit. All nails and fingertips are within 0.05 mm.
- `OBSOLETE`, exit code 1: throw away the pages and tools, all of them. Never mix two kits. Then:

```sh
python -m qualification.pearl_nails.build  --export X/neutral --hero X/hero --out NEW --relock COMMIT
python -m qualification.pearl_nails.verify --export X/neutral --hero X/hero --kit NEW --seam SEAM_NEUTRAL
python -m pytest -q qualification/pearl_nails
```

COMMIT is what the exports were made from. Without `--relock`, build refuses files that are not in `lock.json`.
NEW must be empty. `verify` must say PASS; `--part` runs its parts side by side and `--collect` joins them.
`render_proof.py` draws the tools on the fingers and the cover in both poses.
Commit the new `lock.json`, and update the numbers above.

The kit made from f44586da is obsolete. Its form letters also run off the edge.

The shared helpers in `qualification/seam_nails` may change too. Build with them and compare `SHA256SUMS`:
feb295ca gives the same kit to the byte.

## Slicing

Linux: `cd KIT && sha256sum -c SHA256SUMS`, then `stl/*.stl`, already in print position, bed at z = 0, 100 %.
Kobra X, 0.4 mm nozzle, PETG, 0.16 mm layers, 0.20 mm first layer, 3 walls, 20 % gyroid, no supports.
Not sliced yet. No STEP: the tool faces come from the skin mesh, and a STEP of those triangles adds nothing.
`nails_cut_only.svg` is for a hobby cutter, in mm.
