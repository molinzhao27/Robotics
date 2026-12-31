# WF1 · wrist bench fixture

A bench stand that holds HAND20 by its wrist, fingers up, while you assemble it. **Unpowered use only.** Use one printed stand and four wrist screws. Secure both feet with two bench clamps or with bolts through matching existing bench holes.

![How to bolt on, route the cable, clamp and print](guide.png)

## Check these first

Nothing has been printed, loaded or sliced. All fits below are nominal CAD.

| Not known yet | Do this before trusting it |
|---|---|
| Real insert positions in your printed palm | Print `WF1_gauge` first. All four screws must drop through it and start by hand. **Three turns only**, an M3 × 16 bottoms out through the thin gauge |
| Screw reach | Screw length minus deck minus washer must measure **6.3 to 7.7**. More than 8 can hit the bottom of the hole |
| Insert grip and deck strength | No torque or load limit is given. Tighten by hand until the washer stops turning. Reject cracks, whitening or a lifting insert |
| Your bench and clamps | See the clamp sizes below. Push the empty, clamped stand by hand. It must not slide, rock or creak |
| Finished hand weight | CAD estimate is 0.71 kg for the bare baseline, without covers or wrist cables. Weigh it |
| Wrist cable size and bend limit | Try the real loom. CAD used a Ø9 round and a 14.5 × 3 flat dummy with a 22 bend radius |
| Complete Slim hand | Only its palm was checked as a solid. Slim finger and thumb reach is an estimate from joint positions. Rerun `check.py` if either palm changes |

Never leave the hand on an unsecured stand. By CAD estimate it tips at only about 4° of lean. Recheck the four wrist screws and bench fasteners the next day, because PETG relaxes under load.

## Hardware

| Qty | Item | Note |
|---:|---|---|
| 1 | `WF1_stand`, PETG | 168 × 70 × 45.5 |
| 1 | `WF1_gauge`, PETG | 60 × 31 × 2 pattern check |
| 4 | M3 × 16 socket head screw, ISO 4762 | 2.5 mm hex. Not 14 or 18 long |
| 4 | M3 washer, ISO 7089 | Ø7 × 0.5 |
| 1–2 | Cable tie or hook-and-loop strap | Up to 5 wide, 2 thick |
| 2 | F- or G-clamp | Pad up to Ø30, throat at least 38, upper jaw up to 45 tall, opening at least bench + 10 |
| *or* 2 | M6 or 1/4 in bolt with large washer | Only for a bench that already has holes 125 or 127 apart |

The four RX-M3×5.7 inserts belong to the palm. Tools: a 2.5 mm driver with a shank at most Ø8 and at least 75 long, plus a standard 2.5 mm L-key for work on the bench.

## Use

1. Start with the bare palm frame, before any digit is on it. Clear its arm face: no brim, no insert standing proud. Try the gauge.
2. Pass the **bare wire ends** out of the wrist. The project notes say the plugs do not fit through the duct.
3. Hold the stand against the wrist with the slot and `HAND BACK` lettering toward the back of the hand. Start all four screws from below, then snug them in a cross pattern.
4. Stand it at the bench edge, `HAND BACK` facing you. Clamp both feet with the screw ends under the bench, or bolt through the matching bench holes. Only now add weight.
5. Let the loom hang through the slot, bend it toward the palm side and strap it to the rear bar. Use the inner slots for a round loom, the outer slots for a flat one. Leave slack above the strap. The strap must take a pull, not the hand.
6. Fit fingers from the back and the thumb from the palm side. To face the palm, unclamp and turn the whole stand, or bolt the stand on turned by 180°.

To remove the hand, support it, open the strap (never cut toward the loom), lift the loom out through the open slot and undo the four screws. Plugs fitted later can stay on. The cuff goes on from the arm end, so take the stand off for that step.

## Print on the Kobra X

* **Use the STL as exported.** The stand lies on its palm side, letters up, 45.5 tall. Put the 168 length along X and the 70 along Y. The gauge lies flat.
* PETG, 0.4 nozzle, 0.16 layers, 4 walls, 40 % infill, 3 mm outer brim, **supports off**. These are the project's structural settings.
* This way each layer runs unbroken from the deck down both legs to the feet, and all bolt holes print sideways. Clean strings from them with a 3.6 drill turned by hand.
* Trim the brim fully. Leftover brim on a foot makes the stand rock.
* The solid stand would weigh 139 g. Get the real mass and time from the slicer.

## What CAD checked

One stand fits both hands. Each was checked against its actual palm solid. Full numbers: [Slim](check_slim.json), [baseline](check_baseline.json).

| Check | Slim s0.2 | Baseline |
|---|---:|---:|
| Insert axes measured from the palm | (±18, ±8), 0.00 off | same |
| Overlap with the palm | none | none |
| Contact on the wrist face | 773 mm² | 973 mm² |
| Contact within Ø12 of each screw | 58 mm² | 85 mm² |
| Insert length / hole depth, reach is 7.0 | 5.7 / 8.4 | 5.7 / 8.4 |
| Wire duct, fully open | 17.6 × 12.0 | 17.6 × 12.5 |
| Duct edge to slot | 1.03 | 0.93 |
| Lowest moving hand part | y −23.3, estimate | y −4.5, thumb solids |

Same for both hands: 0.30 play per side at each screw, 4.0 beside a straight driver, 80° or more of L-key swing with a loom in place, 2.7 or more around the cable dummies, 3.2 from clamp pad to leg, 61 free above the feet. Both also fit with the stand turned by 180°. Each exported file is one closed solid, flat on the bed, with no bridge over 4.5.

Slim has hollows closer to its inserts, so less plastic presses on the deck there. Snug its screws with extra care.

## Dimensions and files

Hand frame: +X little finger, +Y fingertips, +Z back of the hand, wrist crease at Y 0. Wrist face Y −25, bench Y −95. All values are in [dimensions.json](dimensions.json).

[Stand STEP](step/WF1_stand.step) · [Stand STL](stl/WF1_stand.stl) · [Gauge STEP](step/WF1_gauge.step) · [Gauge STL](stl/WF1_gauge.stl)

```sh
python fixture.py                      # rebuild step/, stl/, dimensions.json
python -m pytest -q test_readback.py   # reads the files only
python check.py --profile slim --hand PATH_TO_HAND20       # then --profile baseline
python guide.py --export NEUTRAL_EXPORT --hand PATH_TO_HAND20
```

If the hand sources sit two folders up, `--hand` is not needed. STEP is in the hand frame, STL in the print position.
