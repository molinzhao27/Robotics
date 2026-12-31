# Slim thumb pad mold

A four-part PETG mold for `thumb_ip_pad`, the soft pad on the bare Slim thumb (polyurethane, nominal Shore A 40). The cavity is the exact released shape. The hand's geometry is unchanged.

**Status: print development.** Checked in CAD only. Nothing here has been printed or cast. It does not lift any OEM, purchase or powered hold.

This is not the tool for the Plate nail or shell, or for the finger sleeves in `tip_mold` and `seated_tip`.

## Print

All STL files are already in print position. Do not rotate or scale them.

| File in `stl/` | Size, mm | On the bed |
|---|---|---|
| `thumb_pad_block.stl` | 45.0 × 38.1 × 15.4 | Sole side down, cavity up |
| `thumb_pad_lid.stl` | 45.0 × 36.3 × 6.8 | Flat back down |
| `thumb_pad_slide.stl` | 20.3 × 8.8 × 32.4 | Standing on its pull tab, nose up, 4 mm brim |
| `thumb_pad_shoe.stl` | 15.6 × 4.5 × 2.2 | Floor side down, grooves up |

`thumb_pad_plate.stl` holds one of each, 10 mm apart. Print either the plate or the four parts.

Start from PETG, 0.4 mm nozzle, 0.12 mm layers, 4 walls, no supports. Look at the sliced preview for the two Ø1.2 vents in the slide and the thin walls of the shoe. The walls beside its button seats are about 0.7 mm, so print a spare shoe.

You also need four M3×25 screws with nuts and washers, a rubber band and a syringe.

## Dry fit first

1. Clear both slide vents with a 1 mm wire. Remove strings, but do not sand the cavity.
2. Push the shoe onto the slide's two dovetails from the nose end until the split faces meet. It should slide by hand and not drop off.
3. Lay both in the block. Fit the lid and the four screws. Tighten until the parting faces just close.
4. Blow gently into the round port. Air must come out of the slot at the other side **and** both small vents.
5. Open it again in the order below. If anything binds now, fix it before using any rubber.

## Pour

Follow the rubber maker's data sheet for mixing, release agent, cure and protection. Test the rubber on a scrap of the same PETG first, because some prints stop a surface from curing.

1. Stand the mold on its slanted foot, ports up. The foot sets an 8° lean that lets air escape. Do not level it.
2. Put the rubber band over the pull tab and under the foot so the slide cannot float.
3. Fill slowly through the round port. The rubber enters at the nose and rises.
4. Stop when it shows in the slot. The pad is about 0.93 mL and the filled mold about 1.35 mL. Mix extra for the cup and syringe.

## Open

1. Remove the screws and lift off the **block**.
2. Lift off the **lid**. Cut the gate at the nose.
3. Pull the **slide** straight back by its tab. The two vent tails stretch out or snap.
4. Ease the **shoe** up while leaning both buttons toward the open back. It still hooks the front half of each button rim by 0.4 mm. Do not pull on the buttons.
5. Trim the gate, the slot sprue at the back of the crest, and both vent tails. Keep the underside of each button rim whole, because that face holds the pad.

Expect thin flash where the core meets the block and lid. The fit gaps are 0.10 to 0.15 mm.

## What the CAD shows

| Check | Result | Control |
|---|---|---|
| Same pad as the released files | STEP within 0.011 mm, STL within 0.028 mm | File hashes must match |
| Block, lid and slide pull clear | Only a 0.07 mm ripple in the source core touches the slide | Slide lifted instead: 50 mm² hooked |
| Hook left on the shoe | 1.0 mm³ | One-piece core: 8.8 mm³ or more |
| Shoe held over the empty cavity | At most 0.15 mm play | Without dovetails it falls free |
| Trapped air at the 8° lean | None | No button vents: both buttons trap air. Poured flat: the nose traps air |
| Thinnest wall between channels and holes | 1.65 mm | |

The hook volumes show how far rigid shapes overlap. They are not forces.

## Fit on the hand

- Press both Ø3.0 buttons through the core's Ø2.4 holes, then slide the core onto the blade. Each button squeezes by 20 % on the way in.
- Each rim then sits on 2.3 mm² of the core. The blade passes 0.25 mm above the buttons and stops them backing out.
- The two tip screws stay reachable from above with 1.5 mm to spare around a Ø3 driver. Drivers for the rotor screws also clear.
- Glue is not part of the design. How well the buttons hold, wear and recover is untested.

## Shrinkage

The mold is 1:1. Shrinkage depends on the rubber, so measure the first cured pad.

| Linear shrinkage | Width 18.8 | Length 16.8 | Height 9.8 |
|---|---:|---:|---:|
| 0.5 % | 0.09 | 0.08 | 0.05 |
| 1.0 % | 0.19 | 0.17 | 0.10 |
| 1.5 % | 0.28 | 0.25 | 0.15 |

If the pad is too small, scale all four parts together by the measured ratio. Below about 0.5 %, print error is likely to be larger than shrinkage.

## Rebuild

From `hands/hand20`, where `MECHANISM` is the released `slim/mechanism` folder:

```sh
python qualification/thumb_pad_tool/build.py --out OUT
python qualification/thumb_pad_tool/verify.py --out OUT --mechanism MECHANISM
python qualification/thumb_pad_tool/render_proof.py --out OUT
python qualification/thumb_pad_tool/manifest.py --out OUT
HAND20_MECHANISM=MECHANISM python -m pytest -q qualification/thumb_pad_tool
```
