# Slim Plate fingers, thumb and tips

Covers built by `slim/mechanical_digits.py` with `slim/mechanical_sweep.py`. The palm shield, panel and grip are described in [mechanical.md](mechanical.md). All values are nominal CAD in mm, in the drive frame of the joint named in the part: `+Y` distal, `+Z` dorsal, `+X` rotor side.

**Status: CAD and slicer trials only, not cleared to build.** None of these 28 parts (expected Plate total `443 = 412` bare + `31` covers = `3` palm + `28` digit covers, after retiring the 3 cosmetic `plate_{index,middle,ring}_pip_clamp` pads for Option C fingertip wrap-around) has been printed, cast, fitted or pull-tested. What has been sliced is listed under [Print](#print-proposed-and-untested).

## What holds each part
Nothing here snaps. Panels and pads are bonded on lands that sit `0.14` above the hardware. Every other inside face is at least `0.28` away, so the tape closes first. The lands are drawn for a film of about `0.14`. **No adhesive is chosen or qualified.** The choice depends on the cup material, and no hold on these plastics or on the motor cans has been measured. The candidates and flat test pieces are in [nail_retention](../../qualification/nail_retention/README.md).

| Part | Sits on | Land area |
|---|---|---:|
| `plate_*_spread_cap` | rotor flange disc of the spread yoke, then the can of the MCP drive | 136 mm² |
| `plate_*_mcp_back` | dorsal flats of the MCP link and cheek, then the can of the PIP drive | 351 to 370, little 184 |
| `plate_{index,middle,ring}_mcp_clamp` | palmar flat of the MCP link and cheek | 141 to 214 |
| `plate_*_pip_back` | dorsal flats of the PIP link and cheek, then the can of the DIP drive | about 130 to 150, little 85. About 51 of it on the can |
| `plate_little_mcp_clamp` | palmar side of the little PIP drive can | 43 |
| `plate_thumb_mcp_back` | dorsal web of the thumb MCP yoke, then the can of the IP drive | 90 |
| `plate_thumb_mcp_clamp` | palmar web of the thumb MCP yoke | 55 |
| `plate_thumb_ip_shell` | roof of `thumb_ip_tip`, one pad before and one after the two screws | two molded pads, about 24 drawn. Trial strips cover 10 |
| `plate_*_dip_cup` | slips over the hard fingertip core. A `0.25` bead sits in the core's groove at `Y 13.25` | no tape |
| `plate_*_dip_nail`, `plate_thumb_ip_nail` | closed seat in the cup or cap, `0.14` below the nail crown, `0.02` below the finger nail wings, `0.08` around it | centre strip only |

None of the four finger PIP links carries a palmar pad: little PIP was always too short, and the three cosmetic `plate_{index,middle,ring}_pip_clamp` pads (`45` to `46` mm² on the DIP can, clearing `loom_*_dip` by `1.524–1.816` mm and `tap_*_dip` by `0.560–0.587` mm with no wire or motor-retention role) are retired for Option C fingertip wrap-around. All 5 MCP palmar clamps (`index`, `middle`, `ring`, `little`, `thumb`) remain. A cover always belongs to one link and never crosses a joint.

## Fit
Do the wiring and all screw work first. The dorsal panels cover the two dorsal ear screws of the next drive, and the cups cover the tip screws.

1. Dry fit every part without tape. It must lie down by hand and rock on nothing. Move each joint through its range by hand, unpowered.
2. Clean the lands. Cut the tape to the land, never past it, and keep it off the ear screws, the looms and the gap between rotor and stator.
3. Spread petals first, hand open. Set the round end on the rotor flange, then lower the tongue on the can.
4. Dorsal panels from the knuckle outward. Set the curved proximal edge at the joint, look for an even gap, then lower the distal saddle.
5. Palmar pads and thumb pad. The thumb hood goes on its web first, then on the can.
6. Bond each nail into its cup while the cup is off the hand. The cuticle end goes in first. Use one centre strip, `3.5 x 6` to try, never a sheet over the whole seat. The gap is `0.111` to `0.149` under the strip but only `0.02` at the side wings, which stay dry. A `0.13` film is already up to `0.02` too thick at the tightest spot and can hold the nail off its seat, so check that the wings still close.
7. Pull each cup straight on along `-Y` until the bead drops into the groove. The thumb cap goes on last, on two trial strips. **Do not cut them to the molded pads.** The pads inside the cap are drawn `10.0 x 1.45` at `Y 13.625` and `8.4 x 1.10` at `Y 21.10`, the front one rounded off at its corners. The strips are smaller, so that small placing errors stay off the screws: P4a `8.60 x 0.85` centred at `X +0.40, Y 13.625` and P4b `5.20 x 0.55` centred at `X +0.40, Y 21.100`. Place them with a measured [stencil](../../qualification/thumb_stencil/README.md), never by eye, and keep `Y 14.35` to `20.55` dry. Step E4 of the [assembly sequence](../../verification/assembly/SEQUENCE.md) has the tolerances and holds.

## Remove
* **Panels and pads:** lift the free edge opposite the drive with a plastic pick and peel slowly. Do not lever on a can, a loom or an ear screw. No heat or solvent is prescribed. Use fresh tape afterwards.
* **Finger cup:** roll the mouth outward over the bead, then pull along `+Y`. The nail stays on the cup. This frees the two `M1.6` tip screws.
* **To take out a drive:** peel the panel that saddles it, which is the panel of the link before it, and the pad on its can if it has one.

## Checked in CAD
*(Pre-C 31-part / 446-part CAD provenance — values below must be re-verified after Option C shapes land.)*
| Check | Result |
|---|---:|
| Overlap with hardware, looms and other covers, 11 named poses | none, apart from nail to seat mesh contact up to `0.012` mm³ |
| The same without looms, 300 swept poses per finger and 20 for the thumb | none for index, middle, ring and thumb. Little: see limits |
| Finger covers to the next finger, 7 poses | `2.0` or more |
| Spread petal to palm shield | `1.4` or more |
| Covers to looms, neutral, hero, rest and fist | `0.63` or more |
| Gap at a straight joint, MCP / PIP / DIP | `2.7 / 1.8 / 3.8 to 4.3` |
| Thumb pad to cup in the solved pinches, index / middle / ring / little | `0.18 / 0.19 / 0.06 / 0.11` |
| Thumb cap to the same cups | `0.62` or more, so the pad arrives first |
| Any other cover to a part of another link, all 44 solved paths, 2 degree steps, no looms | `0.54` or more |
| Finger nail width at mid nail, index / middle / ring / little | `13.13 / 13.45 / 13.02 / 12.14`, `80 to 82%` of the tip there |
| Thumb nail width at mid nail | `12.76`, `80%` of cap and pad together, centred within `0.03` |
| Nail middle off the tip middle, same order, `+X` positive | `+0.21 / +0.02 / -0.27 / -0.25` |
| Tip left beside the nail at mid nail | `1.4 to 1.9`. Least `0.95`, near the free edge |
| Elastomer under a nail, thinnest sampled point | fingers `0.51`, thumb `0.54`, no opening |
| Finger nail wall, thinnest point, index / middle / ring / little | `0.41 / 0.42 / 0.41 / 0.41`. The seat test asks for `0.40` on index and ring. The square cuticle corner is not counted |
| Nail side edge above the cup beside it, most, same order | `0.57 / 0.51 / 0.51 / 0.50` |

The finger nail edge passes over the shoulder of the hard core near mid nail. Slip `0.15`, elastomer `0.51` and nail share the depth there, so that shoulder sets the nail width. The core sits off the middle of the leaning tip, so each side is as wide as its own depth allows. That is the small offset in the table. More width needs a thinner floor, a thinner nail or a different core. Over that shoulder the nail is squarer, in two steps:

* **Nail and seat together:** up to `0.16` higher at the sides, unchanged on the centre line. The seat follows, so older cups do not match these nails.
* **Outside of the nail only:** a further `0.05` to `0.12` (index `0.12`, middle `0.05`, ring `0.08`, little `0.07`). This brings the wall to `0.40`. Underside, seat, bond gap, cup and nail width stay as they were.

The price is a slightly taller side edge, up to `0.57` above the cup on index, where it was `0.47`. It may be felt or catch on cloth, which has not been tried. The nails before this step, `0.30` to `0.36` at their thinnest, are retired. They fit the same cups, so do not mix up the files.

A dorsal panel may reach `10.35` high, but only within `9.4` of the next drive axis. That is the `8.90` seat, `0.28` clearance and at least `1.10` of wall. On the bone the limit stays `9.75`. `slim/tests/test_mechanical.py` rejects a panel that uses the higher limit elsewhere, or that gets under it with a thin wall.

## Print, proposed and untested
This is how the parts were sliced, for a Kobra X with a `0.4` nozzle. Areas are the first layer without its brim.

| Parts | Material, layer | Orientation |
|---|---|---|
| MCP panels, middle PIP panel | matte white PETG, 100%, `0.12` | `+X` flank down, `5` brim, support from the bed. About `53 / 61 / 52 / 19` mm², middle PIP `19` |
| index, ring and little PIP panels | same | `+X` flank down, `5` brim, support under the crown. About `17 / 16 / 9` mm² |
| thumb hood | same | distal end down, tilted `28` degrees, `6` brim, support on the inside only. About `3` mm² |
| spread petals | same | distal end down, `6` brim, no support. About `9` mm², and `37` tall |
| index, middle and ring MCP pads | same | flat on the bonding land, no brim, no support |
| little MCP pad | same | distal end down, `6` brim, no support. About `3` mm² *(retired: `plate_{index,middle,ring}_pip_clamp` / `plate118-pip-clamps-x3-distal-down_PETG_L0.12_no_sup.3mf` is obsolete)* |
| thumb MCP pad | same | proximal end down, `6` brim, no support. About `3` mm² |
| finger nails | satin warm white PETG, 100%, `0.08`, Arachne walls | cuticle down on edge, `6` brim, no support. About `2` mm² |
| thumb nail | same | cuticle down on edge, `6` brim, no support. About `5` mm² |
| thumb cap | TPU 95A, **not PETG**, `0.16` | `+X` flank down, `6` brim, light support from the bed only |
| finger cups | cast elastomer, Shore 40A to 60A to try | cast, see below |

The petals, the index, ring and little PIP panels and the index MCP panel end on an upright rim `0.62` wide including its `0.28` corner round (`0.34` over a can, where the edge is about `2` tall), `0.05` above the hardware clearance. The clearance cut stays inside that rim, so it leaves no feathered edge. At the free end of those panels the inside rises level with the rim, so no land shows beside the ear screw. The can land runs `0.5` further in on `-X` to make up for most of it. The index MCP panel keeps the outline of the other MCP panels. Remove its name from `RIMMED_MCP` to get the older cut edges back. **Its new edge has not been sliced.** Neither have the changed free ends of the PIP panels. `slim/tests/test_plate_rims.py` checks this layer by layer in CAD. It does not replace a slicer toolpath check.

**Sliced so far:** Option C kits `8b-plate-palm-covers`, `8c-plate-digit-covers` (`18` rigid parts over `7` plates), `8e-plate-four-finger-nails`, and `10c-cast173-specimen-molds` await the single Option C Linux batch (pre-C slices are historic only; old `plate118-pip-clamps-x3-distal-down_PETG_L0.12_no_sup.3mf` is obsolete). **Nothing has been printed.** A clean slice shows closed toolpaths, not strength, fit or hold. Parts with only a few mm² on the bed depend on the brim.

### The four cup mouths
All four finger cups end in a thin crescent mouth. It is the least proven part of the design:
* **Printing:** direct TPU 95A slicing failed on an earlier revision. Mouth down, all four rims started in mid-air and the dome sagged unsupported. Nail side up, thin floor areas dropped out on index and ring. The cups are therefore meant to be cast.
* **Stretch:** the mouth has to open over the `0.25` bead every time the cup goes on or off. No material has been tried.
* **Tear:** the floor under the nail is only about `0.51` thick at its thinnest. Pulling the cup by the nail loads it.
* **Hold:** only the bead keeps the cup on. No pull-off force is known.

### Sample molds are not cup molds
The [seated_tip](../../qualification/seated_tip/README.md) kit makes sample sleeves for all four fingers, to try filling, venting, demolding and the look of the nail seat. The outside and the nail seat match the cups within `0.06`. The inside does not: the samples have no `0.15` slip and no bead, a different neck, and about `0.15` more material under the nail. They cannot show fit on the hand, bead grip or removal. **There is no released mold for the real cups yet.** The nail seat lip is also shallow for a side pull, `0.16` to `0.19` on one side of index, ring and little, so check it for tears.

Volumes for planning, in mm³: petal 712, MCP panels 739 to 1415, PIP panels 451 to 610, pads 112 to 248, cups 488 to 761, finger nails 88 to 148, thumb nail 169, thumb hood 793, thumb cap 397.

## Limits and open checks
* **Little finger:** with MCP 95 and PIP 110, bending DIP past about 27 degrees drives the cup into its own spread motor. The bare metal tip hits there too. Keep that corner out of the motion range.
* **Peel strength** is unknown for every bond, above all the thumb cap with about `10` mm² of trial strip and the `43` to `55` mm² pads. Pull-test a coupon of each pair first.
* **Heat:** panels and pads on motor cans trap heat and warm the tape. Not modelled.
* **Finger cups** need a mold with the bead and slip, then a fit, stretch and pull-off trial.
* **Thumb:** the cast pad ends at `Y 26.4` and the reach is `28.39`, so the soft cap leads there. The hard nail sits `0.97` behind the cap edge but still about `1.0` ahead of the cast pad.
* **Looms & Option C `fit218` wire check:** In all 12 named poses on live Option C `wire211`, closest cover to any wire is `0.75 mm` (middle MCP panel to its own PIP loom) and none of the `6/15` rear-zone (`OUTER_X = -10.85 mm`) excursions reaches a Plate cover (`≥ 1.60 mm` clear — cover room only, NOT a waiver). **Full-curl wire interference found (`fit218`):** `plate_{index,middle,ring}_dip_cup` overlap their own spread wires at extreme curl (`0.850 / 0.561 / 0.091 mm³` at `PIP 110/110/106.5°`); gated by raising Plate `curl_gap ≥ 1.7` / `motion_guard` (no CAD change; little cup is `1.6 mm` clear).
* **Motion guard:** it still refuses `rest > fist` and `contact_index > fist`, because it was pinned to a Plate export from before the thumb hood was cut back. The pair it names, index cup to thumb hood, now measures `0.93` there. Keep to the refusal until the guard is audited again.
* Pads are light contact surfaces, not structure. Friction and object contact were not tested.
