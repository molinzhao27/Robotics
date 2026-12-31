# HAND20 Slim Plate Cover (`slim.mechanical`)

Slender, removable, articulated matte-white plate covers for HAND20 Slim (contract s0.2 r1), keeping all 20 J1506 joints and full longitudinal reach unchanged.

## Design Summary
- **Aesthetic & form:** Fine matte white PETG (`#F0F0ED`) swept phalanx panels, soft warm-white (`#E6E5E0`) fingertips, thumb cap and hypothenar palm pad, and broad satin warm-white PETG nails (`#F8F7F2`, finger nails `80–82%` of the tip width, `0.14 mm` proud on the centre line, side edges up to `0.57 mm` above the cup, `0.60–0.69 mm` distal reveal). Zero boxy rectangles, knuckle swells, bands, ribs, or text.
- **Approved fingertip side profile:** Follows the user-approved Panel A medial curve (`verification/fingertips/data/middle.csv`: middle apex `(26.187, +4.000 mm)`, `R_lip = 1.484 mm`, long convex palmar peel-up, straight dorsal nail to `Y = 25.50 mm`), adapted per digit with subtle lateral lean (`+0.40 / +0.10 / -0.35 / -0.45 mm`).
- **Exposed metallic pivots & narrow reveals:** Circular joint drives (`Ø16` barrel, `17.8` seat flats, `+X` rotor screws, `-X` ear screws) stay exposed. Each dorsal panel only saddles the back of the next drive. Joint gaps are listed in [mechanical_digits.md](mechanical_digits.md).
- **Parts:** `31` single-solid Option C Plate cover parts (`3` palm, `24` fingers, `4` thumb → `443` total = `412` bare + `31` covers, down from historic pre-C `34` / `446` after retiring the 3 cosmetic `plate_{index,middle,ring}_pip_clamp` pads while keeping all 5 MCP palmar clamps including `little`; kit `8c-plate-digit-covers` = `18` rigid parts over `7` plates). Kits `8b-plate-palm-covers`, `8c-plate-digit-covers`, `8e-plate-four-finger-nails`, and `10c-cast173-specimen-molds` await the single Option C Linux print batch; the four real production finger cups are to be cast and have no released mold. **Nothing printed, fitted, or approved.**

## Attachment, Donning & Service Access
1. **Dorsal palm shield (`plate_shield`):** Crowned plate with a flat back that seats on `palm_guard` (`Z = 10.20`). Four `ISO 14581 M2x8` countersunk screws replace the guard's four `M2x6` and hold both pieces. See [Palm and shield](#palm-and-shield).
2. **Palmar panel & grip (`plate_palm`, `plate_palm_grip`):** Two lips hook the free distal edge of the palm floor, then the two unchanged cuff screws clamp the wrist end. The TPU grip is trapped by its own flange. No tape.
3. **Fingers, thumb, tips and nails:** dorsal panels and palmar pads are bonded, finger cups slip over a bead, nails sit in a closed seat. No adhesive is chosen yet. See [mechanical_digits.md](mechanical_digits.md) for what holds each part, how to fit and remove it, clearances, print notes and open checks.

## Palm and shield
`slim/mechanical_palm.py`, checked by `slim/tests/test_mechanical_palm.py`. All values are nominal CAD, in mm. **Nothing here has been printed, fitted, torqued or pull-tested.**

### Screws
| Place | Screw | Grip | Thread in the insert |
|---|---|---:|---:|
| Shield + guard, 4x | `ISO 14581 M2x8`, T6 | 3.9 (2.0 shield + 1.9 guard) | 4.0 of 4.0, `3.8` with the shortest ISO screw |
| Palm panel, 2x | existing `SSHS-M2-6-SD`, 1.3 hex | 1.6 tab | same as the bare hand |

* The M2x8 tip sits at `Z 4.10`, the same depth as M2x6 on the bare guard. The printed pocket ends at `Z 3.10`. The longest ISO screw (`+0.29`) still leaves `0.71`.
* **Never mix the two lengths.** M2x8 without the shield bottoms out `1.0` past the pocket floor and can push the insert or split the tower. M2x6 with the shield has only `2.1` of thread. `hardware/check_bom.py` rejects both mix-ups.
* Only the `mechanical` variant swaps these screws. The bare 412-part hand and every other cover keep M2x6, and the Plate hand is expected to have 443 parts (`412` bare + `31` covers, down from the pre-C `446`-part set after retiring the 3 cosmetic `plate_{index,middle,ring}_pip_clamp` pads).
* Tighten by hand until snug. The cuff head bears on only about `3.5 mm2` of PETG, so a normal steel M2 torque would crush it. Find a torque limit on a coupon first.

### Fit it
1. Finish the wiring and all service work first. Both covers block access to the looms.
2. Lay the bare `palm_guard` on its four posts without screws.
3. Lower the shield straight onto the guard. Start all four M2x8 screws, then snug them in a cross pattern. Heads end `0.1` below the rim.
4. Take out the two cuff screws. Drop the grip into the panel from the inside, flange last.
5. Hold the panel `2` distal of its place, raise it to the floor, and slide it toward the wrist until the lips are home. Keep the ring and little finger looms clear of its edge, they pass within `0.3` during the slide.
6. Refit the two cuff screws through the tabs.

To remove either cover, reverse its steps. Taking off the shield also frees the guard. **If the hand then runs without the shield, go back to M2x6.** The panel is held by the lips and both screws together, so do not run it with one screw missing.

### Longer fingertips
The finger bases sit `3.5` to `4.0` closer to the wrist, and both covers follow them. The shield takes its scallops, crown and corner rule from the spread axes, the panel takes its length from the floor edge. The panel's little finger side now falls away in one curve so the little and ring looms can drop past it, the grip oval moved `0.9` toward the thumb with it, and a hidden step under the ring loom gives it room. Values here are for that palm, with the fourth guard screw at `(30, 27.5)`.

### Seats and gaps
| Check | Value |
|---|---:|
| Shield seated on the guard | over `2000 mm2`, flat on flat |
| Plate under each countersink | full ring, regression for the two seats that were 44% supported |
| Shield to every spread axis | `R 9.6` scallops, `9.0` required |
| Panel float at the lips | `0.20` in total (`0.05` below, `0.15` above the floor) |
| Lip overlap on the floor | `1.8` by `5.6` and `1.8` by `4.6` |
| Closest loom (`fit218`, live Option C `wire211`) | **`1.13 mm` seated / `0.30 mm` panel slide** (`J9` ring to `plate_palm`, superseding pre-C `0.089 mm`); middle `2.73 / 0.68`, little `3.48 / 2.03`, thumb to shield `3.69`, thumb opp `4.21 / 4.26`, `J1` to shield `4.69` |
| Panel wall over the ring loom step | `0.9` at its thinnest |
| Closest moving part, 384 thumb poses and 84 per finger | `1.58`, `thumb_cmc_yoke` at opposition 85, CMC -15 |

If the panel rattles after printing, add one `0.14` layer of 3M 9731 on the floor under the lips. It only takes up play and is not the retention.

### Print
| Part | Material | Size, mass | How |
|---|---|---|---|
| `plate_shield` | matte white PETG | 75 x 60 x 2.7, about 10 g | Flat back down, no support. The crown is shallow, so use `0.08` layers. Contour rings may still show, sand lightly if they do. |
| `plate_palm` | matte white PETG | 51 x 9 x 41, about 4 g | **Distal edge down** on its `66 mm2` flat with an `8` brim. Ledges inside are ramped. Only the grip window's arch is left as a short bridge, clean it up if it sags. |
| `plate_palm_grip` | TPU 95A | 18 x 23 x 5, about 1 g | Flat flange down, no support, solid. |

Masses assume solid parts. Overhangs were measured on the mesh at 48 degrees. **None is printed; kit `8b-plate-palm-covers` awaits the single Option C Linux print batch (earlier pre-C slices are historic only).** Remove the brim fully from the distal edge and lips before fitting.

### Unpowered fit check
Do this before any motor or loom goes in. It needs only the real palm parts, not the [passive mockup](../mockup/README.md): that hand has its own palm with M3 screws, and these covers do not fit it.

1. Print `palm_frame`, `palm_guard` and the three parts above. Set six `RX-M2x4` inserts (four guard, two cuff), as in [palm.md](palm.md).
2. Hook, slide and screw the panel on. It should slide home by hand. If the lips bind, dress the floor edge at `Y 39.25`, not the lips.
3. Seat the shield and guard with the four M2x8. Check that all heads sit at or below the rim and that a `0.1` feeler does not enter between shield and guard.
4. Shake it, push on the panel centre, then pull gently at its distal edge. Nothing should click, crack or move more than about `0.2`.
5. Take both covers off and refit them five times. Look for white stress marks at the lip roots, the tabs and the wrist-side countersinks, where the rim is thinnest.
6. Put the short M2x6 screws back if the shield stays off.

### Still open
* Lip strength, screw preload and creep in PETG are unknown. Print one panel and pull on it before relying on it.
* The shield now also covers the space above the thumb motor, with a clear air gap. Its effect on motor temperature is unknown.
* The panel supports light contact only. It is not an impact or load-bearing part.

## Inter-Finger Clearance & Compressed Stack Analysis
**The table below was measured on the earlier covers (pre-C 446-part pose-aware assembly; re-verify after Option C shapes land).** Current phalanx panels are `20.4 mm` wide and keep `2.0 mm` or more to the next finger. Phalanx shields stay `≤ 22.2 mm` wide — **narrower than the `22.45 mm` drive stack** — so the cover never consumes the inter-finger allowance. Measured on the pre-C 446-part pose-aware assembly (`manifold3d` watertight solids):

| Pair | Neutral Min Gap (Overall / Inside Web / Cover-to-Cover) | Hero Min Gap (Overall / Cover-to-Cover) | vs. `0.8 mm`/side Commercial Coated Liner (`1.60 mm` total stack) |
|---|---:|---:|---:|
| Index–Middle | `1.760 / 1.760 / 1.950 mm` | `3.131 / 4.716 mm` | Neutral `+0.160 mm` (barely clears); Hero `+1.531 mm` |
| Middle–Ring | `2.288 / 2.288 / 2.884 mm` | `3.252 / 4.685 mm` | Neutral `+0.688 mm`; Hero `+1.652 mm` |
| Ring–Little | `1.264 / 1.264 / 1.656 mm` | `3.333 / 4.516 mm` | **Neutral `-0.336 mm` (0.8 mm/side coated liner collides)**; Slim Plate leaves **`+1.264 mm` air** |

*Coupon checks still required before production (per [docs/evidence/research/glove.md](../../docs/evidence/research/glove.md)):*
- `ASTM D3330` 90° peel & residue check of each candidate adhesive ([none is chosen](../../qualification/nail_retention/README.md)) on printed PETG, TPU 95A, the cast cup material, and anodized `7075-T6` after 24 h / 72 h at room temperature.
- `ASTM D1894` static/kinetic COF of the cast cup material against grasp targets.
- Printed fit of the PETG panels on their lands on the target printer.

## Print Process
Palm parts: see [Print](#print) above. Fingers, thumb, nails and cups: see [Print, proposed and untested](mechanical_digits.md#print-proposed-and-untested).

## Fingertip core
- The cup cavity follows the approved Panel A hard tip that `slim/links.py` now builds, with `0.15 mm` of slip. The earlier overlap with the old hard tip is gone.
