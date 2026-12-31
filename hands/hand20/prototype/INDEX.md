# Four-axis index • baseline v1.4 bench kit

> **Baseline v1.4, unpowered.** "Slim 1.4" below means the baseline's slimmed links, not the separate HAND20 Slim profile. Do not mix parts between the two.

**Use the [one-joint instructions](README.md) first.** This builds the right index from a clamped spread seat through the tip, without a palm, wiring or covers. Its axes and interfaces come from HAND20. **The V1 flat proof paddle stays on the bench.** This extension uses the slim 1.4 MCP and PIP links with inward returns, plus the returned DIP arm. No captive bar is used. The passive rotor and seat datums are common.

## Print and gather

Use the removable paddle option in the [joint instructions](README.md) and print each project once at those settings. Keep the orientations in the files. Open as projects, verify the layer preview and remove supports before fitting. The estimated total is **25.37 g PETG, 2 h 12 min** excluding handling. The same temperature and keep-out warnings apply to all four plates. The supported plate also warns that traditional timelapse is unavailable.

| Order | Editable project | Contents | Estimate |
|---|---|---|---|
| 1 | [Joint](plates/joint.3mf) | One body, cup, rotor and adapter, the tab seat and removable flat paddle | 5.37 g · 29 min |
| 2 | [Three more joints](plates/extra.3mf) | Three more body, cup, rotor and adapter sets | 11.49 g · 51 min |
| 3 | [Flat seat](plates/links.3mf) | PIP seat with tongue | 0.53 g · 4 min |
| 4 | [Supported links](plates/links_support.3mf) | Spread yoke, slim MCP arm and bridge, PIP yoke, DIP arm and tip | 7.98 g · 48 min |

The seven [link STLs and STEP files](index/) are direct copies of the mechanism solids in print orientation. The MCP and DIP arms are identical. Print both. Support inspection matters most beneath the raised seat on the spread yoke, whose first section starts in air, and the raised root on the PIP yoke. The latter prints with its seat flat so its centre of mass is inside the contact footprint. An offline reslice showed support extrusion endpoints under the spread seat bounding box up to Z 2.76, with the isolated model section sampled at Z 3.32. Inspect the preview for the actual support gap, coverage and any unsupported starts. Clear the bent cheeks, through holes, oval windows and tip post. Reject sagged seat lips, missing rings or warped faces. Keep tree scars away from the thrust faces. Bed-only supports can miss enclosed overhangs. Check the actual underside before using the part.

For the **whole chain including the proof** gather four measured M3×16 socket screws, four M3 nylon locknuts, adhesive verified on scrap and the following straight Ø1.75 PETG dowels. Prepare extras. The dowels locate and fill the holes. Thin bonded lands retain the parts. These substitutions avoid tapping thin printed walls.

| Count × length, mm | Replaces | Insertion |
|---|---|---|
| 16 × 4 | Rear ear screws | Four per stationary seat, flush |
| 20 × 8 | Output screws | Five per moving stack, flush at arm face |
| 2 × 14 | MCP button screws | From −X through beam into bent cheek |
| 2 × 6 | PIP tongue screws | From +X through beam into tongue |
| 2 × 16 | Tip screws | From −X through tip into bent cheek |

All machined links and adapters here are PETG copies. Flush dowels omit actual screw heads, clamping, metal stiffness and tool restrictions. For a head-clearance trial mock up removable disks matching the selected fasteners. Beam, tongue and tip button heads occupy up to Ø3.8 × 1.1. Leave the reserved wiring space clear. Keep copies out of powered hardware.

## Dry fit before adhesive

Lay out the straight finger dorsal side up with the tip pointing away. +X is toward the little finger. Spread output faces up (+Z), all three bend outputs toward +X. The tab points back toward the wrist. The four straight joint centres along +Y from spread are **0, 24, 70.064, 95.305**. The bare tip ends at 117.915, leaving 2 for the nominal skin. Check the axes lie parallel at the three bends and the spread axis is perpendicular. Do not scale the entire finger to fix a hole.

1. **Recover the proof.** Lift the flat paddle and its five loose pins. Remove the rear screw and separate the moving and fixed halves. Keep the tab and its stationary half together at spread. Use the proof rotor and adapter for the spread yoke. If the paddle was permanently bonded, set that moving half aside and use a spare rotor, adapter, locknut and pins. Check the locknut still resists turning after disassembly.
2. **Prepare all fixed halves.** Bond each cup to its own body as in the proof. Test each barrel rear-first from the output side into its own bare seat. Pair spread with tab, MCP with the spread yoke, PIP with the tongue plate, DIP with the short PIP yoke. Check full shoulder contact. Insert four 4 mm dowels on each seat. Mark each pair and remove the loose halves for link work. Leave previously bonded halves in place.
3. **Make the long link.** Place one inward-return arm against the +X side of the wider end of the MCP beam. Face the beam's broad print land palmar. Insert two 14 mm pins from the −X side through the beam into the cheek at Y 15 relative to MCP. On the far end, nest the PIP tongue against the beam's −X step, ring distal. Add two 6 mm pins from +X at Y 13.2 proximal to PIP. Keep the PIP seat parallel to the MCP root. Check the 46.064 centre distance.
4. **Make the tip.** Turn the oval post up. The DIP arm returns inward across the front of the joint. Place its flat cheek against the +X tip side. Insert two 16 mm dowels from the opposite side at Y 15 relative to DIP. They end just inside the cheek. Check the narrow front crosspiece misses the cup as the arm swings.
5. **Finish moving stacks.** Fit a locknut into every remaining rotor and align the five-hole adapter and matching arm. Spread carries the perpendicular yoke, MCP carries the long link, PIP carries the short yoke and DIP carries the tip. Orient each link distally with the blank sixth position matching the arm. Seat all five pins. Keep the thrust faces clear. Rehearse by supporting both sides of each joint with the pivot inserted. Never lift by unbonded pins.
6. **After a successful loose rehearsal**, mark alignment, take apart as needed and bond only the stationary seams, pin joints and matching lands. Work off the pivots. Keep the screw, nut, rubbing faces and clearance around the rotor dry. Restore the four fixed halves to their marked seats. Let adhesive cure completely.
7. **Join from tip to base.** Nest the DIP rotor into the short yoke's cup and fit its rear axle. Next fit the short yoke's rotor to the PIP cup, the long link's rotor to the MCP cup and finally the spread rotor to the tab cup. Support each root while turning its screw. Set and witness each pivot individually. Check no pin or screw stands proud. Separate at the four rear screws for service. Replace bonded subassemblies as units.

## Check by hand

Support the weight of every link. Clamp the tab only. Mark zero using a straightedge. Rotate one joint at a time through small steps with the others straight, stop at first rub or instability and record the angle in both directions. The model has no stops. Treat the following as upper study bounds. Try the named targets only inside measured free travel, returning to straight between them.

| Target in degrees | Spread | MCP | PIP | DIP |
|---|---:|---:|---:|---:|
| Individual bounds | −18…18 | −5…95 | 0…110 | 0…80 |
| Rest | 1.4 | 18 | 29 | 12 |
| Pinch approach | 0 | 28 | 56 | 55 |
| Fist | 0 | 59 | 94 | 61 |

Repeat three times. Log drag location, first interference pair, drift, end float, loosened pins and permanent deformation. Stop if the thin ring or cheek flexes, a pivot backs out or a pin walks. A dry run only checks the parts on this bench.

**Reuse across digits.** The passive cartridges use the common drive datums, so four can be trialled with the next digit's actual seats and arms. Detach via the axle, retaining the bonded carriers with their links. Make fresh printed halves where necessary. Five chains would use 20 pivots, 80 ear and 100 face pins. Generate digit-specific links and check each fit separately, especially the little finger's short span and the thumb's reversed base and rolled axes. Recheck neighbouring fingers, palm, driver access, wire bends and each cover before any powered build.

## Evidence and repeatability

The [sample log](index/checks.json) covers 74 solids at 117 configurations. It checks neutral, each single-axis sweep at ≤5° spacing and ten steps from neutral toward each of personal, spread, rest, pinch and fist. All pairs enter bounding-box screening. Repeated relative poses reuse earlier checks. No positive intersection above 0.00001 mm³ was detected in the distinct candidates. [Access checks](index/access.json) sweep a conservative closed barrel and ear envelope into each bare seat and test an unobstructed Ø4 rear key lane against all 74 solids at neutral. Neither test proves continuous motion, clearance under error, full assembly paths, holding strength or behaviour of an actual drive.

The index script takes its seven slim solids from the live finger builder. A change to that builder requires regenerating the links, rerunning the checks and reviewing the dowel locations and print orientations. The parametric substitute uses the shared mount and adapter code. Run these from hands/hand20 with the CAD and [printing dependencies](../printing/README.md). The last two commands require macOS and Anycubic Slicer Next and regenerate the local plate files offline.

```sh
python prototype/build.py
python prototype/chain.py
python prototype/access.py
python prototype/slice_kit.py
python prototype/probe.py
```
