# Slim fingers
Four moving fingers, spread rotor to hard tip. `slim/fingers.py` builds them, `slim/links.py` holds the shapes. Drive-local mm, +X output, +Y distal, +Z dorsal. Nominal CAD on contract s0.2 revision 1. No motor, screw or print has been measured.

## Parts
| Per finger | Material | Four fingers |
|---|---|---:|
| Spread yoke, root to MCP seat | 17-4PH H900 | 4 |
| MCP link, root to PIP seat in one piece | 17-4PH H900 | 4 |
| PIP link, root to DIP seat in one piece | 7075-T6 | 4 |
| Distal link, root and tongue | 7075-T6 | 4 |
| Rear cheeks, two | PETG print | 8 |
| Fingertip | PETG print | 4 |
| Rotor screws, 5 on each of 4 axes | NBK SNZCXS-M1.6-3 | 80 |
| Ear screws at MCP, PIP, DIP | NBK SNZCXS-M1.6-4 | 48 |
| Cheek screws 4, tip screws 2 | NBK SNZCXS-M1.6-4 | 24 |

180 solids: 16 machined, 12 printed, 152 screws. The palm adds the four spread seats and their 16 ear screws. About 211 g without motors (+71.3 g over 7075 MCP links: index +19.1, middle +20.5, ring +19.0, little +12.7), from solid volume.

## Shape
* First bone 19.1 x 15.8 (X -9.5..9.6), flaring to 11.20 at the rotor. The same line continues over the second bone. It is one straight taper-free run, because the bare drive sets the joint width. The taper is in the tip.
* Tip 13.96 x 11.8 (little 12.96 x 10.9), centred on the bone, rounded over the last 6 to 7.5, ends 2.0 before the skin landmark. A 0.35 x 0.8 groove round its base holds a skin edge.
* **Two distal lengths per finger.** The profile's L3 is the finished skin. The metal length sizes the root, tongue, pocket, tip screws and groove. `slim.tipshape.metal_length` maps one to the other and refuses a length it does not know, because the size switches at 22.0, 24.2 and 25.0 would otherwise give a longer little finger the large root and move the screws.

| | Metal length | Longer L3 | Longer printed tip ends at | Tip screws at Y |
|---|---:|---:|---:|---:|
| Index | 24.610 | 28.110 | 26.110 | 15.605 |
| Middle | 26.187 | 29.687 | 27.687 | 16.394 |
| Ring | 23.857 | 27.607 | 25.607 | 15.229 |
| Little | 21.455 | 25.455 | 23.455 | 14.600 |

  With the longer L3 only the print beyond the screws grows. It has no cuticle line, since a soft cup and nail cover it. The same push at the tip loads the screws and tongue more. Neither length has been printed or fitted.
* Flat palmar facets at each bend leave 8 degrees per side at the joint limit, 16 in total for two skins.
* Rim above the bezel is R7.3, so rotor screw recesses keep 0.875 of wall. The contract land is **Ø13.14**, 0.409 to the fixed bezel, with 0.57 beside each hole. The neck is about 13.6 wide and 1.25 thick (`NECK_BACK = 9.95`).
* **Real root radii on all 16 metal links:** a revolved **R0.30** concave fillet at the Ø13.14 land step (`X = 9.65..9.95`, leaving 0.10 of flat cylindrical land above `ROOT_BACK = 9.55`) and a fused **R0.50** concave prism at the `Y = 8.50` arm step (matching `own_keepout()` R0.5; OCCT fillet fails on this edge). Both eliminate the sharp re-entrant FEA singularities while keeping exact 0.409 mm bezel clearance, >=0.50 mm arm-fillet clearance, and unchanged outer envelope, motor interfaces and printed solids.
* **Why the neck stays 1.25 mm (not 1.35 mm):** moving `NECK_BACK` to 9.85 leaves 0.400 mm nominal to the bezel (0.310 mm under held 0.04 + 0.05 mm axial tolerance, below the 0.35 mm collar feeler check), leaves 0.00 mm cylindrical land below an R0.30 fillet (`9.85 - 0.30 = 9.55`), and breaks the s0.2 r1 contract (`slim/architecture/stack.py`).
* The rear lane X <= -9.55 is open along every link. The three long first bones also have a lipped trough, 6.3 wide inside, 5.4 at the mouth, from Y 22 to span - 15.5. It takes eight 0.63 wires at 0.75 pitch.
* Cheeks wrap back over the next motor barrel, so they must come off before its ear screws.

## Assembly, one finger on the bench
1. Slide each motor from +X into its seat, ears to the front face. Four ear screws from the rear.
2. Set the next link on the rotor from +X. Five **3 mm** rotor screws from +X. A 4 mm screw would enter the motor.
3. Fit the cheeks after the ear screws. They cover the rear driver lanes.
4. Push the tip over the tongue, two screws from the back of the finger.
5. Bolt the finished yoke to the spread rotor from above. The four fingers do not overlap in plan, so each lifts out on its own.

Use cheek screws 3.80 to 4.10 long under the head, the same sorting as the ear screws. A 4.24 screw still has 0.50 of thread left with the print floor at 1.80.

Print cheeks on their flat side and tips open end down. Cross holes and the tongue pocket have 46 degree roofs.
* **Little cheeks, corrected after slicing.** Two walls beside the screws were 0.24 and 0.30, thinner than one 0.42 bead. Screws and metal taps moved: `little_mcp` Y 17.75 to 15.87, `little_pip` Y 13.32 to 13.22 and Z ±4.60 to ±4.35. Smallest wall beside a head recess is now 0.60 and 0.52. Both need a new slice.
* **Tip fit is 0.20 per side**, was 0.12. With a pocket printed 0.2 undersize it still has 0.20 in total. Two screws hold the tip, not the pocket, so it can sit up to 0.2 off centre before tightening. Try one tip first. If it binds, file the pocket, never the tongue.
* **Little PIP link:** the last 0.7 of each cheek thread runs 0.16 from the end face of the link, ahead of the screw tip. The loaded thread has at least 0.95 all round. Finish it with a bottoming tap. A small breakthrough there does no harm.

The two revised little-finger cheeks and four revised fingertip prints still need a new slice. The six index, middle and ring cheeks match the previously sliced geometry. Physical print fit remains untested.

## Pose limits
The [s0.2 revision 1 profile](../architecture/contract.md) owns the shared rule. Use `profile.motion_warnings(pose)` to check a pose and `profile.feasible_pose(pose)` to adjust it. `fingers.feasible` forwards to `feasible_pose`, and `fingers.base_gap` forwards to `curl_gaps`. All 11 named poses pass unchanged in the profile check.

**Why 0.50 now and 0.55 before.** They measure different outlines, so the numbers do not compare directly. My old rule gave every joint the full motor width at seat radius 11.2 and tried two directions. The profile uses 8.15 at full width, adds the seat as the narrow band it is, and tries 241 directions. A pose at exactly 0.50 there read 0.46 to 0.49 on the old rule. In angle the change is tiny, 0.03 degrees of spread in the median.

| Real solids at the profile limit | Smallest gap |
|---|---:|
| Neighbouring fingers, 240 random commands, 165 of them pushed to exactly 0.50 | **0.51** |
| Same finger, next joint, any pose | 0.40, by design |
| Little finger curled onto its own spread drive | 0.55 |

No solid came closer than the rule said. Meshes carry about 0.04.

**What 0.50 does not cover**
* **Spread angle error is the main risk.** One degree on one spread joint can cost up to 1.8 mm between two long straight fingers, so 0.50 is gone after about 0.3 degrees. One degree of MCP costs up to 0.3, PIP and DIP under 0.05. Calibrate each spread zero, and measure sideways error on the finished finger.
* **The palm-side spread seat sticks out of the plan outline by up to 0.84.** The little finger can cross the ring seat in plan by 0.4 while the rule passes. At the 80 worst of 1,334 poses the solids were 2.3 or more apart, because they sit at different heights. This is a search, not a proof.
* Covers, soft tips, loose wires, thumb links and palm are not in it.
* **The way between two clear poses is not checked.** Neutral to `pinch_little` in a straight line hits the index spread motor (thumb owner's check).

**Little finger, full curl commanded** (PIP / DIP): 110/80 to MCP 60, 109/79 at 65, 105/77 at 70, 99/72 at 80, 90/69 at 90, 86/67 at 95. The other three keep their full curl. Every bend is clear at zero spread. Use this in simulation and control, not as a safety system.

## Checked
| Check | Result |
|---|---|
| Neutral, all finger solids with real J1506 shapes | touching only, no overlap |
| Root to purchased bezel, exact solids, all 16 axes | 0.40 or more, land itself 0.409 |
| Distal metal to printed tip, exact solids | 0.200 on the tongue and at the shoulder |
| Own range of every joint, full curls, little finger end of travel | no overlap, 0.40 minimum nominal |
| Fingers against the real Slim palm at joint and spread limits | 0.40 minimum, yoke to base ear screws at full spread |
| 24 random commands and 24 at the 0.50 limit | no overlap, never closer than the rule |
| Nearest neighbours, real solids | Personal 0.96, rest 1.17, pinch 1.23, fist 0.88, photo fan over 1.5 |
| Print layers, all 12 prints | no single sliver under one bead over 0.08 mm² |
| Driver, motor insertion and screw depth paths | clear |

10 N at a straight fingertip, beam sections only, no stress concentration:

| Neck | MPa | Yield, typical |
|---|---:|---:|
| MCP link, side load, middle / little | 276 / 196 | 500 |
| PIP link, side load, worst | 142 | 500 |
| Distal link, side load, worst | 59 | 500 |
| Spread yoke, palmar load, middle | 350 | 1170 |

The weak place is the 1.25 thick neck where the root leaves the rotor. The contract stack leaves no room for more.

## Open
* Motor bearing load rating (overturning/tilting/radial/axial), ear thread strength and rotor thread depth are unknown. All finger load passes through them; do not assume motor bearing capacity from torque ratings alone.
* **MCP material trade-off (3D FEA with R0.30/R0.50 fillets, `analysis18`):** on `middle_mcp` under sideways tip load, peak land-edge stress is **67.85 MPa/N** (479 MPa at 7.06 N spread peak torque).
  * **Light prototype (`7075-T6` MCP links):** 40.1 g across four MCP links. Against 372 MPa Alcoa minimum plate yield: first corner yield **5.48 N**, 1.5× static limit **3.66 N**, repeated 0–F screen **2.00 N**. Cap sideways load accordingly.
  * **Higher-load candidate (`17-4PH H900` MCP links):** 111.4 g across four MCP links (**+71.3 g**, +5.06 N·mm MCP / +9.89 N·mm spread gravity torque on middle vs 350 N·mm rated). Against 1103 MPa measured yield: first corner yield **16.3 N** (`yield/peak = 2.30` at 7.06 N), 1.5× static limit **10.8 N**, repeated 0–F screen **7.72 N**. Index/middle/ring MCP links already carry deep rear pockets (2.6 mm front / 2.3 mm dorsal-palmar walls) and `little_mcp` is tight around its cheek taps, so further thinning is not justified. PIP and DIP links remain 7075-T6.
  * Benchtop proof tests and shop-machined sample verification are pending (no DIY machining claims).
* The 0.409 mm running gap is nominal. A 0.21 mm off-centre root allowed by the inspection stack leaves about 0.16 mm. The model gives about 0.21 mm with the centring cup along the axis it constrains. See the [tolerance review](../../verification/tolerances/README.md).
* Fatigue is not assessed.
* Fingers measure 22.45 hard at each drive. No shape here can reach Wuji's 15 to 18 with J1506 motors in the fingers.
* Not checked: thumb, skins, wires, print tolerance, the way between poses.

Tests, one to two minutes each: `python -m pytest slim/tests/test_fingers.py slim/tests/test_fingers_strength.py` and `test_fingers_motion.py` (needs `manifold3d`, skipped without it).
