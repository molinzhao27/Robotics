# Four long fingers

The index, middle, ring and little fingers each have independent spread, MCP, PIP and DIP drives. Each motor turns the next link directly. The downstream motor housing bolts to that link. There is no shared shaft, passive DIP or geared coupling between fingers. The [skeleton](../../config/skeleton.json) sets the axes and lengths. See [fingers.py](../../handcad/fingers.py) for the four assemblies and [mounts.py](../../handcad/mounts.py) for common seats, arms and tips.

## What to make

The long-finger group contains **94 parts**. The [palm](palm.md) holds the four spread stators and their rear screws. Count the 16 [drive modules](drives.md), their [output rings and five front screws per axis](transmission.md) separately.

| Quantity | Part | Construction and purpose |
| ---: | --- | --- |
| 4 | Spread elbows | Machined 7075-T6. A windowed web turns the horizontal output plate into the upright MCP seat. |
| 3 + 3 | Index, middle and ring MCP arms and PIP seat tongues | Machined 7075-T6. Each pair clamps one printed bridge at both ends. |
| 5 | Little MCP and all four PIP yokes | One piece of 7075-T6 per span. The output arm, web and next seat are continuous. Keep the short little PIP web solid. |
| 4 | DIP return arms | Machined 7075-T6 with two through taps for the tip. |
| 3 + 4 | Proximal bridges and distal cores | PETG fit prints. One open slot between the bridge ribs and a smooth distal pad with an integral retaining lip. |
| 48 | M1.6 × 4 rear screws | Four per bend motor. The tapped ears stay on the fixed side of each joint. |
| 6 + 6 + 8 | M2 × 14, × 6 and × 16 button screws | Two per proximal cheek, seat tongue and tip cheek respectively. Thread into metal. |

Machine the open pockets and side windows before assembly. Use the bearing flats as setup datums, support thin walls and inspect both faces after machining. Leave critical lands and threads free of finish buildup. The major-diameter thread envelopes in CAD are **not tap-drill diameters**. Confirm access, cutter radii, tolerances, material condition and the actual motor revision with the shop before cutting metal.

## Rear ear joint

Dimensions are in mm in each drive frame. +X faces the output, +Y points toward the next joint on a straight finger. The [J1506 outline](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf) and [actuator evidence](../evidence/actuator.md) control the motor interface. The supplier archive has a different internal model label. Confirm the barrel, clocking and through taps on a sample.

* The 2.50 seat spans X −1.75 to +0.75. The four Ø1.90 clearances are on Ø19.20 at 45°, 135°, 225° and 315°. The Ø16.40 opening around the Ø16 barrel leaves 0.20 radial play. The shortest nominal ligaments at each hole are 0.45 toward the bore and 0.65 toward the R11.20 perimeter.
* The independent rear screw model uses [NBK SNZCXS-M1.6-4](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/miniaturescrew/SNZCXS/SNZCXS-M1.6/SNZCXS-M1.6-4/), SUSXM7, M1.6 × 0.35, 4.00 under head, Ø2.40 × 0.50 head and No. 4 hexalobular drive with 0.30 minimum recess depth. The CAD socket is illustrative. The stainless head appears dark to indicate an optional cosmetic finish on top only. Keep the drive recess, bearing face and thread clear.
* The head sits at X −2.25 to −1.75. Its edge clears the barrel by 9.60 − 8.00 − 1.20 = **0.40**. A Ø2.50 straight T4 blade leaves 0.35, a Ø3.00 test cylinder leaves 0.10 and the Ø3.10 relief permits just 0.05. Check the actual tool shank and shoulder. A wider bit holder must stay behind the motor.
* The tip ends nominally flush at X +2.25. The 1.50 penetration into the ear includes the screw lead and incomplete threads. Check actual length, underhead fillet and full threads. The 5 mm output screws belong on the opposite face.
* The head bears on a nominal 1.69 mm² annulus. Radial land is only 0.25 when centred and 0.10 at the full 0.15 shank float, before chamfers and tolerances. Avoid a countersink. The barrel clearance cannot centre the motor. Locate it with a removable fixture while clamping, then measure eccentricity and inspect the complete bearing imprint. See the [fit gauges](../../qualification/README.md). Obtain a joint-specific tightening limit and check ear thread strength, preload retention and slip on a sacrificial assembly.

## Slim sections and retention

Each output clamps a flat Ø13.20 root, X 11.05 to 12.65, with five plain Ø1.90 holes. Leave the +Z station solid. On a bend axis the rail turns inboard over the barrel at Y 8.60, giving 0.60 nominal radial clearance. The full-width arm ends at Y 10.25. Beyond Y 10.455 its cheek stays within X +8.95 until the next seat. The 22.70 axial stack from rear motor face to front screw head still needs room for the lead. Keep the facing sides of adjacent hinges clear at 27 pitch. A cover near a bend must clear the moving return from X 6.35 outwards.

For the three spliced bones, clamp the bridge from −X with M2 × 14 at Y 15, Z ±2.25. At the next seat clamp from +X with M2 × 6 at Y −13.20 relative to that drive, same Z. For each tip use M2 × 16 from −X at Y 15. The [M2 button envelope](https://us.misumi-ec.com/blog/button-head-socket-cap-size-chart/) is Ø3.80 × 1.10 maximum with a 1.30 hex. Specify fully threaded M2 × 0.4. All three lengths give 2.40 nominal reach into 2.50 metal before thread lead and tolerance losses. Check stick-out, head bearing and PETG creep at the actual grip. No fastener relies on a thread cut in plastic.

The hard tips end 2.00 short of the finished landmarks. The oval post centres 6.00 behind the finished tip on the Z 5.00 dorsal flat. A 5.40 × 3.40 neck grows to a 6.00 × 4.00 lip at Z 5.75 and ends at Z 6.20. Fit the matching flexible skin over the lip after assembly. Test retention and removal on cooled prints.

## Assembly order

1. Work unpowered, one finger at a time off the palm. Gauge the parts and trial-fit threads, bores, flats and driver paths before adding any harness or skin. Fit the bridge to its cheek and tongue. Bolt the distal core to its cheek.
2. Insert each bend motor from +X into its carrier. The rear cylinder passes through the seat and the corner ears stop on the front face. Centre the housing. Install the four short T4 screws from −X in opposing pairs. Check that the face sits flat and the rotor runs free.
3. Build back from the tip. At each bend place the [output adapter](transmission.md) and the next arm from +X. Fit all five front screws using the missing station for clocking. Keep the neighbouring fingers off the bench assembly until the side screws and driver clearance are checked.
4. Fit the spread elbow to the palm-mounted spread output using its own local +X approach. Route the [rear leads](harness.md) clear of the sweeps, then test the joints by hand with drive power disconnected. Verify combined motions and harness slack again with neighbours, grips and covers installed.

## Print and verify

Print all seven PETG parts flat, palmar face down (local −Z), with the tip posts up. The Ø2.30 horizontal passages have 46° tangent roofs to avoid trapped support. Check them with a smooth pin before fitting bolts. A strict [export](../build.md) of the finger group recovered all 94 solids in STEP. The largest STL volume discrepancy was 0.291%. The offline Kobra X 0.4 mm trial used four walls, 0.16 mm layers and the [printing profile](../../printing/README.md). All seven parts fitted one plate with no support, no isolated starts and no sampled thin-section flags. Both passes estimated **10.69 g**, with 44 min 25 s initially and 44 min 27 s on reopening. Slicer Next 2.0.0.3 warned about bed temperature and unavailable traditional timelapse and logged an exclusion-triangle error. Verify the real bed keep-outs, spool settings and first layer. No physical print or load test has been performed.

Run from the hand directory. The plate command below only arranges the geometry.

```sh
python -m unittest discover -s tests -p test_fingers.py
python build.py --module fingers --pose neutral --final --out output/fingers
python printing/plan.py --export output/fingers --out output/finger-plate \
  --down index_mcp_bridge=-z --down middle_mcp_bridge=-z --down ring_mcp_bridge=-z \
  --down index_dip_tip=-z --down middle_dip_tip=-z --down ring_dip_tip=-z --down little_dip_tip=-z
python -m verification.clearance --pose all --focus group:finger --near-mm .61 --jobs 1 \
  --motion neutral:personal --motion neutral:rest --motion neutral:spread \
  --motion neutral:pinch --motion neutral:fist --steps 7 --all-results --out output/finger-clearance
```

## Limits of the checks

The mechanism check selected all 36,049 pairs involving at least one of the 94 finger parts in a 431-part assembly. It sampled the six named poses and five intermediate positions on each path out of neutral, **31 configurations** in total. Bounding boxes and repeated relative positions reduced these to 3,590 exact comparisons. The closest moving gap was **0.60 mm** between a returning arm and its motor barrel. The solver found 254 nominal mates, no hard overlaps, no unclassified contacts and no geometry errors. The report still calls for review. Ring and little spread convergence rose above the 0.4° warning on three samples toward the personal pose, reaching 0.652°. This selection omits pairs entirely outside the finger group, including drive-to-drive and drive-to-harness pairs. It does not cover continuous motion or the skins.

A separate straight-driver sweep on the four isolated neutral chains found no obstruction in 128 T4 approaches (Ø2.50) or 20 hex approaches (Ø2.00), each 40 long. This included the motors and output hardware. The palm, adjacent fingers, leads, driver handles and covers were absent. Assemble before closing those access paths.

**Individual joint limits do not define a collision-free workspace.** With other angles zero, index spread +1.4° and middle spread −1.4° put the first index DIP output screw about 1.96 mm³ into the neighbouring drive. The source-repository regression test `tests/test_fingers.py` preserves this negative control. Coordinate adjacent spread commands and check the actual harness and covers along the path.

**The short little-finger web needs a load test.** At X 3.50 the transverse web between the PIP and DIP drives has a single 19.845 mm² section. The centre ligament is 22.577 − 8.50 − 12.30 = 1.777. The R0.45 shoulders widen toward the edges. Its centroidal Izz is 7.749 mm⁴ and the smaller elastic section modulus is 5.221 mm³. A separate 350 or 900 N·mm bending moment about Z would imply 67 or 172 MPa at the outside fibre.

For torque about X, a uniform-bar estimate on that section gives about 31 and 81 MPa peak shear at 350 and 900 N·mm. The calculation solved −∇²φ = 2 with φ = 0 on the perimeter using linear triangles, J = 2∫φ dA and shear magnitude T|∇φ|/J. At 0.08, 0.04 and 0.02 mm spacing J was 22.44, 22.47 and 22.48 mm⁴. The corresponding 900 N·mm estimates were 78.3, 80.0 and 80.7 MPa. These are separate section screens. The real web is short, with restrained warping and concentrated loads at the ends. No capacity, fatigue life, bearing load or permissible drive torque follows from these estimates.
