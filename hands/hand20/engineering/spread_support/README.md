# Middle spread • optional radial stop

**Bench concept only. Leave the production BOM, hand builder and covers unchanged.** This six-piece kit adds a loose radial stop to the moving arm. The arm still turns on the J1506. After sufficient deflection the stub contacts a short stationary sleeve, so a radial couple can carry some overturning moment. The motor still sees axial force and a potentially large radial reaction. There is no evidence yet that the reduction in tilt outweighs those loads.

[Six-solid STEP](checked/middle_trial.step) · [Nominal fit and forced-tilt results](checked/check.json) · [Parameters](concept.py) · [Checks](check.py)

## Installation drawing data

All dimensions are finished mm. Use hand axes at the neutral middle spread centre **(−13.5, 70.76, 1.47)**. Here x is across the palm, y toward the finger and h is dorsal height (drive X). The STEP uses world coordinates. Only the orange yoke moves. The fixed bridge approaches from the wrist and ends just beyond the journal.

| Trial part | Change |
|---|---|
| carrier | Replace `palm_middle_spread_seat` with its machined 7075-T6 equivalent including an integral mast. Keep the original four ear screws, rear bore, two M2×6 bolts at (±5.5, −13.7), threaded inserts and PETG saddle. Mast foot spans x ±3.25, y −16.6 to −8.7 at h 0.75. Taper its back to clear the flat loom. |
| yoke | Replace `middle_spread_yoke` with one machined 7075-T6 part. Preserve the MCP seat, flat 1.60 arm, five through holes and entire underside. Leave a concentric Ø4 stub in the stock from h 12.65 to 16.60 with R0.35 root and 0.15 lead. No motor machining. Verify wear finish after grinding or lapping. |
| bridge | Machined 7075-T6, 8.5 wide, y −13.1 to +4.25, h 13.75 to 16.75. A 6.52 × 3.42 R0.61 pocket, 0.80 deep, fits over the mast's 6.50 × 3.40 R0.60 end at (0, −10.4). Seat the pocket floor on the mast top at h 14.55. The sidewalls limit shear movement. |
| sleeve | Custom bearing bronze, Ø5.76 OD, Ø4.06 ID, length 3, flush both sides in the Ø6 bridge bore. A nominal 0.12 radial bond line allows alignment before curing. Bond and edge breaks omitted in CAD. Qualify retention, wear, thermal expansion and lubricant compatibility on coupons. A dry sleeve will fall out. |
| bolts 1 and 2 | Add two [NBK SNZCXS-M1.6-5](../../docs/mechanics/transmission.md) at (±1.85, −10.4), entered from above. Ø2 through, Ø3.10 counterbore 0.60 deep. Grip 1.60, reach 3.40 into M1.6×0.35 blind taps, 4.20 modelled depth. Verify full threads and bottom clearance. Cylinders show major diameters, never drill sizes. Verify the narrow 0.30 web between counterbores. |

Keep the existing Ø13.2 × 1.50 adapter, five output screws, drives, frames, loom and every other component. Two swaps plus four additions. Use the STEP as an isolated reference. Do not overlay both versions of either swapped part.

## Fit and assembly gates

1. Measure the actual [drive](../../docs/evidence/actuator.md) and [clamp stack](../../docs/mechanics/transmission.md) first. Assemble the open carrier off the palm. Insert the motor from above, secure its four ears from below. Assemble the downstream finger off the hand and centre the adapter and new yoke on the running axis. Install all five rotor screws with the bridge absent. Check free motion, rim gap, tilt, output zero and runout.
2. Dry-seat the bare bridge against a repeatable pocket datum. Indicate the stub over the full arc at both sleeve ends. Transfer the measured axis and mast datum to a jig, then bond the sleeve **off the motor** on a release-treated precision mandrel. Keep the bore and seating surfaces clean. Verify cure and repeatability after reinstallation. Do not use a printed part to locate this bearing.
3. Install the two original tab bolts before dressing the feed. Lower the cured bridge straight over the journal, without pulling it into line with the screws. Secure the two new T4 screws in stages using separately qualified preload. Confirm the bridge is seated. Check the cable and unloaded sweep again. Remove in reverse order, bridge before rotor screws. Remove neighbours as necessary.
4. Require measured radial clearance throughout the arc and at both ends, cold and warm. The **30 µm** nominal budget must absorb eccentricity, journal and bore size errors, refitting, thermal movement and angular misalignment. Target ≤15 µm combined loss to leave 15 µm free. The pocket alone can shift 10 µm per axis from centre. The baseline adapter centring target of 50 µm is insufficient by itself. Reject any preload, drag increase, sleeve movement, scoring, shift of zero or early rim contact. A wider gap delays protection.
5. Compare supported and open versions on a restrained, instrumented single-joint fixture under OEM-approved increments. Measure force, face angle, sleeve reaction, witness marks, free return and breakaway in both directions. Stop before the lowest approved limit. Even the review's 0.25 and 0.50 N·m points require approval. If there is no allowable window between free running and harmful tilt, omit the bridge and reduce force to the measured combined-load envelope. Obtain a rated external bearing architecture before raising that limit.

## What the stop can change

The straight tip is 127.487 mm away. A 5 N normal force alone gives **637.4 N·mm** at spread and **517.4 N·mm** at MCP. MCP already exceeds the published 350 N·mm rated torque. The [static screen](../loads/README.md) gives about 700 N·mm at spread including adverse gravity, and 318 N·mm even at 2 N with gravity. These are design cases, not instructions to apply a load.

The cylindrical overlap is 2.70 mm after the stub lead, centred at h 15.10. If the opposite radial reaction acted at the output face h 9.55, the couple span would be 5.55 mm. For a hypothetical full transfer of the 637.4 N·mm moment, each side carries 115 N. That gives 10.6 MPa projected sleeve pressure and 44.8 MPa gross pin bending at the arm using 32Fe/(πd³), e = 2.45. Spans of 4 and 8 mm require 159 and 80 N respectively. The actual bearing plane and stiffness split are unknown. Initial edge contact can be much worse than mean pressure. At 115 N, assumed sliding friction 0.1 adds about 0.023 N·m drag.

The sleeve pushes into the bond, bridge pocket, mast and carrier. The opposing reaction returns through the gearbox, housing and ears into the same carrier. For 115 N along y at h 15.1 the mast alone sees 1.65 N·m at its foot. At h 8.5 the gross 6.5 × 3.4 neck has about 61 MPa nominal bending before stress concentrations. The two reaction paths partially cancel at the tab. The palm still receives the entire external load. At the tab line the 5 N moment is 706 N·mm. Even a 3.5 mm toe-to-bolt lever would require about 202 N total tensile reaction before prying. Verify printed saddle creep, pullout, ear loading, fatigue, slip and impact. No fastener torque or payload follows from this study.

A CAD sensitivity test rotates only the stub about a hypothetical axis through the output face. At 0.20° it has 5.9 µm left, at 0.24° only 1.1 µm, and at 0.30° it penetrates the sleeve by 0.00461 mm³. That last deliberate interference demonstrates contact onset near **0.25°** (roughly 0.55 mm of fingertip motion). It does not predict angle under load. A stiff, overloaded drive might never engage the stop.

## Interference screen

The checked snapshot had 430 bare-hand records. After removing the two superseded parts the checker compared every kit part with the rest and with each other. It used transformed bounding boxes, 552 exact distance queries and 26 zero-distance Boolean checks, including mating parts. No trial pair exceeded 0.000001 mm³ overlap. Six single valid solids also survived STEP readback.

- Sampled neutral, personal, spread, rest, pinch and fist plus all four spread axes moving together from −18° to +18° in 3° steps with straight fingers. Neutral repeats at 0°. No claim about independent limits, continuous collision detection, baseline-to-baseline pairs or deforming cables.
- Neutral carrier to middle feed **1.176 mm**, bridge to feed **3.284 mm**. Neutral bridge to index and ring yokes 16.27 and 16.35 mm. The smallest sampled bridge-to-rotor-head gap is 0.60 mm (0.50 at the contract maximum head height). Yoke to bridge 1.00 mm minimum. Sleeve to pin 0.03 mm radial by design.
- Staged Ø3 × 40 driver cylinders from head crowns clear the new parts by 0.50 mm at the rotor, 0.75 at the tab and only 0.05 in the bridge counterbores. Use the qualified slim bit. These are local clearance checks. Dress the cable after the tab screws. Full insertion paths, handles and fixture clearances need physical checks.
- **Remove all gloves for the trial.** The bridge top is h 16.75, world Z 18.22. A roof with 0.80 air needs world Z ≥19.02 over x ±5.05 and y −13.90 to +5.05 relative to the spread centre. The proposed C plane h 13.70 with Ø16 service hole leaves 102.86 mm³ of bridge above the plane outside the opening. That is a keepout test against the minimum envelope. A taller roof or extended opening may work. A and B need the same relief plus allowance for soft collapse and chafe. No finished cover solids were available for this check.

Reproduce from the integrated hand20 directory with CadQuery 2.8 and the project dependencies. The isolated branch needs the other teams' handcad modules. Change `Design` in [concept.py](concept.py) for sensitivity studies. The forced-tilt assertion is for the default dimensions.

```sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 timeout 180 python -m engineering.spread_support.check --out output/spread_trial
```
