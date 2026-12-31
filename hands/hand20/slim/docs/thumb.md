# HAND20 right thumb

The single R120 L8 mount has four driven thumb axes. The one-piece CMC carrier provides a fixed 8° palmar lift and a −120° MCP seat roll. The output screw pattern, opposition and CMC drive stations, actuator limits and finger geometry remain fixed. Dimensions are nominal millimetres. The assembly has no physical fit or load qualification.

The shared transform in [profile.py](../profile.py) uses the CMC output frame. Apply `Rx(−8°) · Ty(24.378) · Ry(−120°)` to locate the MCP zero frame. The lift precedes the translation, so it moves the drive centre. The roll sets the independent MCP and IP bending axes. [thumb.py](../thumb.py) constructs the web and neck in this lifted frame and rejoins the original rotor root. The rear edge draws in by 0.65 with a 5.95 upper corner. The full seat face, bore, holes and driver clearances stay in the drive frame.

The warm-white material display follows the named structures and five contact pads in [the finish map](../../tools/white_finish/role_map.py). Fasteners, motors, PCB insulators and conductors keep their hardware colors. No finish thickness is modeled. Mask the root, seat, bearing faces, holes and threads.

## Parts
| Part | Made as | Volume | Notes |
|---|---|---:|---|
| `thumb_opposition_yoke` | machined 7075-T6 | 1.4 cm³ | Rotor root to CMC seat. Stands 1.8 past the output plane, palm side only |
| `thumb_cmc_yoke` | machined 17-4PH H900 | 1.50449 cm³ | One machined solid carrying the lifted and rolled MCP seat |
| `thumb_mcp_yoke` | machined 7075-T6 | 2.0 cm³ | Turns inward straight after the rotor |
| `thumb_ip_blade` | machined 7075-T6 | 0.7 cm³ | Root plus the hard spine of the tip |
| `thumb_ip_tip` | PETG print | 0.65 cm³ | 12.4 wide, 8.4 deep, ends 5.0 behind the finished skin tip |
| `thumb_ip_pad` | cast, Shore A 40 trial | 1.1 cm³ | Sole 2.2, nose 3.0, +X flank 2.4 |

The thumb uses 20 rotor M1.6x3, 12 ear M1.6x4, 2 tip M2x5 low head. The palm owns the opposition seat and its four ear screws. No motors, adapters or covers here.

## Grip
The pad is one outline from the nose to a crest beside the IP rotor. The crest stands at local X 11.80, 0.65 above the screw heads, from Y 9.6 to about 14. Its back rests on the metal cheek with 0.015 modelled gap, on purpose, so it cannot fold away. The two buttons and the closed nose hold it on. The crest guards the tip side only. An object leaning back by more than about 2 degrees can still reach the bare rotor collar.

The crest is level with a 0.6 skin. Leave it exposed or bring the skin flush to its edge.

## Motion

Treat named poses as geometry targets. A straight path to a target can collide even when both endpoints pass every angle rule. Keep the CMC angle at or above 5° while opposition is between 20° and 70°. Neither this rule nor the coupled finger screen replaces a fresh staged-motion check on the full 416 parts and matching wire bank. Refuse any stale scene or route pin.

There are twelve named poses including neutral. `pinch` aliases `pinch_index`. The four `pinch_*` targets put the finger cup close to the compliant thumb edge. Nominal unloaded STEP gaps are 0.168, 0.160, 0.165 and 0.162 mm in index-to-little order. The little finger has the smallest angular reserve at 2.71°. The gap and the outer skin landmarks below are different measurements. Contact pressure and grip force remain unmeasured.

Round OK is a separate viewer inspection endpoint on this same mount. Keep its exact joint values independent of `pinch_index`. The closest point on the undeformed thumb has 81.31° pitch, beyond the 80° contact screen.

## Strength

The 14 mm wide, 1.25 mm thick CMC root neck has a nominal weak-axis rectangular section modulus of 3.646 mm³. A hypothetical transverse 10 N applied 76.089 mm from this section gives about 209 MPa by simple bending. This estimate omits local stress concentration, preload, bearing compliance, torsion, fatigue and the curved load path. It provides no load rating.

## Printing the tip
* **Mouth down, local -Y on the plate, nose up.** No support, 3 mm brim, about 60 mm² on the first layer.
* In a 0.05 raster of each 0.2 layer, walls hold two 0.42 beads except 0.2 mm² or less at hole cusps. The slot end is a 3.6 bridge held on both sides. All other growth is 0.2 a layer or less, and holes have 45 degree roofs.
* This replaces the palm-down version the slicer check rejected. The shape before the slot change passed the Linux toolpath check. **This one needs a fresh slice.**

## Print fit, tip on blade
Sized for PETG at ±0.20. The screws clamp the slot roof onto the machined top of the blade, so that face is the datum and stays without a gap.

| Fit | Gap | Left at -0.20 |
|---|---:|---:|
| Under the blade | 0.40 | 0.20, or 0.15 with a blade 0.05 thick |
| Each side | 0.20 | 0.20 in total across both sides |
| Past the blade end | 0.40 | 0.20 |
| Slot mouth | 0.40 lead-in all round | clears first layer squash and the heel flare |

Nothing here needs sanding or crush ribs. If the tip still binds, clean the slot mouth and roof, never the blade. The roof is PETG under a screw, so retighten after the first day and after the first loaded test.

Tip screws use M2x0.4 x 5, head 3.8 x 1.3, 1.3 hex, A2-50. Nominal candidate Misumi CBSST2-5 ([catalogue 2-189](https://uk.misumi-ec.com/pdf/fa/p2_0189.pdf)), **not qualified**. The page gives no head or length tolerance. Accept 4.80 to 5.10 under the head.
* 3.0 to 3.2 of thread in the blade, 7 pitches or more. The hole goes through, so the screw cannot bottom in metal.
* The longest accepted screw stops 0.30 above the plastic floor, 0.15 above the soft button.
* The head sits 0.10 below the back of the core. The hex key comes straight in from the back, past a Ø10 handle.

## Reach
The pad ends 2.0 short of the finished tip landmark **on purpose**. The contract gives that 2.0 (`tip_allowance`) to the skin on every digit. With no cover fitted, the thumb is 2.0 short. The printed core ends 3.0 before the pad.

## Assembly
1. Press the pad's two buttons into the core, then slide both onto the blade and fit the two top screws.
2. Slide each motor into its seat from its output side. Fit the four ear screws from the rear.
3. Join the links root to rotor with five M1.6x3. Measure every screw against the 2.80 to 3.10 under-head range.
4. Fit the thumb to its base motor before that cartridge goes into the palm.

At the CMC carrier, the nominal Ø3.0 driver and Ø13 handle clear all five rotor and four ear stations. The handle begins 60 from the relevant drive axis along the shaft. The MCP stator enters from its output side. Install its rear screws before joining the next link. Confirm access again with the actual cable and connector in place.

## Wiring

A routed model still requires independent jacket-to-jacket checks within each four-wire span. Check the actual rear termination, cable diameter, bend radius, motor insertion and driver access together. Nominal placement does not qualify a vendor pigtail or provide strain relief.

## Tests

Run from the hand20 root with the matching wire data installed. The motion tests require python-fcl. They include simplified reference bodies and do not replace a full working-hand audit.

    python -m pytest slim/architecture/test_profile.py slim/tests/test_primary_thumb.py
    python -m pytest slim/tests/test_thumb.py slim/tests/test_thumb_motion.py
