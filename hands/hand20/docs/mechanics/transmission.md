# HAND20 output coupling

**Prototype only.** One machined ring and five purchased screws per joint. The 20 arms bolt directly to 20 geared outputs with no additional reduction. The moving link carries the ring and all five screws. The motor team supplies the rotating face and the digit team supplies the arm. No shaft, additional bearing or extra cover fasteners are implicit.

[Adapter drawing H20-TR01-A](../../engineering/transmission/H20-TR01-A.pdf) · [CAD](../../handcad/transmission.py) · [Actuator evidence](../evidence/actuator.md)

## Fit and sourcing

The [Mosrac J1506 outline J01506-00000 V1.0](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf) shows Ø13.40 +0/−0.005 on the output, projecting 0.060–0.105 above the stationary surround. The [manufacturer STEP](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.zip) corroborates the pattern but identifies DQ1508 internally. Resolve revision and output zero with Mosrac. In drive coordinates, look along −X with +Y right and +Z up. The five M1.6 × 0.35 taps are on Ø10.20 ±0.01 at 30°, 330°, 270°, 210° and 150° in screw-number order. The upper station is blank.

| Per hand | Part | Nominal drive X, mm |
| --- | --- | --- |
| 20 | H20-TR01-A, 7075-T6, Ø13.20 with Ø4.60 centre relief | 9.55–11.05 |
| 20 mating arms, accounted for by digits | Metal root, flat Ø13.20 land, 1.600 ±0.020 thick | 11.05–12.65 |
| 100 | [NBK SNZCXS-M1.6-5](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/miniaturescrew/SNZCXS/SNZCXS-M1.6/SNZCXS-M1.6-5/), SUSXM7, 5 mm under head, Ø2.40 × 0.50 head, No. 4 drive | 7.65 tip to 13.15 top |

The [NBK table](https://www.nbk1560.com/images/en/product/hexalobularscrew/SNZCXS/SNZCXS_1.pdf) gives 0.30 minimum recess depth and **0.10 N·m maximum screw torque**. Mosrac has yet to specify a tightening limit. The CAD shows the thread major envelope, a nominal lead, a small head edge break and an approximate six-lobe recess. Use NBK hardware and gauge the actual bit fit. Stock screws are stainless. Black on the head crown is a proposed secondary treatment only, subject to masking the drive, threads and bearing surface and rechecking dimensions. Keep the stock finish for first fit. Bronze anodize the adapter OD only. Protect bare seats from corrosion and check galvanic compatibility in the intended environment.

### Tolerance gates

All dimensions below are mm after finish. The acceptance windows are proposed inspection limits. Obtain supplier tolerances or sort the parts.

* With ring 1.500 ±0.015, arm 1.600 ±0.020 and under-head length 5.00 ±0.05, penetration is **1.815–1.985**. Even the long case falls 0.215 below the drawing's 2.2 MAX. That callout gives no minimum thread or bottom clearance. For 0.15 tip clearance, require measured permissible insertion ≥2.135 in every hole, including tip shape and tap runout. Nominal reach is 5.43 pitches. Losing one pitch at each end leaves only 1.115 mm, about 3.2 full turns, at minimum reach. Confirm the true thread form, flange alloy, full engagement, pullout and allowable protrusion. Reject bottoming, partial seating or an unverified locking treatment. A stock 4 mm screw reaches only 0.90 nominal in this stack.
* A 0.50 head leaves 0.10 of the 0.60 envelope. Screen finished height ≤0.54. With maximum grip the top reaches 13.225 relative to the nominal drive centre, leaving **0.025** for output position variation. The 19.10 length is reference only. Check the complete seated assembly against X ≤13.25, including runout and loaded tilt. No washer or counterbore. If the stack fails, investigate a single 2.00 thick metal arm with the ring integrated, local relief over the fixed rim and a [4 mm screw](https://www.nbk1560.com/en-US/products/specialscrew/nedzicom/hexalobularscrew/SNZCXS/SNZCXS-M1.6/). Its nominal 2.00 penetration needs a fresh tolerance and bottoming check.
* Specify Ø1.90–1.94 through both parts, hole axes in Ø0.050 position zones. The nominal shank gap is 0.15 radial. At worst ring OD, largest bore and 0.025 pattern error, edge ligament is 6.585 − 5.10 − 0.970 − 0.025 = 0.490 before chamfers. With a nominal head on the maximum arm bore the concentric bearing width is only 0.23. Require flat metal, minimal burr break, no soft coating under the head, and verify actual bearing diameter, under-head fillet and offset. The nominal head-to-root edge margin is 0.30.
* When centred, the maximum ring OD sits only 0.0975 radially inside the minimum flange OD. The modelled flange edge break brings the flat to Ø13.20. The ring chamfer leaves 0.08 nominal radial margin on that flat. Free hole clearance exceeds that margin. Centre the ring in a removable split fixture referenced to the measured running axis, clock the arm to the mechanical zero and indicate after tightening. Target ≤0.05 radial eccentricity. Check **every** tap-to-bore offset through the stack, target ≤0.08 including axis tilt. PCD tolerance alone gives no angular or positional guarantee. Verify the Ø4.60 relief clears the centre detail and the upper insert sits flush. Confirm the contact annulus with transfer blue on a sample. Rotate under load while checking for rim rub.

## Torque reaction and eccentric load

Treat these as load cases for a fixture. The outline gives 0.35 N·m rated and 0.90 N·m peak at the geared output. Neither number specifies an allowable bearing load, screw preload or hand payload.

**Slip governs first.** Torque flows from the output face through both friction joints in series, then through the cantilever arm. The housing, ears and parent seat take the opposite moment. Use the weaker of the two friction interfaces. For illustration only, take friction coefficient 0.15, effective radius 4 mm and five equal retained preloads. From T = 5 μ F r the required preload per screw is 117 N rated and 300 N peak, without safety margin. The ideal Ø2.4 over Ø1.9 bearing annulus is 1.689 mm², giving about 69 and 178 MPa under the head before fillets, local yielding or misalignment. A hypothetical nut factor 0.20 in T_install = K F d gives 0.096 N·m for 300 N. At 0.25 it gives 0.120, above the screw limit. **No installation setting follows from this example.** Surface condition, preload loss, galling, tilt and friction scatter can defeat the joint. If coupons slip or threads strip, reduce permitted drive torque or seek an OEM positive-drive register. Never drill the gearbox.

**After slip.** Removing the +Z hole shifts the five-fastener centroid to (Y,Z) = (0,−1.02) mm. For a pure couple and equal lateral stiffness, with each radius measured from that centroid, Σr² = 124.848 mm² and r_max = 5.679 mm. T r_max / Σr² gives 15.9 N rated and 40.9 N peak at each of the two upper screws. Clearance can leave one screw reacting most of the moment against another constraint. The force scale T / 5.1 mm is 176 N at peak, roughly 73 MPa nominal projected bearing on a 1.5 mm ring at Ø1.6. Reversal impacts, edge tear-out, screw bending and extra direct shear are outside that estimate. A centred shank can travel 0.15 mm to the first wall, about 1.7° at this radius.

**Overturning.** A transverse force along Z at Y = 25 mm producing rated or peak torque is 14 or 36 N. At the arm mid-plane X = 11.85, the 2.30 mm overhang beyond the output face adds 0.032 or 0.083 N·m of bending about Y. The internal bearing sees its own, unknown lever arm. A 10 N side load along X at the same Y adds 0.25 N·m about Z even at zero commanded torque. Obtain combined axial, radial, moment and cycle ratings. Include downstream mass, impact, gravity, acceleration and cable drag in a full link load case. Check eccentric clamp pressure, face opening, fastener relaxation, bearing tilt and stator ear fatigue on a supported sacrificial fixture before powering a hand.

## Assembly and inspection

1. Measure the five taps, flange, register and zero. Qualify screw lots and retained preload against representative threaded coupons and the OEM limits. Check locking and anti-galling measures with the manufacturer. Keep liquid away from the reducer.
2. Fit the adapter and metal arm in the centring fixture, align the vacant +Z station and start all five screws from +X. Hold the output with an approved reaction fixture. Seat in stages, for example 1–4–2–5–3 using drawing IDs. Inspect witness marks, stack height, free clearance and runout before and after cyclic testing.
3. A [Wiha 42477](https://digicat.wiha.com/tools/screwdrivers/precision-screwdrivers/picofinish/torx/picofinish-fine-screwdriver/42485) T4 blade is Ø2.5 × 40. [T4 points span about 1.28](https://www.wihatools.com/pages/torx-sizes). Reserve Ø3 × 40 straight outboard from each seat. Use a qualified torque-controlled tool with comparable reach for final tightening. Check handle, bit shoulder, fixture and cable clearance separately.
4. Assemble each flex chain off the palm before installing neighbouring digits. Leave base screws accessible until the chains are attached. Remove covers and obstructing digits for service. In the neutral drive-and-coupling model alone **32 of 100** driver lanes hit another link, including all five index MCP lanes. The common metal arm blank clears its five lanes. The test does not establish complete hand serviceability.

Run from the hand20 directory. The access report gives overlap with a temporary driver envelope in mm³. A reported intersection concerns assembly order, not necessarily running clearance.

```sh
python -m pytest -q tests/test_transmission.py
python -m engineering.transmission.access --drives-only
python -m engineering.transmission.access
python build.py --module transmission --pose pinch --out output/transmission
```
