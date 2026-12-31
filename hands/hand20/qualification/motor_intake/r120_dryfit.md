# R120 L8 · J1506 captive lead check

**HOLD for one untouched, disconnected sample.** This supplements [SLIM-04](j1506_first_article_intake.csv) and the [factory lead trial](../../electronics/factory-leads.md). It covers the MCP motor at T19 entering the detached CMC yoke. T18 is on the upstream motor. Leave that motor, the loom, skins and adjacent links off the fixture.

The factory lead, grommet, pinout and connector dimensions remain unknown. The active 412 shows a reference foil and clamps at T19 extending 1.25 mm behind the rear face to R7.80. It also shows separate incoming and outgoing four-wire spans. Neither feature establishes an OEM exit, a through-bus or space for an additional plug. Preserve the supplied leads, jacket and latch. No cutting, depinning, pulling on wires, forced bend, powered test or manual backdrive. Use an inert full-envelope dummy until dimensions, handling and bend limits are known. Do not put a screw, pin, tool or probe into motor holes or contacts. The Q6 and Q9 holds in the [first-article intake](README.md) remain in force.

## Establish the T19 datums

All distances are mm in the stationary MCP stator frame. Look into the rear along +X with +Y to the left and +Z up. Identify the actual ear and blank station optically. Record the exit centre Y,Z, clock from +Y toward +Z, heading, fixed boot and strain relief in two views. Do not rotate the motor to gain clearance.

| Feature | Nominal position |
|---|---|
| CMC to MCP | `Rx(−8°) · Ty(24.378) · Ry(−120°)` |
| MCP centre in neutral hand | (−68.4532, 54.9336, −16.5851) |
| Empty yoke seat | X −1.75 to +0.75, Ø16.10 bore |
| Ears | Rear ear face at X +0.75 against the seat. Ear front at +2.25. Four axes at Y,Z = (±6.7882, ±6.7882) |
| Motor | Rear at X −9.55, fixed front shoulder +9.45, output extremity +9.55 |
| Ear screw crown | X −2.25 nominal. Rear approach along +X |

Use worst-case measured extents including uncertainty, runout, offset, coating and burrs. Record the minimum finished bore and maximum barrel. Nominal Ø16.00 in Ø16.10 leaves 0.05 radial. There is no side passage for a jacket once the motor enters.

## Try the plug first

1. Measure the fixed exit to its outermost surface. Keep the existing trial screens of R7.60, 1.30 behind the rear face and 11.60 total behind the rear ear face. Include uncertainty. The 1.70 axial reserve and R7.95 are gross space only. A 0.63 jacket starting 0.70 behind the face with 1.00 straight and a hypothetical 4-diameter inside bend needs 4.85 axial. Such an exit fails the 1.30 trial. A measured supplier bend specification is still required.
2. Measure the largest transverse rectangle W × H enclosing plug, latch, relief, wrap and moving wires. Record full rigid length L, plus the worst offset e of this rectangle's centre from the bore axis during the entire feed. With the long axis parallel to X, require `hypot(W,H) ≤ 14.80` for recentering within 0.25, or `≤ 13.94` for inline feeding. Also require `hypot(W,H)/2 + e ≤ min(7.65, measured minimum bore/2 − 0.40)`. Keep every free lead inside this same radius during the trial. Use the swept outline if it tilts. A rim exit cannot be assumed centred. The bare-yoke Ø15.30 centred gauge only describes an empty bore.
3. With the yoke still empty, pass the intact dummy plug from +X toward −X, then retrieve it and repeat. Support the plug body and wires independently. Stop on drag, scraping, pinching, forced slack, an unverified exit movement or a latch that catches in either direction. Never draw the barrel in by the pigtail.

## Check parking and driver access

For one reversible trial, begin with the motor translated +12.50 from seated. The rear face is then at +2.95 and a 1.30 boot clears the seat front axially by 0.90. The active yoke extends back to X −11.922. Park the whole plug behind X −12.50 before inserting the barrel. Let plug and motor translate together by 12.50 toward −X without changing cable shape.

Measure **N** and **F** rearward from the motor's bare rear face to the nearest and farthest parts of the plug, including its relief. These are axial projections with the actual relaxed route. They are separate from wire cut length. With the measured tool envelope below, require **N ≥ 15.45** and **F ≤ 31.80** throughout. Thus L can be at most 16.35 at the shortest N. A longer straight approach makes this harder.

| Motor approach | Minimum N | Maximum F | Largest L at minimum N |
|---|---:|---:|---:|
| +12.50 | 15.45 | 31.80 | 16.35 |
| +24.00 control | 26.95 | 31.80 | 4.85 |

The supplied rigid gauge has a 39.50 clear shaft from the nominal screw crown to the Ø14 handle. Its leading handle face reaches X −41.75. Keep the seated plug and lead forward of X −41.35. For a different tool or sample, remeasure the crown, handle, rear and yoke extrema. For stroke S, seated rear coordinate R and nearest handle coordinate H, require `N ≥ S + R + 12.50` and `F ≤ R − H − 0.40`. Also check the true initial and seated outlines. If take-up, sideways parking or connector relocation is needed, this straight trial is inapplicable. Hold for a measured path and retrieval check.

Use an external optical template or a separate dummy for the four shaft lanes. At radius 9.60 a plain Ø2.50 T4 shaft has 0.35 to the Ø16 barrel. A Ø3.00 shaft leaves only **0.10** there. The centred R7.65 lead envelope leaves 0.45 to the Ø3 shaft. The 0.10 figure is a nominal barrel gap, neither tolerance nor room for a conductor. Verify the complete tip, shank, collar and handle at all four stations during insertion, seating and withdrawal. Keep shoulders outside the clear shaft length. Stop on any touch or unbounded alignment error. Reverse the sequence to recover the plug intact.

Record sample ID, photos, instrument bounds, W/H/L/e, N/F, actual X positions, supplier bend data, each tool lane, snag observations and retrieval. A successful detached trial still leaves installed stowage, mating half, retention, strain relief, abrasion and complete cable travel unresolved. The programmed T19 landing reversal applies only to the modelled loose wires.

[Reproduce the nominal check](r120_fit.py) with Python and NumPy on the frozen neutral 412 directory, selected R120 L8 metal record and rigid access record. The script checks their SHA-256 values and reads the actual binary STLs. It uses the prior rigid driver measurements without repeating them.

```sh
python r120_fit.py "$NEUTRAL_412" "$METAL_JSON" "$LANES_JSON"
```
