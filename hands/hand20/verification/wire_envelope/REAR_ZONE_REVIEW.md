# Rear wire zone: adversarial review of the 15 moving crossings

Base `70b763f4`. Review only: no code, geometry or threshold changed, no new route or parameter search.
Nothing here certifies a route, releases a hold or proposes a new limit.

Distances are mm behind the motor centre, to the outside of the 0.63 jacket. Bare motor back 9.55,
solder face 10.05, **design plane 10.85**, end of the rear zone 11.25. Names such as `cmc176` are
report folders in the local evidence store, outside git.

## Result

**Strict check against 10.85: FAIL, 11 of 15 crossings.** It stays FAIL under everything below.

* No single larger number is justified. 11.25 would still fail both big thumb joints, and would hide
  the MCP wires in the only gap between fingers.
* A drawn local pocket is worth trying at **5** crossings (4 finger spread, thumb opposition) and is
  probably unavoidable at **1** (thumb CMC). It is wrong at the other **9** (finger MCP, PIP, thumb MCP).
* No candidate route set passes everything. The best MCP and CMC candidates collide with each other.

## 1. Strict table

Stored free solve, 44 points per wire, no artificial wall. Margin = 10.85 minus the furthest point.

| Crossing | Furthest, parent / child side | Margin to 10.85 | Strict | Margin to 11.25 | Smallest radius (floor) |
|---|---|---:|---|---:|---|
| index_spread | 11.186 / 10.68 | -0.336 | **FAIL** | +0.064 | 10.38 (6.9) |
| middle_spread | 10.910 / 10.68 | -0.060 | **FAIL** | +0.340 | 9.35 (6.9) |
| ring_spread | 10.944 / 10.68 | -0.094 | **FAIL** | +0.306 | 9.35 (6.9) |
| little_spread | 11.152 / 10.68 | -0.302 | **FAIL** | +0.098 | 8.61 (6.9) |
| index_mcp | 11.183 / same | -0.333 | **FAIL** | +0.067 | 8.89 (6.9) |
| middle_mcp | 11.202 / same | -0.352 | **FAIL** | +0.048 | 8.69 (6.9) |
| ring_mcp | 11.187 / same | -0.337 | **FAIL** | +0.063 | 8.91 (6.9) |
| little_mcp | 11.119 / same | -0.269 | **FAIL** | +0.131 | 8.04 (6.9) |
| index_pip | 10.68 / 10.68 | +0.170 | pass | +0.570 | 6.92 (6.9) |
| middle_pip | 10.68 / 10.68 | +0.170 | pass | +0.570 | **6.48 FAIL** |
| ring_pip | 10.68 / 10.68 | +0.170 | pass | +0.570 | **6.86 FAIL** |
| little_pip | 10.68 / 10.68 | +0.170 | pass | +0.570 | **6.82 FAIL** |
| thumb_opposition | 11.399 / 10.955 | -0.549 | **FAIL** | **-0.149 FAIL** | 7.21 (5.3) |
| thumb_cmc | 12.104 / 12.310 | -1.460 | **FAIL** | **-1.060 FAIL** | 5.81 (5.2) |
| thumb_mcp | 11.172 / same | -0.322 | **FAIL** | +0.078 | 8.46 (6.9) |

These are the most favourable numbers: nominal wire, nominal cut, coarse points. With 87 points
opposition reaches 11.43. The +0.05 to +0.13 margins to 11.25 are not usable reserve.

**The stored shapes are also out of date.** Their stamp is `d92f8d97ad3db549`; the live inputs hash to
`6e076f5f19d8f1f4`. The local wire ends are unchanged under Option C, so the table is still a fair
picture, but the moved MCP bases and longer fingertips are in none of the cover or neighbour checks cited here.

## 2. Where 10.85 comes from

1. First layout (`182a78d2`): 3.15 behind the motor, budgeted for a relaxed wire bend.
2. Slim (`14167b13`): cut to 1.70 = 0.50 joint + 0.80 wire + 0.40 running gap, "Nothing bulges along X"
   (`slim/architecture/contract.md:59`). The reason was **finger row width**: 93.8, against 99.6 with
   the old zone. 10.85 is that stack without the running gap.
3. `12f396b7` made 10.85 a wall inside the wire solver. The test then passed because the wall made it pass.
4. `2b2f8fd9` removed the wall. The real bow appeared and the test now fails honestly
   (`slim/tests/test_wiring.py:134`).

So 10.85 is a packaging allowance for wires lying flat, never a solved bow. It was applied to all
20 motors, including spread and thumb motors with no finger beside them. That is a reason to look
class by class. It is not evidence that the space is free: two things already use it.

* **Covers.** Seam assumes 10.80 (`slim/balanced.py:61`) and Pearl 10.90 (`slim/organic.py:29`). The
  0.40 gap is already spent there. `rear177` suggests moving both to 11.25, which leaves 0.05 to 0.08 at
  the MCPs and no real gap.
* **Motor intake.** GATE-03 allows the lead 11.60 above the rear ear face, which is this same plane
  (`qualification/slim/README.md:47`). Moving the plane silently relaxes a purchase check.

## 3. By class

| Class | What is behind it | Local pocket? | Cost in appearance | Way to hold 10.85 |
|---|---|---|---|---|
| Finger spread ×4 | Palm side, over its own motor. No finger | **Candidate**, small | Likely none on Bare/Plate; possible palm-side relief on Seam/Pearl, not measured | Re-route or trim; middle and ring miss by under 0.1 |
| Finger MCP ×4 | **The next finger.** Bow is mid-span, 13 to 34 from the motor axis | **No** | Side pocket widens the row or eats the finger gap | `mcp194` route C2+, paid for by a bump on the back of the hand |
| Thumb MCP | Thumb side, close to the CMC bundle | **No** | Bump about 0.55 | C2+, only if solved with the CMC |
| Finger PIP ×4 | Next finger, at the narrowest place | **No** | Thicker finger | Hold the wires together (below) |
| Thumb opposition | Up and back, over its own motor | **Candidate** | Small local relief near the thumb root | None proven in real travel |
| Thumb CMC | Open space, then the CMC yoke | **Needed**, not yet defined | Visible bulge at the thumb base on Seam | None found |

**Finger spread.** Bare and Plate have no solid behind 9.55 (`rear177`: at least 0.459 and 0.719 clear).
The contract lets the base drive zones reach 1.6 below the tail, but the palm floor, guard, feeds and
Option C covers have not been swept against these wires.

**Finger MCP.** Finger gaps close to 0.58 to 0.63 in the pinch poses. `finger_gaps` compares motor boxes
only, so it does **not** cover this mid-span wire. No report proves wire-to-neighbour clearance here.
C2+ holds 10.68 over -5 to 95°, with ±0.10 cut and ±2° exit, radius at least 7.10. Its bow moves to the
back: 0.93 to 1.24 near straight. It pierces today's Pearl and Seam, down to -0.315, which means the wire
centre is in the wall. `air196` proposes a 1.25 bump over index, middle and ring. Its positions predate
Option C and must be redone. Seam already fails in personal and spread poses with the old route.

**PIP.** `pip198` reports "All 4 fingers PASS". That holds for bend radius, but the wires leave the plane
inside its own tolerance window. Its `dx` is centre-line lift. Converted to the outside of the jacket:

| `pip198` case | Lift | Furthest point | 10.85 | 11.25 |
|---|---|---|---|---|
| One wire cut 0.10 off | 0.319 to 0.361 | 11.00 to 11.04 | **FAIL ×4** | pass |
| Its "practical" window: ±0.03 cut, 0.66 wire | 0.552 to 0.891 | 11.25 to 11.59 | **FAIL ×4** | **FAIL ×3**, little at the line |
| 0.68 wire | 0.828 to 1.242 | 11.53 to 11.95 | **FAIL ×4** | **FAIL ×4** |

Only three angles were tried. The bone wall was off, though production has it on. The wires pop out sideways
when unequal, so a better nominal curve is not a fix.

**Thumb opposition.** With `back` 0.50: 11.361 at the fixed motor, 11.143 on the moving side. Nearest known parts:
own motor 0.50, palm frame 0.85, Plate 4.80. Covers were checked at 0° only (Pearl 0.68, Seam 2.26).
A 0.30 joint gives 11.167 and a measured 0.50 wire 11.110
(`qualification/opposition_termination/`). Both fit 11.25, neither fits 10.85. The one 10.85 result
(10.843) uses 0.406 wire, a different route and reserved travel, with 0.007 to spare. Not usable.

**Thumb CMC.** The best trim (`cmc176`) still reaches 11.66 to 11.90, or 0.41 to 0.65 past 11.25. Thinner
wire does not change the moving side (12.357 to 12.355). The nearest other mechanism is 3.80 away, so
there is some room, but the thumb IP wires pass at 0.44 in the hero pose and Seam is only 0.16 clear with
the thumb open. The -15° end is missing from its cover table.

## 4. The candidates do not combine

`bind202`, full-range distance between the CMC and thumb MCP bundles. Production requires more than
0.35 within a digit (`slim/tests/test_wiring.py:186`).

| Combination | Closest | |
|---|---:|---|
| Base CMC + base MCP | +0.573 | passes this gate, fails 10.85 and 11.25 |
| Base CMC + C2+ thumb MCP | +0.224 | **FAIL** |
| Base CMC + C2 thumb MCP | +0.187 | **FAIL** |
| New CMC + base MCP | +0.087 | **FAIL** |
| New CMC + C2+ thumb MCP | **-0.044** | **CLASH** |

`mcp194` used 0.15 as its limit, so its thumb MCP pass (0.2245) does not count in production. Checks on named poses alone
missed failures that the full range found.

## 5. Leanest physical solution to pursue

Row width, motor stack and the 10.85 plane stay as they are.

1. **Finger MCP:** C2+, with one small bump per finger on the back, placed on Option C. No side pocket.
2. **PIP:** the `pip198` curve plus something that physically holds the four wires in plane, such as lacing
   or a small comb at mid-span. Gang cutting alone is not enough: ±0.03 still fails above. This is untested;
   if the wires still pop out, the curve is rejected.
3. **Thumb CMC and thumb MCP:** solve as one problem. MCP stays inside 10.85. CMC gets one drawn pocket.
   Keep the base trio as reference until a pair passes.
4. **Thumb opposition:** `back` 0.50 with wire that *measures* 0.50 or less, plus a small pocket over
   its own motor.
5. **Finger spread:** try trim first. Draw a pocket only for what remains, probably index and little.

A better termination helps opposition only. Fan-out flex or thin pads need the real motor's pad layout,
which is unknown. Winding is untested as a remedy; a coil needs the same missing depth.

**What counts as a pocket.** A named, closed solid in the CAD, owned by one crossing and fixed to one
link. It is subtracted from palm and covers, and neighbours are tested against it as if it were metal.
It must not enter a neighbouring finger's space. A changed constant is not a pocket.

## 6. Mandatory gates before adoption

Every gate applies to the **combined** route set, not one crossing at a time.

1. **Strict result first.** Print all 15 margins to 10.85 on every run, with FAIL shown. A pocket result
   goes in a second column, "strict FAIL, inside pocket P", and never turns the first one green.
2. **Fresh inputs.** Re-solve and re-stamp on Option C. A stale stamp stops the run.
3. **Free solve.** No artificial walls, bone wall on. 44 and 87 points, 131 at the worst angles, residual reported.
4. **Whole travel.** Steps of 2.5° or less, both directions, all stops and overtravel. Any second stable
   shape must pass too.
5. **Joint combinations.** At least 25×25 for CMC with MCP. Compound poses for finger MCP against the
   neighbouring finger's real links, wires and cover.
6. **Real solids.** Swept wire against palm, guard, board, yokes, screws, feeds and each supported cover.
   At least **0.40** to rigid parts *after* tolerances. Covers: 0.80 where feasible
   (`contract.md:18`); anything less is listed as a shortfall.
7. **Tolerance corners.** Unequal ±0.10 cut, largest measured wire diameter (moving the clamp plane
   too), exit angle, joint height. Test them together.
8. **Existing gates unchanged.** Radius 6.9 / 5.3 / 5.2, tap margin 0.15, bundles above 0.35 in a digit
   and above 0.15 between digits, motor gap at least 0.25.
9. **Proof the check works.** A wire pushed 0.1 into the pocket wall, and one into a neighbour, must both fail.
10. **Hardware.** Measure one motor's leads against the unchanged 11.60 limit, then one sample loom per
    class over full travel. Flex life needs its own test. Buying and power holds stay.

**Reject a pocket** if it only passes nominally, needs a named-pose list, enters a finger gap, or if its
size was chosen from the wire's own result without a separately measured wall behind it.

## 7. Not known

* Real pad layout, joint height and wire stiffness.
* Option C clearance to any cover, and wire-to-neighbour clearance at the MCPs.
* Opposition against covers away from 0°, and CMC against covers at -15°.
* Whether spread wires clear the palm parts at full tolerance.

Sources: `rear177`, `mcp194`, `bind202`, `air196`, `pip198` (report and `verify_pip198.py`), `cmc176`,
`opp176`; in the repo `qualification/opposition_termination/`, `engineering/cmc_retention/README.md`,
`slim/architecture/contract.md`. The table in section 1 was recomputed here from the stored shapes; other figures
are quoted from those reports, with the PIP jacket positions converted here.
