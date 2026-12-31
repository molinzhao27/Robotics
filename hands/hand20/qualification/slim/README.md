# Slim s0.2 one-motor coupon
Answers one question before you order metal: **does the back of a real J1506, with its wires, fit in the 1.70 mm Slim allows?** It also checks clocking and room for the wider R7.3 root collar. CAD only so far, no motor has been measured.

The older kit cannot answer this. `g1_reserve` is the 3.15 baseline space. G2 cannot be used on Slim: it overlaps the s0.2 root by 35 mm³ and the parent link beside the finger bend motors. Use G1 and the other checks in [GAUGES.md](../GAUGES.md) as before.

## Print
[exports/plate.stl](exports/plate.stl) holds all four parts, 91 × 30 × 12. Kobra X, 0.4 nozzle, PETG, first layer 0.20, then **0.10 layers**, 0.42 wide, four walls, no supports, orientation as supplied. Not sliced yet. Trim the first-layer bulge.

| Part | Job |
|---|---|
| `tail_gauge` | Sits on the four ears like the metal seat. Its rails mark the 1.70 limit |
| `step_key` | Practice heights 1.20, 1.70, 3.15 |
| `cup_trial` | Stand for the motor, and practice for fitting the root |
| `root_trial` | 1.65 Slim root outline. Clocking and collar room only |
| `cup_master` STEP | Machined version, only if you want to centre metal roots |

You also need calipers, feeler gauges and a straight steel rule. A print is not accurate enough to judge 0.1 mm, so the rule and feelers do the measuring and the printed height is measured, not trusted.

![Section of the setup](setup.svg)

## 1. Practise without a motor
1. Measure `tail_gauge` from its bottom face to the rails at all four corners. Accept 11.90 to 12.10 with corners within 0.05. Rub the bottom flat on fine paper if it rocks.
2. Lay `step_key` in the lane. Stand the rule **on its edge** across both rails over each step.

| Step | You should see |
|---|---|
| 1.20 | 0.50 gap. Good |
| 1.70 | no gap. **Must be rejected** |
| 3.15 | rule lifted 1.45. **Must be rejected** |

Correct for the measured key and gauge heights. If you cannot tell these apart, do not go on.

## 2. Measure the motor
Keep it disconnected. Do not turn the output, clamp the ears or pull on wires. Real sample seating and any lead movement remain **HOLD** until written supplier handling and captive-lead constraints are known; use the inert full-envelope dummy until then. Never force, flatten, cut or presume a soldered joint or pinout. No electrical probing or thread insertion without Q6/Q9-approved methods.

1. Stand the motor output down in `cup_trial`. It must drop in freely and rest on the fixed rim. If it binds, reprint with a larger `--barrel-bore`.
2. Lower `tail_gauge` over the back until all four ears touch. Line the ears up evenly between the side notches. The double notch marks +Z, the side with no output hole.
3. Lead the wires flat out through the narrow gate. No crossing.
4. Find the gap from the rule to the bare back, and from the rule to the highest wire, joint or plug. Take the smallest gap found anywhere.

```sh
python lead_budget.py --height 12.03 --rear 1.72 --lead 0.55 --bound 0.08
```

| Check | Pass |
|---|---|
| Highest point above the ear face | 11.60 or less, including the bound. That keeps the 0.40 running gap |
| Verdict `unresolved` | Not a pass. Measure better or make more room |
| Motor back above the ear face | 10.30 nominal. Report the real value, the drawing gives no tolerance |
| Leads leave the back | one layer, inside the 12 wide gate |
| Leads and plug seen from the back | inside the Ø16 barrel outline, or the motor cannot enter its seat |

If it fails, the command prints the rear space the motor needs. Send that to the contract owner. At the old 3.15 the finger row grows to about 99.6. Do not squash or sharply bend a lead to pass. **A bare motor cannot prove the 0.50 solder joint.** Repeat only with the actual supplier-approved termination and insulation; no speculative soldering. The axial budget does not qualify radial clearance, the lead route or power.

## 3. Check the root
Turn `tail_gauge` over, rails down, and lower the motor in back first until the ears rest on it, output up. This is also how it enters the metal seat.

1. Lay `root_trial` on the output face, neck toward +Y, land down. All five holes must line up, and the empty station must sit at +Z.
2. **Alignment / thread check (HOLD on unknown motor pending `Q9`):** `2.20 MAX` is a conservative maximum screw engagement design limit with **no published minimum** (vendor STEP runs open-through `2.40 mm` with no floor — never treat `2.20 MAX` as a bore floor or minimum usable depth). Practice pilot checks on printed `G1`/`root_trial` dummy parts only; on a real unknown drive, **hold all pin or thread insertion** until written OEM clarification (`Q9`) and a supplier-approved capped procedure are in hand.
3. Feel **axially** under the R7.3 collar at four places. Expected axial gap is the measured land step plus the output projection, `0.50 mm` nominal (`0.409 mm` radial at the `Ø13.14` land). With the metal root a `0.35 mm` feeler must pass axially everywhere. That limit is our choice.

No screws in this step. The printed recesses have a cone below them, so a screw sits at the wrong depth. For the metal root, measure each screw and the floor under its head: length minus floor must be **1.70 to 2.00**.

## 4. Practise the cup
Practise the cup only on the inert dummy. Any real motor screw insertion remains HOLD pending Q9. The Ø3 access gauge is this legacy cup’s CAD screen, not proof of canonical R120 CMC access. Set the dummy root by hand, slide the cup on from +X until it stops on the fixed rim, and check the gauge reaches all five holes. Pull it straight off. It must never stay on when anything turns.

| Machined cup, worst root shift | mm |
|---|---:|
| Pushed away from the neck | 0.10 |
| Sideways | 0.07 |
| Pushed toward the neck | 0.21, no better than the screw holes alone |

**On the inert dummy, the reference procedure holds the neck gently back toward the closed side while starting the dummy screws.** The 14 wide neck leaves the cup open there. The printed cup is for practice only, its shift is up to 0.83. The cup centres the output side, not the motor in its seat.

## What was checked in CAD
* `tail_gauge` rests on the ears with no overlap, lifts straight off, and passes four 0.80 wires on 0.50 joints with 0.40 left.
* The 1.70 and 3.15 controls are rejected. So are a root turned 60 or 180 degrees and the original G2.
* The cup clears the motor, seat, screws and real links at all 20 joints in the neutral pose, smallest gap 0.16 at the thumb MCP. Palm, wires and skins were not included.

Not covered: strength, heat, wire bending life, moving wires, runout, hole position to 0.1, delivered motor revision, and whether the print comes out as drawn.

## Rebuild
From `hands/hand20` of the full tree:

```sh
python qualification/slim/coupon.py
python -m pytest -q qualification/slim/test_coupon.py
```
Record readings in [measurements.csv](measurements.csv).
