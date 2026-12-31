# Passive bench measurements

Use inert stand-ins for all tasks involving real-drive warming or handling while supplier permissions remain unknown.

**Scope: no motor, drive or board is connected to any supply.** Parts are warmed from outside and watched as they cool. This measures how heat leaves. It cannot measure how much heat the drives make, and it gives no permission to power them.

## Before warming anything

Get from the supplier, in writing, the storage temperature of the J1506 and limits for its lubricant, magnets, encoder and board. List the lowest temperature any part, print or adhesive allows. Choose a soak below it with margin, typically aiming for about 15 to 20 K above room. No rating, no warming of a real drive: use an inert stand-in of the same size and material and label the result as such.

## Equipment

Fine-wire thermocouples (36 AWG or thinner, so the leads carry little heat) with a logger at 1 Hz. Ambient sensor beside the part at the same height. Thermal camera if available. A closed cardboard or acrylic box much larger than the hand to stop drafts. A warm-air enclosure with its own temperature control, or a warm room. Scale (0.01 g), calipers, a small push gauge.

## Steps

| # | Measure | How | Replaces |
|---|---|---|---|
| 1 | Masses and sizes | Weigh drive, links, seat, frame, each cover. Measure cover thickness unstretched and on the part, and visible air gaps | `textile_mm`, `foam_mm`, `silicone_mm`, `gap_mm`, areas, a first guess of `C_case`, `C_palm` |
| 2 | Emissivity | On the warmed part, compare camera readings on tape of known emissivity and on the bare surface at the same spot temperature | `eps_*` |
| 3 | One bare joint, cooling | Drive in its real seat and link, thermocouples on case, link and printed part. Soak until all agree within 0.5 K, move to the draft box on thin supports, log until within 0.5 K of ambient | bare K/W per heat capacity |
| 4 | Added-mass repeat | Repeat step 3 with a weighed copper strip clamped flat to the link, adding at least 25 % to the heat capacity without changing the outer surface | separates resistance from capacity |
| 5 | Covers | Repeat steps 3 and 4 with textile, textile with foam, and silicone | cover ranking, the weakest result in the model |
| 6 | Blocked and posed | Resting on soft foam, held in a closed pose, resting on a table | `f_open`, `f_blocked` |
| 7 | Assembled finger, then hand | Same method with thermocouples at each joint and the palm | `R_link`, `R_base_palm`, `R_palm_wall` |
| 8 | Breakaway torque, both ways | HOLD for a real drive until the supplier expressly approves disconnected handling/turning and a restrained fixture; see the electrical qualification plan. No manual backdrive under this passive cooling plan. | a bound on how much friction can help a hold (`eta_hold`) |

Run each case three times. Remount the cover between runs. The names above are `assumptions.json` inputs. In `slim_assumptions.json` the same measurements replace the gap, emissivity and conductivity entries, `R_rotor`, `R_seat`, `R_base_frame`, `R_base_air` and `R_palm_wall`.

## Reading a cooling curve

Plot ln(part temperature − ambient) against time. Drop the first minute or two, where parts are still equalising. The straight part has slope −1/τ, with τ = R·C.

With the added strip of heat capacity Ca (copper: 0.385 J/K per gram): C = Ca·τ1 / (τ2 − τ1) and R = (τ2 − τ1) / Ca. A 0.5 K sensor error on a 15 K soak is already several percent, and the subtraction τ2 − τ1 magnifies it. Report the spread of the three runs. If two time constants are visible, report both rather than forcing one line.

Then run `model.py` with cooling-only segments and adjust the inputs until it reproduces the measured curves. Record the curve summaries, sensor positions, room temperature and revised inputs with the study.

## What stays unknown afterwards

| Unknown | Why passive tests miss it |
|---|---|
| Idle draw, disabled and enabled | No power applied |
| Torque²/heat, hold efficiency under load, motion and iron loss | No torque is commanded |
| Winding-to-case resistance and winding capacity | External warming heats the case and winding together, and the drive hides the phase leads |
| Meaning of 1.5 A, phase against supply current | Needs matched current measurements |
| Sensor accuracy, derating and trip behaviour | Drive is off |
| Cable heating at joints under current | Wiring carries nothing |
| Allowable temperatures, including any surface a person may touch | A requirement to set by risk review, not something to measure here |

These decide most of the answer: in the model's sensitivity table, hold efficiency, torque²/heat and idle draw outrank every cover property. Measuring them needs a powered test with its own reviewed fixture and limits, outside this plan.
