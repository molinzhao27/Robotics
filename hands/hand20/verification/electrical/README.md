# HAND20 electrical and packaging review

**Verdict: not ready to fabricate, wire or power.** The board study is sound as a placement study and can be routed. The unresolved risks are the motor interface, the heat budget and the wiring across the joints.

Reviewed 2026-12-30: electronics commit `9aef6cf`, harness commit `be7299e`. Desk review only. No hardware was powered or measured, and nothing here authorizes fabrication or assigns a motor pin.

## Blocking findings

### 1. Flat looms would have to bend edgewise at every joint

At all 15 joint crossings, the ribbon's flat face is square to the joint axis at the shoe (`normal · axis = 1.0` from [flex.py](flex.py)). Rotation there bends the 4 mm width in its own plane, which a flat flex cannot do.

* Four 0.8 mm wires side by side need outer-wire length differences of 5.3 mm at MCP (95°) and 6.1 mm at PIP (110°). The [harness notes](../../docs/mechanics/harness.md) give long-finger spans about 1.2 to 1.5 mm of total excess.
* Turning the 4 mm width parallel to the axis does not fit the 3.15 mm rear zone.
* The J6 thumb turn has a 1.51 mm edgewise radius, tighter than the ribbon's 2 mm half width. As drawn, its inside edge folds over itself.

The harness owner already says a twisting or rolling transition is needed. It is not designed, and the collision screen treats the looms as neutral-pose envelopes.

**Revise:** choose one joint crossing and prove it on an unpowered index mock-up before more loom CAD. Candidates are a clock-spring flex no wider than the measured rear space, or four loose wires with a defined loop.

### 2. The 0.8 A screen is not a thermal limit

`power.csv` marks 0.8 A per digit as `study_only`. On all five digits that is 96 W of input. During a static hold, all steady input becomes heat.

My estimate for still air uses an assumed 10 W/m²K surface coefficient, including radiation:

| Per drive | Area | K/W | Rise at 1 W, steady | Rise at 1 W, 10 min |
|---|---:|---:|---:|---:|
| Bare Ø16 × 19.1 drive | 1,362 mm² | 73 | 73 K | 36 K |
| Quarter of a covered 28 × 16 × 100 mm finger | 2,200 mm² | 45 | 45 K | 30 K |
| `heat.csv` cases | | 10 and 30 | 10 and 30 K | 9.9 and 24.3 K |

The table's 10 K/W case would need about 73 W/m²K on a bare drive, which is forced-air cooling or a good heat sink. On my estimate, a 20 K rise allows only about 0.3 to 0.4 W per drive, or 5 to 9 W for the hand.

**Revise:** add a whole-hand average power limit beside the branch current limit, add 45 and 75 K/W rows to `heat.csv`, and replace all of them with sample measurements. These estimates are not approved limits.

### 3. "1.5 A rated" cannot size the power path

The [drawing](https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf) lists 24 V, 1.5 A, 0.35 N·m and 150 rpm without saying whether the current is supply or phase. If it is supply current, input is 36 W per drive. If the torque and speed ratings also apply together, output is only 5.5 W. The drawing confirms neither, so do not derive heat or efficiency from it.

* The related [DQ1508 motor](https://www.mosrac.com/products/micro-pmsm-motor/dq15-series-pmsm.html) is listed at 0.72 A, so it does not explain 1.5 A either. Its link to the J1506 is unconfirmed.
* Four axes at that listed torque and speed would deliver 22.0 W mechanical. The 0.8 A screen supplies 19.2 W, so it rules that out **at any efficiency**. At the connector's 1.5 A limit it needs at least 61% wire-to-shaft efficiency.

**Revise:** say plainly that this harness cannot run four axes at rated output within the 0.8 A screen. Ask Mosrac for supply current at no load, rated load, stall and start.

### 4. The motor connection is undefined

The drawing labels two rear rows (485−, 485+, power−, power+). It gives no pad size, position tolerance, connector, internal link between rows, through-current rating or termination. Drive inclusion, addressing and protocol are also unconfirmed. The owner correctly leaves pins `TBD`.

All 20 taps depend on this, yet the BOM has only a generic "stator interface". A parallel tap with a short tail avoids relying on pass-through, but no such part has been shown to fit the 1.2 mm shoe.

**Revise:** buy one sample first. Record continuity between rows unpowered, along with pad geometry. Then design one tap.

### 5. The KiCad file is a placement study, not a board

It has no traces, schematic, footprint library, paste or design rules. KiCad's schematic comparison therefore has nothing to compare against.

* All ten connectors lack the SMD attribute, so an SMD-only placement export lists **zero parts**. Adding `(attr smd)` in a scratch copy restored all ten.
* The connector's no-copper area is only a drawing. DRC will not enforce it.
* `check.py` checks the generator against its own output. It never compares pads with the Hirose drawing.

**Revise:** add a schematic, a local `HAND20.pretty` library, `(attr smd)`, a real copper keepout and net classes, then route and rerun [native.py](native.py).

## Recommended revisions

| Priority | Issue | Change |
|---|---|---|
| High | The 26 AWG `DF57-2628SCF` contact has only a press applicator listed and comes in 35,000-piece reels. Jackets up to 0.88 mm also exceed the 0.8 mm loom. | Evaluate **28 AWG, 0.50 to 0.63 mm jacket**, `DF57H-4S-1.2C` and `DF57-2830SCF`. The 4-way rating stays at 1.5 A per pin and Hirose lists a hand tool. With an assumed 0.25 Ω/m, loss at 0.8 A rises from 0.39 to 0.45 W per digit. Flex life still needs testing. |
| High | The connector's UL rating is 29 V. The owner's 50 mJ example reaches 28.08 V, and 62 mJ into the same 470 µF reaches 29 V. | Set a branch overvoltage limit from the lowest of the connector, motor and tap ratings. Get the motor's absolute maximum first. |
| High | Several [TPS2663](https://www.ti.com/lit/ds/symlink/tps2663.pdf) variants allow twice the set current for about 25 ms. A 0.8 A setting can pass 1.6 A, above the 1.5 A pin rating. | Shortlist TPS26630 or TPS26632 in latch-off mode. Include the ±10% tolerance at 0.6 A. |
| Medium | The 12 Mbps [ISO1430](https://www.ti.com/lit/ds/symlink/iso1430.pdf) has 10 ns typical edges, fast enough for reflections on the 0.84 m trunk. Fingertip termination has no space allocated. | Consider the 500 kbps **ISO1410** (240 ns minimum edges) if the motor's baud allows. By [TI's stub rule](https://www.ti.com/lit/an/slla272d/slla272d.pdf) the trunk is then electrically short, which may remove the fingertip resistor. Motor transmitters need the same check. |
| Medium | The wrist fan-out bends to 2.14 mm at J1 and J5, with 10.2 mm of sideways travel in 4 mm. | Move the saddle or connector row apart, or stagger the headers. Get the wire supplier's minimum radius. |
| Low | The land drawing specifies a 1.0 mm board. The study uses 1.2 mm. | Confirm with Hirose or change to 1.0 mm and update the Z stack. |

## What checked out

| Item | Result |
|---|---|
| Native KiCad 9.0.9 load | Pass. 20 unconnected nets, as expected for an unrouted board. 14 missing-library warnings. No clearance, courtyard or hole errors. |
| Outline and datum | 46 × 30 mm. Center (100, 76) maps to world (0, 24). Four 2.40 mm unplated holes export at the intended positions. |
| Connector lands | Match the dimensions, pin 1 side and exit direction in the [2018 Hirose catalogue, p. 4](https://www.farnell.com/datasheets/3047263.pdf). |
| Connector choice | The [December 2026 catalogue](https://www.hirose.com/product/download/?distributor=mouser&type=catalogue&lang=en&num=DF57AH-6S-1.2C) lists `DF57AH-4S` and rates 4 positions at 1.5 A per pin for 26 and 28 AWG. The 2018 edition shows neither for 26 AWG, so use the current one. |
| Routability | A [two-layer scratch route](route-trial.svg) connects all 20 nets with no clearance errors and stays outside all four 5 mm screw areas. It proves space only, not impedance, current or heat. |
| Matching pin order | Keep it, although traces must cross. Swapping an input plug with an output plug then does not reverse polarity. Cross-digit swaps remain possible. |
| Bus layout | Five separate linear trunks with four taps each. Tables agree, and the Teensy pins do not conflict. ISO1430 transmit is off when DE is low or open. |
| Loom lengths | Every CAD span is shorter than its table allowance. |

## Order of work

1. Get one J1506 and written supplier answers for findings 3 and 4.
2. Prove one joint crossing and one tap on an unpowered mock-up.
3. Set the hand power, branch current and voltage limits from measurements.
4. Choose wire and transceiver, then complete the schematic, library and routing.
5. Request a separate fabrication review.

## Gaps

* Current Hirose customer drawings were blocked to automated download. The land check uses the 2018 catalogue.
* No signal, thermal, flex-life or connector-force test was run. Heat figures are my estimates. The packaging review's earlier heat and power advice was withdrawn in `811a47c` and is not used here.
* Loom results use neutral CAD curves and joint limits, not a cable simulation.

## Reproduce

[evidence.json](evidence.json) holds results and hashes. KiCad 9.0.9 ran on the GPU PC from checksum-verified packages unpacked in a private folder, with no system install.

```sh
# From hands/hand20, with kicad-cli 9 or newer
python3 -I verification/electrical/native.py electronics/interposer.kicad_pcb --out output/hand20-native
PYTHONPATH=. uv run --no-project --python 3.12 --with cadquery==2.8.0 --with scipy python -B verification/electrical/flex.py
```

The route trial is a scratch output for checking space. Do not use it as a layout.
