# HAND20 R120 L8 heat check

**Keep the first fit stationary, supported, unloaded and disconnected from power.** At room temperature the model adds no electrical heat in this state. Check fit, gaps, wire clearance and room for probes. Leave pickup and power-loss trials on hold. In the 95 g and 105 g block simulations the unpowered approaches struck drive and yoke hardware and overlapped the index fingertip tap reference by 0.485 and 0.501 mm. A zero heat input says nothing about mechanical clearance.

## How much does idle matter?

All values are modelled rises in K above 25 °C. One kelvin of rise adds one degree Celsius. The first three columns show the hottest winding at steady zero torque for assumed idle losses per drive. Across 20 drives these give 2, 8 and 19.2 W before wiring. The last column adds neutral gravity at each joint’s worst wrist angle.

| Build | 0.10 W | 0.40 W | 0.96 W | Outer at 0.40 W | Gravity at 0.40 W |
|---|---|---|---|---|---|
| Bare 412 | 7.0 | 23.6 | 50.4 | 23.6 | 28.3 |
| Working 416 | 7.0 | 23.5 | 50.4 | 23.5 | 28.3 |
| Plate 443 | 7.0 | 24.2 | 52.0 | 24.2 | 29.4 |
| Seam 431 | 7.7 | 27.3 | 59.9 | 21.2 | 33.7 |
| Pearl 419 | 7.1 | 25.2 | 55.2 | 21.9 | 33.1 |

A cool cover can hide a hotter winding. Increasing the assumed Seam gap from 0.2 to 1.5 mm raises the winding by 5.1 K while the outside falls by 1.5 K. Neither fitted gap is known.

![Glove air gap sensitivity at steady idle](slim_chart.svg)

## What changes during a grip?

Start with 600 s of supported idle at 0.40 W per drive. For 30 s either continue idle, support the hand’s weight in the index pinch pose or add a hypothetical 2 N normal force at each opposing pad. The grip branch then returns to powered idle for 300 s. Entries show the hottest winding unless marked outer. These times are comparisons only.

| Build | 600 s | 630 s idle | 630 s gravity | 630 s grip | Outer at grip | 930 s | Outer at 930 s |
|---|---|---|---|---|---|---|---|
| Bare 412 | 10.7 | 11.0 | 11.2 | 16.1 | 11.7 | 14.7 | 14.9 |
| Working 416 | 10.7 | 11.0 | 11.2 | 16.1 | 11.7 | 14.7 | 14.9 |
| Plate 443 | 10.7 | 11.1 | 11.2 | 15.9 | 11.7 | 14.7 | 14.9 |
| Seam 431 | 10.7 | 11.1 | 11.4 | 16.2 | 9.0 | 15.0 | 11.7 |
| Pearl 419 | 10.2 | 10.6 | 11.4 | 15.7 | 9.6 | 14.3 | 12.6 |

On Working, contact adds 4.9 K over the same pose under gravity alone. Varying only the assumed motor constant squared and holding efficiency moves the peak winding rise from 14.4 K to 71.8 K. The 75 K reporting cutoff has no physical significance. No duty or temperature limit follows from these estimates.

| Partner | Gap, mm | Highest demand | N·m | Working at 630 s, K |
|---|---|---|---|---|
| Index | 0.1681 | index mcp | 0.1703 | 16.1 |
| Middle | 0.1597 | middle mcp | 0.1581 | 15.2 |
| Ring | 0.1651 | ring mcp | 0.1538 | 15.0 |
| Little | 0.1615 | little mcp | 0.1170 | 13.8 |

All four registered endpoints have an unloaded gap. Little uses lateral opposition. The 2 N calculation uses bare gravity and the two CAD witnesses for each pair. The same demands isolate heat transfer across builds. They omit motion losses, object insulation, cover forces and added cover weight in the torque calculation.

The nominal Working block replays peaked at 0.12405 and 0.12451 N·m. The 32 g cylinder reached 0.166 N·m with 3 structural contacts. These summaries cannot supply a heating history for each drive.

## Before live hand tests

1. Weigh the assembly and measure fitted thickness and air gaps. Compare [passive cooling](BENCH.md) bare, covered and with contact patches blocked. Use inert substitutes until material and storage limits are known.
2. Confirm drive, board, connector and material limits, sensor location, accuracy, lag, fault response and independent shutdown. No internal temperature or tactile channel is assumed. Resolve the unpowered interference separately.
3. In a separately reviewed single-drive fixture, measure disabled and enabled idle input, then synchronise torque, speed, supply voltage and current, phase current and temperature through load and recovery. Validate winding temperature against case and ambient. Measure board, harness, connector and outer hot spots separately.

[Neutral geometry and masses](slim_exposed_results.md) · [Assumptions and reproduction](README.md)
