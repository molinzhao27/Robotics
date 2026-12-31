# Wrist feed study

**Study only. The released route, wires, connectors and printed parts are unchanged.** Nothing here approves a wire, a bend, a harness or any powered use. All existing holds stay.

The tightest fixed bend in the wrist wires can go from **2.1 mm to 4.3 mm** without changing a single part. The released route holds each row nearly straight under the strap, then turns it sharply toward its plug. The study route lets the outer rows start turning inside the duct and cross the tie at an angle.

![Plan view of the released and study routes](route.png)

| | Released | Study |
|---|---:|---:|
| Tightest centreline radius, solved wire points | 2.12 mm | 4.34 mm |
| Tightest centreline radius, exported arcs | 2.58 mm | 4.29 mm |
| Inner radius over wire diameter, worst of both | 2.9 | 6.3 |
| Smallest gap from a wire to the printed palm | 0.03 mm | 0.37 mm |
| Wire turn 3 mm behind the plug | 44° | 39° |

The earlier 2.58 mm figure came from the exported arcs, which smooth the kink at the strap. All diameters use 0.63 mm, the largest jacket the DF57-2830SCF contact accepts.

## What the bend goal is

**The goal of 4 × wire diameter is our own.** It needs a centreline radius of 2.835 mm at 0.63 mm. It is not a limit from any wire maker.

| Source | What it says | Applies here? |
|---|---|---|
| [OKI ORP-30F, July 2021](https://www.okidensen.co.jp/jp/prod/cable/robot/pdf/orp30f_20210727.pdf) | Moving tests at about 10 × (sliding) and 8 to 15 × (swinging) the finished cable diameter. Reference values, not guaranteed. **No fixed-bend figure.** | No. Jacketed multi-core cable, not single leads |
| [NASA-STD-8739.4A, Table 7-1](https://nepp.nasa.gov/files/27631/nstd87394a.pdf) | Finished harness with AWG 10 or smaller and no coax, 3 × minimum and 10 × optimum | Comparison only |
| Wire supplier | No wire is chosen, so there is no figure | **Still needed** |

The study route passes 3 × and 4 ×. It does not reach 10 ×.

## How to lay it

Unpowered, in the order already given in the [build sequence](../../verification/assembly/SEQUENCE.md).

1. Mark each row on the wire, measured from the cable side of the plug. Use J1 40.9, J2 36.8, J3 36.9, J4 37.1 and J5 40.9 mm. In CAD this mark sits at the arm face, Y -25.
2. Thread the rows as usual, J1, J5, J2, J4 and then J3. J3 ends up on top.
3. Fit the board and mate all ten plugs while the wires are loose.
4. Line the marks up with the arm face. **Do not comb the rows straight.** Let them cross the tie at their own angle.
5. Pass flat lacing tape through the tie slot. Keep it against the **wrist side** of the slot. Size 4 polyester, 1.52 × 0.30 mm, fits the space ([Alpha Wire 802566B](https://www.farnell.com/datasheets/1071159.pdf), for example).
6. Put two ink marks on the tape 67 mm apart and tie a flat knot where they meet, on the little-finger side. The loop should stay loose. No commercial tie head is needed, and no printed aid is needed.
7. Open the tie before unmating any plug.

The tie only keeps the wires in place. It is **not strain relief**. A pull on the arm-side cable still needs its own anchor before the hand.

## What happens when it is not perfect

Each case lets the wires settle again as ideal springs. Values are the worst inner radius over wire diameter.

| Case | Result |
|---|---:|
| As drawn / not tied | 6.4 / 6.8 |
| All wires 0.8 mm short / long | 5.1 / 7.5 |
| Neighbours 0.8 mm apart in length | 4.6 |
| One length mark per row | 7.4 |
| Board 0.3 mm sideways and 0.3 mm low | 6.2 |
| Tape loop 1 mm short / also wires 0.8 mm short | 6.7 / 5.1 |
| Tape pulled down to one layer | 4.7 |
| Plugs lifted 1.4 mm with the tie closed | 5.4 |
| **Tape at the plug end of the slot** | **3.5, misses the goal** |

In several cases the wires settle about 0.1 mm from the palm, the closest the model allows, so treat that as touching. Clean stringing off the duct mouth, whose edges are square in CAD.

## The simpler option

Leaving the **released wire lengths** loose, at the released strap height, already gives 5.8 × once the rows are not held straight. If only one thing is adopted, make it that. It has two weaknesses. The wires settle against the palm, and the J3 row has no spare length. Lifting the plugs 1.4 mm with the strap closed did not settle and bent J3 to about 2 ×. The study route adds 1.3 mm to J3 for that reason.

## Checks

- Exact swept wires clear the palm, guard and board. The tape clears the palm by 0.15 mm and the knot space by 0.56 mm.
- No overlap with any part of the 412-part export or the Seam, Plate and Pearl covers. The closest cover is 4.7 mm away. Hashes are in [results.json](results.json).
- A finer solve with 84 points per wire gives 7.0 ×, so 6.3 × is not flattered by the point spacing.

**Not covered.** Friction, wire stiffness, set from the spool, torsion, vibration, tape creep and knot slip. The 1.4 mm plug lift is an assumption. No physical trial has been made.

## Physical trial

Use the unpowered `wrist_duct_coupon` from the [cold-fit kit](../../qualification/loom_fit/README.md) with four-wire dummies of the chosen wire and a tape loop marked at 67 mm. The coupon has no J1 to J5 headers, so hold the dummy plugs at the header positions or use the unpowered board in the palm. Photograph from above with a scale and fit circles to the bends. Repeat five times, retying each time. Stop if any centreline radius is under 2.84 mm, if a wire is pinched, or if a plug tilts.

## Run it

From `hands/hand20`, one process at a time. Each command takes from 20 seconds to 3 minutes.

```sh
python -m engineering.wrist_feed.route                 # solve, writes route.json
python -m engineering.wrist_feed.check cad --mechanism core=DIR seam=DIR plate=DIR pearl=DIR
python -m engineering.wrist_feed.check hand            # then limits, then free
python -m engineering.wrist_feed.figure
python -m pytest engineering/wrist_feed
```

`DIR` is a neutral-pose export folder with a `manifest.json`. The mesh check needs `python-fcl` and `trimesh`. Add `--step FILE` to `cad` to save the wires and tape as STEP.
