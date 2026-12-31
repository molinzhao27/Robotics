# Overtravel limiters for the Slim hand

**A trial, not a release.** Nothing here has been made, fitted or loaded. The released CAD is unchanged. The trial parts live in separate files.

The released hand has no metal stop when a finger bends backwards. All 12 finger bend joints turn at least 45° past straight without touching anything. Folding does end on metal, 13 to 28° past the limit.

## What works on paper

| Part | Joint | Stops at | Made from | Held by |
| --- | --- | --- | --- | --- |
| Arch, a strut over the motor | MCP, PIP, DIP, backwards | 3° past the limit | 17-4PH H900 steel | One M1.6x6 in place of an M1.6x4 ear screw |
| Bar, a wedge under the joint | PIP, folding | 113°, instead of 126° on metal | Printed PETG | A dovetail in a changed MCP cheek |

Both are squeezed between flat metal faces the hand already has. The screw and the dovetail only keep them in place. Reach, axes and the outside shape do not change. The arches and bars are the same on all four fingers, except a slightly different little-finger DIP arch. Each finger needs its own cheek.

Checked on the released 412-part STEP, all 12 joints fitted together:

- First touch is at least 2.2° outside the stroke. With machining errors of 0.05 mm on each face it is still at least 0.6° outside.
- Smallest gap to a moving part inside the stroke is 0.15 mm, at a straight little-finger DIP.
- No overlap with any part, the Plate covers included, in the 12 named poses. Wires stay at least 4.5 mm away.
- The Seam and Pearl fabrics solved so far clear the parts within the 0.05 mm mesh error (worst reading -0.022 mm). The arch lies right under the Seam knit.

## Limits you need to know

| Middle finger, 0.90 N·m motor peak | MCP | PIP | DIP |
| --- | ---: | ---: | ---: |
| Extra turn under load | 0.71° | 1.33° | 1.77° |
| Arch starts to yield | 1.36 N·m | 1.26 N·m | 1.04 N·m |
| **Existing finger link starts to yield** | 1.37 N·m | **0.49 N·m** | **0.46 N·m** |

- **The 7075 PIP and DIP links are the weak point, not the stops.** They survive the 0.35 N·m rated torque but not the 0.90 N·m peak. That is scaled from the project's link FEA. Make both links in 17-4PH H900, or limit torque to 0.35 N·m, before any joint meets a stop under power.
- **This is not a crash stop.** With an assumed rotor inertia, the links reach yield when a joint arrives at about 33 rpm (PIP) and 36 rpm (DIP). The motor's own inertia is not published. Its maximum is 200 rpm.
- Pushing on a stop also loads the motor's output bearing, by about 140 to 170 N at peak. That bearing has no published rating.
- The arch bore must not be undersize. It keeps only 0.025 to 0.04 mm to the motor at peak torque.
- Contact is on an edge of the land. Expect bedding marks. No contact stress is claimed.
- A full fist under fabric is unchecked. The cover builders have no solution for it, nor for Seam `pinch_middle` and Pearl `pinch`.

## The other joints

The wires need stops most in the **thumb**, not the fingers. These are bend radii from the project's wire solver.

**The table uses the wire shapes from before the free-wire routing.** In the current [wiring summary](../../slim/wiring/summary.json), thumb opposition reaches 7.21 mm at 85° and thumb CMC 5.81 mm at 65°, which is now the tightest of all. The columns past the limit have not been run again.

| Joint and direction | At the limit | 15° past | 30° past | Metal stop today |
| --- | ---: | ---: | ---: | --- |
| Finger joints, backwards | 7.2 to 15.3 | 6.4 to 13.4 | 5.7 to 6.9 | None |
| PIP, folding | 7.6 to 8.1 | 5.4 to 5.7 | 3.8 to 4.0 | 14 to 16° past |
| Thumb opposition, folding | 5.8 | 3.0 | 3.0 | 24° past, on the palm print |
| Thumb CMC, folding | 5.4 | 3.9 | 2.9 | None within 60° |
| Thumb CMC, backwards | 9.6 | 6.0 | 1.8 | None within 60° |
| Thumb MCP, folding | 9.6 | 5.0 | 3.2 | 26° past |

No wire goes taut within 120° past any limit. The danger is tight bending. No wire crosses a DIP or the thumb IP.

| Joint | Verdict |
| --- | --- |
| Index, ring and little fingers | Same parts, already checked |
| **Thumb CMC** | A finger-style strut does **not** fit here because the parent link lacks a thrust face. See the separate experimental metal clips trial in [cmc/README.md](cmc/README.md) (unqualified, not in released CAD; build hold maintained) |
| **Thumb opposition** | No released metal faces metal. The first idea was a pad on a new palm print, 19 mm from the axis, about 47 N at peak torque. **Its 3.7 mm is a gap along the joint axis, not the thickness of a stop.** In the direction of travel the yoke is at least 7 mm from the palm print at 85°, and only a narrow strip lines up. The yoke is 7075-T6 aluminium, not steel. No pad has been drawn there or checked for strength. Backwards needs a chassis change |
| Thumb MCP | Folding could take a wedge. Backwards, the parent metal is too low to push on, so the CMC yoke must change |
| Thumb IP | A strut looks possible, but no wire is at risk |
| Spread, all four | Needs new lugs on both the seat and the yoke. A plain tooth between the seat lugs would wedge outward onto the motor bearing. Neighbouring fingers can touch before the limits, so software must guard spread anyway |

### Later thumb studies

All three are studies on paper. None changes the profile limits, the released parts or the holds above, and none shows that a joint stops safely under power.

| Study | Covers | Does not cover |
| --- | --- | --- |
| [cmc_fit/README.md](cmc_fit/README.md) | A second pair of thumb CMC clips. No-go at full travel and under motor power | Bearing play, fatigue, impact. Its wire radii are from before the free-wire routing |
| [cmc_fit/TRAVEL.md](cmc_fit/TRAVEL.md) | A 60° CMC bend limit instead of 65°. Keeps all poses and paths, refuses the opening of the two clean pickups it checked | Whether to adopt it. The limit stays 65° |
| `opp_fit/README.md` | A 77.5 to 80° opposition cap, and a trial metal hook that meets the yoke's shoulder instead of the palm print. Refuses no pose or path | The -20° end, how the hook is held, fabric covers. The full -20 to 85° wire audit is still required, and it fails |

## Print rig

One PIP joint, turned by hand. No motor and no metal. The contact faces are copied from the released parts. The STL files are already turned for printing without supports. Nothing has been printed.

The first `base` failed slicing on Linux and must not be used: air round the motor plug and four 0.20 mm slots could not be printed. The plug, the slots and a 0.05 mm seam in `lever` are now closed. Both arches now stand on their flat front end. No contact face, hole or stop angle changed.

`cheek` has changed once more, for the rig only. Its three screw pockets are 3.60 mm wide, so ordinary M1.6 socket heads fit without drilling. Do not use the older one with 3.04 mm pockets, and do not fit this one to the hand. The new `cheek` still has to be sliced.

Print in PETG: `base`, `lever`, `cheek`, `bar`, `arch_push`, `arch_fit`, `check_back`, `check_bend`. Also needed:

| Part | Count | Largest size | Key | Use |
| --- | ---: | --- | --- | --- |
| M3x16 socket cap, ISO 4762, full thread | 1 | Head 5.7 x 3.1 | 2.5 mm hex | Hinge |
| M3 nylon locknut, DIN 985 | 1 | 5.5 across flats x 4.0 | None, the pocket holds it | Hinge |
| M1.6x6 socket cap, ISO 4762, full thread | 3 | Head 3.14 x 1.60, plain or knurled | 1.5 mm hex | Two for the cheek, one for the arch |

- **M3x16, not x12.** An M3x12 enters the nut by only 1.65 mm and never reaches its nylon.
- **M1.6x6, not x4.** An x4 meets plastic on 44% of the circle only. The x6 adds 1.0 mm of full circle in the cheek holes.
- **No countersunk or pan heads.** They are too wide or do not sit flat. No washers, they do not fit the pockets.
- The M3x16 ends 3.05 mm behind `base`, 3.4 at most. It clears the lever and the cheek at every angle. Without the cheek it sticks out of the back, so do not lay or clamp `base` on it.

These are catalogue and drawing sizes, see [hardware.json](hardware.json). No screw has been measured or fitted.

**Check before assembly.** Measure all three M1.6 heads. Then drop each screw into its pocket in the loose `cheek`, head last. The head must fall to the floor by itself, and the third must pass through the ear pocket. If one sticks, stop. Do not drill or file the pocket: the floor under the head is only 1.80 mm thick.

The front edge of each arch contact face is now its first layer. Trim any squashed edge there before fitting, or the stop comes early.

1. Chase the pivot holes with a 3.0 mm drill. Put the locknut in its pocket with the nylon outward and fit the lever before the cheek. Stop as soon as the lever stops rocking. It must still fall under its own weight. The nylon holds that setting, the screw does not need to be tight.
2. **Without limiters:** the lever must swing backwards freely, and fold to about 126°.
3. Fit the bar and cheek. Start the two cheek screws straight. Turn the 1.5 mm key with two fingers until the heads just touch, then stop. That key can strip the plastic easily. They only hold the cheek in place. If one spins without grip, stop and do not test the bar. Then fit `arch_push` with the third M1.6x6, from the back through the ear pocket, just as lightly. The lever must still move freely from 0 to 110°.
4. Press lightly, 1 N at the lever end. It must stop before -6° and before 116°. The two templates show the nominal stops.
5. Swap in `arch_fit` to check fit only. **Do not push on it.** In PETG it yields at about 0.04 N·m. `arch_push` is 3 mm thicker and yields at about 0.55 N·m.

Print errors of 0.1 mm move the backward stop by about 1°. The rig shows that the idea works and goes together. It does not measure the final angle or strength.

## Files

Run from `hands/hand20`. `RELEASE` is the folder of the 412-part `assembly.step` and its `manifest.json`.

```sh
python -m engineering.overtravel.check RELEASE/assembly.step --part bench --out bench.json   # also rest, poses, rig
python -m engineering.overtravel.strength --out strength.json
python -m engineering.overtravel.wires --out wires.json --joints middle_pip thumb_cmc
python -m engineering.overtravel.feasibility RELEASE/assembly.step --part hits --out hits.json
python -m engineering.overtravel.export RELEASE/assembly.step --out trial --full   # or --rig-only
python -m engineering.overtravel.drawing RELEASE/assembly.step --results engineering/overtravel/results.json --out drawing
python -m engineering.overtravel.hardware trial/rig --out engineering/overtravel/hardware.json
python -m pytest engineering/overtravel
```

[limiter.py](limiter.py) holds the shapes. [results.json](results.json) holds every number above, with source hashes. [room.json](room.json) is the space under the fabrics, from `skin.py`.
