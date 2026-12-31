# J1506 fit and Wuji Hand 2.3 topology

**Use a Ø16 × 19.10 mm body with corner ears for layout. Hold the mounting design open.** The wire exit, bearing capacity, actuator control and resistance to backdriving still need verification. Twenty catalogue modules alone weigh 520 g.

All links checked 2026-12-30. The two supplied feasibility formats repeat the same study. The evidence below comes from manufacturer publications and computations on their files. No sample was measured. [Machine-readable values, file hashes and unknowns](../../config/actuator-evidence.json) use millimetres for geometry.

## Identify the module

The [Mosrac J15 page][product] names **J1506**, a 100∶1 cycloidal joint. Its heading says Ø15 and its download captions say 15 × 6. Its table gives 16 × 19 and overall height 19.1. The [Chinese table][cn] separately lists 5 mm core height. Use the [outline][drawing] J01506-00000 V1.0 dated 2026-11-28 and [selection manual, p. 8][catalogue] for the assembled dimensions. The internal motor diameter remains unconfirmed.

The [English STEP archive][step_zip] and [Chinese archive][cn_step_zip] contain identical STEP data. The internal name translates to “DQ1508 motor with reducer outline” and the reducer is labeled CD-1606-100-2. The [standalone DQ1508][bare_motor] is Ø15 × 17.7 with a magnetic encoder listing. Neither its dimensions nor its feedback specification establish the J1506 configuration. Resolve the exact revision before tooling.

## What fits on paper

High confidence in the transcribed callouts. The parenthesized overall dimensions are reference values. The table combines the outline with a CadQuery import of the eight STEP solids. The drive origin is mid-length, +X faces the output, +Z points at the blank flange position. PCD means pitch circle diameter.

| Interface | Evidence and consequence |
| --- | --- |
| Body | Ø16 +0/−0.01. Length (19.10) includes the flange projection. STEP bounds are 16 × 16 × 19.10, X −9.55 to +9.55 after centering. Excludes wiring and fasteners. There is no hollow passage. |
| Fixed side | Four M1.6 threaded **through** ears on Ø19.20 ±0.01 PCD, at 45°, 135°, 225° and 315°. Centers at Y,Z = ±6.7882 in all combinations. Thickness 1.50, front edge 7.20 behind the housing shoulder. STEP places the ears on the front end cover at X 0.75 to 2.25. Seating against X 0.75 is a design assumption. |
| Ear clearance | The ears fit the (16) square at the shown clocking. The STEP corner arcs reach radius 10.745, giving Ø21.49 for arbitrary clocking at the ear band. A Ø16 pocket alone misses them. At radius 9.60 a Ø3.20 screw head would just touch the Ø16 barrel. Check the head, tool and assembly path. |
| Rotating side | STEP occurrence NAUO6 is named output flange. Ø13.40 +0/−0.005 with projection 0.10 +0.005/−0.040 over the housing. Five M1.6 × 0.35 on Ø10.20 ±0.01 PCD. Use 30°, 150°, 210°, 270°, 330° from +Y toward +Z. The sixth position at +Z is blank. **2.2 maximum** thread depth gives no guarantee of full usable engagement. Keep the arm clear of the fixed rim even at 0.060 projection. |
| Rear | As drawn from the rear, upper row left to right is green 485−, yellow 485+, black power−, red power+. Lower row reverses this order. Two sets of labels do not establish pass-through capacity. The STEP lacks matching lead geometry. Route around the barrel and reserve strain relief. |

[Published ratings][product] give 24 V DC, 1.5 A rated, 26 g, IP51, no brake, 0.7 arcmin accuracy and 3 arcmin backlash. The geared output is rated 0.35 N·m and 150 rpm with separate instantaneous 0.9 N·m and maximum 200 rpm figures. The maxima cannot be assumed simultaneous. A 1∶1 arm gives 15.71 rad/s rated and 20.94 rad/s maximum. This maximum falls below Wuji’s unloaded PIP/DIP speeds of 38/35 rad/s and thumb MCP/IP speeds of 28/45 rad/s. Each product uses its own supply.

**RS485 is the only confirmed communications detail.** The J1506 specification provides no evidence of encoder type, resolution, sensor location, control modes, current limits, temperature telemetry, bus timing or included controller hardware. Angular accuracy does not establish encoder resolution. Neither the ratio nor the absence of a brake proves passive backdrivability.

## What Wuji establishes

[Hand 2.3 specifications][wuji_specs] describe 20 independently controlled, backdrivable rotary joints in five serial chains, 1 kHz control, a 12 V nominal supply and a 180 × 80 × 40 mm body excluding adapter and flange. The [original hand][wuji_original] is self-locking. Wuji’s term “direct drive” does not settle the internal gearing. [Wuji patent application WO2026119324A2, claim 11][wuji_thumb_claim_11] describes a possible thumb worm stage. The shipping reduction, motor model and location of every motor relative to its hinge remain unresolved.

The [joint table][wuji_joint_table] agrees with the [pinned right bare URDF][wuji_urdf]. Following parent and child links from the wrist gives 20 revolute joints, zero mimic constraints and local axes X, Y, X, X. Frame rotations matter, especially for the thumb.

| Chain | Proximal to distal | Adjacent axis separations at zero, mm |
| --- | --- | --- |
| Index, middle, ring | MCP flexion → MCP spread → PIP → DIP | 14.50 / 37.60 / 29.50 |
| Little | MCP flexion → MCP spread → PIP → DIP | 14.50 / 33.60 / 27.50 |
| Thumb | CMC flexion → CMC abduction → MCP → IP | 14.49 / 32.33 / 35.00 |

Distances are shortest distances between transformed axis lines. The angle between the first two axis directions is 90° for fingers and 83.88° for the thumb. For a substitution check, center a Ø16 × 19.10 solid cylinder on each of the first two URDF origins along its transformed axis. CadQuery Boolean intersection at zero gives **53.88 mm³ index and 55.10 mm³ thumb** before ears or screws. This rules out those centered cylinders at Wuji spacing. HAND20 places spread or opposition first and separates the bases. Recheck its own travel, collisions and commands since changing axis order changes the motion.

Wuji’s [layer description][wuji_layers] places transmission, motors and active palm cooling inside, compliant pads in the middle and a passive friction skin outside. The [service guide][wuji_skin] flags exposed flex cables. The [glove model][wuji_models] reuses rigid pad physics. Wuji reports about 5° less PIP flexion with covers in one example. Measure drag, travel, cooling and cable clearance for each removable cover.

## Evidence needed before release

1. **Revision and interfaces** — confirm the supplied controller, encoder, leads, price and minimum order. Measure overall stack, register, runout, clocking at zero, usable thread depths, ear seating and clearance for screw heads and tools. Check permitted axial, radial and overturning loads before relying on the output bearing.
2. **Wiring and controls** — verify terminal positions and pinout, conductor size, plug or solder height, bend radius through full motion, current limits and bus topology. Obtain command, feedback, fault and watchdog definitions. Test position, effort limiting, telemetry and update rate.
3. **Bench measurements** — on a supported hinge measure breakaway and running torque both ways, power off and torque disabled per the drive procedure. At a 50 mm perpendicular lever, 0.40 N corresponds to 0.020 N·m, a study benchmark only. Repeat with leads, pads and skin. Record reversal play, loaded speed, sustained torque and temperature versus duty and cooling.

[product]: https://www.mosrac.com/products/dexterous-hand-modules/j15-series-cycloidal-module.html
[drawing]: https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.pdf
[catalogue]: https://www.mosrac.com/uploads/pdf/lists/mosrac-j15-module-motor-catalog.pdf
[step_zip]: https://www.mosrac.com/uploads/pdf/mosrac-j1506-motor-catalog.zip
[cn]: https://www.mosrac.cn/products/cycloidal-module/J15-series-module.html
[cn_step_zip]: https://www.mosrac.cn/uploads/stp/j1506-module-motor.zip
[bare_motor]: https://www.mosrac.com/products/micro-pmsm-motor/dq15-series-pmsm.html
[wuji_urdf]: https://github.com/wuji-technology/wuji-description/blob/21af8a041ede95e8e8c9993db85a2dd7c4646e72/hand2/hand2_3/body/urdf/right.urdf
[wuji_specs]: https://docs.wuji.tech/en/wuji-hand2/v2.3/specs
[wuji_joint_table]: https://docs.wuji.tech/en/wuji-hand2/v2.3/joint-table
[wuji_skin]: https://docs.wuji.tech/en/wuji-hand2/v2.3/skin
[wuji_layers]: https://docs.wuji.tech/en/wuji-hand2/v2.3/about
[wuji_models]: https://docs.wuji.tech/en/wuji-hand2/v2.3/resources
[wuji_original]: https://www.wuji.tech/en/hand
[wuji_thumb_claim_11]: https://patents.google.com/patent/WO2026119324A2/en
