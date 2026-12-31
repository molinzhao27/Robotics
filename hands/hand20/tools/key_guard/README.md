# Index key guard

An optional printed clip for the thumb side of the index first bone (MCP to PIP). Today a key held there presses on four loose wires, which stand 1.18 mm outside the cheek. With the clip, the key rests on a 1.00 mm wall that is carried by the cheek, not by the wires.

**CAD and a linear load model only.** Nothing has been printed, fitted or pressed. It is not in any build, parts list or export.

    python -m tools.key_guard --out <dir>          # guard STEP, print-pose STL, screw STEP, report.json
    python -m pytest tools/key_guard

## Fit

* No stock part changes shape. One screw changes: `index_mcp_cheek_screw_1` (palm side) goes from M1.6x4 to **M1.6x10**, same low head and same 2.20 mm thread engagement.
* A foot sits on the palm screw floor and a tab on the back screw floor. Both long edges follow the rounded cheek with a 0.10 mm gap.
* Fit it last, after the wires: push it straight on from the thumb side, then drive one screw. Take it off to reach the back cheek screw.
* It is for the bare hand with cups. It overlaps the space of the Plate panel `plate_index_mcp_back`, so do not fit both.
* Print with the flat outer face on the bed. The lip along the back edge needs supports, and its wire side must be cleaned smooth.

## Checked in the model

| Check | Result |
|---|---|
| Air to the wires, MCP -5 to 95 and PIP 0 to 110 degrees | 0.40 mm throughout |
| Other parts in the same sweeps, spread -15 to 2, and all named poses | more than 3 mm away |
| Size | outer face at X -12.08: 1.28 mm wider than the motor taps, 0.47 mm proud of the joint at the back |
| Mass | about 1.0 g as solid PETG |

Inward dip over the wires, in mm. **At 0.40 the wall touches a wire.** Load on an 8 x 8 mm patch, E = 1600 MPa, one-third mm bricks, worst Z.

| Distance from the MCP axis | 6 N (about rated thumb force) | 17.5 N (about peak) | Force that touches a wire |
|---|---:|---:|---:|
| 15 mm | 0.29 | **0.57, touches** | about 10 N |
| 20 mm | 0.20 | 0.32 | 26 N |
| 25 mm | 0.07 | 0.18 | 50 N |
| 30 mm | 0.14 | 0.19 | 54 N |
| 34 mm | 0.17 | 0.25 | 43 N |

Quarter mm bricks changed three spot checks by 0.02 mm or less.

Thumb forces are motor torque limits from [`slim/loads`](../../slim/loads/README.md), not measured grip.

## Limits

* **Fit matters more than stiffness.** With 0.20 mm edge gaps instead of 0.10, the peak dip at 20 mm is 0.46 and touches. At 30 to 34 mm it stays at or below 0.36. Check the gap with a feeler on the first print.
* Clear thumb poses were found touching at 32 to 34 mm, with the pad tilted about 31 degrees. A pose touching at 21 mm grazed the index spread tap. The tilt means the grip leans on pad friction.
* A long flat card can tilt 2.7 degrees toward the PIP before it meets the next bone's wires (finger straight), or 3.8 degrees toward the MCP before it meets that motor tap. The guard does not cover those.
* The cheek is treated as rigid apart from local squash. Creep, drops, wear, layer strength and screw loosening are not modelled.
* The M1.6x10 low-head T4 screw is a length assumption. The project has only used 3, 4 and 5 mm, so confirm supply.

## Why not something else

* **Existing parts:** `plate_index_mcp_back` stops inside the wires, and `plate_index_mcp_clamp` is on the palm side only. Neither carries a key.
* **Formed steel strip:** by plate stiffness (E times thickness cubed), 0.5 mm steel would be roughly 15 times stiffer in bending and save 0.5 mm of width. But the dip here is mostly fit gap, and it puts a metal edge beside insulated wires.
* **A shorter bridge** starting at 16.5 mm was less stiff at 20 mm than the full length in an early coarse run.
