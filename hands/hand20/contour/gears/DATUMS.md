# Contour miter drives: interface for the housing, digit metal, cable, and PC assembly
Status: CAD and static hand calculation only. Same frame, apex, `d_mcp`, `d_pip`, and limits as Contour v0.1. No axis or motor moves. Nothing has been made, loaded, or measured.

**Frame:** link-local digit drawing, gear on `+X`, wire on `-X`, mm. Origin = apex = joint axis. `s` = distance from the apex toward the motor (`s = -y` for pinion, `s = +x` for joint gear). Index, middle, and ring are X mirrors (`side = -1`; little is native `side = +1`).

## Joint table
| Joint | Motor face `s` | Hub disc `s` (`Ø12.8`) | Screw heads start `s` | Bearing `s` (`MR106`) | Coupling plane `s` | Joint gear teeth |
|---|---:|---|---:|---|---:|---|
| index, middle, ring MCP | 11.4 | 10.0 to 11.2 | 9.5 | 5.85 to 8.85 (ZZ1, 3.0) | 9.25 | 7, -18° to 108° |
| index, middle, ring PIP | 11.0 | 9.6 to 10.8 | 9.1 | 5.85 to 8.85 (ZZ1, 3.0) | 9.25 | 8, -18° to 126° |
| little MCP | 14.0 | 12.6 to 13.8 | 12.1 | 5.85 to 8.85 (ZZ1, 3.0) | 9.25 | 7, -18° to 108° |
| little PIP | 10.4 | 9.0 to 10.2 | 8.5 | 5.85 to 8.35 (open, 2.5) | 8.75 | 8, -18° to 126° |

Tooth angles are in the child frame, 0° on `-Y`, positive toward `-Z`. Hub disc OD is **Ø12.8** (reduced from A1's Ø13.2 to clear the cheek root at `X = 6.60` by `0.20 mm`); hub stem OD is **Ø7.0** (`R3.5`) so a Ø3 rotor driver clears all five M1.6 screws including on `little_mcp`.

## Cap (nose and cheeks), owned by the metal worker
| Feature | Value |
|---|---|
| Bearing seat | Ø10 H6 through, open to the front. **Open risk:** without a rear lip, retaining ring, or retaining compound (e.g. Loctite 609/680), `34–56 N` bevel axial thrust dumps into the motor's own bearing, and `MC3` radial clearance (5–10 µm) adds ~`0.05–0.10 mm` unpreloaded axial end play |
| Nose outside | Ø12.4, front face no closer than `s = 5.80` |
| Rotor pocket behind the seat | Ø14, starts at `s = d` to `s = 8.95` (`8.45` on little PIP), at least `0.3 mm` in front of screw heads |
| Seat axis | concentric with the motor body within `0.02`, square to and level with the joint axis within `0.02` |
| Cheek inner / outer faces | gear side `x = +6.60 / +8.80` (`2.2 mm` thick); wire side `x = -8.30 / -9.50` (`1.2 mm` thick) |
| Cheek bores | **Ø4.5 H7** on both sides for Ø3 plain bushes (`METAL.md` reconciled). **Procurement note:** stocked ISO 3547 bushes (`PCM 030403 E/VB055`, `0303 DU`, `GSM-0304-03`) start at `3.0 mm` width, so `1.2` and `2.2 mm` require custom/cut-down bushes or thicker cheeks |

* The front cap must be fitted after the motor and hub: the housing blocks straight access to the five rotor screws.
* Keep the bearing seat in **one uncut ring**. The v0.1 split on `X = 0` would cut it through.

## Shaft, pins, dowel, and shims (reconciled with `METAL.md` and `contour-cable.md`)
| Item | Size | Position | Fit / Notes |
|---|---|---|---|
| Joint shaft (integral with gear) | Ø5.6 g6, neck Ø4.6 | `x = -8.20..2.45` (neck `2.45..3.28`) | Child hub stays within `x = -5.4..2.4`; cable wheel (`contour-cable.md` c0.1) sits at `x = -7.95..-5.75` (`Ø5.66` bore) |
| Gear-side journal pin | Ø3 body + M2 tail, hard steel | Ø3 `x = 5.00..8.80`, M2 `x = 2.00..5.00` | Screws into shaft (`Ø3 H7` register `x = 5.0..6.4`, M2 tap to `x = 1.6`), turns in cheek bush, hex 1.3 outer end flush with cheek, threadlocker |
| Wire-side journal pin | Ø3 body + M2 tail, hard steel | Ø3 `x = -9.50..-7.00`, M2 `x = -7.00..-4.60` | Screws into shaft (`Ø3 H7` register `x = -8.2..-7.0`, M2 tap to `x = -4.0`), turns in cheek bush, hex 1.3 outer end flush with cheek, threadlocker |
| Torque dowel, MCP / PIP | Ø2 × 6 (MCP), Ø2 × 5 (PIP) | `x = -1.60, y = 0, z = -1.0..5.0` (MCP) / `-1.0..4.0` (PIP) | Through-hole in shaft for push-out (`METAL.md`), Ø2 H7 in child hub, M2.5 grub screw on top (reconciles `CONTOUR.md` Ø1.5) |
| Gear shim / thrust washer | Ø3 / Ø6 ring, `0.20` nominal | `x = 6.40..6.60` | **Selective precision-ground shims (`±0.005 mm`)**, NOT standard DIN 988 (`-0.04/0` shifts backlash `0.019 mm`). Verify thrust wear under `34–56 N` axial load |
| Pinion shim | Ø12.8 / Ø4.6 ring, `0.20` nominal | `s = d - 0.20..d` | Precision steps `0.05..0.35 mm` so five M1.6×3 rotor screws engage `1.45..1.75 mm` (never past `2.20 mm`) |

## Assembly order (straight-line paths verified on `index_mcp`, `index_pip`, `little_mcp`, `little_pip`)
1. Hub and pinion shim on the motor rotor with five NBK `SNZCXS-M1.6-3` screws (Ø3 driver clears hub on all joints).
2. Front cap over the motor and hub.
3. Pinion with `MR106` bearing from the front along `-Y`, then `SNZCXS-M2-6` centre screw through a Ø3 lane.
4. Child with joint gear, integral shaft, and pre-wound cable wheel (`contour-cable.md`) drops in along `-Y` at `0°` flexion.
5. Gear shim, then screw both Ø3/M2 journal pins in from outside through the cheek bushes.

## Import API for PC assembly (portable, relative, no personal paths)
Place the parent directory of `gears/` on `sys.path` (or import from `hands.hand20.contour.gears`), or place `gears/` directly on `sys.path` and `import miter`:

```python
from gears import JOINTS, Part, drive, gear_spec, motor, cassette, pinion_angle, pinion_sweep

# All 8 joints: index_mcp, index_pip, middle_mcp, middle_pip, ring_mcp, ring_pip, little_mcp, little_pip
parts = drive("index_mcp")                           # native digit frame (+X gear, -X wire); apply frames.embed(digit)
parts_world = drive("index_mcp", mirror=True)        # already X-mirrored for side=-1 digits
parts_dedup = drive("index_mcp", mirror=True, exclude=("dowel",))  # omit dowel when metal v4.2 supplies it
ang_y = pinion_angle("index_mcp", q_deg, mirror=True)              # signed +Y rotor rotation (+q if mirrored, -q if native)
spec = gear_spec()                                   # machine-readable geometry & interface datums (mm, deg)
```
**Critical caller convention (`layout/assemble.py`):** Child flexion `+q` rotates `joint_gear` by `-q` about `+X` in both native (`side=+1`) and YZ-mirrored (`side=-1`) frames. The meshing pinion rotation about `+Y` is **`-q` for native (`little`)** and **`+q` for YZ-mirrored (`index`, `middle`, `ring`)** — always call `pinion_angle(joint, q, mirror=mirror)`. Using `(-q if mirror else +q)` inverts all 8 meshes and causes up to `1.90 mm³` tooth-through-tooth clash. Also pass `exclude=('dowel',)` (or filter `metal_*_dowel`) so the 8 torque dowels are not duplicated. `layout/frames.py` needs no gear-orientation edit.
Each `Part` is a dataclass `(name: str, link: str, shape: cadquery.Shape, color: str, kind: str)` where `link` is `'rotor'` or `'child'` (or `'parent'` for cassette/stator) and `kind` is `'make'`, `'buy'`, or `'reference'`. `miter.py` depends only on `cadquery` and `numpy` (no `manifold3d` required for assembly import, and single-thread capping is opt-in via `onecpu.limit_one_thread()` or `CONTOUR_SINGLE_THREAD=1`).
