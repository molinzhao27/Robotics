# Free-Wire Rear-Zone Envelope & Frozen-Export Margin Gate (`verification/wire_envelope`)

Minimal, strict, read-only audit and fail-closed gate for `slim/wiring/{shapes.npz,summary.json}` and optional frozen STL/GLB cover or hardware exports.

## Origin of the `1.70 mm` Rear Zone (`profile.json`)
`slim/architecture/profile.json` defines `rear_keepout_x = [-11.25, -9.55]` (`1.70 mm` behind the J1506 motor back at `X = -9.55 mm`) as the additive `interface.tail` stack:
- `termination = 0.50 mm` (`-9.55 -> -10.05 mm`)
- `wire_od_max = 0.80 mm` (`-10.05 -> -10.85 mm = OUTER_X`)
- `running_gap = 0.40 mm` (`-10.85 -> -11.25 mm`, air/cover reserve claimed by Seam `REAR = -10.80 mm` and Pearl `LEADS = -10.90 mm`)

## Separated Condition Axes (No Waivers)
1. **Cover / rear-zone:** parent & child drive-local outer-jacket `min_x` vs `OUTER_X (-10.85 mm)`, `rear_keepout_x[0] (-11.25 mm)`, Seam (`-10.80 mm`), and Pearl (`-10.90 mm`).
2. **Retention / termination:** all 30 tap strips (`out_strip`, `in_strip`) inside `TAP_R = 7.80 mm` (`>= 0.15 mm` margin).
3. **Bend radius:** kinematic floor (`6.9 mm` fingers, `5.3 mm` `thumb_opposition`, `5.2 mm` `thumb_cmc`) and `R_inner / d`.
4. **Physical motor shell vs foil edge vs `0.50 mm` termination-protection cylinder:**
   - **True physical motor shell (`X in [-9.55, 9.45], rho <= 8.00`):** conservative analytic sharp-corner cylinder (`>= 0.25 mm` gate) AND optional `--brep` exact OCCT BRep `slim.drives.local_shapes()['stator']` (excluding `contacts` pads intentionally). On `route172`, all 15 crossings clear the physical motor shell with **zero contact** (`>= +0.299 mm` analytic, `>= +0.496 mm` exact BRep; the `0.00–0.20 mm` delta is the stepped J1506 stator shoulder uncertainty).
   - **Foil / tap disc (`X in [-10.05, -9.55], rho <= 7.80`):** intentional `0.000 mm` seating on the `-10.05 mm` termination plane (`>= -0.01 mm` no-intrusion gate).
   - **Conservative `0.50 mm` termination-protection cylinder (`rod.Can`, `X in [-10.05, 9.45], rho <= 8.00`):** synthetic solver obstacle `0.50 mm` behind the real motor shell (`>= -0.01 mm` no-intrusion gate), plus `BONE_X (-9.60 mm)` cheek clearance.
5. **Optional frozen-mesh FCL contact (`--mesh`):** exact `FCL(wire_segments, mesh) - OD/2` outer-jacket margin and nearest contact point per loom.

## Usage
```bash
# Run unit + negative-control + BRep reconciliation tests
python -m pytest verification/wire_envelope/test_wire_envelope.py

# Audit current slim/wiring with exact OCCT BRep stator check (--strict fails closed)
python -m verification.wire_envelope.audit --brep --out /path/to/report.json

# Include frozen cover/hardware mesh nearest-contact check
python -m verification.wire_envelope.audit --brep --mesh /path/to/balanced_glove.stl --pose neutral --out /path/to/report.json
```
