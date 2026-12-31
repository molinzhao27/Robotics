# HAND20 Slim Cheek Driver-Access Manufacturability Fix

Scoped CAD remediation for the 16 deep `Ø2.80 mm` (`r = 1.40 mm`) M1.6×4 screw driver throats across the 8 printed PETG finger cheeks (`hands/hand20/slim/links.py`, `_cheek()` only).

## Engineering Basis (Measured Hardware & FDM Process)

- **Driver:** `Wiha 26704` / `Wera 2067 TX 4` measured blade `Ø2.50 mm` (`r = 1.25 mm`); `verification/assembly` reserve `r >= 1.50 mm` (`tool_r + 0.25 mm`).
- **Screw & Seat:** `NBK SNZCXS-M1.6-4` (`Ø2.40 × 0.50 mm` head, `Ø1.60 mm` shank) seated on the `X = head = SPLIT - FLOOR = -3.55 mm` flat plane over a `1.80 mm` PETG clamping floor (`Ø1.80 mm`, `r = 0.90 mm` clearance bore).
- **Printer / Material:** Anycubic Kobra X `0.4 mm` nozzle, PETG, `0.42 mm` bead width, `0.15–0.20 mm` conservative diametral shrinkage on small bores.
- **Why baseline `Ø2.80` fails & naive closed `Ø3.00` fails:**
  - Baseline `Ø2.80` (`r = 1.40`) prints at `~Ø2.60 mm` (`0.05 mm/side` on a `Ø2.50` driver, `tight` at `r = 1.392–1.395 mm` in `verification/assembly`).
  - Naive closed `Ø3.00` (`r = 1.50`) drops 6 walls to `<= 0.50 mm`: `index/middle/ring_mcp_cheek_screw_2` (`0.49–0.50 mm` dorsal), `little_mcp_cheek_screw_1` (`0.50 mm` palmar relief), and `little_pip_cheek_screw_1/2` (`0.42 mm < 1 bead` to both own drive and next barrel in the `3.84 mm` radial hourglass). Additionally, tessellation chord drop at `r = 1.50` reads `1.492 < 1.50` (`tight`).

## Source Changes (`hands/hand20/slim/links.py`, `_cheek()` only)

Added `CHEEK_THROAT_R = 1.52` (`Ø3.04 mm` nominal → `>= Ø2.84 mm` after `0.20 mm` PETG shrink, `+0.17 mm/side` over `Ø2.50` driver, and `r >= 1.513 mm >= 1.50` in `verification/assembly`) with three span-driven mechanical reliefs above `X = head = -3.55 mm`:

1. **MCP cheeks (`span > 28 mm`: `index/middle/ring/little_mcp`):** `r = 1.52` throat with existing side-open `±Z` U-slot extended inward from `X = -7.50` to `X = head = -3.55`. Eliminates the `< 0.50 mm` dorsal/palmar walls while retaining `100%` of the `1.80 mm` floor (`>= 1.09 mm` wall around `r = 0.90` bore) and `0.88 mm` (`> 2` beads) to the MCP wire trough.
2. **Tall PIP cheeks (`24 <= span <= 28 mm`: `index/middle/ring_pip`):** `r = 1.52` throat with matching `y ± 1.52` outer corner slot from `X = -7.50` outward. All walls remain `>= 1.03 mm` (`> 2.4` beads).
3. **Little PIP cheek (`span < 24 mm`: `little_pip`):** Because the radial hourglass between own keepout (`R12.0`) and next barrel (`R8.4`) is only `3.84 mm` across (`1.92 + 1.92`), any `Ø3.00` closed bore or `±Z`-only slot leaves `<= 0.42 mm` necks on both `-Y` and `+Y`. Above `X = head = -3.55`, the cheek is relieved outboard of `|Z| = z - 1.52 = 2.83 mm`, preserving `100%` of the `1.80 mm` clamping floor (`1.02 mm` min wall, full `360°` `Ø2.40` screw head seat, unchanged `41.9 mm²` bed) and a sturdy `2.18–3.01 × 5.66 × 5.95 mm` central rear spine to `X = -9.50`.

No metal links, tips, fillet functions, `_cheek_fixings`, personal axes, or joint limits were touched. Every revised cheek is a strict geometric subset of baseline (`added_outside_baseline = 0.000000 mm³`).

## Before / After Table (All 16 Cheek Screw Throats)

| Screw | Relief Kind | Baseline `r` / Status / Wall | Naive `Ø3.0` Wall | Revised `r` / Status | Floor Min Wall | Throat Min Wall | Printed `Ø` (`-0.20`) |
|---|---|---|---|---|---|---|---|
| `index_mcp_cheek_screw_1` | `u_slot_to_head` | `1.392` (`tight`) / `0.95` (bottom) | `0.85` (bottom) | `1.514` (`ok`) | `1.45` | `0.88` (trough) | `2.84` |
| `index_mcp_cheek_screw_2` | `u_slot_to_head` | `1.392` (`tight`) / `0.60` (top) | **`0.50`** (top) | `1.514` (`ok`) | `1.10` | `0.88` (trough) | `2.84` |
| `index_pip_cheek_screw_1` | `bore_3.04_outer_slot_7.50` | `1.395` (`tight`) / `1.15` (fac) | `1.05` (fac) | `1.514` (`ok`) | `1.65` | `1.03` (fac) | `2.84` |
| `index_pip_cheek_screw_2` | `bore_3.04_outer_slot_7.50` | `1.392` (`tight`) / `1.39` (ear) | `1.29` (ear) | `1.514` (`ok`) | `1.89` | `1.27` (ear) | `2.84` |
| `middle_mcp_cheek_screw_1` | `u_slot_to_head` | `1.392` (`tight`) / `0.95` (bottom) | `0.85` (bottom) | `1.514` (`ok`) | `1.45` | `0.88` (trough) | `2.84` |
| `middle_mcp_cheek_screw_2` | `u_slot_to_head` | `1.392` (`tight`) / `0.59` (top) | **`0.49`** (top) | `1.514` (`ok`) | `1.09` | `0.88` (trough) | `2.84` |
| `middle_pip_cheek_screw_1` | `bore_3.04_outer_slot_7.50` | `1.395` (`tight`) / `1.63` (fac) | `1.53` (fac) | `1.514` (`ok`) | `2.13` | `1.51` (fac) | `2.84` |
| `middle_pip_cheek_screw_2` | `bore_3.04_outer_slot_7.50` | `1.393` (`tight`) / `1.65` (top) | `1.55` (top) | `1.513` (`ok`) | `2.15` | `1.53` (top) | `2.84` |
| `ring_mcp_cheek_screw_1` | `u_slot_to_head` | `1.392` (`tight`) / `0.95` (bottom) | `0.85` (bottom) | `1.514` (`ok`) | `1.45` | `0.88` (trough) | `2.84` |
| `ring_mcp_cheek_screw_2` | `u_slot_to_head` | `1.392` (`tight`) / `0.60` (top) | **`0.50`** (top) | `1.514` (`ok`) | `1.10` | `0.88` (trough) | `2.84` |
| `ring_pip_cheek_screw_1` | `bore_3.04_outer_slot_7.50` | `1.395` (`tight`) / `1.21` (fac) | `1.11` (fac) | `1.514` (`ok`) | `1.71` | `1.09` (fac) | `2.84` |
| `ring_pip_cheek_screw_2` | `bore_3.04_outer_slot_7.50` | `1.395` (`tight`) / `1.50` (ear) | `1.40` (ear) | `1.514` (`ok`) | `2.00` | `1.38` (ear) | `2.84` |
| `little_mcp_cheek_screw_1` | `u_slot_to_head` | `1.392` (`tight`) / `0.60` (fac) | **`0.50`** (fac) | `1.514` (`ok`) | `1.10` | `3.29` (own) | `2.84` |
| `little_mcp_cheek_screw_2` | `u_slot_to_head` | `1.392` (`tight`) / `0.77` (top) | `0.67` (top) | `1.514` (`ok`) | `1.27` | `3.29` (own) | `2.84` |
| `little_pip_cheek_screw_1` | `open_above_head_spine` | `1.395` (`tight`) / `0.52` (own) | **`0.42`** (own) | `1.520` (`ok`) | `1.02` | `2.18` (spine) | open (`r=1.52`) |
| `little_pip_cheek_screw_2` | `open_above_head_spine` | `1.395` (`tight`) / `0.52` (own) | **`0.42`** (own) | `1.520` (`ok`) | `1.02` | `2.18` (spine) | open (`r=1.52`) |

## Identified Residuals

1. **Linux slicer G-code verification pending:** Print-oriented STEP/STL parts and `SHA256SUMS` can be exported to `.work/cheeks29/` for the Linux slicer owner; actual toolpath slicing and physical PETG test prints on Kobra X remain to be run.
2. **Little PIP rear-corner skin step:** Above `X = -3.55 mm` (`h = 1.80 mm`), `little_pip_cheek` retains its central rear spine (`|Z| <= 2.83 mm`, `X = -9.50 mm`) and full `1.80 mm` base (`Z = -7.27..+7.90 mm`), stepping back at `|Z| > 2.83 mm` where the `4.21 mm` inter-motor hourglass cannot hold a closed `Ø3.04` bore. The metal `little_pip_link` (`X = -1.75..+9.60 mm`) and both adjacent motors (`Y = 0`, `Y = 22.58`) continue to support the dorsal/palmar skin.
3. **Finger tips (`*_dip_tip`) out of scope:** Owned separately; untouched here.
4. **Physical PETG shrinkage & non-magnetic screw handling:** Nominal CAD assumes `<= 0.20 mm` diametral shrinkage; verify first printed cheek with `Wiha 26704` (`Ø2.50`) and `SNZCXS-M1.6-4`.

## OCCT Shared-Triangulation Hygiene (`suite53` Regression Fix)

`slim/drives.py:local_shapes()` cuts `stator` by `contacts`, so both cached solids share OCCT `TopoDS_TShape` pad sub-shapes. Calling `shape.tessellate(0.02, 0.2)` directly on `drives.build()` stators in `audit.fcl_mesh_object()` mutated the shared triangulation in place; when `verification/assembly/model.py:_tessellate()` later meshed `contacts` then `stator` at `(0.03, 0.35)`, 648 stator triangles were dropped (`V=3900, F=7164` vs `7812`), raising `manifold3d.ManifoldError: Not manifold`. `audit.py` now meshes isolated `BRepBuilderAPI_Copy(..., copyGeom=True, copyMesh=False)` copies, and `test_fcl_tessellation_does_not_corrupt_shared_stator_manifold` enforces both positive and negative regression controls.

