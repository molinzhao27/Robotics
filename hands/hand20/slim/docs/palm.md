# Slim palm

`slim/palm.py`, contract s0.2 (parametrically tracks active `slim/architecture/profile.json` spread Y datums; currently Option C proximal rack shift: index `-3.50`, middle `-3.50`, ring `-3.75`, little `-4.00 mm`, with thumb, PCB `X = +3, Y = 9..39`, `J6..J10`, and wrist `ARM_Y = -25` fixed). World mm. `build()` returns 75 neutral parts.

## Idea
An open tray instead of a thick slab. A 2.2 floor and three deep ribs run from the wrist to the finger seats. The circuit board sits between the ribs, and a flush guard closes the top. Each base motor is built on a metal seat at the bench, then slides in as one module on two M2 screws.

| Hard size | Slim (Option C OCCT BRep) |
|---|---:|
| Mid palm, floor to guard (`mid_dz <= 21.8`) | 21.630 (floor `z -10.5` to guard `z +10.2`) |
| Deepest / highest envelope | `z -15.50..+15.50` (thumb root about `z -17`, little tail `z -14.9`) |
| Width at the finger seats | 86.41 (`x -40.45..+45.96`, `y -25.00..+57.67`) |
| Wrist | 60 x 31 at the arm (`ARM_Y = -25`), 60 x 29 at the crease |
| Guard screw stations (`GUARD_XY`) | `(-22.0, 3.2)`, `(23.0, 3.2)`, `(-21.0, 44.0)`, **`(30.0, 27.5)`** *(was `(30, 31)` pre-C)* |
| Floor wire-drop edge (`SLOT_Y`) | **`39.25`** *(pulled `-3.75` from `43.0` pre-C; keeps `0.25` past board `Y = 39.0`)* |

Hard depth over the drives is about 30, so a 0.6 to 1 skin lands at 31 to 32.

## Option C Palm Rack Updates (OCCT BRep Checked, Unprinted)
* **Relocated ulnar guard screw (`guard_4`):** `(30.0, 31.0) -> (30.0, 27.5)` (`-3.50 mm` Y), leaving `2.821 mm` to `little_spread` seat, `2.621 mm` to module sweep, and `1.100 mm` to the fixed board (`guard_3` stays `(-21.0, 44.0)`: `2.572 mm` to `index_spread` seat, `2.372 mm` to sweep). All 4 guard screws hold `1.0000` boss, countersink rim, and tower wall fractions.
* **Pulled-back wire window (`SLOT_Y = 39.25`) & ribs:** Restores the `4.28 mm` ring wire opening and `2.05 mm` Plate palmar panel slide room. Radial and centre ribs pull back `-3.50 mm`; ulnar rib pulls back `-3.75 mm`, extends its outer cutout to `Y = 29.8`, and steps inward `0.20 mm` (`X = 23.4`) for little-finger static feed clearance.
* **Gussets & little-finger plug pass:** Ulnar gusset pulls back `-4.00 mm` (`Y = 33.0`) and lifts `+1.00 mm` in Z (`-7.9 -> -6.9`) to stay above `z -10.5` without thin `< 0.42 mm` print slivers. `_little_tie` shifts with the rack while preserving a straight-through **`8.0 × 3.6 mm` little-finger loom plug pass at `(26.0, 37.5, 97°)`** between fixed `board_4 (23, 29)` and `_little_tie`.
* **Fixed-hardware clearances (Option C OCCT):** `little_spread` seat `7.062 mm` to board / `5.630 mm` to `ring_spread` seat; stator `7.889 mm` to board / `8.769 mm` to guard; `ring_spread` seat `4.745 mm` to board; `palm_frame` `0.5000 mm` to board; straight `Ø4` driver lanes, cartridge module sweeps, ear-screw reach, and seat-screw head clearance (`min = 0.4000 mm`) all pass.

## Parts
* `palm_frame`, printed, one piece. `palm_guard`, printed. *(Historic pre-C note: the earlier 412-part `final-core93` export stamped pre-C STLs `13c34be9bc6e32f8` and `c56e7d81da2f2403`; Option C palm parts require a fresh export and re-slicing — never mix pre-C slices with Option C hardware.)*
* Five identical `palm_{joint}_seat`, 7075-T6. The contract seat plus a 14.5 wide tab (`TAB` local Y -19.2..-9.7, `TAB_FIT = 0.20` per side, `Ø2.40` M2 holes at local Y -15.2, Z ±5.3 so 3.8 mm heads stay inside the tab edge). Printed cheeks beside the tab take twist, so the screws do not have to.
* 20 `{joint}_ear_screw_n` M1.6x4, 10 seat M2x6, 4 board M2x5, 4 guard M2x6 countersunk (`GUARD_RECESS = 0.1` below top surface in Ø4.0 90° countersinks, Ø2.40 bores), 2 cuff M2x6.
* Heat-set inserts: 20 M2x4, 4 M3x5.7. Four 0.5 insulating washers under the board.

## Assembly
1. Set all inserts in the bare frame. Seat inserts need a setting tip of Ø3.7 or less (2.14 mm free radius). Use a real seat and the guard as templates when setting their inserts.
2. Screw each base motor to its seat, off the hand. Verify ear screw tips (at most 0.05 proud of the ear front), then build the digit onto it.
3. Keep the **guard off**. Fingers drop in straight from dorsal, the thumb from the palm side; two M2x6 screws each, from the same side (5/5 digits and 10/10 bolt lanes clear with the guard removed).
4. With the wrist and digit plugs already through the palm, fit the insulators, board and four M2x5. Mate the plugs, then close the open wrist lashing loosely and fit the guard and cuff. See steps `C1` to `E3` in the [build sequence](../../verification/assembly/SEQUENCE.md).
5. **Service:** remove the guard first. With the guard off, any one digit lifts out with its neighbours still fitted. With the guard on, middle and ring digits and `palm_ring_spread_seat_2_screw` are blocked.

## Print
* Kobra X, 0.4 nozzle, PETG. Frame palm side down (-Z), so layers run along the fingers and carry the bending load. Do not stand it on the arm face.
* The wrist underside stays level at z -15.5 from y -25 to -13 as a flat print foot (>500 mm² bed contact; arm face unchanged at 60 x 31 R7). The floor sits 5 above the bed line and needs support underneath (hidden by skin).
* The +X wrist cavity starts at x 12.4 to keep wall thickness above one 0.42 mm bead beside the drifting wire duct.
* The saddle tie slot (`y 1..4`, `z -2.4..-0.4` straight with a 52° pointed roof to `z 1.52`) bridges 3 mm and needs no support inside; 1.48 mm saddle roof remains above the apex.
* Cheek ends stop square and tilted thumb cheeks have level feet. Finger lands print facing up. **The thumb land faces down at 20 degrees** and will be rough; dress it flat before fitting the seat.
* Land heights are not multiples of the layer height, so expect up to about 0.1 error. Shim if the knuckle line matters.
* Guard prints outer face down (+Z). Frame guard towers have 1.30 mm radial wall around the M2 insert; guard bosses have 1.70 mm around the Ø2.40 bore. All four Option C guard screws (`(-22.0, 3.2)`, `(23.0, 3.2)`, `(-21.0, 44.0)`, `(30.0, 27.5)`) hold `1.0000` boss, countersink rim, and tower wall fractions, with `0` `< 0.42 mm` bead findings on `palm_guard` and `1` thumb dressing layer finding on `palm_frame` (`z = -3.54`, `0.32 mm²`, matching baseline).
* **Option C Linux slices (`print-review219` + `print-review215` — software slicer evidence only; nothing printed):** `8-slim-powered-parts` Option C `palm_frame` (`46ff90f0cb8f`, `54.28 g`, `24/24` insert pockets `0.000 mm³`) and `palm_guard` (`c77636120635`, `4.00 g`), plus `8a-palm-insert-coupons` (`2af6327f165d`, `215fb0d1721f`). Historic pre-C `print-review170` slices (`SLOT_Y = 43.0`, `guard_4 = (30, 31)`) are archived only.

## What the tests cover
* `test_palm.py` & `test_palm_rack_c.py` (Option C OCCT BRep + printability): `75/75` valid single solids, screw stations, envelope (`mid_dz = 21.630 mm`), `0` overlaps among palm, cuff, board, connectors, motors and wire reserves, exact classification of all `106/106` zero-volume palm contacts (zero global exemptions), straight-out path of all five modules, `Ø4` driver lanes, insert walls (`>= 1.2 mm`), guard tower/boss/countersink rim walls, tie slot and saddle roof, seat screw head clearance (`min = 0.4000 mm`), cuff and board air gaps (`0.35` and `0.50 mm`), and all 4 loom plug passes (`little` clear at `(26.0, 37.5, 97°)`).
* `test_palm_print.py`: frame bed contact (`> 500 mm²` at `z -15.5`), unchanged arm face, and layer-by-layer `0.42 mm` bead checks on both `palm_frame` (`-Z` down) and `palm_guard` (`+Z` down).
* **Historic pre-C checks below — require Option C rerun & downstream refresh (no Option C clearance certified yet):**
  - `test_palm_motion.py` (historic pre-C: fingers `0.80 mm` across 47/48 poses, thumb `1.90 mm` across 191/192 poses) — rerun once Option C links/poses freeze.
  - `verification/tolerances` (historic pre-C stacks: `TAB_FIT = 0.20`, `CUFF_FIT = 0.35`, `Ø2.40` seat holes) — refresh after Option C freeze.
  - `verification/assembly` (**live Option C `d213cc7e86`**, `412` parts, `wire211`): `A1..F2` `0` build blockers; `D1` `5/5 ok` (`0.186 mm` thumb seat) & `D2` `10/10 ok` (`r ≥ 2.30 mm`) in ordered `middle → index → ring → thumb → little` after board-bolted `D7` `J8→J7→J9→J6→J10` (unfastened `+2–3 mm` relief); `D5` `4/4 ok` at `SLOT_Y = 39.25` (`little` `0.264 mm` to PCB, `0.356 mm` to frame); `D3` `0` clips (`loom_j1` `0.429 mm`, `loom_j5` `0.534 mm` in enclosed duct); `S2` explicitly flags `3` neighbor-feed service blocks (`index` vs `loom_thumb_opposition`, `ring` & `ring_seat_1` vs `loom_little_spread`).
  - **Still open / pending:** `8b`/`8c`/`8e`/`4`/`10c` await the single Option C Linux print batch; `6/15` rear-plane wire excursions (`OUTER_X = -10.85 mm`), wrist/J8 exact BRep signoff, wire bend/flex life, `test_palm_motion.py`, `verification/tolerances`, and physical gauge/hand measurements remain open.

## Inspect before use
Before powering or assembling a printed palm onto hardware:
1. Check print foot flatness, bed adhesion, and that no walls dropped around the +X wrist cavity, insert towers, or guard countersink rims (`(-22.0, 3.2)`, `(23.0, 3.2)`, `(-21.0, 44.0)`, `(30.0, 27.5)`).
2. Clear any stringing from the tie slot and confirm an open strip of the CAD section, 2.0 wide and 0.6 thick, passes freely under the saddle and up both sides. Its closure is not designed yet.
3. Dress the 20° thumb seat land flat and test-fit a real metal seat tab in every printed slot (free drop-in, no force; file lightly if tight).
4. Set all 24 heat-set inserts square using a real seat and the guard as alignment templates; confirm seat screws bear on metal only and stay clear of printed walls, and that guard countersunk heads seat flush/below without splitting the outer rim.
5. Check cuff tongue fit into the wrist groove (free, no force), hand-measure printed plug pass openings (`little` `(26.0, 37.5, 97°)` and ring window `SLOT_Y = 39.25`) with a real gauge/coupon, and verify ear screw tips (`<= 0.05 mm` proud) before mounting any digit.

## Strength estimate
Straight beam sums on real cross sections, 5 N on all four fingertips at once: highest stress about 11 MPa, just behind the finger seats. The palm alone tilts about 0.8 degrees, or 2.4 at the middle fingertip, with an assumed PETG stiffness of 1900 MPa. One loaded finger gives about 3 MPa, ignoring twist.

## Not proven — no certification
* CAD and geometry checks only. This document is **not** a safety, strength, print, or hardware certification.
* No part has been printed; no insert pull-out, screw preload, creep, thermal, or fatigue test has been run. The beam estimate omits twist, thumb load, layer bonding, and seat screw shear.
* PETG softens with motor heat, and motor temperature is unknown.
* Skins were not in these checks. Poses are discrete samples, not continuous paths.
* No motor, fastener, or insert has been physically measured.
