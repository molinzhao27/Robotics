# HAND20 Slim — DF57H Cold-Fit Threading & Lever-Unmating Coupon (`loom_fit`)

A compact, 1:1 printable physical rehearsal of the two tightest wiring passages flagged in assembly review `c213b19` (`D5` little-finger drop with `J10` board edge, and `D6` wrist-duct neck with 4 bundles + final 5th `DF57H-4S-1.2C` plug). **Mechanical spatial rehearsal only — unpowered, zero electrical tests.**

Every coupon wall, drop lip, duct loft, saddle, tie slot, board tower, and guard ceiling is a **genuine boolean intersection** of canonical `slim.palm` (`palm_frame`, `palm_guard`) and `slim.electronics` (`wrist_interposer`, `interposer_j10`). No duct, slot, or stem profile is enlarged or invented. To make `little_drop_coupon` reliably support-free on `-Z` (all 5 alternative orthogonal orientations produce `7.6–15.8 mm` mid-air cantilevers vs `667 mm²` flat bed contact on `-Z`), three small non-testing exterior support features (~`0.18 cm³` total) are fused strictly outside the wire drop and datum elevations: two `45°` conical corbels under the board-tower bases (`Z = -5.6..-3.0`), a flush shadow pedestal under `_little_tie` (`Z = -10.5..-9.3`, `Y ≥ 43.5`), and a flush shadow pedestal under the cropped distal ring-beam corner (`X = 16..21.5, Y = 47..52, Z = -10.5..-7.6`). All D5 wire clearances and board/guard datums remain `0.000 mm` unchanged.

## Why Print This Instead of the Full Slim Palm + J10 Dummy

| Metric | `loom_fit` Coupon Kit (13 parts, 1 plate) | Full Slim `palm_frame` + `palm_guard` |
|---|---:|---:|
| Solid volume | **18.45 cm³** (~22.7 g PETG, **34.4%** of full palm+guard) | **53.7 cm³** (~66.0 g PETG) |
| Print footprint | **161.7 × 71.4 × 31.3 mm** (single Kobra X plate) | 86.4 × 82.7 × 31.0 mm + separate guard |
| Brass heat-set inserts required | **0** (optional M2 screws/tape only) | 24 (`RX-M2×4` / `RX-M3×5.7`) |
| Side-window visibility | Open crop faces let you see `J10` edge turn (`Z = +7.5`) and `Y = -1` duct clearance directly | Enclosed ribs hide the turn and duct neck |
| Negative-test control | Included (`plug_nogo` `7.40 × 4.80 × 3.00 mm`) | None |
| Real PCB compatibility | Full real `wrist_interposer` bolts onto the two genuine ulnar towers `(23, 19)` & `(23, 29)` with `0.000 mm³` collision | Full palm only |

---

## Hardware Classes (Keep Strictly Separate)

| Class | Items | Role & Protection Rules |
|---|---|---|
| **1. Printable Spatial Gauges (PETG)** | `little_drop_coupon`, `wrist_duct_coupon`, `guard_slice_j10`, `board_datum_proxy`, `board_datum_real_j10`, `board_spacer_1/2`, `plug_dummy_1..5`, `plug_nogo` | Rehearse threading, turning, guard-ON block, and wrist-duct congestion **before** touching real Hirose hardware. Measure with calipers before trusting any pass. |
| **2. Optional PCB Sample (Unpowered)** | Bare or populated `wrist_interposer` PCB (or cut `J10` coupon taped inside the scribe on `board_datum_real_j10`) | Checks real FR-4 board edge (`Z = 3.0..4.2`) and real `DF57H-4P-1.2V` header height/lever feel. Mount on towers `(23, 19)` & `(23, 29)` with `0.50 mm` spacers (`board_spacer_1/2` or PET insulators). **Never power.** |
| **3. Optional Real Hardware (Unpowered)** | Real crimped `DF57H-4S-1.2C` plug + 4× 28 AWG (`OD ≤ 0.63 mm`) leads, or scrap 28 AWG wire laced into `plug_dummy_1..5` | **Protect real plugs & strain relief:** never pull on wires; never mate/unmate energized (`UL E52653`); never extract and reuse a Hirose `DF57H` housing (`ETAD-H0421-00`); always hook the inboard lever center (`ETAD-H0652`) with a thin plastic pick/fingernail and lift straight `+Z`. |

---

## Print on Anycubic Kobra X (0.4 mm Nozzle, PETG)

Use the staged plate STL `plate_kobra_x_petg_0p4.stl` (all 13 parts pre-oriented flat at `Z = 0` with `10.0 mm` spacing on the 260 × 260 mm bed) or slice the individual `stl/*.stl` files.

* **Material & nozzle:** PETG, 0.4 mm hardened-steel nozzle, textured PEI plate (`230 °C` / `75 °C`).
* **Layers & widths:** `0.16 mm` layers (`0.12 mm` recommended if printing `plug_dummy_1..5` separately for sharper `1.35 mm` height), `0.20 mm` first layer, **`0.42 mm` first-layer line width**, 4 walls, 40% infill, **supports OFF**.
* **Adhesion:** `3 mm` outer brim on `little_drop_coupon` and `wrist_duct_coupon`; trim brim and any first-layer elephant's foot completely before measuring.
* **Orientations (already applied in `stl/*.stl` and `plate_kobra_x_petg_0p4.stl`):**
  * `little_drop_coupon`: `-Z` down (flat on genuine `Z = -10.5 mm` palm floor).
  * `wrist_duct_coupon`: `-Y` arm face down (`rx = +90°`, flat on `Y = -25 mm` arm face; duct loft rises `< 22°` support-free).
  * `guard_slice_j10`: `+Z` dorsal face down (`rx = 180°`).
  * `board_datum_proxy`, `board_datum_real_j10`, `board_spacer_1/2`, `plug_dummy_1..5`, `plug_nogo`: flat on `Z = 0`.

---

## 1. Pre-Test Calibration & Negative-Test Gate

Do **not** trust a printed fit without measuring first. Record all values in [measurements.csv](measurements.csv).

1. **Measure `plug_dummy_1..5` (nominal max `DF57H-4S-1.2C`: `6.05 × 4.80 × 1.35 mm`):**
   * Accept `width 5.95–6.15 mm`, `length 4.70–4.90 mm`, `height 1.30–1.45 mm`.
   * **Hard rule:** if a dummy prints undersize (`< 5.95 × 4.70 × 1.30`), do **not** accept a pass — reprint or adjust XY compensation.
2. **Measure critical printed passages & board stack:**
   * `little_drop_coupon` X-slot width (nominal `5.00 mm`, `x = 23.7..28.7`).
   * `wrist_duct_coupon` narrow mouth height at `Y = -1..+1` (nominal `6.00 mm`, `17.6 × 6.0`).
   * `board_datum_proxy` / `board_datum_real_j10` thickness (`1.20 mm` nominal, accept `1.12–1.30`) and `board_spacer_1/2` (`0.50 mm` nominal, accept `0.44–0.58`).
3. **Lace 4 × Ø0.63 mm (28 AWG) wire bundles onto `plug_dummy_1..5`:**
   * Lay 4 scrap Ø0.63 mm wires flat in one layer inside the dorsal rear tray (`4.25 × 2.40 × 0.65 mm`), loop one tie through the rear strain-relief lace slot (`3.20 × 0.90 mm`), and secure flush with thin Kapton/masking tape so total height stays `≤ 1.35 mm`.
   * Note the side witness notches (`1..5` notches on `+X` edge) for `J1..J5` and the `0.45 mm` Pin-1 nose-left chamfer (`-X, +Y`), as printed and as seated in `J1..J5`. Turned round to sit in `J6..J10`, the chamfer is on the right (`+X, -Y`).
4. **Negative-Test Gate (MUST FAIL before continuing):**
   * `plug_nogo` (`7.40 × 4.80 × 3.00 mm`, X-grooved top) **MUST NOT** pass nose-first through `little_drop_coupon` with `board_datum_proxy` mounted.
   * Any `plug_dummy` rolled `90°` (`6.05 mm` vertical) **MUST NOT** pass through `wrist_duct_coupon` at `Y = -1` over 4 flat bundles.
   * If either negative control passes freely, your print is severely over-eroded/undersize — stop and recalibrate.

---

## 2. Rehearsal Order & Actual CAD Poses (Matching `SEQUENCE.md`)

### Stage A — Wrist Duct Neck (`D6`, `wrist_duct_coupon`)
1. Hold `wrist_duct_coupon` with the arm face (`Y = -25`) toward you and saddle (`Y = +2`) away. Keep the tie slot (`Y = 1..4`) empty (band OFF).
2. Thread **`plug_dummy_1, 5, 2, 4`** (`J1, J5, J2, J4`) nose-first from `Y = -25` to `Y = +1`, then hold all 4 wire bundles **flat on the duct floor** (`11.6 mm` wide × `0.63 mm` high, `Z ≤ floor + 0.63 mm`).
3. Thread the **5th plug (`plug_dummy_3`, `J3`)** nose-first, flat (`roll = 0°`, `6.05 mm` along X, `1.35 mm` along Z), along the **staged high-ride corridor**:
   * `(Y = -22, X = 0.0, Z = 0.31)` → `(Y = -10, X = 1.6, Z = 2.92)` → `(Y = -5, X = 2.6, Z = 4.10)` → **`(Y = -1, X = 3.0, Z = 4.66)`** (`+0.99 mm` nominal CAD gap to duct roof, `+1.76 mm` above flat bundles).
   * *Fallback corridor (if bundles sit higher):* shift 5th plug to `(Y = -1, X = -1.0, Z = 5.6, roll = 0°)` (`+0.79 mm` nominal CAD gap).
4. **Negative check:** verify `plug_dummy_3` rolled `90°` (`6.05 mm` vertical) binds at `Y = -1`.
5. Seat all 5 bundles on the saddle (`Y = 2.0`) and rehearse passing an open strip through the tie slot (`Y = 1..4, Z = -2.4..-0.4`) and closing it in place. In the real build this comes last, after `J1..J5` are mated (`D8`).

### Stage B — Little Finger Drop, Board-OFF Forward Build (`D5`, `little_drop_coupon`)
1. Remove `guard_slice_j10` and `board_datum_proxy` (**guard OFF, board OFF**).
2. Bring `plug_dummy_5` (with its 4×Ø0.63 wire bundle) up from palmar (`-Z`) nose-first at **`X = 26.0, Y = 37.5, yaw = 97°`** (`+1.56 mm` nominal CAD gap on Option C `SLOT_Y = 39.25`).
3. Pitch horizontal toward `J10` once above `Z ≥ +6.0 mm`. Verify smooth passage without snagging the `Y = 43` floor lip.

### Stage C — Little Finger Drop, Board-ON Service & Withdrawal (`D5` / `D7` / `S2`)
1. Place `board_spacer_1/2` on the two genuine ulnar towers `(23, 19)` & `(23, 29)`, seat `board_datum_proxy` (or `board_datum_real_j10` with taped real header, or a real unpowered `wrist_interposer` PCB), and hold with 2× M2 screws or light tape (**guard STILL OFF**).
2. **Forward thread (board ON):** Bring `plug_dummy_5` straight up (`+Z`) nose-first at **`X = 27.1, Y = 37.2, yaw = 90°`** (`+0.51 mm` nominal CAD gap to palm, `+0.43 mm` to board edge on Option C `SLOT_Y = 39.25`).
3. **Dorsal turn:** Pull plug up to **`Z ≥ +7.5 mm`** (`+0.63 mm` CAD clearance) before pitching toward `J10`. Verify that pitching prematurely at `Z ≤ +6.5 mm` hits the `J10` board edge!
4. **Dry-fit seat & lever unmating (`D7`):** Seat the plug into the `J10` proxy bay (cable exiting `+Y`, Pin-1 chamfer on the right at `+X, -Y`, inboard lever on `-Y`). Seen from the back of the hand with the fingers up, pin 1 is on the left at `J1..J5` and on the right at `J6..J10`. This dummy checks orientation only, never wiring. Unmate by hooking the **`-Y` inboard lever** with a thin plastic pick and lifting straight `+Z` — **never pull the wires**.
5. **Guard-ON block verification (`S2`):** Place `guard_slice_j10` onto the genuine `(30.0, 27.5)` Option C guard tower (`Z = 8.2` land). Confirm it physically blocks both the `J10` inboard lever lift and the `Z = +7.5 mm` dorsal turn. Remove `guard_slice_j10` before continuing.
6. **Reverse withdrawal (board ON):** Lift plug to `Z ≥ +7.5 mm`, pitch vertical (`yaw = 90°`, `X = 27.1, Y = 37.2`), withdraw straight down (`-Z`) through the slot until nose clears below **`Z ≤ -13.5 mm`**, then pitch horizontal.

## Compact Unpowered Board-Down `J6..J10` Cold-Fitting Procedure (CAD Reference Only — Physical Hold Active)

> **Unpowered bench reference only — NOT a validated physical fit.** Keep `wrist_interposer` bolted down (`dz = 0.0 mm`) so `J1..J5` wrist cables stay positive (`+0.10..+1.20 mm` lashed at `SADDLE_Y = 2.3 mm`; do **not** lift the board `+5 mm` after lashing, which over-extends `J1..J5` and `J6..J9`).

1. **Order around neighboring plugs:** Mate **center-out (`J8 middle → J7 index → J9 ring → J6 thumb → J10 little`)** with `palm_guard` OFF and upright Pin-1 (`+X` on `J6..J10`, zero pin reversal).
2. **Low-slant (`45°`) approach (both `DF57H_MAX` and `DF57AH_MAX`, `2.0 mm` rigid straight crimp tail, all adjacent plugs mated):**
   - Arrive at **`45°`** (nose UP, tail DOWN) at `(Y = 40.5, Z = 7.80)` with fine ESD tweezers, smoothly level out (`45° → 0°`) to `(Y = 38.5, Z = 8.35)` (`0.416 mm` / `0.316 mm` min 3D gap to own header lip `Z = 7.20`; `>= 2.47 mm` to already-mated neighbors), then drop vertically into the Swing-Lock receptacle (`Z = 5.20`; `1.95 mm` seated X-gap on `8.0 mm` pitch; `0.325 / 0.225 mm` above PCB top `Z = 4.20`).
3. **Live `wire211` (`d3426053e83318b7`) corridor slack & zero-recut option:**
   - With digit seats already bolted down, `J10` passes as-is (`+2.83 mm` spare), while `J6..J9` need **`+0.98..+1.22 mm`** extra pre-mate slack (`J6 +0.98`, `J7 +1.22`, `J8 +1.03`, `J9 +1.12 mm`, all `<= +1.50 mm`).
   - **Zero-recut assembly-order option (for later `verification/assembly/SEQUENCE.md` owner):** Mate `J6..J10` while each unbolted digit is held `+2–3 mm` in `+Z` (`J7..J9`) or `−2–3 mm` in `−Y` (`J6` thumb) before fastening the `10× M2×6` seat screws (do not move already-mated plugs through wires).
   - **Hard uncertainties / separate physical hold:** On current Option C `plate_palm` (`wire211` `d3426053e83318b7`, `X/fit218`), `J9` ring clears `plate_palm` by **`1.13 mm` seated** and **`0.30 mm` during panel slide** (do not add downward/palmar slack loops that encroach on the `0.30 mm` slide margin); dynamic seat-drop wire pinch, wire stiffness/memory, crimp pull-force, and OEM J1506 rear-tap termination remain unverified under physical hold.
7. **Optional real connector check:** Swap in `board_datum_real_j10` (with an unpowered `DF57H-4P-1.2V` taped inside the `J10` scribe) or a real unpowered `wrist_interposer` PCB, and repeat steps 2–6 with a single real crimped `DF57H-4S-1.2C` lead. **Do not force; if PETG shrinkage binds the slot, stop and log the measured slot width before risking a real housing.**

---

## Kobra X Printability Fixes & Option C Wrist-Duct Linkage (`loom225`)

* **Resolved `print-review220` slicer findings (`0.4 mm` nozzle, `0.16 mm` layers, `0.20 mm` first layer):**
  1. **Coplanar `z = 2.28 mm` uncovered wall on `little_drop_coupon` (`12.243 mm²` + `1.797 mm²`):** `palm.FLOOR = (-10.5, -8.3)` placed the flat floor top at `z_bed = 2.200 mm`, dead-coplanar with Layer 14's mid-layer slice plane (`0.20 + 13 × 0.16 - 0.08 = 2.200 mm`). Adding a non-testing `0.04 mm` bed-contact pad strictly below `Z = -10.50` (`Z ∈ [-10.54, -10.50]`) shifts the floor top to `z_bed = 2.240 mm` (`|dz| = 0.040 mm`, zero coplanar faces across the whole part) with `0.000 mm³` change to any `Z >= -10.50` working passage, datum, plug, cable, or pocket.
  2. **`14` toolpath bodies vs `13` STL bodies on `wrist_duct_coupon`:** `WRIST_CROP` (`x1 = +16.0`) caught an isolated `8.05 mm²` ulnar-palmar corner sliver (`world_x ∈ [14.2, 16.0], world_y ∈ [-25, -16]`) on Layer 1 (`z = 0..9 mm`). A 45° non-testing exterior corner relief (`X 14.0..16.5`, `Y -25.5..-13.0` ramping to `-10.5`) removes that island (`13` Layer-1 footprints = `13` STL bodies, `0.000 mm³` outside `palm_frame`) while preserving the full `>= 2.37 mm` ulnar wall around the widened `Y = -5..+1` duct exit.
* **Pending final `palm.py` stamp:** The `X/loom225/transfer/` reslice transfer set was cut from scratch-patched `slim/palm.py` (`9e158652` thumb-brace relief + `wrist223/transfer/palm_duct_relief_223.patch` widening the duct exit to `23.6 mm` at `Y = 1.0`, `patched palm.py` SHA-256 `661e74ac…`). Re-stamp/re-verify after both `palm.py` updates land on `main` and after Linux `AnycubicSlicerNext` reslicing.

---

## Rebuild & Automated Verification

From `hands/hand20` (single-threaded):

```sh
python qualification/loom_fit/coupon.py --out <staging_dir>
python qualification/loom_fit/verify.py --out <staging_dir>
python -m pytest -q qualification/loom_fit/test_loom_fit.py
```

## Real Unknowns Not Covered by CAD

* **FDM PETG shrinkage & elephant's foot** on the `5.0 mm` little drop and `6.0 mm` wrist duct mouth (~0.15–0.20 mm typical shrinkage can cut the `0.44 mm` nominal little-drop margin in half).
* **Actual crimped wire bend stiffness & lance snagging** of real 28 AWG PTFE/PVC leads against PETG layer lines at `Y = 43` and `Y = -1`.
* **Real Hirose `DF57H` swing-lock tactile retention & 30-cycle wear** (only verifiable with an unpowered real `DF57H-4P-1.2V` + `DF57H-4S-1.2C` pair on `board_datum_real_j10` or a real `wrist_interposer` PCB).
* **Full-hand thermal, electrical, and dynamic finger-pose flexing** (out of scope for this cold-fit spatial coupon).
