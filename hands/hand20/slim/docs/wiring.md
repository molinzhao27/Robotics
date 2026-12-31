# HAND20 Slim Joint Wiring & Interposer Layout

Scope: `slim/electronics.py`, `slim/wiring/`, and pose-aware `POSED_WORLD = True` handling in `slim/assembly.py`. Coordinates are world mm unless marked drive-local. **CAD kinematic fit and clearance study only; no electrical, thermal, crimp, or continuous-flex life approval is claimed.**

---

## 1. Frozen CAD Interface

- **57 parts in `slim.electronics.build(pose)`:**
  - `wrist_interposer` (46 × 30 × 1.2 mm FR-4 at `BOARD_X = +3`, `BOARD_Z = 3.0`, four Ø2.4 mm holes at `(-17, 19/29)` and `(23, 19/29)`).
  - `interposer_j1..j10` (ten 7.4 × 6.0 × 3.0 mm connector keepout reservations at `X = -13, -5, 3, 11, 19`, `Y = 12.5 / 35.5`, top `Z = 7.2 mm`).
  - `wrist_loom_band` (open low-profile lashing, drawn in its closed shape, through the palm tie slot at `Y = 1.5..3.5`, bottom bar `Z = -1.8..-1.2`, clearing `palm_frame` by `0.50 mm` and `loom_j1..j5` by `>= 0.105 mm`).
  - `tap_<joint>` × 20 (drive-local rear tap envelopes inside the 16.1 mm seat bore and 1.70 mm rear tail zone: 0.50 mm assumed termination + 0.75 mm clamp cap).
  - `loom_j1..j5` (five fixed wrist-duct feeds), `loom_<base>` × 5 (five fixed board-to-base-motor feeds), and `loom_<joint>` × 15 (fifteen moving inter-joint crossings). Each loom is four separate wire solids (100 individual wire solids total, modelled at `0.63 mm` OD).
- **Pose-aware assembly (`POSED_WORLD = True`):** Moving looms deform with joint angle. `slim/assembly.py` rebuilds `slim.electronics.build(pose)` per pose (never caching neutral wires as rigid bodies across poses, while reusing same-pose parts across cover variants in `--variant all`).

---

## 2. Fit vs. Bend-Life Separation (Honest Kinematic Results)

The elastic-rod solver (`slim/wiring/rod.py`) minimizes static bending energy of inextensible rods with clamped ends, wire-to-wire contact, and obstacle clearance. It models **geometric fit only** (no friction, torsion stiffness, plastic set, or fatigue life).

### Moving Joint Crossings (`15` crossings, `60` wires)

**HOLD on moving bend radii.** The radii in the list below are earlier solver values, not bounds on the exported wires. The exported CAD wires are tighter on 12 of the 15 crossings, by up to about a quarter.

| Crossing | Solver value | Exported CAD | Inner radius of the export at `0.63 mm` OD |
|---|---:|---:|---:|
| `thumb_cmc` | `5.36 mm` | **`4.05 mm`** | **`5.9×`** |
| `thumb_opposition` | `5.51 mm` | `4.34 mm` | `6.4×` |
| `little_pip` | `7.18 mm` | `5.65 mm` | `8.5×` |
| `middle_pip` | `7.72 mm` | `5.99 mm` | `9.0×` |
| `thumb_mcp` | `7.99 mm` | `6.24 mm` | `9.4×` |

The tight arcs sit at the clamps, where the export curves a wire end that should be straight. Until that is fixed and checked again, use the exported value for wire selection. No moving wire is approved at either value.

- **Finger crossings (12):** minimum centerline bend radius `7.18–12.03 mm` (`little_pip` `7.18 mm` at `0°`, `middle_pip` `7.72 mm` at `110°`).
- **`thumb_mcp`:** `7.99 mm` at `0°`.
- **`thumb_cmc`:** `5.36 mm` at `65°` (`R_inner = 5.05 mm = 8.0× OD` at `0.63 mm`).
- **`thumb_opposition` (step convergence & path dependence):**
  - At the original `8.0°` continuation step (`7.5°` actual, `BRACE_GAP = 0.3`), the coarse jump pushed warm-started nodes past the palm thumb brace corner into a higher-energy local minimum (`R = 3.18 mm`, `E = 0.853`, `2.67 mm` reversal drift, `1.35 mm` off the converged curve).
  - Refining the continuation step proves convergence onto the lower-energy physical branch: at `BRACE_GAP = 0.3`, `step = 2.5°` and `1.25°` agree to **`0.0001 mm`** (`R = 5.98 mm`, `E = 0.685`, `res < 1e-5`, reproducing `R = 5.98 mm` on full `85° → -20° → 85°` reversal, while retaining honest mid-travel hysteresis of `0.37–1.43 mm`).
  - Raising `BRACE_GAP` from `0.30` to **`0.55 mm`** at `step = 2.5°` (`THUMB_OPP_STEP = 2.5`) yields `R = 5.51 mm` at `85°` (`R_inner = 5.20 mm = 8.25× OD`) and increases actual swept-solid clearance to `palm_frame` to **`0.542–0.579 mm`** across `70..85°` (`0.556 mm` in `pinch_little` at `84.09°`, `0.542 mm` in `val-overlay` `pinch_ring` at `69.63°`).
- **Bend-life caveat:** No public single-conductor 28–34 AWG hookup wire datasheet certifies continuous-flex fatigue life at `5.36–5.51 mm` under reverse bending and short-span torsion (`~27–54 mm`). Dynamic flex life remains **unqualified** until bench-tested on the `slim/wiring/coupon.py` fixture with continuous 4-wire Kelvin monitoring.

### Fixed Feeds (`loom_j1..j5` and `5` Base-Motor Feeds, Actual Swept Solids)
- **Untrapped wrist duct (`loom_j1..j5`, `Y <= 1.0`):** routed through the unchanged `17.6 mm` wrist duct (`SADDLE_Y = 2.3`, `SADDLE_PITCH = 3.7`, `ROW = 1.05`, 5 centered `STATIONS` including `Y = 0.0` at `pitch = 3.45` with no duct loop-back). Actual swept-solid clearance to `palm_frame` inside the duct is **`0.403–1.552 mm`** (`0.405` on `loom_j1`, `0.403` on `loom_j5`), `>= 3.280 mm` to `palm_guard`, and `>= 0.260 mm` bundle-to-bundle. Near the mouth (`Y = -1..1.5`) the outer wires come within `0.11 mm` of the saddle edge.
- **Static wrist radius caveat:** these wires are fixed, and the same released route gives three readings.

| Reading | What it covers | `loom_j1` | `loom_j5` | Inner radius on `loom_j5` at `0.63 mm` OD |
|---|---|---:|---:|---:|
| Stored nodes (binding) | Three-point fit at the solved wire points, whole span | `2.38 mm` | **`2.12 mm`** | **`2.9×`** |
| Exported CAD | Tightest arc of the drawn wires, whole span | `2.69 mm` | `2.58 mm` | `3.6×` |
| `summary.json` | Free fan from the lashing to the header only | `3.06 mm` | `3.06 mm` | `4.4×` |

Use `2.12 mm` for wire selection until the route is solved again. No wire is approved for this bend, and the wrist feeds stay on **HOLD**. Our own provisional screen of `4×` inner radius needs `2.835 mm`, so `loom_j1` and `loom_j5` miss it. That screen is a project goal, not a supplier or standard limit. See [electronics/limits.md](../../electronics/limits.md).

- **Intentional saddle/tie guide seating (`loom_j1..j5`, `Y = 1.5..3.5`, explicitly classified):** `0.034–0.106 mm` above the `Z = 3.0` saddle floor and `0.105–0.156 mm` below the `Z = 3.96` elastomer `wrist_loom_band` (physically constrained inside the `0.96 mm` saddle-to-band pocket for `0.63 mm` OD wires). No blanket clearance exemption is used.
- **Untrapped digit feeds (`palm_field(margin = 0.75)`):** 4.0 mm spare length on fingers (3.5 mm on thumb). Actual swept-solid clearances to `palm_frame` are **`0.477 mm` (thumb), `0.613 mm` (index), `0.535 mm` (middle), `0.805 mm` (ring), and `0.365 mm` (little)**, all `>= 2.535 mm` below `palm_guard`.
- **Named poses & export consistency (`p58` / `poses62` 14-pose set):** All 12 `profile.json` poses (`neutral`, `personal`, `spread`, `rest`, `pinch_index`, `pinch_middle`, `pinch_ring`, `pinch_little`, `fist`, `pinch`, `hero`, `open`) plus `reach` and `hook` from `slim/loads/statics.py` pass joint limits (`spread_diff = 0.0°`), bundle-to-bundle clearance (`>= 0.182 mm`), and exact CAD clearance against the full mechanism solids with zero clashes (`>= 0.347 mm` centerline / `0.365 mm` actual swept solid untrapped; `0.543 mm` in `pinch_ring` and `0.549 mm` in `pinch_little` on `loom_thumb_cmc`). In the four revised surface-selected pinches, minimum wire centerline bend radii are `7.41 mm` (`pinch_index`/`pinch`), `7.34 mm` (`pinch_middle`), `7.15 mm` (`pinch_ring`), and `6.52 mm` (`pinch_little`, `len_err <= 0.028 mm`). `summary.json` retains `stamp = 3f9ff38007a728e0` and records `sources` (`profile_sha256`, `skeleton_sha256`, `palm_sha256`); `electronics/check.py` passes without refresh. `assembly.build('mechanism', 'pinch_little', 'electronics')` matches `electronics.build('pinch_little')` across all 57 parts with `0.00e+00` volume and centroid difference.

---

## 3. Hirose DF57 Plug Threading, Serviceability & Unqualified Caveats

- **Option A (Slim target):** `DF57H-4P-1.2V(21)` header + `DF57H-4S-1.2C` socket + `DF57-2830SCF` tin contacts (28–30 AWG, Ø0.50–0.63 mm). Option B (`DF57AH-4S-1.2C` + `DF57-2628SCF(41)`, up to Ø0.88 mm) breaches Slim's `0.80 mm` rear-tail wire OD ceiling.
- **Loose-socket threading envelope (`slim.wiring.check plug`):**
  - `DF57H-4S-1.2C` worst-case max housing (`6.05 × 1.35 × 4.80 mm`, Hirose `EDC3-343901-00`): straight cross-section sweep clears all closed palm gaps (`0.75 mm` middle, `0.56 mm` ring, `0.55 mm` little; index is open on the side). Even `DF57AH-4S-1.2C` max (`6.05 × 1.55 mm`) clears by `>= 0.51 mm`.
  - **Caveat:** A straight sweep checks only the bare socket cross-section (`6.05 × 1.35 mm`). It does **not** model the `4.80 mm` socket depth turning a corner with straight wire exit behind the housing lance; a straight vertical `7.4 × 3.0 mm` reservation box is tight in the little-finger gap (`X 23.7..28.7`). If a printed gap snags the terminated wire exit, thread the four crimped leads singly and insert them horizontally into the socket housing afterward (**never reuse a housing after contact extraction**, per Hirose `ETAD-H0421-00`).
- **Mated height & top-release serviceability:**
  - Mated `DF57H` top is `Z = 5.75 mm` max (`4.2 + 1.55 mm`), clearing `palm_guard` underside (`Z = 8.8 mm`) by `3.05 mm` (`1.60 mm` above the `7.2 mm` keepout).
  - Unmating uses the inboard swing-lock lever lifted straight up (`ETAD-H0652`). **The palm guard must be removed** to mate/unmate `J1..J10` or remove index, middle, or ring digits. Never pull by wires and never mate/unmate energized.
- **Contact-wire & procurement caveats (unqualified):**
  - Hirose qualifies `DF57-2830SCF` only on 7-strand tin-plated soft copper (`7/0.127 mm` UL1571/UL3767/UL10584), prohibits textile-core tinsel and double-crimping, and warns that crimp height changes with fine-strand robotic wire. Any fine-strand (e.g., 40–65 strand) or Cu-alloy lead requires custom crimp-height, cross-section, and `>= 16 N` (28 AWG) pull-force qualification.
  - Hirose supplies no factory pre-crimped DF57 leads; budget contract crimping (`AP105-DF57-2830S`) and spare housings.
- **Board & electrical caveats (unqualified; electrical sizing owned separately):**
  - Header drawing `EDC-343906-21-04` specifies `0.1 mm` metal mask (stencil) thickness rather than a `1.0 mm` PCB limit; this does **not** by itself certify a 1.2 mm PCB without controlling warpage (`<= 0.02 mm` across the connector span) and verifying reflow temperature profiling.
  - Binding UL/C-UL connector ceilings are **29 V AC/DC** (tight against 24 V bus + regen transients) and **`+75°C`** including current temperature rise inside the enclosed PETG palm. J1506 motor pinout, pad geometry, and DC supply vs. phase current remain unverified; do not copy board pin order to any motor.

---

## 4. Assembly & Service Order (Palm Guard OFF)

Step codes match [SEQUENCE.md](../../verification/assembly/SEQUENCE.md), which has the tools and clearances.

1. Check the bare board and each loose harness by continuity against pin number and silkscreen, before any lead is joined to a motor or the bench box. Motor contacts remain unknown, so leave them unassigned.
2. With the board off, route `loom_j1..j5` through the wrist duct and leave them untied (`D6`).
3. Install the five digits with each base feed already terminated at the base motor and hanging free on the palmar side (`D1–D2`).
4. Pass each digit plug up through its palm gap, or thread crimped leads and snap into the housing (`D5`). The little plug has `1.326 mm` with the board off and `0.333 mm` with it on.
5. Hold the plugs aside, seat the four PET insulating washers and fasten `wrist_interposer` with four M2×5 screws (`C1–C2`).
6. Mate `J1..J10` cable-side first per `ETAD-H0652` and verify zero side-load on the swing-lock (`D7`). Seen from the back of the hand with the fingers up, pin 1 is on the left at `J1..J5` and on the right at `J6..J10`.
7. Close the wrist lashing loosely (`D8`) and fit `palm_guard`.
8. To replace the board or a wrist feed, open the lashing before unmating any of `J1..J5`. Tied `J2..J4` wires have only `0.07–0.30 mm` to spare, less than an assumed `1.4 mm` plug lift needs.
9. To service a digit: remove `palm_guard`, unlatch the inboard lever, pass the plug down, remove the two seat screws, and lift the digit straight out.

---

## 5. Verification Commands

```bash
python -m pytest -v slim/tests/test_wiring.py slim/tests/test_wiring_cad.py slim/tests/test_export_slim.py
python -m slim.wiring.check wires
python -m slim.wiring.check plug
python -m slim.wiring.check cad --pose neutral fist hero pinch_little
python -m slim.build --variant mechanism --pose neutral --final --out output/slim-mechanism
```
