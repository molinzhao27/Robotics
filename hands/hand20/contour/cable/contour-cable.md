# Contour cable: integration datums, adapter manifest & dual-variant spec (issue c0.3, 2026-12-30)

Conforms to the Contour `layout21` adapter interface (`ADAPTER_INTERFACE.md`, `adapter_contract.json` `schema: "contour.subassembly.v0.2"`, and `BLOCKERS_AND_KEEPOUTS.md`). Inputs synced to `layout21` (`contour.layout.v0.2`, `contour.poses.v0.2` incl. `graceful`, `profile.json` `wire_diameter: 0.45`).

Local digit frame (`handing: "native_little"`): wire on `-X`, gear on `+X`, origin on the named joint axis, mm and degrees. Mirror X (`embed(digit)`) for `index`, `middle`, `ring` (`side = -1`); `little` is native (`side = +1`).

**Status & Anti-Claims:** CAD and CPU geometric verification only. **No cable, wheel, shoe, termination, or fingertip has been built, pull-tested, or fatigue-cycled. No claim of cycle life, safety rating, safe grip force, or firmware qualification is made.**

---

## 1. Practical Baseline (`ss045`) & Custom Qualification Path (`w035`)

Both interchangeable CAD/API variants are published and verified so the practical verified stock-SKU baseline (`ss045`) can be built immediately while the baseline `0.35 mm` tungsten world (`w035`) remains 100% reproducible if stainless runs into bench fatigue/strength limits:

| Parameter | **`ss045` (Default Practical Baseline)** | **`w035` (Custom OEM Qualification Only)** |
|---|---|---|
| Wire & Construction | **0.45 mm bare `6×19-WSC` (`7×19`) SS** (Carl Stahl `SE000022` 316 SS `145 N` / Strand `CB-0018-719-CS` 316 SS `146.8 N` or 304 SS `164.6 N`) | **0.35 mm stranded tungsten `6×19-WSC`** (custom OEM RFQ only; **no stock SKU MBL or CBOS curve**; **never substitute solid W wire**, `σ_b = 13.1 GPa` fractures on first wrap) |
| Coating Policy | **Bare only** (PA12 `0.45 → 0.61 mm` exceeds `0.60 mm` lane pitch) | Custom OEM only |
| Groove Radius `GROOVE_R` | **`0.240 mm`** (`0.480 mm` width; Carl Stahl `0.53·d`) | **`0.185 mm`** (`0.370 mm` width) |
| Lane Pitch / Bare Wire Gap | `0.60 mm` / **`0.150 mm`** | `0.60 mm` / **`0.250 mm`** |
| Wheel Groove-to-Groove Rib | **`0.120 mm`** (tight; inspect machining) | **`0.230 mm`** |
| Wheel Outer Rim Wall (`X = -7.95`) | **`0.310 mm`** | **`0.365 mm`** |
| Eyelet Bore / Wire Entry Slot | `Ø0.60 mm` (`+0.15`) / `Ø0.55 mm` (`+0.10`) | `Ø0.50 mm` (`+0.15`) / `Ø0.45 mm` (`+0.10`) |
| Palm Wire Window Clearance (`R = 0.525`) | **`0.300 mm`** radial | **`0.350 mm`** radial |
| Min Moving `D_root / d` (`little` MCP `R = 5.4`) | **`23.00`** (`>= 18` CMA abs min, `< 24` pref; `σ_b = 536 MPa`) | **`29.86`** (`>= 24` pref; `σ_b = 875 MPa`) |
| Rated Active Tension (`54.2 N`) vs MBL | **`37.4%`** (316 SS, 20% WLL = `29 N`; `32.9%` on 304 SS) — **stall `119.7 N` = `82.6%` MBL** | Unverified (`30.1%` vs unverified `180 N` est.) |
| Axial `EA` / Middle DIP Compliance | `9.19 kN` / `2.13° / 10 N` | `16.21 kN` / `1.21° / 10 N` |

*Practical selection justification:* `ss045` is the only metallic candidate in the Contour envelope with independently cross-checked stock-SKU MBL (`1.2%` agreement across Carl Stahl and Strand) that clears the `18:1` absolute `D:d` floor on `R = 5.3–5.4 mm` (`7×7` SS fails `30:1`; `0.35 mm` stranded tungsten is unverified custom OEM; `0.419 mm` Vectran `222 N` requires capstan-anchor redesign and sliding-shoe abrasion protection). Bench tests T1 (static pull) and T2 (reversing CBOS + R5.5 shoe) remain mandatory before hardware freeze.

---

## 2. Confirmed Interface Datums (Dorsal Lip, Little Shoe Wire Centres, Dowels, `+X` Keepout)

1. **Dorsal Hold-Down Lip (`R = 5.3 mm`):**
   - Contact surface radius `LIP_R = 5.300 mm`; wire centreline radius `rho = 5.525 mm` (`ss045`) / `5.475 mm` (`w035`); gap to seated wire `0.03 mm`; dorsal rim `D_RIM = -0.02 mm`.
   - Screwed to wire-side cheek (`X = -9.50..-8.30`). Lip centre `(Y, Z)` in carrier frame: `(-1.15, 14.455)` (`index`/`middle`/`ring`) and `(0.54, 11.002)` (`little`).
   - **Palmar keeper pins dropped** (intersect departing wire during flexion, per `contour-metal/METAL.md`).
2. **Little-Finger Ear Shoes (`|Z| = 8.65` Confirmed as Wire Centre):**
   - `|Z| = 8.65 mm` and `SHOE_R = 5.500 mm` are **wire centreline** datums (at carrier `Y = -21.0 mm`, proximal `Y = 17.52 mm`).
   - **Contact surface datums:** `R_surf = 5.275 mm`, `|Z|_surf = 8.425 mm` (`ss045`); `R_surf = 5.325 mm`, `|Z|_surf = 8.475 mm` (`w035`).
3. **Torque Dowels (Dorsal-Only):**
   - Palmar dowel deleted (clash). Dorsal-only `Ø2` dowel at `X = -1.60, Y = 0`: `Z = -1.0..5.0` (`L = 6 mm`, MCP in `proximal`), `Z = -1.0..4.0` (`L = 5 mm`, PIP in `middle`). Min 3D clearance to all cable parts: **`3.15 mm`**.
4. **Tensioner Retainer `+X` Keepout (Unbroken Dorsal Nail Surface):**
   - Dorsal nail roof above internal tensioner cavity: **`3.43–3.50 mm`** solid across all 4 digits (including `little`, `L3 = 21.45 mm`).
   - **Distal-local keepout** (identical on all 4 digits):
     - Side retainer plate (`+X` face): `X = [4.50, 5.70]`, `Y = [8.11, 15.66]`, `Z = [-3.40, +3.30]` mm.
     - M1.6 screw head (recessed): `X = [5.70, 6.95]`, `Y = [11.76, 14.66]`, `Z = [-2.15, +0.75]` mm.
     - Hex-driver approach cylinder: origin `[6.95, 13.21, -0.70]`, direction `[+1, 0, 0]`, clearance radius `1.8 mm`.
   - **World access side:** `-X` (radial/thumb side) for `index`, `middle`, `ring` (`side = -1`); `+X` (ulnar/outer side) for `little` (`side = +1`). Exact world-neutral boxes per digit are published in `cable_spec.json`.
5. **Little-Finger Combined Bend Rule & `layout21` Poses:**
   - `5.4*MCP + 7.7*PIP + 7.2*DIP <= 1587.6 deg` (`MCP wheel turn <= 294.0°`).
   - Verified PASS on `fist` (`1542.77°`, `+8.30°` margin) and `graceful` (`1422.8°`, `+30.5°` margin).
   - Palm wire routing matches `layout21/layout.json` `wires_palm` to **`0.000 mm`** at both drum exit and spread eyelet across all 4 digits.

---

## 3. Portable Adapter Manifest, 3D API & Clean-Checkout Reproduction

- **Adapter deliverables:** [`manifest.json`](manifest.json) (`schema: "contour.subassembly.v0.2"`, 68 default `ss045` parts + full `w035` variant, portable relative STEP paths, `T_role_part`, `T_world_neutral`, `mirror_for_handing`, and world-frame routing placement) and [`cable_spec.json`](cable_spec.json).
- **Python 3D API:** `from hands.hand20.contour import cable` (`digits()`, `variants()`, `check_little_coupling()`, `drum_angle()`, `side_adjuster_keepout()`, `link_parts()`, `posed_parts(..., variant='ss045'|'w035')`, `hand_assembly()`, `export_step()`).
- **Clean-checkout reproduction (portable `run.sh`, single-threaded OCCT pool, zero hardcoded local paths):**

```sh
./hands/hand20/contour/cable/run.sh 60  src/tendon_eval.py
./hands/hand20/contour/cable/run.sh 60  src/test_spread_sign.py
./hands/hand20/contour/cable/run.sh 60  src/differential_audit.py
./hands/hand20/contour/cable/run.sh 60  src/cut_schedule.py
./hands/hand20/contour/cable/run.sh 180 src/independent.py
./hands/hand20/contour/cable/run.sh 240 src/verify.py
./hands/hand20/contour/cable/run.sh 60  src/manifest.py
./hands/hand20/contour/cable/run.sh 600 src/build.py --variant both index middle ring little
```

---

## 4. As-Assembled v4.2 Differential Motion, `D_SPREAD_SIGN` Fix, Preload & Cut/Swage Schedule

Verified directly against `hands/hand20/contour/layout` (`CONTOUR_ROOT=hands/hand20/contour/layout`) across the 5 named poses (`neutral`, `rest`, `graceful`, `fist`, `pinch_index`), coupled gesture paths & reversals, 3D moving eyelets, drum tangent shifts, and MCP dorsal lip lift (`results/differential_audit.json`, `results/spread_sign_regression.json`, `results/cut_swage_schedule.json`):

1. **`D_SPREAD_SIGN` Corrected & Regressed (`layout/frames.py::drum_angle` & `cable/src/route.py::drum_turn`):**
   - Sign corrected from `+0.3*sin(spread)` to **`-0.3*sin(spread)`** (`-s*0.3*degrees(sin(radians(spread)))/9.5` in world signs), independently verified from world 3D spool winding (`rot(-X, +θ)` pays out `D` `+Y` and pulls in `P` `-Y`) and eyelet motion (`src/test_spread_sign.py`).
   - Across all 4 digits, **nominal geometric** spread DIP drift drops from **`0.746°–1.475°`** (known-wrong `+` baseline control) to **`<= 0.0015°`** (pure spread) and **`0.017°–0.140°`** across all 5 named poses + reversals (residual is MCP `-5°` dorsal lip lift).
   - **Nominal vs. actual unmeasured drift:** The `< 0.002°` figure is **nominal rigid-body geometric compensation only**. Actual physical DIP drift under load, elastic compliance (`2.13°/10 N` on `middle` `ss045`), capstan friction hysteresis over wheels/`R5.3` lip/`R5.5` shoes, and lot-to-lot `E_eff`/bedding variation is **unmeasured** and requires bench verification.

2. **Differential Motion, Single-Turn Spool & Preload (`ss045`, `EA = 9.19 kN`):**

| Digit (`ss045`) | `L_loop` (mm) | `δ_sum` `[min, max]` (mm) | Worst Nominal Geom DIP Drift (Fixed / Wrong `+` Ctrl) | Single-Turn Max Wrap (`< 360°`) | Min Preload `T_0` @ `±0.21 N·m` (Nom / +Unc) |
|---|---:|---:|---:|---:|---:|
| `index` | `486.1` | `[-0.0198, +0.0000]` | `0.017°` / `1.316°` | `276.1°` (`+83.9°`) | `20.0 N` / `21.4 N` |
| `middle` | `542.7` | `[-0.0062, +0.0001]` | `0.018°` / `0.747°` | `276.0°` (`+84.0°`) | `19.7 N` / `20.9 N` |
| `ring` | `521.4` | `[-0.0116, +0.0000]` | `0.017°` / `0.991°` | `276.0°` (`+84.0°`) | `19.8 N` / `21.1 N` |
| `little` | `386.6` | `[-0.0291, +0.0352]` | `0.140°` / `1.475°` | `195.3°` (`+164.7°`) | `20.3 N` / `22.1 N` |

3. **Practical Cut/Swage Setup & Proof-Fixture Dimension Schedule (`ss045`, `3.2 mm` `+X` Side Adjuster):**
   - **Mandatory conditioning:** Un-prestretched strands (`0.5%` bedding + `1.0 mm` cut tolerance) require `4.01–5.20 mm` and **exceed** the `3.2 mm` adjuster stroke. Pre-cycle strands `50×` to `55 N` (~38% of `145 N` 316 SS MBL; **bedding-in setup target only — NOT a validated safe strength or cycle-life claim**) on the proof fixture before final cut/swage, hold cut tolerance to **`±0.25 mm/strand`**, install unstressed with slider at `0.40 mm`, and verify actual preload tension with a tensiometer/load cell (do not infer tension from screw turns alone).

| Digit (`ss045`) | Neutral Drum Wrap `D / P` (°) | Clear Between Stops `D / P` (`±0.25 mm`) | Proof-Fixture Outer Stop Span `D / P` (mm, `STOP_L = 2.6`) | `25 N` Loop Elastic Stretch (mm) | Slider Travel `[short .. nom@25N .. long+0.1%bed]` vs `3.2 mm` |
|---|---:|---:|---:|---:|---:|
| `index` | `271.2 / 29.9` | `202.81 / 282.05` | `208.01 / 287.25` | `1.32` | `[1.22 .. 1.72 .. 2.71]` (fits) |
| `middle` | `271.0 / 30.0` | `231.25 / 310.22` | `236.45 / 315.42` | `1.48` | `[1.38 .. 1.88 .. 2.92]` (fits) |
| `ring` | `270.9 / 30.1` | `220.48 / 299.74` | `225.68 / 304.94` | `1.42` | `[1.32 .. 1.82 .. 2.84]` (fits) |
| `little` | `192.4 / 27.9` | `158.80 / 226.56` | `164.00 / 231.76` | `1.05` | `[0.95 .. 1.45 .. 2.34]` (fits) |
