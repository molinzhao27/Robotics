# HAND20 Slim Middle Finger — First-Article Machining Review & Process Sheet

**Verdict: Machinable by a capable 5-axis (or 3+2) precision CNC job shop, NOT a simple 3-axis part.**  
**Status: Preliminary 5-part representative sample review only (Build Hold, Slim Rev P5 drawings `H20S-FG01..03`).** Not a full 29-part hand machined set; no CAM program, vendor quote, mill certificate, motor sample, fastener lot, finish coupon, fatigue/bearing qualification, or procurement/release commitment exists. All material properties are candidate literature values only.

## 1. Minimal Machined Part Set (One Powered Slim Middle Finger)

Selected from the verified 412-part neutral mechanism assembly (`slim.assembly.collect("mechanism")`), exported in part-local datum frames (`+X` motor output / Datum B axis, `+Y` distal, `+Z` dorsal), and re-imported via OCCT STEP to measure every value below:

| Part | Common / Unique | Qty (1 finger / 1 hand) | Material | Nominal Volume (mm³) / Mass (g) | Part Envelope (mm) | Min Raw Stock (mm) | Drawing Ref |
|---|---|---:|---|---:|---|---|---|
| `palm_middle_spread_seat` | **Common** (5 base axes) | 1 / 5 | `7075-T6` | 571.8 / 1.61 | `2.50 × 28.10 × 17.80` | `4.0 × 32.1 × 21.8` | `H20S-FG01`, `H20S-FG02` |
| `middle_spread_yoke` | **Common** (4 finger spreads) | 1 / 4 | `17-4PH H900` | 1475.1 / 11.51 | `20.10 × 40.20 × 14.60` | `24.1 × 44.2 × 18.6` | `H20S-FG01`, `H20S-FG02` |
| `middle_mcp_link` | **Unique** (`span 49.956`) | 1 / 1 | `17-4PH H900` | 4112.8 / 32.08 | `12.95 × 66.16 × 17.80` | `17.0 × 70.2 × 21.8` | `H20S-FG01`, `H20S-FG02`, `H20S-FG03` |
| `middle_pip_link` | **Unique** (`span 27.344`) | 1 / 1 | `7075-T6` | 1911.6 / 5.37 | `12.95 × 43.54 × 17.80` | `17.0 × 47.5 × 21.8` | `H20S-FG01`, `H20S-FG03` |
| `middle_dip_link` | **Unique** (`L3 26.187`) | 1 / 1 | `7075-T6` | 725.6 / 2.04 | `16.10 × 27.89 × 14.60` | `20.1 × 31.9 × 18.6` | `H20S-FG01`, `H20S-FG03` |

* **Optional supporting machined jig (separate from flight STEPs):** `cup_master` (`qualification/slim/coupon.py`, common across all 20 drive axes; Ø16.04–16.06 barrel bore / Ø14.64–14.66 collar bore, 0.03 TIR) for centring roots during assembly.

## 2. Datums, Setups & Geometric Tool-Reach Conflicts

| Part | Primary / Secondary / Tertiary Datums | Required Setups & Verified Cutter Access | Flagged Shop Conflicts / Tight Features |
|---|---|---|---|
| `palm_middle_spread_seat` | **A:** `+X` ear face (`X = +0.75`) · **B:** Ø16.10 bore · **C:** 17.80 flats (`Z = ±8.90`) | **2.5D plate (1 setup):** Ø3.0 rough, Ø2.0 for `R1.20` tab-root fillets, Ø1.80 / Ø2.40 drills, interpolated Ø16.10 bore. | `0.650 mm` bore-to-ear ligament; `0.700 mm` ear-to-lug wall; `0.750 mm` M2-to-Z edge. |
| `middle_spread_yoke` | **A:** Rotor land face (`X = +9.55`) · **B:** Ø13.14 land · **C:** Orthogonal MCP seat bore (`Y = 24.00`) | **5-axis / 3+2:** 90° orthogonal rotor and seat axes; `+X` rotor cbore; **15–35° tilted `-X` ball** for `R0.30` land & `R0.50` arm fillets. | Straight `0°` `-X` plunge with Ø3.0 shank (behind 6 mm flute) **crashes** (`0.52 mm³`) into the `16.35 mm` tall arm wall; requires 5-axis tilt or necked lollipop cutter. |
| `middle_mcp_link` | **A:** Rotor land face (`X = +9.55`) · **B:** Ø13.14 land · **C:** Parallel PIP seat bore (`Y = 49.956`) | **5-axis / 3+2:** `+X` rotor cbore & outer loft; `-X` twin `8.75 mm` deep pockets (`Ø3.0`, `R1.60` corners, `L/D = 2.92`), cheek blind taps, PIP seat; **15–35° tilted `-X` ball** for `R0.30` land & Candidate D rolled `R0.50`/`R1.00`/`R1.35` sweep. | `0.570 mm` rotor land wall beside Ø1.80 holes; `1.100 mm` cbore floor; `1.250 mm` neck; `11.70 mm` arm wall blocks `0°` `-X` Ø3.0 shank (`4.15 mm³`); `2.60 mm` pocket floor, `2.30 mm` side walls; `8.11 mm` solid behind cheek taps. |
| `middle_pip_link` | **A:** Rotor land face (`X = +9.55`) · **B:** Ø13.14 land · **C:** Parallel DIP seat bore (`Y = 27.344`) | **5-axis / 3+2:** same parallel architecture as MCP without rear pockets; **15–35° tilted `-X` ball** for `R0.30` land & rolled `R0.50`/`R1.00`/`R1.35` sweep. | Same `0.570 mm` land wall, `1.100 mm` cbore floor, `11.70 mm` wall height; `8.07 mm` solid behind cheek taps (zero breakthrough risk on middle). |
| `middle_dip_link` | **A:** Rotor land face (`X = +9.55`) · **B:** Ø13.14 land · **C:** 2.60 tongue midplane (`Z = 0`) | **5-axis / 3+2:** `+X` rotor cbore; orthogonal `±Z` tongue faces (`2.60 mm`), 45° bevels & `2× M1.6` through-taps; **15–35° tilted `-X` ball** for `R0.30` land & `R0.50` arm fillets. | `14.85 mm` arm wall blocks `0°` `-X` Ø3.0 shank; `1.040 mm` upper tap ligament (`1.100 mm` `-X` / `1.680 mm` `+X` at `z = 0`). |

* **No physical impossibilities found on the middle finger** (every feature clears verified 5-axis tool approaches with `0.000 mm³` collision, `minEdge >= 0.0285 mm` on all links, and STEP round-trips within `0.0002 mm³`). The **hardest real shop constraints** are: (1) 5-axis tilted / necked-ball access to the `R0.30` land fillet and `R0.50` arm fillet behind the `11.7–16.35 mm` arm wall, (2) holding the `0.570 mm` Ø13.14 land ligament and `1.10 ±0.05 mm` counterbore floor in 17-4PH H900, and (3) blind `M1.6×0.35` tapping in 17-4PH H900.

## 3. Modeled Holes vs Final Thread Spec & Critical Screw Coordination

| Feature | Modeled in STEP | Shop Machining Spec | Segregated Rev P5 Sub-Bin (`H20S-FG01`, `hardware/sorting`) |
|---|---|---|---|
| Rotor holes (5× per link/yoke) | Ø1.80 through + Ø2.65 × 0.55 cbore (`+X`) | Unthreaded clearance; hold Ø1.80–1.85, true position Ø0.05 to Ø13.14 land; floor `1.10 ±0.05` | **`S1r` (20×):** `NBK SNZCXS-M1.6-3` sorted **`2.80–3.10 mm`** (`L - floor = 1.70–2.00 mm`, hard reject `> 2.20 mm` into J1506; reject `-ALK`) |
| Stator ear holes (4× per seat) | Ø1.80 through | Unthreaded clearance; hold plate `2.50 ±0.05` | **`S2e` (16× incl. base seat):** `NBK SNZCXS-M1.6-4` sorted **`3.80–4.05 mm`** (`≤ 0.05 mm` proud of ear front, `≥ 1.25 mm` engaged; never mix `> 4.05` cheek stock) |
| Palm seat mount holes (2×) | Ø2.40 through | Unthreaded clearance | **`M2×6` (2×):** low-head 1.3 hex into palm M2 brass inserts |
| Cheek blind taps (2× on MCP, PIP) | **Ø1.60 × 3.20 CAD cylinder (`-X`)** *(modeled geometry only)* | **Do not drill Ø1.60.** **PROPOSED, CONFIRM WITH ACTUAL TOOL** (`engineering/small_taps/README.md`, **Build Hold**): `2× M1.6×0.35-6H, FULL THREAD 2.60 MIN. DRILL Ø1.25–1.30, FULL Ø DEPTH 3.50–4.10, POINT EXTRA` (clear full thread + tap chamfer + any external centre by one pitch `0.35 mm`; shop to state tap chamfer & end form), OR single-form thread mill (`2.60 MIN` reach, `FULL Ø DEPTH 3.20–3.40`). **7075-T6 (`middle_pip_link`):** `1.5P` spiral-flute cutting tap (`Yamawa SP` or equal); finish order `DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H`. **17-4PH H900 (`middle_mcp_link`):** cutting tap rated for actual hardness, shop to propose. **NO FORM TAPS.** | **`S3c` (4×):** `NBK SNZCXS-M1.6-4` sorted **`3.80–4.10 mm`** (**segregate `4.05 < L ≤ 4.10 mm` strictly to cheek bin only**) |
| Distal tongue taps (2× on DIP) | **Ø1.60 through 2.60 (`±Z`)** | **Do not drill Ø1.60.** **PROPOSED, CONFIRM WITH ACTUAL TOOL** (`engineering/small_taps/README.md`): drill **Ø1.25–1.30 mm**; cut **M1.6×0.35-6H** through; dorsal entry chamfer `≤ 0.20 × 45°`; 7075 finish order `DRILL, TAP, DEBURR, INSPECT, MASK THREADS, ANODISE, UNMASK, GAUGE 6H`. | **`S4t` (2×):** `NBK SNZCXS-M1.6-4` sorted **`3.80–4.05 mm`** (segregated from `> 4.05` cheek stock) |

## 4. Material Trade-Off (17-4PH H900 vs 7075-T6) & Finish/Fit Confirmation

* **17-4PH H900 (`middle_spread_yoke`, `middle_mcp_link` — governing CAD/BOM grade):** Required by static 3D FEA for full spread-motor peak torque (`7.06 N` sideways on Candidate D `middle_mcp` reaches `462 MPa`, exceeding 7075-T651 `372 MPa` min yield; disregard historical `7075-T6` MCP references). Ask shop to confirm whether parts are rough-machined in Condition A, aged to H900 (`~40–44 HRC`), and finish-machined on Datum A/B/C, Ø16.10 bore, Ø13.14 land, and root fillets to prevent heat-treat distortion. Finish: black oxide with masked seats, bores, and threads.
* **7075-T6 (`palm_middle_spread_seat`, `middle_pip_link`, `middle_dip_link`, or light-prototype `middle_mcp_link`):** Faster cycle time, easier M1.6 tapping, `-20.52 g` on middle MCP (`-71.3 g/hand`), but caps `middle_mcp` sideways tip load at `≤ 2.0 N` repeated / `≤ 3.7 N` static. Finish: graphite anodise with masked seats, bores, and threads (confirm buildup does not close Ø16.10 bore or Ø1.80 holes).
* **Shop first-article confirmation & missing tool-consumable spec:** Confirm actual machined `R0.30` land and `R0.50` arm fillets optically, verify `6.90 ±0.05 mm` rotor-land-to-inner-step, `1.10 ±0.05 mm` cbore floor, `2.50 ±0.05 mm` seat thickness, M1.6 6H go/no-go thread gauge, and deburring on all motor/wire lanes. **Tooling/consumables not specified here (shop to propose):** specific micro-cutter SKUs/coatings (`Ø0.60`/`Ø1.00` ball endmills), H900 feeds/speeds/coolant, `M1.6` spiral-flute tap grade/lubricant, and workholding/masking consumables.
* **Small-link scope caveat:** This 5-part sample covers one powered middle finger only (not the full 29-part machined hand). Out-of-scope small links (`little_pip_link` `0.16 mm` blind-tap end wall — proposed `0.958 ±0.05` axis-to-distal-face / tap before finishing distal face; `little_dip_link` `0.455 mm` palmar exit wall — tap before bevels, dorsal CSK `Ø2.00 MAX`, palmar deburr `0.10 MAX`; `thumb_ip_blade` `M2×0.4-6H` thru) are detailed in `engineering/small_taps/README.md` (**PROPOSED, CONFIRM WITH ACTUAL TOOL**, **Build Hold**) and require separate shop review before full-hand quoting.

## 5. Run & Regenerate RFQ Pack

From `hands/hand20` (single-threaded):
```sh
python -m verification.machining.rfq --out OUT_DIR
python -m pytest -q verification/machining/test_machining.py
```
