# HAND20 Slim Provisional Fabricator Wiring Schedule

**Status: PROVISIONAL CAD STUDY ONLY — FULL LIBRARY REMAINS ON BUILD HOLD; NOT RELEASED FOR MANUFACTURING, CUTTING, OR PROCUREMENT.**
Derived strictly from `slim/wiring/summary.json` (R120 L8 Option C `wire256`, stamp `0ba8aacb2a20a409`, `profile_sha256` `065c7ac1…`, `skeleton_sha256` `f73037e5…`, `palm_sha256` `661e74ac…`, integrated STEP fix, `0.63 mm` modelled wire OD, `0.75 mm` clamp pitch), [axes.csv](axes.csv), and [harness.csv](harness.csv). Machine-readable table: [fabricator_schedule.csv](fabricator_schedule.csv) (regenerated directly from `summary.json` via `budget.py --write`, which fails closed on any stamp or source-hash drift).

**Strict non-assumptions & active holds:**
* **Confirmed 5 / 15 crossings fail strict `OUTER_X = -10.85 mm` rear-plane packing allowance (HOLD — distinct from physical collision):** Under R120 L8 `wire256` (`0ba8aacb2a20a409`, `obstacle_mode="free"`), `thumb_cmc` is **fully inside** `-10.85 mm` at **`-10.680 mm`**. Only five crossings exceed `-10.85 mm`, with G1 projection excesses: `index_spread` (`+0.33379 mm`), `middle_spread` (`+0.05931 mm`), `ring_spread` (`+0.09366 mm`), `little_spread` (`+0.30097 mm`), and `thumb_opposition` (`+0.46408 mm`, also outside `rear_keepout_x[0] = -11.25 mm`). Same-bundle holds remain explicit; the strict `-10.85 mm` gate stays active and failing, and simulated wiring never clears hardware or cover fit.
* **No motor pinout or pad map is assigned.** Board pin order (`1=SUPPLY, 2=RETURN, 3=LINE1, 4=LINE2` on `J1–J10`, Pin 1 `-X` on `J1–J5` and `+X` on `J6–J10`; verified `J8` trace: `B3` middle / `Serial3`, `J3.1..4 → J8.1..4 → T05`, Slim CAD center `(3.0, 35.5, 5.7)`, reservation `7.4 × 6.0 × 3.0 mm`, `DF57H-4P-1.2V(21)` max `6.80 × 4.35 × 1.55 mm`, mated `~1.55 mm` max, `3.05 mm` under `palm_guard`) applies **only** to the passive interposer PCB and must never be copied to a J1506 motor.
* **Prototype design values ≠ guaranteed process:** No motor tail length (`1.70 mm` rear-tail envelope / `R ≤ 7.95 mm` radial gate pending one J1506 sample), solder/connector process, or external bench tether length beyond the arm face is frozen. All CAD lengths below are free-span centerline lengths between modelled clamp planes (`slim/wiring/routes.py` / `feeds.py`) and exclude motor-side tails and external bench tether routing.
* **No Gerbers, purchasing authorization, power release, or flex-life certification is issued here.** One-unknown-J1506-sample-first and written OEM `Q1–Q9` holds remain active.

---

## 1. Bundle, Connector & Working Tolerance Summary

| Parameter | Provisional Specification (Option A — Slim) | Controlling Source / Basis |
|---|---|---|
| **Bundles** | 5 independent lanes (`B1` thumb, `B2` index, `B3` middle, `B4` ring, `B5` little); 4 separate loose insulated wires per lane (20 nets, 100 individual wire segments). No flat ribbons, no inter-lane sharing, no double-crimping. | [nets.csv](nets.csv), `slim/docs/wiring.md`, Hirose `ETAD-H0421-00` |
| **Board-side connector** | Header `DF57H-4P-1.2V(21)` (tin) + socket `DF57H-4S-1.2C` + contact `DF57-2830SCF` (28–30 AWG, jacket `Ø0.50–0.63 mm`). Max loose socket body `6.05 × 4.80 × 1.35 mm` (+ straight wire exit). Never reuse a housing after contact extraction (`ETAD-H0249`). | Hirose `EDC-343906-21-04`, `EDC3-343901-00`, `ETAD-H1041-00` |
| **Wire OD & clamp pitch** | Modelled at `0.63 mm` max OD (DF57-2830SCF ceiling; Slim rear-tail hard limit `0.80 mm`), `0.75 mm` side-by-side clamp pitch (`2.0 mm` clamp + `1.2 mm` static land outside bend zone). | `slim/wiring/routes.py` |
| **Conductor candidate** | Prioritize 28 AWG thin-wall ETFE (`UL 10584`) / elastomer (`49/0.05 mm` tin-plated Cu class) or custom-insulated ASTM B624 Cu alloy (`Fisk Percon 24/28`). Fine-strand leads are outside Hirose's 7-strand crimp table (`ETAD-H1041-00`) and require pull (`≥ 16 N` @ 28 AWG) + cross-section qualification or static `UL 10584` pigtail decoupling. | `loom/HANDOFF.md`, `connectors/HANDOFF.md` |
| **Working cut-length sensitivity** | `slim/wiring/simulate.py` screens `±0.5 mm` uniform and `±0.1 / ±0.2 / ±0.5 mm` alternating per-wire trim errors on crossings. Final production cut tolerances remain **TBD** pending physical coupon build (`slim/wiring/coupon.py`) and one-sample motor termination measurement. | `slim/wiring/simulate.py` |
| **Tooling** | Zero Hirose factory pre-crimped leads (`Cable Assembly: No`). Budget contract harness house with `AP105-DF57-2830S` press applicator and spare housings (`HT305/DF57-2830HC` hand tool is UL1571-only, ~$2,305 non-stocked). | Hirose `CL0666-0106-2-21` / `ETAD-H1041-00` |

---

## 2. Stationary vs. Dynamic Span Schedule (All 5 Lanes, 20 Ordered Axes)

### Stationary Spans (Fixed-Install Only — No Cyclic Joint Motion)

| Span | Lane / Digit | Regime | Endpoints | CAD Length Min–Max (mm) | Study Allowance (mm) | Slack / Allowance Note | Solver `R_c` (mm) | Exported CAD `R_c` (mm) | Stored-point `R_c` (mm) | Tightest inner radius / `0.63 mm` OD |
|---|---|---|---|---:|---:|---|---:|---:|---:|---:|
| `B1-S0` | `B1` thumb | Stationary wrist duct | `arm_face → J1` | 38.2–39.2 | 500 | `±0.20 mm` cut (`J1–J5` only); flush `Y=1.00`, reject `0.10 mm` feeler; excl. bench tether | 3.47 | 3.36 | 3.47 | 4.83× |
| `B2-S0` | `B2` index | Stationary wrist duct | `arm_face → J2` | 35.6–36.2 | 500 | `±0.20 mm` cut (`J1–J5` only); flush `Y=1.00`, reject `0.10 mm` feeler; excl. bench tether | 11.11 | 10.86 | 11.11 | 16.74× |
| `B3-S0` | `B3` middle | Stationary wrist duct | `arm_face → J3` | 35.8–36.0 | 500 | `±0.20 mm` cut (`J1–J5` only); flush `Y=1.00`, reject `0.10 mm` feeler; excl. bench tether | 18.89 | 18.79 | 18.89 | 29.33× |
| `B4-S0` | `B4` ring | Stationary wrist duct | `arm_face → J4` | 35.8–36.8 | 500 | `±0.20 mm` cut (`J1–J5` only); flush `Y=1.00`, reject `0.10 mm` feeler; excl. bench tether | 15.07 | 14.73 | 15.11 | 22.88× |
| `B5-S0` | `B5` little | Stationary wrist duct | `arm_face → J5` | 38.7–40.1 | 500 | `±0.20 mm` cut (`J1–J5` only); flush `Y=1.00`, reject `0.10 mm` feeler; excl. bench tether | 4.33 | 4.37 | 4.33 | 6.37× |
| `B1-S1` | `B1` thumb | Stationary palm feed | `J6 → T17` (`17:thumb_opposition`) | 48.6–50.1 | 120 | `+3.5 mm` plug service slack; excl. motor tail | 4.63 | 4.63 | 4.63 | 6.85× |
| `B2-S1` | `B2` index | Stationary palm feed | `J7 → T01` (`1:index_spread`) | 53.7–55.2 | 120 | `+4.0 mm` plug service slack; excl. motor tail | 5.48 | 5.41 | 5.48 | 8.09× |
| `B3-S1` | `B3` middle | Stationary palm feed | `J8 → T05` (`5:middle_spread`) | 41.1–42.3 | 120 | `+4.0 mm` plug service slack; excl. motor tail | 4.82 | 4.87 | 4.82 | 7.15× |
| `B4-S1` | `B4` ring | Stationary palm feed | `J9 → T09` (`9:ring_spread`) | 36.4–43.7 | 120 | `+4.0 mm` plug service slack; excl. motor tail | 3.63 | 3.61 | 3.64 | 5.23× |
| `B5-S1` | `B5` little | Stationary palm feed | `J10 → T13` (`13:little_spread`) | 46.3–47.6 | 120 | `+4.0 mm` plug service slack; excl. motor tail | 4.17 | 4.18 | 4.18 | 6.12× |

*All ten stationary spans now pass our own provisional `4×` screening goal at nominal (`0.63 mm` OD, tightest wrist `B1-S0` at `3.47` solver / `3.36` exported / `3.47` stored = `4.83×`; tightest palm feed `B4-S1` at `3.63 / 3.61 / 3.64` = `5.23×`), which is **not** a supplier limit. Every span stays on HOLD. See [limits.md](limits.md) for the basis. All values are CAD, not measured wire.*

#### Mandatory Span-Specific Cut & Inspection Rules (Prototype Design Values — Keep Strictly Distinct)

1. **Wrist `J1–J5` (`B1-S0`..`B5-S0` ONLY — no universal tolerance claim):**
   * **Cut tolerance:** Conventional **`±0.20 mm`** symmetric cut tolerance on `J1–J5` only (other spans' study cut tolerances are unchanged without evidence).
   * **Lacing strap material & seating (`Y = 1.00 mm` wrist-side slot wall, `X/wrist225-robust/ADDENDUM.md` & `X/load230/REPORT.md`):** Order **`CID A-A-52081-C-3` Size 3, Finish C (7–17 wt% synthetic rubber/elastomer)** — **NOT Finish B (microcrystalline wax)** (legacy CAD metadata in `slim/electronics.py` carries a stale `'waxed'` label; do not order waxed Finish B). Max-width `2.39 mm` (nominal `2.16 mm`), converged max-width solve (`res = 0.0091`), nominal cuts give **`3.347 mm` (`4.81× OD`)**. At `-0.20 mm` all-short + `+0.10 mm` slip, worst bend is **`3.047 mm` (`4.34× OD`, `0.619 mm` exact gap — PASS)**; at `+0.20 mm` slip, worst bend drops to **`2.832 mm` vs `2.835 mm` (`4×` screen) — FAIL** (`+0.25 mm` also fails).
   * **Bench inspection gate:** Seat the Size 3 strap **flush against the existing `Y = 1.00 mm` wrist-side tie-slot wall** before tying, and **reject if a `0.10 mm` feeler gauge fits at either exposed side** just before closing `palm_guard` (both flanks directly accessible dorsally with guard off at `X ∈ [-10.25, -8.80]` and `[+14.80, +16.85]`, and palmward along `Y = 1.00..4.00 mm`).
2. **Thumb CMC Dynamic 4 Lines (`B1-S3`, `T18 → T19` ONLY — strictly distinct from `J1–J5` and finger spreads; R120 L8 `wire256`):**
   * **Length conventions (keep strictly separate — NEVER double-apply `+5.20 mm`):**
     * **Four edge-to-edge free design lengths:** `53.281922 / 55.271130 / 57.294061 / 59.347933 mm` (`53.28, 55.27, 57.29, 59.35 mm`).
     * **Nominal visible tail allowance (`shapes._tails`):** adds `2 × 2.600 mm = 5.200 mm` total (electronics CAD uses `2.60 mm` visible tail per end; neutral CAD metadata also includes `0°` interpolation stretch/shortening between `-7°/+1°`, so `58.47–64.54 mm` there is expected — **do NOT add `+5.20 mm` twice**).
     * **Unknown solder/termination prep:** motor-side solder/lead prep remains **unknown / TBD** pending one physical J1506 sample; no build-ready or vendor pinout claim is made.
     * **Archived jig warning:** `qualification/thumb_wire_jig/jig.py` defines a different `3.20 mm`/end allowance including full land (`6.40 mm` total) — **do NOT reuse its cut board, numbers, or old `T19` order.**
   * **T19 physical landing order reversed (MANDATORY continuity check; NO vendor lead inference):** Under `wire256` (`slim/wiring/routes.py` `ends()`), `T19` (`19:thumb_mcp`) receives the four `B1-S3` loose wires in the **reversed physical row direction** relative to `T18` (`offsets = -offsets`), while loose net IDs remain fixed at `T18` (`B1_SUPPLY, B1_RETURN, B1_LINE1, B1_LINE2`). **Do NOT infer that any J1506 vendor lead or motor connector is wired in reversed order** — `motor_pinout_status` remains `TBD_pinout_unassigned`, and continuity + polarity verification against the actual measured motor sample is mandatory before any power application.
   * **Cut tolerance & cap-fit caveat (build study target, NOT production release):** Apply `+0.05..+0.20 mm` (`nominal + 0.125 ± 0.075 mm`, reject `< +0.05 mm`) **strictly on each edge-to-edge free design length, once** (prior pre-R120 sensitivity study showed `+2°` tilted exit drop to `R = 4.46 mm` vs `5.2 mm` floor). Early R120 L8 full-rod trials show tilted layouts remain inside `-10.85 mm` (`-10.680 mm` nominal), **but a `±2°` relocation of the strip cannot be installed as drawn in the original fixed cap** (full cut/slot/cap results tracked separately; `HOLD` maintained).
   * **Unpowered bench gate (exit & reach gauge required):** On one physical sample loom, verify exit heading, continuity/net identity across the reversed `T19` landing row, and cycle CMC unpowered across **`-15°` to `+65°`** checking wire reach (`≤ 12.30 mm` prior guard — re-verify on R120 L8 bench coupon) and tightest bend (`5.56 mm` CAD @ `+65.0°`).
3. **Four Finger Spreads (`B2-S2` `index_spread`, `B3-S2` `middle_spread`, `B4-S2` `ring_spread`, `B5-S2` `little_spread` ONLY — current limits only, `X/knuckle227/REPORT.md`):**
   * **Cut tolerance (current limits only; wider trial NOT authorized for production, no release):** Hold **`±0.10 mm`** against the **four unique drawn per-wire free lengths** between clamped strip edges (solver offsets `-1.125, -0.375, +0.375, +1.125 mm` — do **not** confuse a single center-path length with four identical wires). **`±0.20 mm` fails:** at `-0.20 mm`, all four spreads drop below the `6.9 mm` fit floor (worst `little_spread` **`R = 5.74 mm`**, crossing `6.9 mm` at `-0.12 mm`); `+0.20 mm` exceeds current reserved pockets (`working_envelope`) without redraw.
     * `B2-S2` (`T01 → T02`, `loom_index_mcp`, `-15..+2°`): **`26.86, 26.87, 26.91, 27.12 mm`** (add clamped ends)
     * `B3-S2` (`T05 → T06`, `loom_middle_mcp`, `-7..+7°`): **`26.67, 26.78, 26.91, 27.12 mm`** (add clamped ends)
     * `B4-S2` (`T09 → T10`, `loom_ring_mcp`, `-7..+8°`): **`26.67, 26.78, 26.91, 27.12 mm`** (add clamped ends)
     * `B5-S2` (`T13 → T14`, `loom_little_mcp`, `-3..+16°`): **`26.56, 26.71, 26.89, 27.12 mm`** (add clamped ends)
   * **Direct bench verification (`little` sample first — do NOT assume `±0.10 mm` from 3D printing alone):** Build **one `little_spread` (`B5-S2`) sample bundle first** (tightest short-cut margin). Mark both clamped strip edges on each of the 4 wires and verify straight mark-to-mark length directly with `0.02 mm`-resolution calipers / steel datum gauge + magnifier (FDM-printed fixtures alone cannot guarantee `±0.10 mm` without direct metrology). Clamp at the drawn ends, hold at `-3°` and `+16°`, and verify bend radius (`8.6 mm` computed at `-3°`) and rear reach (`11.15 mm` computed at `+16°`).

### Dynamic Spans (Moving Inter-Joint Crossings — Cyclic Flex, Reverse Bend & Twist)

| Span | Lane / Digit | Endpoints | Ordered Axes | CAD Length Min–Max (mm) | Study Allowance (mm) | Route Slack / Skew / Cut Rule | Min `R_c` (mm) @ Angle |
|---|---|---|---|---:|---:|---|---:|
| `B1-S2` | `B1` thumb | `T17 → T18` | `17:thumb_opposition → 18:thumb_cmc` | 31.85–32.92 | 80 | `4.00 mm` / `-0.02 mm/mm` | **6.25** @ `-20.0°` (`2.5°` conv.; `OUTER_X` FAIL) |
| `B1-S3` | `B1` thumb | `T18 → T19` | `18:thumb_cmc → 19:thumb_mcp` | 53.28–59.35 | 80 | `20.24 mm` / `+1.32 mm/mm`; **T19 physical row reversed** (verify continuity; no vendor lead inference); cut `+0.05..+0.20 mm` on free lengths once (`nom+0.125 ± 0.075`, reject `< +0.05`); bench `≤ 12.30 mm` | **5.56** @ `+65.0°` (inside `OUTER_X` @ `-10.680 mm`) |
| `B1-S4` | `B1` thumb | `T19 → T20` | `19:thumb_mcp → 20:thumb_ip` | 29.84–34.50 | 60 | `2.15 mm` / `+1.55 mm/mm` | 7.49 @ `0.0°` |
| `B2-S2` | `B2` index | `T01 → T02` | `1:index_spread → 2:index_mcp` | 26.86–27.12 | 80 | `1.16 mm` / `+0.30 mm/mm`; **cut `±0.10 mm` on 4 unique lines** (current limits only) | 10.38 @ `-15.0°` (`OUTER_X` FAIL) |
| `B2-S3` | `B2` index | `T02 → T03` | `2:index_mcp → 3:index_pip` | 46.75–51.41 | 80 | `2.50 mm` / `+1.88 mm/mm` | 7.57 @ `95.0°` |
| `B2-S4` | `B2` index | `T03 → T04` | `3:index_pip → 4:index_dip` | 28.54–33.56 | 60 | `2.79 mm` / `+1.81 mm/mm` | 7.26 @ `110.0°` |
| `B3-S2` | `B3` middle | `T05 → T06` | `5:middle_spread → 6:middle_mcp` | 26.67–27.12 | 80 | `1.16 mm` / `+0.30 mm/mm`; **cut `±0.10 mm` on 4 unique lines** (current limits only) | 9.35 @ `-7.0°` (`OUTER_X` FAIL) |
| `B3-S3` | `B3` middle | `T06 → T07` | `6:middle_mcp → 7:middle_pip` | 50.62–55.29 | 80 | `2.50 mm` / `+1.88 mm/mm` | 7.47 @ `95.0°` |
| `B3-S4` | `B3` middle | `T07 → T08` | `7:middle_pip → 8:middle_dip` | 29.49–34.43 | 60 | `2.59 mm` / `+1.80 mm/mm` | 7.18 @ `110.0°` |
| `B4-S2` | `B4` ring | `T09 → T10` | `9:ring_spread → 10:ring_mcp` | 26.67–27.12 | 80 | `1.16 mm` / `+0.30 mm/mm`; **cut `±0.10 mm` on 4 unique lines** (current limits only) | 9.35 @ `-7.0°` (`OUTER_X` FAIL) |
| `B4-S3` | `B4` ring | `T10 → T11` | `10:ring_mcp → 11:ring_pip` | 46.46–51.12 | 80 | `2.50 mm` / `+1.88 mm/mm` | 7.58 @ `95.0°` |
| `B4-S4` | `B4` ring | `T11 → T12` | `11:ring_pip → 12:ring_dip` | 28.12–33.15 | 60 | `2.69 mm` / `+1.79 mm/mm` | 7.23 @ `110.0°` |
| `B5-S2` | `B5` little | `T13 → T14` | `13:little_spread → 14:little_mcp` | 26.56–27.12 | 80 | `1.16 mm` / `+0.30 mm/mm`; **cut `±0.10 mm` on 4 unique lines; sample little first** | 8.61 @ `-3.0°` (`OUTER_X` FAIL) |
| `B5-S3` | `B5` little | `T14 → T15` | `14:little_mcp → 15:little_pip` | 31.96–36.59 | 80 | `2.50 mm` / `+1.88 mm/mm` | 7.78 @ `95.0°` |
| `B5-S4` | `B5` little | `T15 → T16` | `15:little_pip → 16:little_dip` | 28.32–34.06 | 60 | `4.40 mm` / `+1.84 mm/mm` | **7.13** @ `0.0°` |

*Total solved in-hand length (`S1–S4`) per digit is `133.1–167.3 mm` (max `167.3 mm` on index), leaving `> 2.0×` margin beneath the `340 mm` study allowance in [harness.csv](harness.csv) before motor tails.*

### Board-Down `J6–J10` Cold Fitting & Arm-Side `Y = -25` Rules (Option C `SLOT_Y = 39.25 mm`, Unpowered)

* **Board-down `J6–J10` ordered slant (do NOT lift board `+5 mm`):** Keep the interposer bolted down on its four `M2×5` standoffs (guard OFF). Lifting the board `+5 mm` over-extends installed feeds (`+2.2` to `+4.5 mm` slack deficit). Instead, feed and mate `J6–J10` with the board down using the ordered low-slant (`45°`) approach in [qualification/loom_fit/README.md](../qualification/loom_fit/README.md) (`J8` middle first, then `J9` ring, `J7` index, `J10` little, `J6` thumb; never rotate or drag a plug through an already-mated neighbor's wires; never reverse Pin 1 `+X` on `J6–J10`). Physical cold-fit on real `DF57H-4S-1.2C` housings remains unvalidated (`HOLD`).
* **No plug-through-duct at `Y = -25 mm`:** Three loose `DF57H-4S-1.2C` plugs (`3 × 6.05 = 18.15 mm` max) exceed the `17.60 mm` wrist duct width (`X ∈ [-8.8, +8.8]`). Keep `Y = -25 mm` as free wire bundles (`J1, J3, J5` bottom tier; `J2, J4` top tier), place any arm-side connectorized endpoint **proximal to `Y = -25 mm`** outside the duct, and keep **both arm-side tiers `+Z` upright with Pin 1 (`SUPPLY`) at `-X`** (matching `J1–J5`, zero 180° roll/reversal).

---

## 3. Near-PETG Cheek Soldering, Thermal Protection & Assembly Order (7 Validated Drives)

Exact B-Rep clearance checks on the integrated `p58` mechanism (`412` neutral parts, `15` PETG parts) independently validated the adversarial review finding: **seven PIP/DIP drives sit `3.60 mm` from their rear contact pads to an adjacent PETG cheek** (`little_dip` is `5.50 mm`; all other 12 drives are `6.93–40.95 mm` from PETG):

| Lane | Tap | Logical ID | Drive | Pad-Edge / Pad-Center to PETG (mm) | Adjacent PETG Cheek |
|---|---|---:|---|---:|---|
| `B2` | `T03` | 3 | `index_pip` | **3.10 / 3.60** | `index_mcp_cheek` |
| `B2` | `T04` | 4 | `index_dip` | **3.10 / 3.60** | `index_pip_cheek` |
| `B3` | `T07` | 7 | `middle_pip` | **3.10 / 3.60** | `middle_mcp_cheek` |
| `B3` | `T08` | 8 | `middle_dip` | **3.10 / 3.60** | `middle_pip_cheek` |
| `B4` | `T11` | 11 | `ring_pip` | **3.10 / 3.60** | `ring_mcp_cheek` |
| `B4` | `T12` | 12 | `ring_dip` | **3.10 / 3.60** | `ring_pip_cheek` |
| `B5` | `T15` | 15 | `little_pip` | **3.10 / 3.60** | `little_mcp_cheek` |

*(8th cheek drive `little_dip → little_pip_cheek` is `5.00 mm` pad-edge / `5.50 mm` pad-center due to `cheeks29`'s spine relief; all other 12 drives are `6.44–32.13 mm` edge / `6.94–32.63 mm` center from PETG. Pad diameter `1.00 mm`, `r = 0.50 mm`.)*

*Motor pinout, rear termination process, and tightening torques remain **unverified**; no energization, hot-tool/soldering, or tightening prescription is issued here. Mechanical order below is verified unpowered in [verification/lead_exit](../verification/lead_exit/README.md) (`lead-exit80`) and matched in [verification/assembly/SEQUENCE.md](../verification/assembly/SEQUENCE.md):*

* **Envelope gate (`1.70 mm` rear exit & `R ≤ 7.95 mm`):** Confirm one unpowered J1506 sample against `qualification/slim` `tail_gauge` (`≤ 1.70 mm` axial) and `PASS_R ≤ 7.95 mm` radial before any cheek/loom work. A radial boot at `R = 8.80 mm` (`> GAP 8.40 mm`) snags **8/8 cheeks**; an axial exit exceeding `1.70 mm` (`3.15 mm` placeholder) clears A4 radially (`+0.40 mm`) but fails the `1.70 mm` rear-tail envelope.
* **Forward A4 (`-X → +X` slide) & B1–B2 / B3–B4 order:**
  * **Never route inter-joint looms before A4:** Fitting cheeks over as-routed / undressed `loom_*` (`X = -10.365 mm`) causes **8/8 hard collisions** (`loom_*` crosses `18%–61%` of the cheek Y footprint).
  * **Conditionally supported pre-attached pigtail path (before B1–B2):** If a confirmed J1506 carries off-hand pigtails within `R ≤ 7.95 mm` and `≤ 1.70 mm` axial, dress the free un-anchored 4×Ø0.63 pigtail **axially `-X` inside `R = 8.40 mm`** OR **distally `+Y` past the open C-end of the cheek** (`R_bend ≥ 6.5 mm`, light tape holdback, `0.000 mm³` collision on 8/8 cheeks, `0.59 mm` gap to pigtail / `0.39–0.40 mm` to `tap_*`/stator), install A4 cheek + 2× `M1.6×4` (`Wiha 26704 Ø2.50 mm`), then chain **B1–B2** and lay in / route **B3–B4** from `-X`.
* **Reverse disassembly & service (release one end BEFORE withdrawing cheek):**
  * On an assembled removed digit (`S1`), routed looms block **24 screws** (`8/8` `*_cheek_screw_2` at `r = 0.000–0.748 mm < 1.25 mm` + `16` ear screws). A `~2 mm` lateral nudge (`ΔL ≈ 0.15–0.28 mm`) admits the `Ø2.50 mm` driver, **but withdrawing the `7.75 mm` thick cheek (`8.55 mm` `-X` lift) requires `2.77–4.81 mm` `ΔL` vs `2.23–4.27 mm` slack**: **7/8 cheeks hard-lock** (worst deficit `+1.94 mm` on `little_mcp_cheek`), and the **8th (`middle_pip_cheek`, `0.06 mm` nominal margin)** has zero tolerance for shrink/trim error.
  * **Mandatory service rule:** **Release/detach one end of the inter-joint loom BEFORE withdrawing the cheek along `-X`** (or unclip the upstream feed at `J6–J10` with guard OFF). For hidden-motor removal (`Ø21.5 mm` ears `> Ø16.1 mm` seat bore), a continuous inter-joint loom cannot pass through the seat bore unless one end is detached (or per-motor connectors fitting inside `R ≤ 7.95 mm` and `≤ 1.70 mm` axial are later validated on a physical sample).
* **Unpowered work-cell dry-run:** Rehearse forward A4 dress (`NC1` undressed snag vs dressed `-X`/`+Y`) and reverse slack-lock (`NC5`) unpowered on scrap Kobra X PETG `little_mcp_cheek` + `index_mcp_cheek` with `tail_gauge`, `plug_dummy_1..5` (4×Ø0.63 scrap wire), and `Wiha 26704` (`Ø2.50 mm`) vs `MISUMI CMM-4` (`Ø3.00 mm`, must fail `NC4`).

---

## 4. What Real One-Actuator Validation Resolves

Characterizing **one physical Mosrac J1506 sample** on a restrained bench fixture with a detached direct harness (Stage 2 in [qualification.md](qualification.md)) resolves the exact open gates that currently block PCB release, loom cutting, and multi-motor purchasing:

1. **Rear termination & pinout (unpowered first; STOP/HOLD pending `Q6`):** Visual inspection of rear pad/connector geometry and `1.70 mm` Slim tail clearance first; hold all unknown-motor pad/row/chassis electrical tests until written supplier pinout/ESD constraints (`Q6`) and a supplier-approved unpowered method are in hand (no energization; keep off-board empty-cable/PCB continuity distinct).
2. **Mechanical interface (unpowered; HOLD pin/thread insertion pending `Q9`):** `2.20 mm MAX` on `SUS304` is a conservative max screw engagement design limit with unknown minimum (vendor STEP holes run open-through `2.40 mm` with no floor); hold pin/thread entry until written `Q9` clarification and a supplier-approved capped method, alongside ear seating and supplier-approved unpowered breakaway checks.
3. **DC supply vs. phase current & power budget:** Whether published `1.5 A` is DC bus or motor phase current; actual idle, rated, peak, startup, and stall DC waveforms; and whether 4 axes per digit stay inside the `0.8 A` study screen / `1.5 A/pin` DF57 ceiling or require a heavier/detached harness.
4. **Regeneration vs. `29 V` UL cap:** Measured backdrive and braking energy return per axis to size per-branch load-side clamping safely below Hirose's binding `29 V AC/DC` UL limit.
5. **Thermal behavior vs. `+75 °C` UL cap:** Measured winding/case heating and cooling constants to replace the `10–75 K/W` sensitivity endpoints and confirm enclosed-palm connector temperatures stay `≤ 75 °C` (incl. self-heating).
6. **RS-485 protocol & bus feasibility:** Physical framing, baud rate, addressing/persistence, turnaround latency, built-in termination/bias, disabled-boot behavior, independent watchdog timeout, and whether 4 drives share one half-duplex lane at the target update rate.
