# Adopted Plate (`base110` / `3762478c`) 4-Wire Guide Proposal Verification (`ADOPTED_PLATE.md`)

**Status:** Guides are **proposals only and NOT part of the assembly**. Measurements below are **historic pre-C provenance against the archived 446-part Plate assembly (`base110` / `3762478c`, `34` Plate parts)**. Current Option C Plate is **`443 = 412` bare + `31` covers** (`28` digit covers, `5` MCP palmar clamps; `3` cosmetic `plate_{index,middle,ring}_pip_clamp` pads retired). On live Option C `wire211` (`fit218`), closest Plate cover to any wire in all 12 named poses is `0.75 mm`, `J9` ring clears `plate_palm` by `1.13 mm` seated / `0.30 mm` slide, `6/15` rear-plane (`-10.85 mm`) excursions remain unresolved (no waiver), and `plate_{index,middle,ring}_dip_cup` overlap their own spread wires at extreme curl (gated by `curl_gap ≥ 1.7`). Re-verify these MCP-crossing guide proposals on Option C before any adoption. No baseline hardware, wiring, or drive files were modified.

## Adopted Plate Provenance (`209bc2f556ba641aa6f8a35221a7833afdde3462`)
- `slim/mechanical.py`: `aebdc4ce69336ce1`
- `slim/mechanical_digits.py`: `61c693c0766720f4` (updated from superseded `base100` `302096f85ec0f554`)
- `slim/mechanical_palm.py`: `3e55b5ab6cc0dcf5` (palm shield `f4f5a7533e`)
- `slim/mechanical_shell.py`: `4c12fca7c1a7b532` (updated from superseded `base100` `f6edbd5783ddc43e`)
- `plate_thumb_ip_shell`: verified **`TPU 95A, soft warm white`** and kept as an active clearance body (`34` total Plate parts in the historical `base110` snapshot; `31` expected post-C after retiring the 3 PIP clamps).
- **Thumb MCP-to-PIP:** Absent / N/A (thumb chain is `opposition → cmc → mcp → ip`; no `thumb_pip`).

## Full 4-MCP 3D Results vs NEW Adopted Plate (Converged `iters=300, tol=1e-5`, `+0.20 mm` Buckling Kick, Physical Cheek `-9.500 mm` Only)

| Proposal | Crossing | `nominal` Cheek / NEW Plate (mm) | `alt ±0.10` Cheek / NEW Plate (mm) | `-X` Cover Relief Needed | Inter-strand Slip (`0→95°`) |
|---|---|---:|---:|---:|---:|
| **`continuous_seamless_50um`** (`0.05 mm` PTFE, `total_X = 0.77 mm`) | `index_mcp` | **`+0.4799` / `+0.8243`** (`@95°`) | **`+0.4799` / `+0.8405`** (`@95°`) | **`0.00 mm` (None)** | `2.86 mm` |
| **`continuous_seamless_50um`** | `middle_mcp` | **`+0.4792` / `+0.7487`** (`@95°`) | **`+0.4757` / `+0.7586`** (`@95°`) | **`0.00 mm` (None)** | `2.90 mm` |
| **`continuous_seamless_50um`** | `ring_mcp` | **`+0.4799` / `+0.8320`** (`@95°`) | **`+0.4799` / `+0.8479`** (`@95°`) | **`0.00 mm` (None)** | `2.86 mm` |
| **`continuous_seamless_50um`** | `little_mcp` | **`+0.4799` / `+1.7007`** (`@0°`) | **`+0.4800` / `+1.7849`** (`@0°`) | **`0.00 mm` (None)** | `2.65 mm` |
| `three_zone_seamless_50um` (`3 × 5.1 mm`, `0.77 mm`) | `index/mid/ring` | `0.250–0.264` (FAILS kick!) / `+0.741–0.823` | `0.258–0.320` (FAILS kick!) / `+0.780–0.941` | `0.00 mm` (None) | `2.86–2.90 mm` |
| `three_zone_seamless_50um` | `little_mcp` | `+0.4799` / `+1.7008` | `+0.4800` / `+1.7848` | `0.00 mm` (None) | `2.65 mm` |
| `prior_lap_sleeve_870um` (`0.06 mm + lap`, `0.87 mm`) | all 4 MCPs | `+0.459–0.460` / `+0.734–1.685` | `+0.457–0.460` / `+0.744–1.768` | `0.00 mm` (None) | `2.65–2.90 mm` |

## Actionable Fit vs Ideal & Worst
- **NEW Adopted Plate eliminates the `base100` cover clash completely:** Even under the worst kicked `alt ±0.10 mm` state at `95°`, `continuous_seamless_50um` clears `plate_middle_mcp_back` by **`+0.7487 mm`** (`+0.7336 mm` even for the thicker `0.87 mm` lap sleeve, up from `0.0000 mm` clash on the superseded `base100` Plate). **Zero `-X` cover relief is needed.**
- **Best proposal (ideal vs worst):** **`continuous_seamless_50um`** (`50 μm` seamless extruded PTFE tube, `total_X = 0.77 mm`, `s ∈ [0.15, 0.85]`, captive sliding between tap clamps):
  - **Ideal (`nominal`, `0..95°`):** cheek `+0.479–0.480 mm`, Plate `+0.749–1.701 mm`, fasteners/metal clear.
  - **Worst (`alt ±0.10 mm` + `+0.20 mm` kick, `0..95°`):** cheek **`+0.4757 mm`** (`middle_mcp @ 95°`), Plate **`+0.7586 mm`** (`plate_middle_mcp_back @ 95°`).
- **Why `three_zone_seamless_50um` is secondary:** Although it clears the new Plate (`+0.741–1.785 mm`), its open windows between bands still buckle under a `+0.20 mm` kick (`0.250–0.320 mm < 0.40 mm` on index/middle/ring).

## Limitations & Cold Bench Checks
- Unmodeled: sleeve-to-jacket friction during the `2.65–2.90 mm` longitudinal slip, lateral Y–Z lumen constriction (the free ribbon fans to `wYZ ~ 6.6–9.0 mm` in the un-constricted kicked model; a real `~3.5–4.5 mm` flat PTFE tube must be bench-tested cold to confirm it neither pinches strands nor induces internal wire riding), jacket creep, and flex life.
- `alt ±0.20 mm` cut mismatch still fails closed (`< 0.40 mm`) under a `+0.20 mm` kick as proven in `wire-guide97` and `sleeve103`.
