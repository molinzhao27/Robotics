# Split/Open & Seamless Low-Profile Sliding Guides (`SPLIT_GUIDES.md`)

Evaluates physically constrained split/open and seamless `0.05 mm` (`2 mil`) extruded PTFE low-profile guides (`total_X = 0.77 mm`, NO `-X` lap seam, preserving all bare `Ø0.63 mm` wiring, metal, and fastener-head access) against unrestrained bare wire and the prior `0.87 mm` lap sleeve (`sleeve103`).

## Provenance of Prior Cover Clash (Superseded / Pre-Updated Plate)
- The `0.0000 mm` `plate_middle_mcp_back` clash reported in `sleeve103` occurred at **`middle_mcp = 95°`** against the **superseded pre-updated `base100` (`924bbbea`) Plate** (`slim/mechanical.py` `aebdc4ce69336ce1`, `slim/mechanical_digits.py` `302096f85ec0f554`, `slim/mechanical_palm.py` `3e55b5ab6cc0dcf5`, `slim/mechanical_shell.py` `f6edbd5783ddc43e`).
- It does **not** represent the upcoming adopted Plate design. Re-run `python -m verification.wire_guide.split_guides` once the adopted Plate lands to recheck cover clearance.

## Measured Comparison (`middle_mcp`, physical cheek `-9.500 mm` only, zero phantom wall)

| Concept | Total X (mm) | `fwd` `0→80 / 0→95°` (mm) | `bwd` `95→80 / 95→0°` (mm) | `kick95` whole / pair (mm) | 3D Cheek @ 95° | 3D Fasteners / Rigid Metal | Superseded `base100` Plate @ 95° |
|---|---:|---:|---:|---:|---:|---:|---:|
| Unrestrained bare (`nom` / `alt±0.10`) | `0.63` (`1.26` stacked) | `+0.445/+0.088` / `+0.096/0.000` | `+0.383/+0.186` / `+0.095/+0.095` | `+0.080/+0.021` / `0.000/0.000` | `0.088 / 0.000 mm` | `> 2.0 mm` | n/a |
| Prior lap sleeve (`0.06 mm + lap`, `sleeve103`) | `0.87` | `+0.460/+0.460` | `+0.460/+0.460` | `+0.490/+0.486` (`0.06` film) | `0.459 / 0.387 mm` | `> 1.38 mm` | **`0.0000 mm` CLASH** (`plate_middle_mcp_back`) |
| Dual 2-wire seamless (`pair_01` + `pair_23`, `0.05 mm`) | `0.77` | `+0.480/0.000` / `+0.480/0.000` | `+0.319/+0.125` / `+0.480/+0.286` | **`0.000/+0.004`** (FAILS!) | **`0.000 mm`** (inter-pair stack!) | `> 2.0 mm` | `+0.040 / +0.181 mm` |
| **3-zone seamless 4-wire bands (`0.05 mm`, `3 × ~6 mm`)** | **`0.77`** | **`+0.480/+0.480`** / `+0.480/+0.160` | **`+0.480/+0.480`** / `+0.480/+0.346` | `+0.013/+0.094` (open-window buckle) | **`+0.480`** / `0.353 mm` | **`> 2.0 mm` clear** | **`+0.2489` / `+0.1064 mm` CLEAR** |

## Actionable Findings, 3D Locations & Retention
1. **Dual 2-wire sleeves fail closed:** Splitting into two uncoupled 2-wire pairs lets `pair_01` ride over `pair_23` in X above `80°` (`0.000 mm` cheek contact at `95°`). All 4 strands must share one X-plane.
2. **3-zone seamless `0.05 mm` PTFE 4-wire bands (`three_zone_seamless_0.05mm`):**
   - **Passes bare mechanism & fasteners (`> 2.0 mm` clear of all cheek/rotor/ear screws and rigid metal)** through `0..80°` (`+0.480 mm` fwd/bwd for BOTH `nominal` and `alt ±0.10 mm`) and `0..95°` (`+0.480 mm` fwd/bwd for `nominal`), while **eliminating the superseded `base100` Plate clash (`0.000 → +0.2489 mm` nominal, `+0.1064 mm` `alt ±0.10`)**!
   - **Actionable 3D band locations (`middle_mcp` drive frame at `45°`, captive floating open-ended sliding between the two motor tap clamps, zero adhesives on wires):**
     - `zone_1` (`s = 0.18..0.30`, length `~6.3 mm`), `zone_2` (`s = 0.44..0.56`, length `~6.3 mm`), `zone_3` (`s = 0.70..0.82`, length `~6.3 mm`) — exact start/end coordinates in `out/split_guides_report.json`.
   - **Physical retention:** Bands are captive along the 4-wire span between the MCP and PIP tap clamps (cannot slide off either end); no fasteners, clips, or adhesives are added, preserving full screwdriver/assembly access.
   - **Honest limitation & exact local fix:** Open windows between the 3 bands still allow buckling under a `+0.20 mm` kick at `95°` (`+0.013 mm`), and `alt ±0.10` at `95°` drops to `+0.160 mm`. To achieve BOTH full `95°` kick-stability AND cover clearance without shrinking `0.63 mm` wire, use a **continuous seamless `0.05 mm` extruded PTFE tube (`total_X = 0.77 mm`, NO `-X` lap seam)** and add **`~0.25–0.35 mm` local `-X` / lateral pocket relief** on the inner face of the upcoming adopted `plate_*_mcp_back` cover at the MCP knuckle (verify once adopted Plate lands). Risk of adding a continuous sleeve: sleeve friction and lateral Y–Z constriction (`wYZ` up to `~5.1 mm` at `95°`) must be bench-checked cold for smooth `2.9 mm` longitudinal slip.

## Reproduce
```sh
timeout 360 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m verification.wire_guide.split_guides --out out/split_guides_report.json
timeout 180 nice -n 15 taskset -c 0 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 python -B -m unittest -v verification.wire_guide.test_wire_guide verification.wire_guide.test_envelope verification.wire_guide.test_split_guides
```
