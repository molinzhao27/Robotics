# HAND20 FEA A/B Evaluation — `blend30` Palmar R0.3 Runout Blend (`24b5b62c`) vs `mech29` (`4b840fff`)

**Integration disposition: This A/B study rejected the `blend30` (`24b5b62c`) change in favor of profile A (`mech29` / `FEA28` baseline); `slim/links.py` and approved print profiles are unchanged.**  
**Recommendation: REJECT `blend30` (`24b5b62c`) as currently implemented; RETAIN `mech29` (`4b840fff`) / `FEA28` baseline until the palmar runout is redesigned.**  
Date: 2026-12-30. Units: **mm, N, MPa**. Sizing study only (not a strength certification).

## Why `blend30` Fails the A/B Check

1. **Exact geometry confirmed:** `slim/links.py` (`24b5b62c5b4aead18d915c7b1efa546700d1a0e03a1c19da48279e680e71ec89`, commit `85c287e6`) adds `ARM_END_FILLET = 0.30` on the overhanging palmar strip-end edge `(X = 9.95, Z = zmin)` of the 4 MCP (17-4PH H900) + 4 PIP (7075-T651) links (`+0.0067 mm³` on `middle_mcp`, `+0.0071 mm³` on `middle_pip`; `middle_spread` `1475.1374 mm³` unchanged).
2. **New geometric pinch & unblended sliver:** Because the R0.3 runout cylinder spans only `X ∈ [9.65, 9.95]` while the R0.5 arm fillet spans `X ∈ [9.45, 9.95]`, the two concave cylinders meet along a **sharp non-tangent crease** at **`[9.71, 8.43, -5.85]`** (`middle_mcp`) / **`[9.72, 8.42, -4.34]`** (`middle_pip`) and leave a **`0.0027 mm²` unblended flat end-cap sliver** (`X ∈ [9.45, 9.65]`, `Y ∈ [8.458, 8.500]`, `Z = -5.842`).
3. **3D FEA peak stress gets WORSE on `middle_mcp` at every mesh level** (and barely moves on `middle_pip`):

| Link & Load (10 N side) | `h` / `h_end` (mm) | A (`mech29` `4b840fff`) palmar end (MPa) | B (`blend30` `24b5b62c`) palmar end (MPa) | Delta B vs A | Interior R0.5 arm (A / B, MPa) | Land R0.3 (A / B, MPa) |
|---|---:|---:|---:|---:|---:|---:|
| `middle_mcp` (H900) | 0.15 / 0.090 | 786.6 `@[9.83,8.32,-5.84]` | **843.0** `@[9.72,8.42,-5.85]` | **+7.2%** | 616.6 / 619.0 | 628.0 / 618.6 |
| `middle_mcp` (H900) | 0.10 / 0.060 | 806.1 `@[9.83,8.33,-5.79]` | **827.3** `@[9.72,8.42,-5.85]` | **+2.6%** | 612.4 / 617.5 | 651.1 / 644.0 |
| `middle_mcp` (H900) | 0.08 / 0.048 | 834.8 `@[9.94,8.28,-5.84]` | **850.3** `@[9.71,8.43,-5.85]` | **+1.8%** | 616.4 / 629.2 | 647.7 / 649.2 |
| `middle_pip` (7075) | 0.15 / 0.090 | 414.2 `@[9.92,8.25,-4.33]` | 413.9 `@[9.72,8.42,-4.34]` | −0.1% | 290.4 / 312.3 | 352.2 / 330.1 |
| `middle_pip` (7075) | 0.10 / 0.060 | 421.7 `@[9.93,8.24,-4.33]` | 412.2 `@[9.72,8.42,-4.34]` | −2.3% | 305.6 / 309.8 | 346.8 / 346.5 |

* **Independent CalculiX 2.24 verification (`blend30` `middle_mcp`, `h = 0.15`, clamped land, 10 N side, 274k DOFs):** Confirms `arm_fillet` peak **`857.35` vs `857.34 MPa`** (`0.0007%` agreement; `1.00e-6` displacement L2 difference) — **+5.3% higher** than `mech29` (`814.3 MPa`).
* **Preloaded contact (`blend30` `middle_mcp`, 7 N side, 150 N preload):** `arm_raw = 553.3 MPa` (frictionless) / `553.0 MPa` (tied, `μ_req = 0.090`, max screw `157.1 / 149.5 N`), still ~135 MPa above the `418 MPa` interior R0.5 arm fillet.
* **Manufacturability:** A Ø0.6 mm ball endmill cannot cut the sharp concave-on-concave internal cusp at `[9.71, 8.43, -5.85]` or the `0.042 mm` flat triangular sliver as modeled in CAD.

## Actionable Options for Mechanical Lead

1. **Retain `mech29` (`4b840fff`)** for now (`engineering/fea` in `mech29` / `fea-delivery24` remains valid and untouched); call out a smooth ball-mill runout on the drawing if freezing immediately.
2. **If fixing in CAD:** Eliminate the sharp R0.3/R0.5 mismatch by either **(a)** tapering the R0.5 arm-fillet prism smoothly to `R → 0` over `1.0–1.5 mm` in `Z` (or using a full `R ≥ 0.50` spherical/variable-radius runout so no flat end-cap sliver remains), or **(b)** adding a `R1.0–R1.5` Y-Z fillet where the cheek relief meets `Y = 8.50` and sweeping the R0.5 arm fillet continuously around that corner.

Full numerical evidence is in [ab_blend30_results.json](ab_blend30_results.json). Heavy meshes and solver outputs are kept on bulk storage outside this directory.
