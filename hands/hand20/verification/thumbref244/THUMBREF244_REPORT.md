# `thumbref244` — Authoritative Palm-Frame Thumb Orthogonality: Wuji Hand 2.3 vs. HAND20 `base243`

**Scope:** Read-only kinematic measurement only (no CAD edits, no new pose solves, no re-exports, zero host paths in `out/`).
**Sources:**
- Wuji Hand 2.3 Right Bare MJCF (`right.xml`, `SHA-256 = 39a2638059b080032af7ba5a84f160f8248ee1a5e1af84027a5814a9bec7ee9c`, pinned commit `21af8a041ede95e8e8c9993db85a2dd7c4646e72`).
- HAND20 Option C `base243` (`86c8548225d6f5469b25701ae948d20361b9ef9e`, `skeleton_sha256 = f9616ce1e251fa4a9aa0031e20a7f38ea7aada0e6f0078b140545b7b53d2eaab`).

## 1. Matching Anatomical Palm Frame (Not Raw World Axes)
- **`u_ulnar`:** `index_knuckle -> little_knuckle` (in finger-base plane).
- **`u_dist`:** Mean neutral `index/middle/ring` proximal-to-PIP direction orthogonalized to `u_ulnar` (agrees with wrist-to-knuckle midpoint within `0.82°` on Wuji and `0.99°` on HAND20).
- **`u_palmar`:** Normal to `(u_ulnar, u_dist)`, sign-verified so `+45°` index MCP flexion moves index PIP toward `+u_palmar` (`dot = +0.916` Wuji, `+0.922` HAND20). **Positive angle/depth = palmar (grasping side); negative = dorsal.**
- **Finger-base plane origin:** `0.5 * (P_index_knuckle + P_little_knuckle)`.

## 2. Short Comparison Table (Out-of-Plane Segments vs. Flexion Hinge Axes vs. Depth)

| Model & Pose | Mount `J0→J1` OOP (°) | `CMC→MCP` OOP (°) | `MCP→IP` OOP (°) | `CMC_flex` vs `Idx_flex` (°) | `MCP/IP_flex` vs `Idx_flex` (°) | `Axis0` to Palm Normal (°) | Root / MCP Depth (mm, +palmar) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Wuji 2.3 `q=0`** | **`+19.8°`** | **`+10.0°`** | **`+5.6°`** | **`88.1°`** | **`69.9°`** | **`66.4°`** | **`+8.8 / +19.5`** |
| **Wuji 2.3 `flex=+45°, abd=-45°`** | `+57.7°` | **`+67.5°`** | **`+62.7°`** | `88.1°` | `64.0°` | `66.4°` | `+8.8 / +51.3` |
| **Wuji 2.3 `flex=+60°, abd=-60°`** | `+65.8°` | **`+86.5°`** | **`+81.8°`** | `88.1°` | `60.4°` | `66.4°` | `+8.8 / +54.7` |
| **HAND20 `base243` `q=0` (`neutral`)** | **`+23.8°`** | **`+2.3°`** | **`+2.3°`** | **`44.0°`** | **`60.5°`** | **`17.5°`** | **`+4.7 / +16.1`** |
| **HAND20 `base243` `pinch_index`** | `+34.4°` | **`+19.8°`** | **`+20.1°`** | `15.9°` | **`54.4°`** | `17.5°` | `+4.7 / +27.6` |
| **HAND20 `base243` `pinch_little`** | `+40.0°` | `+28.9°` | `+34.0°` | `35.5°` | `51.9°` | `17.5°` | `+4.7 / +33.1` |

*(Relative joint order — **Wuji 2.3**: `cmc_flex (X, [-68,+74]) -> cmc_abd (Y, [-85,+40]) -> mcp (X) -> ip (X)` [flex-first]; **HAND20 `base243`**: `thumb_opposition (Z, [-20,+85]) -> thumb_cmc (X, [-15,+65]) -> thumb_mcp (X after fixed -70° Y-roll) -> thumb_ip (X)` [opposition-first].)*

## 3. Wuji 2.3 Active Sweep vs. Fixed Mount
- **`r_thumb_cmc_flex` sweep (`abd=0°`):** `CMC->MCP` OOP moves from `-31.8°` (`-60°`) → `+10.0°` (`0°`) → `+26.5°` (`+60°`); `MCP` flex hinge vs index flex peaks at **`87.6°`** (`+30°`).
- **`r_thumb_cmc_abd` sweep (`flex=0°`):** `CMC->MCP` OOP moves from `-12.4°` (`+39°`) → `+10.0°` (`0°`) → `+35.2°` (`-80°`); `MCP` flex hinge vs index flex peaks at **`89.9°`** (`-30°`).
- **Combined opposition (`flex=+45..+60°, abd=-45..-60°`):** Because `r_thumb_cmc_flex` (`axis0`) is tilted **`66.4°`** from palm normal (`88.1°` from index flex), combined actuation swings the thumb segments out of the palm plane to **`+67.5°..+86.5°`** (`MCP` depth `+51.3..+54.7 mm`).

## 4. Key Distinction (Hinge Axis vs. Segment) & Scope Limits
1. **At `q=0`, Wuji's thumb segments are near-planar to the palm** (`+10.0°` `CMC->MCP`, `+5.6°` `MCP->IP`, MCP depth `+19.5 mm` vs HAND20 `+16.1 mm`). What *is* already near-orthogonal at `q=0` in Wuji is the **flexion hinge orientation** (`cmc_flex = 88.1°`, `mcp/ip = 69.9°` vs index flexion) and the **base axis tilt (`66.4°` from palm normal)** — which drives the segments to `+67°..+86°` out of plane when opposed.
2. **Measured distal flexion-hinge alignment (roll):** HAND20's built-in `-70°` axial roll at `thumb_mcp` places `thumb_mcp/ip` flexion hinges at **`54.4°–60.5°`** vs index flexion (compared with Wuji's `60.4°–69.9°`). This kinematic measurement alone does **not** prove whether a fixed bracket roll change is unnecessary for grasp, reach, or packaging.
3. **Measured base-axis tilt vs. fixed out-of-plane pitch:** Wuji does not mount its thumb sticking out at `70–90°` at `q=0` (`+10.0°` `CMC->MCP`, `+5.6°` `MCP->IP`); the primary kinematic differences observed here are **base-axis tilt (`axis0` = `66.4°` vs `17.5°` from palm normal)** and **joint order (flex-first vs opposition-first)**. This read-only kinematic comparison does **not** establish that a fixed bracket pitch/roll is unnecessary, does **not** authorize or rule out CAD changes, and does **not** complete thumb opposition, reach, or grasp evaluation.
