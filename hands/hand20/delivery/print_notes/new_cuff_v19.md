# Open-Collar Unpowered Bench Trial (v19)

> **Scope & Holds:** Optional, completely separate unpowered PETG cold-fit bench trial. **No clinical, strength, load, or real-fit acceptance is claimed.** Offline Kobra X slicing is not physical proof. Keep strictly separate from the 23-part passive hand and powered Slim kits.

## Three Matched Projects (`0.16 mm` PETG, Support-Free — Total `23.11 g`, `84m 54s`)

Print strictly in this order (all geometry-only `.3mf`, blank `plater_name`, zero G-code, stock Kobra X PETG preset caution: `75 °C` bed vs `60–70 °C` spec):

| Order | Project | Source Review | Mass | Time | Brim / Walls / Infill |
|---:|---|---|---:|---:|---|
| 1 *(first)* | `cuff-release93-groove-gauge_PETG_L0.16.3mf` (`9b6d44c9…`) | `print-review109` | `3.31 g` | `17m 51s` | no brim / 3 walls / 25 % gyroid |
| 2 | `cuff-release93-glove-collar_PETG_L0.16.3mf` (`d583271a…`) | `print-review109` | `2.03 g` | `11m 11s` | 4 mm outer brim / 3 walls / 100 % solid |
| 3 | `cuff109-wrist-stub-v2_PETG_L0.16.3mf` (`60e40515…`) | `print-review111` | `17.77 g` | `55m 52s` | no brim / 4 walls / 20 % gyroid |

*(Obsolete failed `wrist_stub` `852300790f88` from `print-review109` is rejected and excluded.)*

## Bench Checks & Explicit Limitations
- **Gauge first:** Print `groove_gauge` first and verify the `1.40 / 1.55 / 1.70 mm` stepped groove roofs before printing the collar and stub.
- **Latch gap can fuse (`0.25–0.30 mm`):** The `glove_collar` latch/hook split gap is very tight for a `0.4 mm` PETG nozzle and may lightly tack or fuse — **dry-test opening and closing by hand** before mounting on the stub.
- **`1.5 mm` rod check on stub groove:** Gauge the `wrist_stub` groove (`z = 16.36 mm` roof) with a **`1.5 mm` cord-diameter rod** before testing (minor `~0.1–0.2 mm` PETG roof sag is possible).
- **Fastener heads:** Check `M2×6` screw heads and through-holes (`2.238 mm` sliced) dry; do not apply heat on the hand or heat-press onto PETG.
- **Cold fit, collar-opening only:** This truncated stub **only tests opening/closing the collar** — it **cannot test donning over the palm or real sliding** past the rest of the hand.
