# `washer_fit` — 82-Solid Washed Passive Hardware CAD Verification (`passrisk117`)

Portable supplemental verification module (`audit_washer_fit.py` + `test_washer_fit.py` + `reproduce_passrisk117.sh`) checking both **head side** and **nut side** of the unpowered 23-part passive hand with:
- `17 × M3×18` (15 flexion + 2 wrist, ISO 4762 / DIN 912 full-thread)
- `5 × M3×14` (spread / opposition, ISO 4762 / DIN 912 full-thread)
- `22 × DIN 985 M3` nylon locknuts
- `15 × DIN 433 / ISO 7092 M3` small washers (`3.2 × 6 × 0.50`, ID `3.20–3.38`, OD `5.70–6.00`, `t 0.45–0.55`) under the **15 flexion socket heads ONLY** (never under nuts, none on wrist or spread).

## Reproduction (Single-Core, Timeout-Bounded)
```bash
PY=/path/to/venv/bin/python \
PASSBUILD_DIR=/path/to/passive_kit_out \
BASE110_DIR=/path/to/hand20 \
./reproduce_passrisk117.sh
```
Clean outputs are written to `out/` (`passrisk117_report.json`); bulk logs and pytest cache are kept outside `out/` in `_logs/`.

## Scope & Limitations
- Purely geometric B-Rep audit across all 44 revised `base110` routes (`924` waypoints) with exact OCCT B-Rep verification of every closest case.
- Does **not** independently verify ideal under-head fillet shape or printed counterbore shrinkage; single-joint dry-fit on one printed joint is mandatory before ordering spares or assembling the hand.
- Preserves explicit distinctions from earlier bare `16/12` 67-solid controls, the independent overtravel bench (`1× M3×16`), and the powered bill.
