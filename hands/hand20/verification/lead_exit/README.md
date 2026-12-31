# `verification.lead_exit` — A4 Cheek vs. Pre-Attached Lead Exit & Reverse Service CAD Verifier

First-party portable CAD verifier for evaluating the `electronics/wiring_schedule.md` §3 off-hand lead-attachment order on the 412-part HAND20 Slim mechanism (`master58` / `base78` `a45dd2f9`, `poses62`). Zero host or local paths embedded.

## Scope & Non-Assumptions
- **Unpowered mechanical CAD spatial study only.** No hot-tool instruction, energization, abrasive action, or production release claims.
- **Explicitly labeled placeholders:** Mosrac J1506 rear pinout and external lead-exit geometry remain **unverified** pending one-sample physical inspection. `tap_*` (`0.50 mm` foil + `0.75 mm` clamp within `PASS_R = 7.95 mm`), `P1` (`3.15 mm` axial growth within `R <= 7.95 mm`), and `P2` (`R = 8.80 mm` radial boot overshoot) are explicitly labeled placeholders.

- **Bend radii are readings, not limits.** The report recomputes the released route's tightest radii under `released_bend_radii`. The binding fixed radius is the stored-node value, not the larger header-fan value in `slim/wiring/summary.json`. They do not change any collision or service verdict. `test_bend_radii.py` checks them against `electronics/fabricator_schedule.csv` and a wire of known radius.

## Portable CLI Usage (Single-Threaded via `one_thread.py`)
```bash
PYTHONPATH="<lead-exit80-root>/hand20" python "<ops-root>/cap/one_thread.py" \
  -m verification.lead_exit.analyze \
  --mechanism-dir "<mechanism-412-dir>" \
  --hand20-dir "<base78-hand20-dir>" \
  --out-dir "<lead-exit80-root>/out"

PYTHONPATH="<lead-exit80-root>/hand20" python "<ops-root>/cap/one_thread.py" \
  -m verification.lead_exit.graphics \
  --report "<lead-exit80-root>/out/lead_exit_report.json" \
  --out-dir "<lead-exit80-root>/out"
```
