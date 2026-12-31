# `verification.contour_fork` — Reconciled 399-Body Audit (`contour-final95`)

Portable independent verification module and `pytest` suite reconciling the active Contour `fork_revision` geometry (`opus-fork/out`) with the corrected final BOM & name map (`fork-bom90/out`). Zero host/local paths or cache dependencies embedded; zero threshold loosening.

## Portable CLI Usage (Single-Threaded via `one_thread.py`)
```bash
PYTHONPATH="<contour-final95-root>/hand20" python "<ops-root>/cap/one_thread.py" \
  -m verification.contour_fork.audit \
  --fork-out-dir "<opus-fork-out>" \
  --bom-dir "<fork-bom90-out>" \
  --base-dedup-dir "<dedup50-out>" \
  --hand20-dir "<base95-hand20>" \
  --out-dir "<contour-final95-root>/out" \
  --pinch68-json "<pinch68-audit-json>"

CONTOUR_FORK_REPORT="<contour-final95-root>/out/contour_final95_audit.json" \
  pytest -q "<contour-final95-root>/hand20/verification/contour_fork/test_contour_fork.py"
```
