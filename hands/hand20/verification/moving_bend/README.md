# `verification/moving_bend`

Independent geometric bend-radius verification for the 15 dynamic inter-actuator flex crossings (60 wires) using the real production `slim.electronics.wire_path(pts, moving=True, step=...)` pipeline.

## Scope & Guarantees
- Evaluates every stored travel angle and midpoint across all 15 crossings (`387` shapes) at `step = 2.6, 1.3, 0.65 mm`, all 14 named `p58` poses (`2.6, 1.3, 0.65 mm`), and all 44 staged `slim.reach` motions.
- Reports both **centerline** and **cautious inner** bend radii (`R_inner = R_centerline - OD/2`, `OD = 0.63 mm`), straight-tail checks (`Geom_Line` at both ends), and $G^1$ tangency.
- Retains the legacy `~4.05 mm` tail-overshoot check (`wire_path(pts, moving=False)` / `_arcs`) on `thumb_cmc @ 65°` as an **explicit negative control**.
- Flags stored solver residuals in `slim/wiring/summary.json` exceeding the `1e-5` target (notably `thumb_cmc` at `0.1612`, `thumb_opposition` at `0.0219`, `little_mcp` at `0.0219`).
- **No threshold relaxation and no supplier-rating, fatigue, or bearing claims.** `4× OD` (`2.52 mm` inner / `2.835 mm` centerline) is our own provisional static screen only.

## Usage
```bash
pytest -v verification/moving_bend/test_moving_bend.py
python -m verification.moving_bend.moving_bend_audit \
  --summary-json slim/wiring/summary.json \
  --out-dir /path/to/out
```

Generated reports (`moving_bend_report.json`, CSVs) belong in an external output directory, not committed inside `verification/moving_bend/`.
