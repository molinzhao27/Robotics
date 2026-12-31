# HAND20 Slim Distal Pad Indentation & Contact-Stack Study (`verification.pad_contact`)

Purely geometric, rerunnable engineering study quantifying how elastic
indentation at the palmar pad, tip edge, and lateral pinch flanks shifts
**useful soft-only contact** vs **hard backing**, **nail/rim contact**, and
**simultaneous neighboring-metal contact**, directly from validated mechanical
STL layers.

## Scope & Honest Limitations
- **Zero material/force assumptions:** Elastomer modulus, Shore hardness curves,
  friction, bond strength, and contact forces are **not** assumed or inferred.
- **Geometric upper-bound areas:** Platen slice footprints (`A_soft(δ)`) measure
  exact geometric intersection area at indentation `δ` (distinguishing solid wall
  ring area from outer contour footprint); real elastomer sink-in/bulging shifts
  exact area and requires physical coupon testing.
- **Active ingredients modeled geometrically:** Soft wall thickness, internal
  hollow seating gap (`0.10–0.15 mm` inside `plate_*_dip_cup` to hidden
  `*_dip_tip` backing — never mistaken for open free space), direct bond
  (`0.00 mm` gap on `thumb_ip_pad` to `thumb_ip_tip`), nail/shell overhangs, and
  distal-pad vs global-link metal root contact.

## Rerun Command (For Opus Mechanical Full Export)
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 TBB_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
CUDA_VISIBLE_DEVICES="" DISPLAY="" MPLBACKEND=Agg PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH=<HAND20_ROOT> \
taskset -c 4 nice -n 15 timeout -k 20 180 \
  <PYTHON> -m verification.pad_contact \
  --export-dir <MECHANICAL_EXPORT_DIR> \
  --out <OUT_DIR>
```

Run tests:
```bash
HAND20_MECHANICAL_EXPORT=<MECHANICAL_EXPORT_DIR> PYTHONPATH=<HAND20_ROOT> \
  <PYTHON> -m pytest <HAND20_ROOT>/verification/pad_contact/test_pad_contact.py -v
```
