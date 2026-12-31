# `slim.simulation.search.card_balance`

Standalone, transportable pad-first & contact-synchronized search for strict `clean_whole_pickup_full_soft` on the unmodified standing `10 × 24 × 90 mm` (`32 g`, `stand_mm = 0`) card.

- **Stage 1 (Pad-first FK/FCL/Loom):** Binary-searches the exact `10 mm` soft-pad touching pose via FCL surface nearest-points (`plate_index_dip_cup` vs `thumb_ip_pad`), centers the card symmetrically at the surface midpoint, rejects any hood-first or non-pulp-first geometry (`d_shell < 2.0 mm` or `min_non_pulp < 0.25 mm`), checks `45 mm` free linear approach, table clearance, self-clashes, and static 55-part loom clearance, and computes exact FK contact-synchronization fractions `(f_ix_touch, f_th_touch)`.
- **Stage 2 (1000 Hz MuJoCo Training + Freeze):** Runs unmodified `whole_pickup` physics with synchronized per-digit monotone closing inside `[CLOSE=0.75, PRELOAD=1.50]`, logs actual contact-time delta (`dt_contact_ms`) and closing speed delta (`dv_contact_mm_s`), trains on `nominal` + 6 `±2 mm` world offsets, and freezes the winner with a SHA-256 fingerprint.
- **Stage 3 (Disjoint Held-Out + Controls):** Evaluates 6 brand-new disjoint oblique offsets (`NEW_HELD_OUT_CARD170`), 4 mandatory controls (`held_open`, `unpowered`, `release`, `slick_mu0.08`), `half_step` (`dt=0.0005 s`), and exports a 30 fps replay JSON.

## Usage (Final-CAD Rerun)
```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 \
nice -n 15 python -m slim.simulation.search.card_balance.search \
  --plate-manifest <FINAL_CAD_MECHANICAL_MANIFEST_JSON> \
  --robust93-json <ROBUST93_SUMMARY_JSON> \
  --jobs 2 \
  --out <OUT_DIR> \
  --scratch <SCRATCH_DIR>
```
