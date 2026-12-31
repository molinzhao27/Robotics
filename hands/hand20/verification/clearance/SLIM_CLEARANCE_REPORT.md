# HAND20 Slim Bare 412-Part Mechanical & Wiring Clearance Qualification — `base95`

**Scope:** Final bare 412-part mechanism (`fingers`, `thumb`, `palm`, `drives`, `electronics`, including 57 live electronics) OCCT B-rep and staged-vs-direct qualification on `base95` (`da643744`, `poses62` with the 2 revised fist paths). **No Plate runs** (Plate study deferred until replacement Plate lands). Discrete nominal CAD geometry checks only; no hard claims on wire fatigue, dynamic whip, friction, or assembled tolerances.

---

## 1. Source Provenance & Unchanged Geometry Confirmation

- **Snapshot commit:** `da643744` (`base95`, `poses62`)
  - `slim/architecture/profile.json`: `3fdec0ce035cdc95303b262168bad637825900c30dd35bb3f21c62804488e161` (**UNCHANGED** vs `precision58`)
  - `slim/reach/results/waypoints.json`: `31b4cd2a154b0e9ce3f5da287de5a88b10314259408b0a341c6b75ed2d258f86` (**CHANGED** — 2 revised fist paths)
  - `slim/links.py`: `37832cfabc4f21163c1666b113fabc6e190fe1bbfa5881387af0237e30fe991b` (**UNCHANGED**)
  - `slim/palm.py`: `eae92437ff705726647fa5c8ad3607ea4f4d21b66edf1ded0457d0060f9cf34b` (**UNCHANGED**)
  - `slim/thumb.py`: `eee78cd630313518f26116e8dc1ac1b03476663ff2b1260f2a86078c0af762c6` (**UNCHANGED**)
  - `slim/drives.py`: `1c51624b771b71a59c751322eda80b73b784be348becb2dc121a656ac2041166` (**UNCHANGED**)
  - `slim/electronics.py`: `143d6ff393bcb5917e03eecf5998293b67374f9ffd8501fd2600c0d664625217` (**UNCHANGED**)
- **Inventory & tests:** `412` mechanism parts (`365` rigid, `46` routing, `1` soft `thumb_ip_pad`), `0` hardware mismatches, **28/28** clearance unit tests (`test_clearance.py` + `test_staged_paths.py`) and **29/29** `slim/architecture/test_profile.py` **PASS**.
- **Runtime versions (recorded in `results/final/report.json`):** Python `3.12.3`, CadQuery `2.8.0`, OCP `7.9.3.1`, NumPy `2.5.5`, python-fcl `0.7.0.11`.

---

## 2. Exact Route Digest Diff & Verification of the 2 Revised Fist Routes (`results/final/route_digests.json`)

Comparing all 88 directed staged routes and 44 direct routes against `precision58`:
- **Unchanged:** `84/88` directed staged routes (`42/44` stored) and `44/44` direct routes have identical `route_sha256` and unchanged nominal bounds.
- **Changed (`4/88` directed staged routes = 2 revised fist paths, forward & reverse):**

| Route ID | Waypoints | Legs / Samples | Surrogate Warnings | Min Non-Adj Rigid (mm) | Min Moving Wire-on-Wire (mm) | Min Moving Wiring-vs-Solid (mm) | Verdict |
|---|---|---:|---:|---:|---:|---:|---|
| `rest>fist` | `rest -> via1(0.71887) -> fist` | 2 / 9 | **0** | **1.5405** (`via1->fist@1.00`) | **0.5201** | **0.4943** | **PASS** |
| `fist>rest` | exact reverse | 2 / 9 | **0** | **1.5405** (`fist->via1@0.00`) | **0.5201** | **0.4943** | **PASS** |
| `contact_index>fist` | `contact_index -> pregrasp_index -> via1(0.3307) -> via2(0.91957) -> fist` | 4 / 17 | **0** | **1.5405** (`via2->fist@1.00`) | **0.8924** | **0.4991** | **PASS** |
| `fist>contact_index` | exact reverse | 4 / 17 | **0** | **1.5405** (`fist->via2@0.00`) | **0.8924** | **0.4991** | **PASS** |

- **Exact 412-part OCCT B-rep on all 3 revised intermediate waypoints (`results/revised_fist_brep/report.json`):** `rf_via1`, `cf_via1`, `cf_via2` (`2,930` unique exact checks): **`hard = 0`, `error = 0`, `hardware_mismatches = 0`, `warnings = 0`** (`2,071 clear`, `713 info`, `146 review` — all fixed palm-duct/route-terminal/soft-pad only; zero moving wire `< 0.40 mm`).

---

## 3. Full 412-Part Bare Qualification Summary (`results/final/report.json`)

- **All 12 Named Poses (`results/final/brep_named_all/report.json`, `8,216` exact OCCT checks):** **`hard = 0`, `error = 0`, `hardware_mismatches = 0`, `spread_warnings = 0`, `coupled_warnings = 0`**, exact `moving_rigid` `[0.400, 0.400] mm` in every pose, `0` moving wire `< 0.40 mm`. All 57 unique `review` pairs (`findings_summary.json`) are fixed palm-duct/saddle/bundle clearances (16), minor `route_terminal` end-cap overlaps (33, `2e-6..0.0426 mm³`), 3 `route_disconnect ~1e-5 mm`, 1 `trace_overlap`, 1 intentional `0.50 mm` tie-slot clearance, and 3 `thumb_ip_pad` soft same-link fits.
- **5 Priority Staged/Hook Poses (`results/final/brep_staged_priority/report.json`, `4,157` exact OCCT checks):** **`hard = 0`, `error = 0`, `hardware_mismatches = 0`, `warnings = 0`**.
- **All 88 Directed Staged (`650` unique poses) vs. 44 Direct:** Staged **0/88 fail** (`min_rigid = 1.4579 mm`, `min_ww = 0.5201 mm`, `min_wr = 0.4924 mm`; `neutral>hook` passes `2.6646 / 0.8924 / 0.4935 mm`). Direct **10/44** fail rigid `< 0.40 mm`, **23/44** trigger surrogate warnings; OCCT B-rep negative control `open:fist` (`results/final/brep_straight_control/report.json`) **FAILS as expected (exit 1, `hard = 1`, `review = 3`)**.
- **6 Fresh `base95` Bare Negative Controls (`results/negative_controls.json`, all PASS):** Ø3.04 cheek shift (`494.68 mm³`), little DIP tip shift (`10.01 mm³`, nominal `0.2000 mm`), crossing cylinders (`interior_proof`), wire-to-palm clash (`2.35 mm³`), 57-part electronics single-transform (`0.00e+00` box/vol diff across 5 poses), old thumb CMC `< 5°` rule (`2/2` old flagged vs `0/4` `base95`).

---

## 4. Reproducible Commands & Limitations

```sh
# From hand20/ with single-thread OCCT cap (one_thread.py), taskset -c 0-1, nice -n 15:
timeout 300 nice -n 15 taskset -c 0-1 "$PY" "$CAP" -m unittest -v \
  verification.clearance.test_clearance verification.clearance.test_staged_paths && \
timeout 180 nice -n 15 taskset -c 0-1 "$PY" "$CAP" -m pytest -q slim/architecture/test_profile.py && \
timeout 1500 nice -n 15 taskset -c 0-1 "$PY" "$CAP" -m verification.clearance.staged_paths \
  --mode final --jobs 2 --cache <cache>/pairs.sqlite --out <out>/final && \
timeout 300 nice -n 15 taskset -c 0-1 "$PY" "$CAP" -m verification.clearance \
  --profile slim --variant mechanism --poses-json <out>/revised_fist_poses.json \
  --pose rf_via1 --pose cf_via1 --pose cf_via2 \
  --jobs 2 --cache <cache>/pairs.sqlite --out <out>/revised_fist_brep
```

- **Limitations:** Strictly nominal CAD geometry on the bare 412-part mechanism (`continuous_proof = false`, discrete samples only). No Plate/cover parts tested here; no claims on assembled tolerances, bearing play, print/machining stackup, wire dynamic whip/friction, or bend-life fatigue.
