# HAND20 Slim URDF Exporter & Verifier (`tools/urdf`)

Reusable URDF export, companion coupled-limit validation, and independent physics verification (`Pinocchio`, `MuJoCo`, `check_urdf`) built strictly from a validated neutral HAND20 Slim CAD export (`slim/profile.py` + `slim/loads/ledger.py`).

## What This Tool Does (and Does Not Claim)
- **True neutral CAD geometry:** Consumes a strict neutral Slim mechanism export (`manifest.json` + local STLs) verified by `slim.loads.ledger`. Refuses non-Slim, posed, diagnostic, or tampered exports.
- **Exact SI kinematics & inertia:** 20 revolute joints (`5 digits x 4`), exact joint origins (`mm -> m`), exact RPY, exact axes & drive signs, exact per-part CAD mass/COM/inertia tensors combined by Parallel Axis Theorem, and positive-definite + triangle-inequality checks on every link.
- **Honest scope distinction & electrical reference omissions:**
  - **412-part complete electronic mechanism (`complete_mechanism_with_electronics`, `--strict-complete`):** Includes the 355 rigid structural parts + 2 real fixed palm electronics parts (`wrist_interposer` FR-4 PCB, `wrist_loom_band` elastomer saddle tie) = **357 weighed rigid/fixed parts** (exact mass computed directly from the validated neutral CAD manifest and `slim/loads/ledger.py` density/mass rules). Explicitly omits all **55** electrical `process="reference"` parts (25 deformable loose-wire looms: 15 articulated/joint-crossing + 10 palm spans; 20 rear motor tap keepout envelopes; 10 interposer connector keepout boxes) from URDF mass, inertia, visual, and collision geometry — never faking fixed mass or rigid visuals for articulated wiring.
  - **355-part structural mechanism (`structural_mechanism_without_electronics`):** Partial 4-module export (`fingers`, `thumb`, `palm`, `drives`), zero invented electronics. Rejected when `--strict-complete` is passed.
- **Coordination with `slim/loads/ledger.py`:** Delegates per-part checks to `ledger.check_part` (when available) and matches `ledger.MESH_COM_MM` (0.25 mm for lofted NURBS tip quadrature drift) while keeping `ledger.STATION_MM` (0.05 mm) strictly on drive and screw stations. Any mesh-vs-CAD COM drift above `STATION_MM` is explicitly recorded in `model_manifest.json`.
- **Visuals vs collision proxies:** Exact CAD neutral STLs grouped by `(link, CAD color)` for visuals; documented `vhacdx` convex hull decomposition proxies for collision (volume ratios and hull counts recorded in `model_manifest.json`). Portable relative paths only (`meshes/visual/...`, `meshes/collision/...`).
- **Witness frames:** `wrist_mount`, `<digit>_tip_skin`, `<digit>_tip_hard_end`, `<digit>_tip_pad_skin` as zero-mass fixed links (with `<mujoco><compiler fusestatic="false" strippath="false" discardvisual="false"/></mujoco>` so MuJoCo preserves fixed witness frames and relative mesh paths).
- **Companion coupled-limit broad screen & pinned motion guard:**
  - `check-pose` judges the bare hand. Add `--plate` for the hand with its Plate cover, which needs more curl room (`plate_ok`, `plate_curl_gap_mm`).
  - Plain URDF cannot express Slim's coupled clearances. `tools.urdf.limits.validate_pose` (and `coupled_limits.json`) retains 20-axis manual pose validation as a **BROAD SCREEN ONLY** — it dynamically reads per-digit `pip_derate` (`pip_caps_deg` for all fingers, keeping `little_pip_cap_deg` for backwards compatibility), `spread_plan` (`min_gap`, `curl_gap`), and `coupled_curl_warnings` from the authoritative `slim.profile`, while explicitly disclaiming that it misses thumb links, palm, covers, deformable wires, and swept paths and **NEVER** constitutes clearance proof or arbitrary move approval.
  - `tools.urdf.limits.validate_coupled_limits_spec` fails closed if `skeleton_sha256`, `pip_derate`, `spread_plan`, `joint_limits_deg`, or `motion_guard_pinned` disagree with the authoritative `slim.profile`.
  - For fail-closed path checking against the exact pinned Plate inventory (`slim/architecture/motion_inventory.json` + `motion_allowlist.json`), use `tools.urdf.limits.validate_staged_move` / `validate_arbitrary_move` or `python -m tools.urdf check-move`. Unlisted, refused (e.g. `rest -> fist`), stale-skeleton, or unverified arbitrary moves are blocked fail-closed.
- **Explicit non-claims:** Do **not** treat this URDF as proof of working grips, grasp stability, contact friction fidelity, bearing/structural ratings, or an actuator control protocol.

## Reproducible Commands
1. **Export neutral Slim CAD** (single-threaded OCCT cap before any CAD import):
```bash
PYTHONPATH=/path/to/hand20 \
taskset -c 4 nice -n 15 timeout -k 20 600 \
  /path/to/cad_venv/bin/python /path/to/ops/cap/one_thread.py \
  -m slim.build --variant mechanism --module fingers --module thumb --module palm --module drives \
  --pose neutral --final --out /path/to/slim_export
```

2. **Export portable URDF bundle**:
```bash
PYTHONPATH=/path/to/hand20:/path/to/delivery/hand20 \
taskset -c 4 nice -n 15 timeout -k 20 300 \
  /path/to/urdf_venv/bin/python -m tools.urdf export \
  --manifest /path/to/slim_export/manifest.json \
  --out /path/to/hand20_slim_urdf
```

3. **Verify outside dev tree with Pinocchio, MuJoCo, and `check_urdf`**:
```bash
PYTHONPATH=/path/to/hand20:/path/to/delivery/hand20 \
taskset -c 4 nice -n 15 timeout -k 20 180 \
  /path/to/urdf_venv/bin/python -m tools.urdf verify \
  --urdf-dir /path/to/hand20_slim_urdf \
  --manifest /path/to/slim_export/manifest.json \
  --out /path/to/verification
```

4. **Run pytest regression suite**:
```bash
PYTHONPATH=/path/to/hand20:/path/to/delivery/hand20 \
HAND20_URDF_DIR=/path/to/hand20_slim_urdf \
HAND20_SLIM_MANIFEST=/path/to/slim_export/manifest.json \
  /path/to/urdf_venv/bin/pytest /path/to/delivery/hand20/tools/urdf/test_urdf.py -v
```
