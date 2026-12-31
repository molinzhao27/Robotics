# Contour v4.2 Full-399 Opposed-Pinch Validation (`hand20/contour/pinch_validation`)

Independent full-399 CAD validation of the additive opposed index pinch poses (`tip_pair_bare`, `tip_pair_cover`) on original Contour v4.2 geometry (`0` omitted parts, `0` supplemental tip edits).

## What This Validates Beyond 279-Mesh / 6-Sample Checks
- **All 399 parts driven live:** `palm_v04` + moving spread linkage (`16` parts) + `16` palm reference envelopes + `core34` thumb + `metal_v42` + all `8` miter-gear cassettes (with live `pinion_angle`) + live `c0.3` (`ss045`) swept cable strands/drums/wheels/stops (`0` omitted parts).
- **31+ continuous transition stages** (`rest -> tip_pair_bare` and `rest -> tip_pair_cover`) plus 6 extra dense approach samples in `α ∈ [0.88, 0.99]` (`37` samples per trajectory).
- **Endpoint narrow-phase exact OCCT B-Rep closest contacts** (`BRepExtrema_DistShapeShape`) on target tip-to-pad, guard pairs (`distal_fork`, `tip_screw`, `thumb_ip_tip`, `thumb_ip_blade`), index cable strands vs. carrier/bridges/palm/thumb, spread linkage, and all 8 miter gear pairs.
- **4 adversarial negative controls:** over-closed `+3°` DIP clash, inverted `index_mcp` gear phase, thumb kinematic rule violation, and part-omission guard.
- **Deliverables:** Full 399-part posed GLBs (`contour_v42_{tip_pair_bare,tip_pair_cover}_399.glb`), machine-readable JSON audit (`pinch68_full399_audit.json`), and clearance visualization (`pinch68_clearance_audit.png`).

## Reproducible Run
```bash
PY=/path/to/venv/bin/python \
ONE_THREAD=/path/to/one_thread.py \
HAND20_ROOT=/path/to/snapshots/layout50/hand20 \
POSES_JSON=/path/to/orig399/tip_pair_poses.json \
OUT_DIR=/path/to/out \
CORE=0 TIMEOUT_S=480 STAGES=31 \
./hand20/contour/pinch_validation/reproduce_pinch68.sh
```

## Claim Boundary & Limitations
- **Supplemental option only:** Preserves all existing nominal poses (`pinch_index` untouched).
- **No rated forces or physical grip claims:** Purely kinematic/geometric FCL & exact B-Rep clearance verification; friction, elastomer compliance, and motor torque limits are not certified here.
- **Separates intended engagements from true collisions:** Same-digit structural fasteners/bearings/cable-groove contacts are explicitly excluded from unintended-contact counts while all non-target inter-body, cable-vs-carrier/bridges/palm/thumb, thumb-vs-palm, and 8-gear-pair clearances are audited.
