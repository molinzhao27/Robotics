# `contour.opposition` — Real 3D-Surface Opposed Index Pinch Solver & FCL Verifier

Portable, additive 3D-surface pinch solver for HAND20 Contour (`399`-part assemblies). Solves two separate unpowered geometric precontact poses (`tip_pair_bare` / `index_near` and `tip_pair_cover`) directly on actual triangle meshes via FCL + `trimesh` without overwriting nominal `pinch_index`, substituting capsule proxies, or claiming powered grip.

## Run (Portable, Single-CPU)

```sh
# Candidate 1: Original 399 (preserves orig399 schema for parallel 399-body approach validator)
python -m contour.opposition.solve \
  --config-dir contour/layout/config \
  --glb-neutral contour_v42_neutral.glb \
  --glb-pinch contour_v42_pinch_index.glb \
  --candidate-name orig399 \
  --out out/orig399

# Candidate 2: Fitted 399 with re-lofted tip70 (outward winding verified)
python -m contour.opposition.solve \
  --config-dir contour/layout/config \
  --glb-neutral contour_fitted_neutral.glb \
  --glb-pinch contour_fitted_pinch_index.glb \
  --candidate-name fitted71 \
  --cross-check-poses out/orig399/tip_pair_poses.json \
  --out out/fitted71

# Candidate 3: Adopted 399 Fork Revision (`fork_revision`, experimental unpowered hard-body study)
python -m contour.opposition.solve \
  --config-dir contour/layout/config \
  --glb-neutral contour_fork_neutral.glb \
  --glb-pinch contour_fork_pinch_index.glb \
  --candidate-name fork_revision \
  --out out/fork_revision

# Targeted verification & negative-control tests (run against any candidate report)
CONTOUR_OPPOSITION_REPORT=out/orig399/opposition_report.json python -m pytest -q contour/opposition/test_opposition.py
CONTOUR_OPPOSITION_REPORT=out/fitted71/opposition_report.json python -m pytest -q contour/opposition/test_opposition.py
CONTOUR_OPPOSITION_REPORT=out/fork_revision/opposition_report.json python -m pytest -q contour/opposition/test_opposition.py
```

## Current `fork_revision` Goals & Holds
- **Experimental covered-pose advance (`tip_pair_cover`, hard bodies only):** `1.775 mm` target-pad separation on hard bodies — **not** an actual gloved verification (white knit cover / liner thickness, drape, and contact compliance are not modeled here).
- **Bare pose (`tip_pair_bare`) status:** Failed opposition/gap screen on `fork_revision` hard bodies; kept explicitly as a failed/open check rather than masked.
- **Unpowered hold:** Geometric FCL triangle-mesh proximity, rigid-body registration audit, and static Jacobian force bounds only; **never promote to a powered grip, motor, or physical qualification claim**.

## Limitations
- Geometric FCL triangle-mesh proximity, rigid-body registration audit, and static Jacobian force bounds only; no dynamic contact simulation, measured friction, or powered grip claim.
- Requires watertight outward-wound GLB meshes for exact surface normals; any repaired negative-volume winding is explicitly reported in `inverted_winding_repaired`.
