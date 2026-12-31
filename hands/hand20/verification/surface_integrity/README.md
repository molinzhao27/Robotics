# HAND20 Surface Integrity & Self-Intersection Audit (`verification/surface_integrity`)

Independent, read-only topological and geometric integrity audit for exported HAND20 meshes (`.stl`, `.glb` + `manifest.json`, `.npz`, or export directories). Uses existing NumPy/SciPy dependencies only — zero new mandatory dependencies, zero geometry auto-repair.

## What It Detects

1. **Exact transverse self-intersections (no depth cut-off for strict FAIL):** Uniform 3D spatial hash broad-phase + exact vectorized Moller-Trumbore edge-vs-triangle piercing (`plane depth > 1e-9 mm` and strictly inside triangle `> 1e-7 mm`):
   - **Nonadjacent pairs** (0 shared vertices): tests all 6 edges (3 of A vs B, 3 of B vs A).
   - **Shared-vertex folds** (1 shared vertex): tests ONLY the 2 opposite edges not incident on the shared vertex, catching pinched shared-vertex folds without flagging legitimate manifold vertex fans.
   - **Shared-edge pairs** (`>= 2` shared vertices): excluded from transverse piercing (legitimate manifold edge touching) and audited separately via adjacent dihedral fold angles (`>= 175°`).
   - **Depth reporting buckets:** `gross` (`>= 0.02 mm`) vs `fine` (`< 0.02 mm`) are reported for triage while ANY genuine crossing fails strict runs.
   - **Near-contact / grazing & coplanar touching:** classified separately from transverse crossings.
2. **Topology & winding:** Open rims (`boundary_edges`, `open_rim_loops`), non-manifold edges (`count > 2`), inconsistent winding / flipped normals, inverted negative-volume closed shells, degenerate triangles (duplicate vertex, tiny area `< 1e-8 mm²`, tiny edge `< 1e-6 mm`), and disconnected islands.
3. **Actionable witnesses:** Exact offending triangle pairs `(face_a, face_b)`, kind (`nonadjacent_transverse` / `shared_vertex_transverse`), 3D crossing coordinates `(x, y, z)`, penetration depth (mm), and 5 mm spatial hotspot clusters.

## Dependencies

Requires only `numpy` and `scipy` (already in `hands/hand20/requirements.txt`). Zero optional or third-party dependencies required.

## Usage

Run from `hands/hand20` on 1 CPU:

```sh
# Unit tests & positive/negative/nearly-touching controls
python -m pytest -q verification/surface_integrity/test_surface_integrity.py

# Audit exported cover bodies from an export directory or STL/GLB file
python -m verification.surface_integrity /path/to/export /path/to/skin.stl \
  --out .work/surface-integrity --strict
```
