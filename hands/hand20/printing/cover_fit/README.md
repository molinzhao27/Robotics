# Plate fit on the R120 L8 hand

This is a standalone comparison of production parts and print projects. It does not edit the hand, an inventory, a guard or a slicer project. See the companion engineering note for the decisions.

## Reproduce on a fresh copy

Use the HAND20 environment with its CAD and motion dependencies plus VTK, SciPy, trimesh, manifold3d and python-fcl. Start at the HAND20 root with the production profile, wire files and the G1 guard listed in the report. Keep the corresponding bare and Plate proof folders beside their neutral exports. The local reference supplies only link-local meshes for comparison.

Set the directory variables below to the two production neutral exports, the print project library root, the local mesh reference and fresh output locations. `PLAN` is the earlier library classification JSON. `REGISTER` is the separate Round OK registration. Use the supplied production waypoints and contacts. The commands use one CPU. Apply the host's resource limits outside this block.

```bash
set -euo pipefail
export PYTHONPATH="$PWD" PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export VTK_SMP_IMPLEMENTATION_TYPE=Sequential VTK_SMP_MAX_THREADS=1
export TBB_NUM_THREADS=1 RAYON_NUM_THREADS=1
u=printing/cover_fit
run_cover() { python -B ../ops/cap/one_thread.py "$u/$1.py" "${@:2}"; }
input=(--plate "$PLATE" --proof "$PROOF" --cache "$CACHE")
run_cover projects "${input[@]}" --library "$LIBRARY" --plan "$PLAN"
run_cover surfaces "${input[@]}" --library "$LIBRARY" --reference "$LOCAL_REFERENCE"
run_cover clearance "${input[@]}" --bare "$BARE" --waypoints "$WAYPOINTS" \
    --contacts "$CONTACTS" --register "$REGISTER"
run_cover contacts "${input[@]}"
run_cover local "${input[@]}"
run_cover check "$PROOF"
```

Only after the exact solid check confirms the original 8b corner interference, use the following commands to make a separate optional panel and check its installation.

```bash
run_cover panel8b "${input[@]}" --output "$PANEL"
run_cover installation "${input[@]}" --output "$PANEL"
run_cover readback "${input[@]}" --output "$PANEL"
run_cover check "$PROOF" --panel "$PANEL"
```

The STEP uses the palm frame in millimetres. The STL is already in print orientation. Keep the production panel and any revised print project separate. A new assembly containing a replacement would need its own export and verification.

## Reading the results

* `placement.json` identifies the production inputs and gives each link's neutral world transform. Use `P.frames(q)[link]` for other poses. For a project point already on the bed, multiply by the inverse of `source_to_bed` before applying that link transform.
* `projects.json` lists complete project and mesh hashes. The shape comparisons use rigid transforms only. For differing triangulations, the sample maximum is a nearest-surface measurement in each direction. It is not a bound over the continuous surface.
* `production.json` covers the 27 printed parts and four replacement screws against the 443-part assembly. `projects_fit.json` changes the eight alternate meshes and checks every pair involving them. A fixed pair has no relative joint motion. The near list keeps the smallest reserve by group among gaps up to 3 mm. A missing group had no gap in that range. Sweep records give the tightest samples the interval check needed to evaluate.
* `local.json` compares selected independently generated parts against production and records exact fixed-seat intersections. The thumb cap and nail solids in the cache are both local to `thumb_ip`. Intersect them directly and sum the volumes of the common solids. Their identical `world_from_local` applies only when placing them on the hand. `contacts.json` reports separate intersections of the tessellated surfaces.
* `panel8b.json` identifies the optional solid, bed mesh and hook relief. `installation.json` reports 25 positions with both cuff screws out. Intersections at the frame and insert seats are sampled. For other nearby parts, the lower bound on mesh clearance for a translation of length L is half the sum of its endpoint gaps minus L/2. Subdivide any unresolved interval before accepting it.
* `readback.json` checks each lip on the reimported STEP and measures the rib clearance on that solid and on the actual bed STL after undoing its placement.
