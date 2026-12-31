# HAND20 CAD Export (Historical Baseline v1.x)

> [!NOTE]
> **Historical reference only.** `build.py` exports the earlier Baseline v1.x hand (`handcad/`). For the sole active **HAND20 R120 L8** main design (`416` `working` primary, `412` bare `mechanism`, `443` `mechanical` Plate, plus secondary `balanced`/`organic` skins), run `python -m slim.build` and `python -m tools.working_hand` (see [slim/docs/build.md](../slim/docs/build.md) and [reproduce.md](reproduce.md)). The manifest, STEP, GLB, and BOM schemas below still apply to Slim exports.

Run from `hands/hand20` with Python 3.12. Install the export dependencies once.
Use a dedicated output directory for each pose and selection.

```sh
python -m pip install -r requirements.txt
python -m pytest -q tests/test_export.py
python build.py --variant all --pose neutral --final --out output/neutral
python build.py --variant balanced --pose rest --out output/balanced-rest
python build.py --module drives --module transmission --out output/couplings
python build.py --variant organic --module organic --pose rest --out output/organic-rest
python build.py --variant mechanical --diagnostic --out output/diagnostic
```

The defaults are bare `mechanism`, all of its modules, `neutral`, strict export and
`output/`. For a batch use `--variant all` with all modules. This writes four
standalone directories named `mechanism`, `balanced`, `organic` and `mechanical`.
Each covered assembly includes the same mechanism and one cover. Builders run once
for shared parts. The exporter checks the original mesh digest before copying each
shared STL and validates each finished assembly independently. A later failure leaves
earlier completed variants in place. Keep notes and slicer projects outside these
directories. Rebuilding replaces a previously generated directory after validation
and refuses a destination containing unrelated files.

For a subset repeat `--module` with any of `fingers`, `thumb`, `palm`, `drives`,
`transmission`, `electronics` and the selected cover's name. A cover-only export
can be placed over the bare assembly at the same pose and origin. The named poses
come from `config/skeleton.json`. They include `neutral`, `personal`, `spread`, `rest`, `pinch`
and `fist`. For Python callers, `handcad.assembly.collect(variant, modules)` returns
neutral world parts. `handcad.assembly.build(variant, pose, modules)` returns posed
world parts. Omit the module selection for a complete assembly.

## Pose-aware covers

Organic supplies the complete cover in the requested pose. Balanced and mechanical
use rigid placement unless their module sets `POSED_WORLD = True`. The same
protocol applies to the CLI and `assembly.build`.

* A rigid builder implements `build()` in neutral wrist coordinates. Assembly
  moves each part once with its link, equivalent to `part.posed(pose)`.
* A pose-aware builder implements `build(pose="neutral")`. Assembly calls
  `build()` for neutral and `build(pose)` for other requests. The argument is
  the supplied pose name or, for Python callers, a joint-angle mapping. Return
  every part in **posed world mm**, including any rigid attachments. Assembly
  applies no further displacement. Each part still needs a link as a reference
  frame for its mesh.
* Optionally declare `SUPPORTED_POSES` as a collection of accepted names.
  Reject unsupported inputs or failed deformations with `ValueError`. In strict
  mode the export fails. Diagnostic mode reports the error and can export the
  remaining mechanism. The exporter never retries with a neutral cover.

Each manifest part has `pose_mode` set to `rigid` or `posed_world`. For
`posed_world`, the mesh is a snapshot of that pose, expressed in its current
link frame. To compare two poses, rebuild the cover for each one. Applying a
second rigid transform to a deployed skin gives an incorrect result. Use the
neutral design for fabrication review. A deformed snapshot establishes neither
material feasibility nor contact clearance.

## Files and units

All paths in `manifest.json` are relative to its directory. Read `schema`
(`hand20.export.v1`), `variant`, `modules`, `pose`, `diagnostic` and `errors` first.

| File | Use |
| --- | --- |
| `assembly.step` | Named, colored, unfused components in world millimetres. Import as an assembly. |
| `assembly.glb` | Standalone triangle scene in metres with one named node per part. Import directly in Blender or a glTF viewer. |
| `stl/*.stl` | Binary print meshes, one per printed part instance. Import as mm. Choose the material, orientation, supports and bed placement separately. |
| `reference/*.stl` | All other geometry, including purchased, machined, cast, textile and reference components. Exclude from the print queue. |
| `bom.csv`, `bom.json` | One unit per modeled instance. JSON also totals by process and by known SKU. Reference rows describe included geometry or keepouts and are excluded from SKU totals. Count only one variant for a single hand. |
| `manifest.json` | Component table, joint angles in degrees, frames, source configuration digest, library versions, STEP readback and errors. |

The wrist is the origin. +X points toward the little finger, +Y toward the tips,
+Z toward the back of the hand. GLB maps CAD `(x,y,z)` to `(x,z,-y) * 0.001`
with Y up. Blender's glTF importer handles the axis change. The GLB contains a
static pose with linearized base colors. It has no animation or joint rig.

Each entry of `parts` has a unique `name` shared with STEP and GLB, `link` (alias
`body`), `group` (alias `kind`), `builder`, `meta`, `quantity`, `sku`, `material`,
`process`, sRGB `color`, `printable`, `stl`, `stl_sha256`, `triangles`, `solids`,
CAD `volume_mm3`, world centroid `center_mm`, world mesh limits `bounds_mm` and
placement matrices. Four-by-four matrices are stored row by row and multiply
homogeneous column vectors on the left. STL itself carries no units or placement.
The vertices are link-local millimetres, so `body_from_stl` is identity in v1.

```python
import json
from pathlib import Path
import numpy as np
import trimesh
from handcad.skeleton import frames

root = Path("output/neutral/mechanism")
manifest = json.loads((root / "manifest.json").read_text())
live = frames("pinch")
for part in manifest["parts"]:
    if part["pose_mode"] != "rigid":
        continue  # Rebuild the cover at pinch instead.
    mesh = trimesh.load_mesh(root / part["stl"])
    mesh.apply_transform(live[part["link"]] @ np.asarray(part["body_from_stl"]))
    # For the saved pose instead, apply part["world_from_stl"] to the original mesh.
```

For a simulator in SI units, scale both lengths and translations by 0.001 once.
Use the neutral all-module export for kinematics. Review each part's `meta` for
source information, material assumptions, included components and flexible routes.

## Validation boundary

Strict export checks unique names, groups, links, joint limits and the selected
builders. When drives are selected, each of the 20 axes needs one purchased unit
on its parent. Every print needs one valid CAD solid and one connected volume
mesh. All written STLs are reopened and must enclose volume within 0.5% of CAD.
The mesher retries with finer deflection before failing. STEP is reopened by
component name to check color, validity, solid count, centroid within 0.01 mm and
volume within the larger of 0.01 mm³ or 0.01%. Its generated timestamp is set to
the Unix epoch for reproducibility. GLB nodes are reopened to check triangle
counts and world bounds within 0.001 mm.

Strict errors exit nonzero. `--diagnostic` records problems in `errors`, can skip
missing builders and failed parts, and sets failed assembly paths to null. It
still fails if no part can be exported. Never release a diagnostic folder. A
successful export covers file integrity for the selected modules only. The
exporter does not validate skin strain, harness flex, clearances, strength,
bearing loads, printer limits or actuator fit.
