# Contour Native FreeCAD 26.3 Inspection Assemblies (`hand20/contour/native`, `fork-native81`)

Macro-free native FreeCAD 26.3 (`.FCStd`) static inspection assemblies supporting BOTH:
- **`--variant fork_revision` (current build):** Experimental dorsal-slot fork revision 399 (`neutral` + `graceful`), replacing **12 parts** (`distal_fork`, `distal_tip`, standardized `ISO 4762 M1.6x3` `tip_screw` on index, middle, ring, and little) while keeping 387 parts untouched.
- **`--variant v42` (retained baseline support):** Original exact Contour v4.2 399 baseline.

## Reproducible Build & Fresh-Process Verification
```bash
FC_APP=/path/to/FreeCAD_26.3/squashfs-root/AppRun \
VARIANT=fork_revision \
STEP_DIR=/path/to/opus-fork/out/step \
GLB_DIR=/path/to/opus-fork/out/glb \
BOM_JSON=/path/to/opus-fork/out/bom_fork_revision_399.json \
POSES_JSON=/path/to/base81/hand20/contour/layout/config/poses.json \
OUT_DIR=/path/to/out \
LOG_DIR=/path/to/logs \
CORE=0 TIMEOUT_S=540 \
./hand20/contour/native/reproduce_fork_native81.sh
```

## Model Tree & Limitations
- **`Mechanical_383`** (`Palm`, `Thumb`, `Index`, `Middle`, `Ring`, `Little` → `Metal_Structure`, `Gears`, `Cable`, `Actuators`) + **`ReferenceEnvelopes_16`** (35% translucent keepouts: 1 PCB, 10 plugs, 5 wrist looms; press **Space** to toggle).
- **`README`** & **`BOM_And_Joints`** spreadsheet (zero macros, zero `*Python*` objects, zero host paths or off-host links).
- **Limitations:** Experimental bare CAD study only (not machined, printed, load-tested, or torque-certified in PA12; `M1.6x3` stock not checked); 16 `ref_env_*` solids remain unmeasured placeholders; verified headless on Linux FreeCAD 26.3.
