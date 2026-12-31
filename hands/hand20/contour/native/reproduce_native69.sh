#!/usr/bin/env bash
# Single portable reproducible command for Contour native69 dual-set FreeCAD 26.3 assemblies (.FCStd).
# Builds & independently reopen-verifies BOTH v4.2 baseline (bom68) AND fitted distal supports (core69, bare).
# Bounded 1 CPU (taskset), nice 15, explicit timeouts; zero hardcoded host paths.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FC_APP="${FC_APP:?Set FC_APP to FreeCAD 26.3 AppRun binary}"
V42_STEP_DIR="${V42_STEP_DIR:?Set V42_STEP_DIR to dir with contour_v42_neutral_complete399.step}"
FITTED_STEP_DIR="${FITTED_STEP_DIR:?Set FITTED_STEP_DIR to dir with contour_fitted_neutral_complete399.step}"
BOM_V42="${BOM_V42:?Set BOM_V42 to corrected bom68 bom_399_verified.json}"
BOM_FITTED="${BOM_FITTED:?Set BOM_FITTED to core69 bom_fitted_399.json}"
OLD_BOM="${OLD_BOM:-}"
FITTED_GLB_DIR="${FITTED_GLB_DIR:-}"
POSES_JSON="${POSES_JSON:-}"
OUT_DIR="${OUT_DIR:?Set OUT_DIR to output directory}"
CORE="${CORE:-0}"
TIMEOUT_S="${TIMEOUT_S:-540}"

mkdir -p "$OUT_DIR/fcstd" "$OUT_DIR/results" "$OUT_DIR/logs"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1

POSES_ARG=()
[[ -n "$POSES_JSON" ]] && POSES_ARG=(--poses "$POSES_JSON")
OLD_BOM_ARG=()
[[ -n "$OLD_BOM" ]] && OLD_BOM_ARG=(--old-bom "$OLD_BOM")
GLB_ARG=()
[[ -n "$FITTED_GLB_DIR" ]] && GLB_ARG=(--fitted-glb-dir "$FITTED_GLB_DIR")

for pose in neutral graceful; do
    taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
        "$FC_APP" python "$HERE/build_freecad.py" \
        --variant v42 --pose "$pose" \
        --step "$V42_STEP_DIR/contour_v42_${pose}_complete399.step" \
        --bom "$BOM_V42" "${POSES_ARG[@]}" \
        --out "$OUT_DIR/fcstd/contour_v42_${pose}_399.FCStd" \
        2>&1 | tee "$OUT_DIR/logs/build_v42_${pose}.log"

    taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
        "$FC_APP" python "$HERE/build_freecad.py" \
        --variant fitted --pose "$pose" \
        --step "$FITTED_STEP_DIR/contour_fitted_${pose}_complete399.step" \
        --bom "$BOM_FITTED" "${POSES_ARG[@]}" \
        --out "$OUT_DIR/fcstd/contour_fitted_${pose}_399.FCStd" \
        2>&1 | tee "$OUT_DIR/logs/build_fitted_${pose}.log"
done

taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
    "$FC_APP" python "$HERE/verify_freecad.py" \
    --fcstd-dir "$OUT_DIR/fcstd" \
    --bom-v42 "$BOM_V42" \
    --bom-fitted "$BOM_FITTED" \
    "${OLD_BOM_ARG[@]}" \
    "${GLB_ARG[@]}" \
    --report "$OUT_DIR/results/native69_dual_freecad_audit.json" \
    2>&1 | tee "$OUT_DIR/logs/verify_native69.log"
