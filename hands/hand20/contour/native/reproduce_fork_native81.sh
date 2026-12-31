#!/usr/bin/env bash
# Single portable reproducible command for Contour fork_revision (or v42) native FreeCAD 26.3 assemblies.
# Bounded 1 CPU (taskset), nice 15, explicit timeouts; logs written outside out/; zero host paths.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FC_APP="${FC_APP:?Set FC_APP to FreeCAD 26.3 AppRun binary}"
VARIANT="${VARIANT:-fork_revision}"
STEP_DIR="${STEP_DIR:?Set STEP_DIR to dir with complete399 STEP files}"
GLB_DIR="${GLB_DIR:-}"
BOM_JSON="${BOM_JSON:?Set BOM_JSON to bom_fork_revision_399.json (or bom_399_verified.json)}"
POSES_JSON="${POSES_JSON:-}"
OUT_DIR="${OUT_DIR:?Set OUT_DIR to clean output directory}"
LOG_DIR="${LOG_DIR:-$(dirname "$OUT_DIR")/logs}"
CORE="${CORE:-0}"
TIMEOUT_S="${TIMEOUT_S:-720}"

mkdir -p "$OUT_DIR/fcstd" "$OUT_DIR/results" "$LOG_DIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1

POSES_ARG=()
[[ -n "$POSES_JSON" ]] && POSES_ARG=(--poses "$POSES_JSON")
GLB_ARG=()
[[ -n "$GLB_DIR" ]] && GLB_ARG=(--glb-dir "$GLB_DIR")

for pose in neutral graceful; do
    taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
        "$FC_APP" python "$HERE/build_freecad.py" \
        --variant "$VARIANT" --pose "$pose" \
        --step "$STEP_DIR/contour_${VARIANT}_${pose}_complete399.step" \
        --bom "$BOM_JSON" "${POSES_ARG[@]}" \
        --out "$OUT_DIR/fcstd/contour_${VARIANT}_${pose}_399.FCStd" \
        2>&1 | tee "$LOG_DIR/build_${VARIANT}_${pose}.log"
done

taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
    "$FC_APP" python "$HERE/verify_freecad.py" \
    --variant "$VARIANT" \
    --fcstd-dir "$OUT_DIR/fcstd" \
    --step-dir "$STEP_DIR" \
    "${GLB_ARG[@]}" \
    --bom "$BOM_JSON" \
    --run-negative-controls \
    --report "$OUT_DIR/results/fork_native81_audit.json" \
    2>&1 | tee "$LOG_DIR/verify_${VARIANT}.log"
