#!/usr/bin/env bash
# Single reproducible command for Contour v4.2 native FreeCAD 26.3 inspection assemblies (.FCStd).
# Portable: zero hardcoded host/user paths; 1 CPU (taskset), nice 15, explicit timeouts.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FC_APP="${FC_APP:?Set FC_APP to FreeCAD 26.3 AppRun binary (or freecad python wrapper)}"
STEP_DIR="${STEP_DIR:?Set STEP_DIR to dir containing contour_v42_neutral_complete399.step}"
BOM_JSON="${BOM_JSON:?Set BOM_JSON to bom_399_verified.json}"
POSES_JSON="${POSES_JSON:-}"
STEP_AUDIT_JSON="${STEP_AUDIT_JSON:-}"
MECH383_STEP="${MECH383_STEP:-}"
OUT_DIR="${OUT_DIR:?Set OUT_DIR to output directory}"
CORE="${CORE:-0}"
TIMEOUT_S="${TIMEOUT_S:-300}"

mkdir -p "$OUT_DIR/fcstd" "$OUT_DIR/results" "$OUT_DIR/logs"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1

POSES_ARG=()
[[ -n "$POSES_JSON" ]] && POSES_ARG=(--poses "$POSES_JSON")
AUDIT_ARG=()
[[ -n "$STEP_AUDIT_JSON" ]] && AUDIT_ARG=(--step-audit "$STEP_AUDIT_JSON")
MECH_ARG=()
[[ -n "$MECH383_STEP" ]] && MECH_ARG=(--mech383-step "$MECH383_STEP")

for pose in neutral graceful; do
    taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
        "$FC_APP" python "$HERE/build_freecad.py" \
        --step "$STEP_DIR/contour_v42_${pose}_complete399.step" \
        --bom "$BOM_JSON" \
        "${POSES_ARG[@]}" \
        --pose "$pose" \
        --out "$OUT_DIR/fcstd/contour_v42_${pose}_399.FCStd" \
        2>&1 | tee "$OUT_DIR/logs/build_${pose}.log"
done

taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
    "$FC_APP" python "$HERE/verify_freecad.py" \
    --fcstd "neutral=$OUT_DIR/fcstd/contour_v42_neutral_399.FCStd" \
    --fcstd "graceful=$OUT_DIR/fcstd/contour_v42_graceful_399.FCStd" \
    --bom "$BOM_JSON" \
    "${AUDIT_ARG[@]}" \
    "${MECH_ARG[@]}" \
    --run-negative-controls \
    --report "$OUT_DIR/results/native65_freecad_audit.json" \
    2>&1 | tee "$OUT_DIR/logs/verify_native65.log"
