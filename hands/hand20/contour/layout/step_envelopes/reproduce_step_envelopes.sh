#!/usr/bin/env bash
# Single reproducible command for Contour v4.2 complete 399-solid STEP export & native XCAF validation.
# Portable: zero hardcoded host/user paths; 1 CPU (taskset), nice 15, timeout, optional one_thread.py.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_ROOT="$(cd "$HERE/../../../../.." && pwd)"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"
CORE="${CORE:-0}"
TIMEOUT_S="${TIMEOUT_S:-300}"
MECH_STEP_DIR="${MECH_STEP_DIR:?Set MECH_STEP_DIR to dir with mechanical-only neutral/graceful STEPs}"
GLB_DIR="${GLB_DIR:?Set GLB_DIR to dir with neutral/graceful GLBs}"
OUT_DIR="${OUT_DIR:?Set OUT_DIR to output directory}"

mkdir -p "$OUT_DIR/step" "$OUT_DIR/results" "$OUT_DIR/logs"
# Copy verbatim mechanical-only 383-solid STEPs alongside complete 399-solid STEPs
for pose in neutral graceful; do
    if [[ -f "$MECH_STEP_DIR/contour_v42_${pose}.step" ]]; then
        cp -f "$MECH_STEP_DIR/contour_v42_${pose}.step" "$OUT_DIR/step/contour_v42_${pose}_mech383.step"
    fi
done
export PYTHONPATH="$SRC_ROOT/hands:$SRC_ROOT:${PYTHONPATH:-}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
    "${RUNNER[@]}" -m hand20.contour.layout.step_envelopes.envelopes \
    --mech-step-dir "$MECH_STEP_DIR" --out "$OUT_DIR" \
    2>&1 | tee "$OUT_DIR/logs/step_envelopes_build.log"

taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
    "${RUNNER[@]}" -m hand20.contour.layout.step_envelopes.verify \
    --mech-step-dir "$MECH_STEP_DIR" --glb-dir "$GLB_DIR" --out "$OUT_DIR" \
    2>&1 | tee "$OUT_DIR/logs/step_envelopes_verify.log"

taskset -c "$CORE" nice -n 15 timeout 60 \
    "$PY" -B "$HERE/test_step_envelopes.py" --out "$OUT_DIR" \
    2>&1 | tee "$OUT_DIR/logs/step_envelopes_test.log"
