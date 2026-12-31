#!/usr/bin/env bash
# Single portable reproducible command for full-399 Contour v4.2 opposed-pinch validation.
# Bounded 1 CPU (taskset), nice 15, explicit timeout, optional one_thread.py; zero host paths.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"
HAND20_ROOT="${HAND20_ROOT:?Set HAND20_ROOT to read-only snapshots/layout50/hand20}"
POSES_JSON="${POSES_JSON:?Set POSES_JSON to candidate orig399 tip_pair_poses.json}"
OUT_DIR="${OUT_DIR:?Set OUT_DIR to output directory}"
CORE="${CORE:-0}"
TIMEOUT_S="${TIMEOUT_S:-600}"
STAGES="${STAGES:-31}"

mkdir -p "$OUT_DIR/glb" "$OUT_DIR/results" "$OUT_DIR/plots" "$OUT_DIR/logs"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

taskset -c "$CORE" nice -n 15 timeout "$TIMEOUT_S" \
    "${RUNNER[@]}" "$HERE/validate_pinch.py" \
    --hand20-root "$HAND20_ROOT" \
    --poses-json "$POSES_JSON" \
    --out "$OUT_DIR" \
    --stages "$STAGES" \
    2>&1 | tee "$OUT_DIR/logs/pinch68_validate.log"
