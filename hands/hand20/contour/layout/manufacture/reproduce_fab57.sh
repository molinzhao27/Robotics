#!/usr/bin/env bash
# Single-core (nice 15, taskset), timeout-bounded standalone cold runner for Contour RP-only 3-piece palm frame.
# Rebuilds all 3 pieces cold from live CAD in the current hand20 tree (no --v52-out required).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${OUT_DIR:-$HERE/../../../../out}"
V52_OUT_DIR="${V52_OUT_DIR:-}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"

mkdir -p "$OUT_DIR/logs"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

CMD=("${RUNNER[@]}" "$HERE/rp_frame_v57.py" --out "$OUT_DIR")
if [[ -n "$V52_OUT_DIR" ]]; then
    CMD+=(--v52-out "$V52_OUT_DIR")
fi

if command -v taskset >/dev/null 2>&1 && command -v timeout >/dev/null 2>&1; then
    taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-300}" "${CMD[@]}" 2>&1 | tee "$OUT_DIR/logs/fab57.log"
else
    nice -n 15 perl -e 'alarm shift; exec @ARGV or die $!' "${TIMEOUT_S:-300}" "${CMD[@]}" 2>&1 | tee "$OUT_DIR/logs/fab57.log"
fi
