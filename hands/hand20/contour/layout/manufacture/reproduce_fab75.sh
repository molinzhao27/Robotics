#!/usr/bin/env bash
# Single-core (nice 15, taskset), timeout-bounded standalone runner for Contour fab75 passive PETG palm frame.
# Keeps v52 wrist & distal_shelves unchanged, replaces ONLY distal_floor with v75 arch-relieved floor,
# reproduces v57 skirt interference as negative control, and measures full 0..83.5 deg coupled 3D thumb gap.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${OUT_DIR:-$HERE/../../../../out}"
HAND20_ROOT="${HAND20_ROOT:-}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"

mkdir -p "$OUT_DIR/logs"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

CMD=("${RUNNER[@]}" "$HERE/rp_frame_v75.py" --out "$OUT_DIR")
if [[ -n "$HAND20_ROOT" ]]; then
    CMD+=(--hand20 "$HAND20_ROOT")
fi

if command -v taskset >/dev/null 2>&1 && command -v timeout >/dev/null 2>&1; then
    taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-300}" "${CMD[@]}" 2>&1 | tee "$OUT_DIR/logs/fab75.log"
else
    nice -n 15 perl -e 'alarm shift; exec @ARGV or die $!' "${TIMEOUT_S:-300}" "${CMD[@]}" 2>&1 | tee "$OUT_DIR/logs/fab75.log"
fi
