#!/usr/bin/env bash
# Portable single-core cold-build recipe for hand20/contour/layout (v4.2 ready, 399 parts).
# Zero hardcoded home paths; zero logs in source; all outputs & cold caches go strictly to OUT_DIR (--out).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${OUT_DIR:-$HERE/../../../out}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"

mkdir -p "$OUT_DIR/logs"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

run_bounded() {
    local secs="$1"; shift
    if command -v taskset >/dev/null 2>&1 && command -v timeout >/dev/null 2>&1; then
        taskset -c "${CORE:-0}" nice -n 15 timeout "$secs" "$@"
    else
        nice -n 15 perl -e 'alarm shift; exec @ARGV or die $!' "$secs" "$@"
    fi
}

run_bounded "${TIMEOUT_S:-900}" \
    "${RUNNER[@]}" "$HERE/assemble.py" --out "$OUT_DIR" "$@" \
    2>&1 | tee "$OUT_DIR/logs/assemble_v42.log"

# Single-core cold gear tessellation in test_layout_v42.py takes ~70-90s; bound at 360s+ and verify all 5 poses incl. rest.
run_bounded "${TEST_TIMEOUT_S:-360}" \
    "${RUNNER[@]}" "$HERE/tests/test_layout_v42.py" --out "$OUT_DIR" --poses neutral,rest,graceful,fist,pinch_index \
    2>&1 | tee "$OUT_DIR/logs/test_v42.log"
