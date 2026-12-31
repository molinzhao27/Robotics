#!/usr/bin/env bash
# Single-core, nice 15, timeout-bounded runner for Contour v4.2 manufacturing split & Kobra X print prep (399 parts).
# Portable on Linux & macOS; zero hardcoded home paths; NO slicer invoked.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT_DIR="${OUT_DIR:-$HERE/../../../../../out}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"

mkdir -p "$OUT_DIR/logs"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

CMD=("${RUNNER[@]}" "$HERE/export_kobra.py" --out "$OUT_DIR")
if command -v taskset >/dev/null 2>&1 && command -v timeout >/dev/null 2>&1; then
    taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-480}" "${CMD[@]}" 2>&1 | tee "$OUT_DIR/logs/fab38.log"
else
    nice -n 15 perl -e 'alarm shift; exec @ARGV or die $!' "${TIMEOUT_S:-480}" "${CMD[@]}" 2>&1 | tee "$OUT_DIR/logs/fab38.log"
fi
