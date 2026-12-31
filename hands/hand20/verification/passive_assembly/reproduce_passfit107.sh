#!/usr/bin/env bash
# Single-core (nice 15, taskset), timeout-bounded runner for passfit107 hardware tradeoff & assembly sweeps.
# Writes clean outputs to out/ and bulk logs to _logs/ (outside out/).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$HERE/../../.." && pwd)"
OUT_DIR="${OUT_DIR:-$ROOT_DIR/out}"
LOG_DIR="${LOG_DIR:-$ROOT_DIR/_logs}"
PY="${PY:-python3}"
ONE_THREAD="${ONE_THREAD:-}"
PASSBUILD_DIR="${PASSBUILD_DIR:?Set PASSBUILD_DIR to a passive_kit output directory}"
BASE100_DIR="${BASE100_DIR:?Set BASE100_DIR to a hand20 source root}"

mkdir -p "$OUT_DIR" "$LOG_DIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1

if [[ -n "$ONE_THREAD" ]]; then
    RUNNER=("$PY" -B "$ONE_THREAD")
else
    RUNNER=("$PY" -B)
fi

taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-300}" \
    "${RUNNER[@]}" "$HERE/audit_hardware_tradeoff.py" \
    --passbuild "$PASSBUILD_DIR" --base100 "$BASE100_DIR" --out "$OUT_DIR" \
    2>&1 | tee "$LOG_DIR/audit_hardware_tradeoff.log"

PASSFIT107_REPORT="$OUT_DIR/passfit107_report.json" \
taskset -c "${CORE:-0}" nice -n 15 timeout "${TIMEOUT_S:-60}" \
    "$PY" -B -m pytest -v -o cache_dir="$LOG_DIR/pytest_cache" "$HERE/test_hardware_tradeoff.py" \
    2>&1 | tee "$LOG_DIR/pytest_passfit107.log"
